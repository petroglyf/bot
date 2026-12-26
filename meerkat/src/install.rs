//! `meerkat install` / `meerkat uninstall`: run meerkat as a systemd user service.
//!
//! `install` (Linux only):
//!
//! 1. Copies the running `AppImage` (`$APPIMAGE`, or this executable) to
//!    `~/.local/bin/meerkat`.
//! 2. Writes `~/.config/systemd/user/meerkat.service` running `meerkat run` with the
//!    given flags, then enables and starts it.
//! 3. Enables lingering (`loginctl enable-linger`) so the service starts at boot without
//!    a login, unless it was already on.
//! 4. Unless `--no-udev`: installs `/etc/udev/rules.d/60-meerkat.rules` through `sudo`,
//!    giving access to Adafruit boards and the Azure Kinect.
//!
//! Everything it creates or changes is recorded in `~/.local/share/meerkat/install.json`,
//! and `uninstall` undoes exactly that.

use std::path::{Path, PathBuf};
use std::process::Command;

use serde::{Deserialize, Serialize};

/// The udev rule file `install` writes.
pub const UDEV_RULE: &str = "/etc/udev/rules.d/60-meerkat.rules";

const UDEV_RULES: &str = "\
# Installed by `meerkat install`; removed by `meerkat uninstall`.
# Adafruit boards (CircuitPython Feathers): serial access.
SUBSYSTEM==\"tty\", ATTRS{idVendor}==\"239a\", MODE=\"0666\"
# Azure Kinect DK: depth/color camera, microphone array, firmware.
SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097a\", MODE=\"0666\"
SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097b\", MODE=\"0666\"
SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097c\", MODE=\"0666\"
SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097d\", MODE=\"0666\"
SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"045e\", ATTRS{idProduct}==\"097e\", MODE=\"0666\"
";

/// What `install` did, so `uninstall` can undo exactly that.
#[derive(Debug, Default, Serialize, Deserialize)]
pub struct Manifest {
    /// Files written (binary, unit file, udev rule).
    pub files: Vec<PathBuf>,
    /// The systemd user unit enabled, if any.
    pub service: Option<String>,
    /// True when `install` turned lingering on (it was off before).
    pub enabled_linger: bool,
    /// True when the udev rule was installed (needs `sudo` to remove).
    pub udev_rule: bool,
}

/// Why install/uninstall failed.
#[derive(Debug, thiserror::Error)]
pub enum InstallError {
    #[error("install is for Linux (systemd); run meerkat by hand elsewhere")]
    NotLinux,
    #[error("HOME is not set")]
    NoHome,
    #[error("meerkat isn't installed (no {0})")]
    NotInstalled(PathBuf),
    #[error("could not access {path}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("the install record {path} is corrupt")]
    Manifest {
        path: PathBuf,
        #[source]
        source: serde_json::Error,
    },
}

fn io(path: &Path) -> impl FnOnce(std::io::Error) -> InstallError + '_ {
    move |source| InstallError::Io {
        path: path.to_path_buf(),
        source,
    }
}

fn home() -> Result<PathBuf, InstallError> {
    std::env::var_os("HOME")
        .map(PathBuf::from)
        .ok_or(InstallError::NoHome)
}

/// Where the install record lives.
///
/// # Errors
///
/// [`InstallError::NoHome`] without `HOME`.
pub fn manifest_path() -> Result<PathBuf, InstallError> {
    Ok(home()?.join(".local/share/meerkat/install.json"))
}

/// Run a command, reporting (not failing on) errors: systemd or sudo may be missing, in
/// a container for example. Returns whether it succeeded.
fn run(program: &str, args: &[&str]) -> bool {
    match Command::new(program).args(args).status() {
        Ok(status) if status.success() => true,
        Ok(status) => {
            eprintln!("warning: `{program} {}` failed ({status})", args.join(" "));
            false
        }
        Err(e) => {
            eprintln!("warning: could not run {program}: {e}");
            false
        }
    }
}

/// Install meerkat as a user service running `meerkat run <run_args>`.
///
/// # Errors
///
/// An [`InstallError`] if a file can't be written. Failing `systemctl`, `loginctl` or
/// `sudo` steps only warn, and are left out of the record.
pub fn install(run_args: &[String], udev: bool) -> Result<(), InstallError> {
    if !cfg!(target_os = "linux") {
        return Err(InstallError::NotLinux);
    }
    let home = home()?;
    let mut manifest = Manifest::default();

    // 1. The executable: the AppImage when running from one.
    let source = std::env::var_os("APPIMAGE")
        .map(PathBuf::from)
        .map_or_else(std::env::current_exe, Ok)
        .map_err(io(Path::new("current executable")))?;
    let bin = home.join(".local/bin/meerkat");
    std::fs::create_dir_all(bin.parent().unwrap_or(&home)).map_err(io(&bin))?;
    if source != bin {
        std::fs::copy(&source, &bin).map_err(io(&bin))?;
    }
    set_executable(&bin)?;
    manifest.files.push(bin.clone());
    println!("installed {}", bin.display());

    // 2. The service. APPIMAGE_EXTRACT_AND_RUN avoids needing FUSE (libfuse2 isn't on
    //    stock JetPack 6).
    let unit = home.join(".config/systemd/user/meerkat.service");
    std::fs::create_dir_all(unit.parent().unwrap_or(&home)).map_err(io(&unit))?;
    let exec = std::iter::once(format!("{} run", bin.display()))
        .chain(run_args.iter().map(|a| shell_quote(a)))
        .collect::<Vec<_>>()
        .join(" ");
    let text = format!(
        "# Installed by `meerkat install`; removed by `meerkat uninstall`.\n\
         [Unit]\n\
         Description=meerkat: joints to the Feather, point clouds to bot\n\
         After=network-online.target\n\n\
         [Service]\n\
         Environment=APPIMAGE_EXTRACT_AND_RUN=1\n\
         ExecStart={exec}\n\
         Restart=on-failure\n\
         RestartSec=2\n\n\
         [Install]\n\
         WantedBy=default.target\n"
    );
    std::fs::write(&unit, text).map_err(io(&unit))?;
    manifest.files.push(unit.clone());
    println!("wrote {}", unit.display());
    if run("systemctl", &["--user", "daemon-reload"])
        && run(
            "systemctl",
            &["--user", "enable", "--now", "meerkat.service"],
        )
    {
        manifest.service = Some("meerkat.service".into());
        println!("started meerkat.service (logs: journalctl --user -u meerkat -f)");
    }

    // 3. Start at boot without a login session.
    let user = std::env::var("USER").unwrap_or_default();
    let lingering = Command::new("loginctl")
        .args(["show-user", &user, "--property=Linger"])
        .output()
        .is_ok_and(|o| String::from_utf8_lossy(&o.stdout).contains("Linger=yes"));
    if !lingering && run("loginctl", &["enable-linger", &user]) {
        manifest.enabled_linger = true;
    }

    // 4. Device access.
    if udev {
        let tmp = std::env::temp_dir().join("60-meerkat.rules");
        std::fs::write(&tmp, UDEV_RULES).map_err(io(&tmp))?;
        let tmp_str = tmp.to_string_lossy();
        if run("sudo", &["install", "-m", "0644", &tmp_str, UDEV_RULE]) {
            run("sudo", &["udevadm", "control", "--reload-rules"]);
            run("sudo", &["udevadm", "trigger"]);
            manifest.udev_rule = true;
            println!("installed {UDEV_RULE}");
        }
        let _ = std::fs::remove_file(&tmp);
    }

    save(&manifest)?;
    println!("done; `meerkat uninstall` removes all of it");
    Ok(())
}

/// Undo what `install` recorded.
///
/// # Errors
///
/// [`InstallError::NotInstalled`] without a record, or an [`InstallError`] if a file
/// can't be removed.
pub fn uninstall() -> Result<(), InstallError> {
    let path = manifest_path()?;
    let text =
        std::fs::read_to_string(&path).map_err(|_| InstallError::NotInstalled(path.clone()))?;
    let manifest: Manifest =
        serde_json::from_str(&text).map_err(|source| InstallError::Manifest {
            path: path.clone(),
            source,
        })?;

    if let Some(service) = &manifest.service {
        run("systemctl", &["--user", "disable", "--now", service]);
    }
    for file in &manifest.files {
        match std::fs::remove_file(file) {
            Ok(()) => println!("removed {}", file.display()),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => return Err(io(file)(e)),
        }
    }
    if manifest.service.is_some() {
        run("systemctl", &["--user", "daemon-reload"]);
    }
    if manifest.enabled_linger {
        let user = std::env::var("USER").unwrap_or_default();
        run("loginctl", &["disable-linger", &user]);
    }
    if manifest.udev_rule && run("sudo", &["rm", "-f", UDEV_RULE]) {
        run("sudo", &["udevadm", "control", "--reload-rules"]);
        println!("removed {UDEV_RULE}");
    }

    std::fs::remove_file(&path).map_err(io(&path))?;
    if let Some(dir) = path.parent() {
        let _ = std::fs::remove_dir(dir); // only if empty
    }
    println!("meerkat uninstalled");
    Ok(())
}

fn save(manifest: &Manifest) -> Result<(), InstallError> {
    let path = manifest_path()?;
    std::fs::create_dir_all(path.parent().unwrap_or(Path::new("."))).map_err(io(&path))?;
    let text = serde_json::to_string_pretty(manifest).map_err(|source| InstallError::Manifest {
        path: path.clone(),
        source,
    })?;
    std::fs::write(&path, text).map_err(io(&path))
}

#[cfg(unix)]
fn set_executable(path: &Path) -> Result<(), InstallError> {
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o755)).map_err(io(path))
}

#[cfg(not(unix))]
fn set_executable(_path: &Path) -> Result<(), InstallError> {
    Ok(())
}

/// Quote an argument for a systemd `ExecStart=` line.
fn shell_quote(arg: &str) -> String {
    if arg
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || "-_./:=".contains(c))
    {
        arg.to_string()
    } else {
        format!("\"{}\"", arg.replace('\\', "\\\\").replace('"', "\\\""))
    }
}
