//! Repo chores that Cargo can't do itself, run as `cargo xtask <command>` (the alias is
//! in `.cargo/config.toml`):
//!
//! ```text
//! cargo xtask clean            # cargo clean + Python caches (.venv, .pytest_cache, ...)
//! cargo xtask fetch [--force]  # download the files in ASSETS, checked by sha256
//! ```

#![deny(clippy::all)]
#![deny(clippy::pedantic)]

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

use sha2::{Digest, Sha256};

/// A file `fetch` downloads, into the repo root.
struct Asset {
    /// Path relative to the repo root.
    path: &'static str,
    /// Where to download it from. `None` until it's known.
    url: Option<&'static str>,
    /// Expected sha256 (hex). `None` accepts any content and prints the hash to pin.
    sha256: Option<&'static str>,
    /// What it's for, shown in messages.
    about: &'static str,
}

/// Everything `cargo xtask fetch` downloads.
const ASSETS: &[Asset] = &[
    Asset {
        path: "nao.glb",
        // Google Drive's direct-download form of the shared file (a `/view` link returns an
        // HTML page, not the file).
        url: Some(
            "https://drive.google.com/uc?export=download&id=12UsMmhB3sNACL5rweGtlpD4Dlu3JymIQ",
        ),
        sha256: Some("4ebb9ddffcb5624ca4b031b5e71757d7eab0cc1c0556619653a3bc7c82f5c823"),
        about: "the default robot for `cargo run`, and tests/kinematics.rs + tests/anim.rs",
    },
    Asset {
        path: "mycobot_280.glb",
        // The myCobot 280 Arduino, converted with `to_gltf` from Elephant Robotics'
        // mycobot_ros URDF (noetic @ e275d8b). Google Drive's direct-download form.
        url: Some(
            "https://drive.google.com/uc?export=download&id=1d_pW02oQooErz3uLqWoBohCuS3Qazcos",
        ),
        sha256: Some("6aa81f62cc4d4af4cd08b340c0ff591b390efce658ac47c627843924503158e8"),
        about: "the myCobot 280 Arduino arm (`cargo run -- mycobot_280.glb`)",
    },
];

/// What `clean` removes besides `cargo clean`: tool caches that are rebuilt on demand
/// (`uv run` recreates `.venv`). Every `__pycache__` below the repo is removed too.
const CACHES: &[&str] = &[".venv", ".pytest_cache", ".ruff_cache"];

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let root = repo_root();
    let result = match args.first().map(String::as_str) {
        Some("clean") => clean(&root),
        Some("fetch") => fetch(&root, args.iter().any(|a| a == "--force")),
        _ => {
            eprintln!("usage: cargo xtask clean | cargo xtask fetch [--force]");
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// The workspace root: the directory above this crate.
fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask lives one level below the repo root")
        .to_path_buf()
}

/// `cargo clean`, then the Python caches.
fn clean(root: &Path) -> Result<(), String> {
    let cargo = std::env::var("CARGO").unwrap_or_else(|_| "cargo".into());
    let status = Command::new(cargo)
        .arg("clean")
        .current_dir(root)
        .status()
        .map_err(|e| format!("could not run cargo clean: {e}"))?;
    if !status.success() {
        return Err(format!("cargo clean failed ({status})"));
    }

    let mut targets: Vec<PathBuf> = CACHES.iter().map(|c| root.join(c)).collect();
    targets.extend(pycaches(root));
    for path in targets.iter().filter(|p| p.exists()) {
        std::fs::remove_dir_all(path)
            .map_err(|e| format!("could not remove {}: {e}", path.display()))?;
        println!(
            "     Removed {}",
            path.strip_prefix(root).unwrap_or(path).display()
        );
    }
    Ok(())
}

/// Every `__pycache__` directory below `root`, skipping build output, `.venv` and `.git`.
fn pycaches(root: &Path) -> Vec<PathBuf> {
    let mut found = Vec::new();
    let mut stack = vec![root.to_path_buf()];
    while let Some(dir) = stack.pop() {
        let Ok(entries) = std::fs::read_dir(&dir) else {
            continue;
        };
        for entry in entries.filter_map(Result::ok) {
            let path = entry.path();
            if !path.is_dir() || path.is_symlink() {
                continue;
            }
            match entry.file_name().to_str() {
                Some("__pycache__") => found.push(path),
                Some("target" | ".venv" | ".git" | "node_modules") => {}
                _ => stack.push(path),
            }
        }
    }
    found.sort();
    found
}

/// Download every asset that is missing or doesn't match its pinned checksum.
fn fetch(root: &Path, force: bool) -> Result<(), String> {
    let mut missing_urls = Vec::new();
    for asset in ASSETS {
        let dest = root.join(asset.path);
        if !force && dest.exists() {
            match (asset.sha256, sha256_file(&dest)) {
                (Some(want), Ok(have)) if have == want => {
                    println!("  up to date {}", asset.path);
                    continue;
                }
                (None, Ok(_)) => {
                    println!("     present {} (no checksum pinned)", asset.path);
                    continue;
                }
                _ => println!("    outdated {}: downloading again", asset.path),
            }
        }
        let Some(url) = asset.url else {
            missing_urls.push(asset);
            continue;
        };

        // Download beside the destination, check it, then move it into place.
        let partial = dest.with_extension("download");
        println!(" downloading {} from {url}", asset.path);
        let status = Command::new("curl")
            .args([
                "--fail",
                "--location",
                "--retry",
                "3",
                "--silent",
                "--show-error",
            ])
            .arg("--output")
            .arg(&partial)
            .arg(url)
            .status()
            .map_err(|e| format!("could not run curl: {e}"))?;
        if !status.success() {
            let _ = std::fs::remove_file(&partial);
            return Err(format!("downloading {} failed ({status})", asset.path));
        }
        let have = sha256_file(&partial)?;
        match asset.sha256 {
            Some(want) if want != have => {
                let _ = std::fs::remove_file(&partial);
                return Err(format!(
                    "{} has the wrong checksum: expected {want}, got {have}",
                    asset.path
                ));
            }
            Some(_) => {}
            None => println!("              sha256 {have}: pin it in xtask/src/main.rs"),
        }
        std::fs::rename(&partial, &dest)
            .map_err(|e| format!("could not move {} into place: {e}", asset.path))?;
        println!("  downloaded {}", asset.path);
    }

    if missing_urls.is_empty() {
        return Ok(());
    }
    let mut message = String::from("no download URL yet for:");
    for asset in missing_urls {
        let _ = write!(message, "\n  {} ({})", asset.path, asset.about);
    }
    message.push_str("\nadd it to ASSETS in xtask/src/main.rs");
    Err(message)
}

/// The sha256 of a file, as lowercase hex.
fn sha256_file(path: &Path) -> Result<String, String> {
    let bytes =
        std::fs::read(path).map_err(|e| format!("could not read {}: {e}", path.display()))?;
    Ok(sha256_hex(&bytes))
}

fn sha256_hex(bytes: &[u8]) -> String {
    Sha256::digest(bytes)
        .iter()
        .fold(String::new(), |mut hex, b| {
            let _ = write!(hex, "{b:02x}");
            hex
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sha256_matches_the_standard_test_vector() {
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    #[test]
    fn finds_pycaches_but_not_inside_build_or_venv() {
        let root = std::env::temp_dir().join(format!("xtask_test_{}", std::process::id()));
        for dir in [
            "bot/viz/__pycache__",
            "bot/viz/tests/__pycache__",
            ".venv/lib/__pycache__",
            "target/__pycache__",
        ] {
            std::fs::create_dir_all(root.join(dir)).unwrap();
        }
        let found: Vec<PathBuf> = pycaches(&root)
            .into_iter()
            .map(|p| p.strip_prefix(&root).unwrap().to_path_buf())
            .collect();
        assert_eq!(
            found,
            [
                PathBuf::from("bot/viz/__pycache__"),
                PathBuf::from("bot/viz/tests/__pycache__")
            ]
        );
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn every_asset_path_is_relative() {
        for asset in ASSETS {
            assert!(Path::new(asset.path).is_relative(), "{}", asset.path);
        }
    }
}
