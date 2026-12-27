//! `to_gltf` CLI: URDF ⇄ glb.
//!
//! ```text
//! to_gltf urdf2glb robot.urdf -o robot.glb [--package NAME=DIR]... [--missing-meshes skip]
//! to_gltf glb2urdf robot.glb  -o robot.urdf [--export-meshes DIR]
//! to_gltf inspect  robot.glb
//! ```

#![deny(clippy::all)]
#![deny(clippy::pedantic)]

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use clap::{Parser, Subcommand};
use to_gltf::meshes::PackageMap;
use to_gltf::urdf_to_glb::MissingMeshes;
use to_gltf::{glb_to_urdf, urdf_to_glb, ConvertError, Warning};

#[derive(Parser)]
#[command(version, about = "Convert URDF robot descriptions to and from glb")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Convert a URDF (already expanded from xacro) into a single .glb.
    Urdf2glb {
        urdf: PathBuf,
        #[arg(short, long)]
        output: PathBuf,
        /// Map a `package://NAME` to a directory (repeatable). Falls back to
        /// `ROS_PACKAGE_PATH`.
        #[arg(long = "package", value_name = "NAME=DIR", value_parser = parse_package)]
        packages: Vec<(String, PathBuf)>,
        /// What to do when a mesh file is missing.
        #[arg(long, value_enum, default_value_t = MissingMeshes::Error)]
        missing_meshes: MissingMeshes,
    },
    /// Convert a .glb written by `urdf2glb` back into a URDF.
    Glb2urdf {
        glb: PathBuf,
        #[arg(short, long)]
        output: PathBuf,
        /// Write embedded meshes as STL files here and reference them, instead of the
        /// original mesh URIs.
        #[arg(long, value_name = "DIR")]
        export_meshes: Option<PathBuf>,
    },
    /// Print the links and joints stored in a .glb.
    Inspect { glb: PathBuf },
}

fn parse_package(s: &str) -> Result<(String, PathBuf), String> {
    let (name, dir) = s.split_once('=').ok_or("expected NAME=DIR")?;
    Ok((name.to_string(), PathBuf::from(dir)))
}

fn main() -> ExitCode {
    match run(Cli::parse().command) {
        Ok(warnings) => {
            for warning in warnings {
                eprintln!("warning: {warning}");
            }
            ExitCode::SUCCESS
        }
        Err(e) => {
            let mut message = format!("error: {e}");
            let mut source = std::error::Error::source(&e);
            while let Some(cause) = source {
                message.push_str(": ");
                message.push_str(&cause.to_string());
                source = cause.source();
            }
            eprintln!("{message}");
            ExitCode::FAILURE
        }
    }
}

fn read(path: &Path) -> Result<Vec<u8>, ConvertError> {
    std::fs::read(path).map_err(|source| ConvertError::Io {
        path: path.into(),
        source,
    })
}

fn write(path: &Path, bytes: &[u8]) -> Result<(), ConvertError> {
    std::fs::write(path, bytes).map_err(|source| ConvertError::Io {
        path: path.into(),
        source,
    })
}

fn run(command: Command) -> Result<Vec<Warning>, ConvertError> {
    match command {
        Command::Urdf2glb {
            urdf,
            output,
            packages,
            missing_meshes,
        } => {
            let options = urdf_to_glb::Options {
                packages: PackageMap::new(&packages),
                missing_meshes,
            };
            let out = urdf_to_glb::convert(&urdf, &options)?;
            write(&output, &out.glb)?;
            println!("wrote {} ({} bytes)", output.display(), out.glb.len());
            Ok(out.warnings)
        }
        Command::Glb2urdf {
            glb,
            output,
            export_meshes,
        } => {
            let export_meshes = match export_meshes {
                Some(dir) => {
                    std::fs::create_dir_all(&dir).map_err(|source| ConvertError::Io {
                        path: dir.clone(),
                        source,
                    })?;
                    // Reference the meshes relative to the URDF when they sit below it.
                    let base = output.parent().unwrap_or(Path::new(""));
                    let uri_prefix = dir
                        .strip_prefix(base)
                        .unwrap_or(&dir)
                        .to_string_lossy()
                        .into_owned();
                    Some(glb_to_urdf::MeshExport { dir, uri_prefix })
                }
                None => None,
            };
            let out = glb_to_urdf::convert(&read(&glb)?, &glb_to_urdf::Options { export_meshes })?;
            let text = to_gltf::encoder::with_encoders(
                &urdf_rs::write_to_string(&out.robot)?,
                &out.encoders,
            );
            write(&output, text.as_bytes())?;
            println!("wrote {}", output.display());
            Ok(out.warnings)
        }
        Command::Inspect { glb } => {
            let out = glb_to_urdf::convert(&read(&glb)?, &glb_to_urdf::Options::default())?;
            print_summary(&out.robot);
            Ok(out.warnings)
        }
    }
}

fn print_summary(robot: &urdf_rs::Robot) {
    println!(
        "robot '{}': {} links, {} joints",
        robot.name,
        robot.links.len(),
        robot.joints.len()
    );
    println!(
        "\n{:<28} {:>10} {:>7} {:>9}",
        "link", "mass (kg)", "visuals", "collisions"
    );
    for link in &robot.links {
        println!(
            "{:<28} {:>10.4} {:>7} {:>9}",
            link.name,
            link.inertial.mass.value,
            link.visual.len(),
            link.collision.len()
        );
    }
    println!(
        "\n{:<24} {:<11} {:<36} {:<22} limits",
        "joint", "type", "parent → child", "axis"
    );
    for j in &robot.joints {
        let axis = j.axis.xyz.0;
        println!(
            "{:<24} {:<11} {:<36} [{:+.3} {:+.3} {:+.3}]   [{:.3}, {:.3}]",
            j.name,
            format!("{:?}", j.joint_type).to_lowercase(),
            format!("{} → {}", j.parent.link, j.child.link),
            axis[0],
            axis[1],
            axis[2],
            j.limit.lower,
            j.limit.upper
        );
    }
}
