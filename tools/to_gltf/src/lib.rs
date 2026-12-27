//! `to_gltf`: convert URDF robot descriptions to and from a single `.glb`.
//!
//! # Where URDF data goes
//!
//! Everything the Khronos physics extensions can express is stored there:
//!
//! - [`KHR_physics_rigid_bodies`](ext::khr) (Draft): link mass, centre of mass and
//!   inertia (`motion`), collision geometry (`collider`), and joints as limits between
//!   two attachment frames.
//! - `KHR_implicit_shapes` (Release Candidate): box, sphere, cylinder and capsule
//!   collision shapes.
//!
//! What they can't express is stored in our extension, [`UNSTR_robotics`](ext::unstr):
//! joint type, effort/velocity/acceleration limits, dynamics, mimic, safety controller,
//! calibration, the URDF geometry behind each visual, and material references. Both are
//! listed in `extensionsUsed` only, so ordinary glTF viewers render the robot and ignore
//! the robotics data.
//!
//! # Node layout
//!
//! ```text
//! <robot>                    UNSTR Root: rotates URDF Z-up into glTF Y-up
//! └── <root link>            UNSTR Link, KHR motion; transform = joint origin
//!     ├── <link>/visual0     UNSTR Visual, glTF mesh; transform = visual origin
//!     ├── <link>/collision0  UNSTR Collision, KHR collider
//!     ├── <joint>            UNSTR Joint, KHR joint → child frame; X = joint axis
//!     └── <child link>       (same structure, recursively)
//!         └── <joint>/child_frame   UNSTR JointChildFrame; X = joint axis
//! ```
//!
//! Each fact is stored once: poses are node transforms (full `f64` JSON numbers), so a
//! URDF → glb → URDF round trip is exact up to float rounding. The inertia comes back in
//! the link frame (`rpy = 0`), which is equivalent.

#![deny(clippy::all)]
#![deny(clippy::pedantic)]
#![allow(clippy::module_name_repetitions)]

pub mod collada;
pub mod encoder;
pub mod error;
pub mod ext;
pub mod frames;
pub mod geometry;
pub mod glb_to_urdf;
pub mod meshes;
pub mod urdf_to_glb;

pub use error::{ConvertError, Warning};
