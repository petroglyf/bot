//! Typed errors and warnings for both conversion directions.

use std::path::PathBuf;

/// Why a conversion failed.
#[derive(Debug, thiserror::Error)]
pub enum ConvertError {
    /// The URDF could not be parsed.
    #[error("could not parse the URDF")]
    Urdf(#[from] urdf_rs::UrdfError),
    /// A file could not be read or written.
    #[error("could not access {}", path.display())]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    /// A mesh URI points at a `package://` the tool can't locate.
    #[error("unknown package '{package}' in {uri}; pass --package {package}=DIR or set ROS_PACKAGE_PATH")]
    UnknownPackage { package: String, uri: String },
    /// A mesh URI resolved to a file that doesn't exist.
    #[error("mesh {uri} not found (looked at {})", path.display())]
    MeshNotFound { uri: String, path: PathBuf },
    /// A mesh file could not be parsed.
    #[error("could not read mesh {}", path.display())]
    Mesh {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    /// The URDF's links and joints don't form a single tree.
    #[error("invalid kinematic tree: {0}")]
    Topology(#[from] TopologyError),
    /// The glb could not be parsed.
    #[error("could not parse the glb")]
    Gltf(#[from] gltf::Error),
    /// The URDF's XML could not be read for `<encoder>` elements.
    #[error("could not read the URDF XML")]
    Xml(#[from] roxmltree::Error),
    /// An `<encoder>` element is invalid.
    #[error("joint '{joint}' has an invalid <encoder>: {reason}")]
    BadEncoder { joint: String, reason: String },
    /// The glb is not a robot written by this tool.
    #[error("the glb has no {} document extension", crate::ext::unstr::NAME)]
    NotARobot,
    /// The glb was written by a newer, incompatible version.
    #[error(
        "unsupported {} version {found} (this tool reads {})",
        crate::ext::unstr::NAME,
        crate::ext::unstr::VERSION
    )]
    UnsupportedVersion { found: u32 },
    /// An extension object in the glb is malformed.
    #[error("malformed {extension} on {location}")]
    Extension {
        extension: &'static str,
        location: String,
        #[source]
        source: serde_json::Error,
    },
    /// The glb's structure doesn't match what this tool writes.
    #[error("unexpected glb structure: {0}")]
    Structure(#[from] StructureError),
}

/// Problems with the URDF's link/joint tree.
#[derive(Debug, thiserror::Error)]
pub enum TopologyError {
    #[error("joint '{joint}' names unknown link '{link}'")]
    UnknownLink { joint: String, link: String },
    #[error("link '{link}' is the child of more than one joint")]
    TwoParents { link: String },
    #[error("expected exactly one root link, found {count}")]
    RootCount { count: usize },
}

/// Problems reading back a glb's robot structure.
#[derive(Debug, thiserror::Error)]
pub enum StructureError {
    #[error("no node is marked as the robot root")]
    MissingRoot,
    #[error("joint '{joint}' has no KHR_physics_rigid_bodies joint")]
    JointWithoutPhysics { joint: String },
    #[error("joint '{joint}' connects to node {node}, which is not a child-side joint frame")]
    BadConnectedNode { joint: String, node: usize },
    #[error("node {node} references missing physics joint or shape {index}")]
    MissingIndex { node: usize, index: usize },
}

/// Something the conversion skipped or approximated. Never silent: the CLI prints these.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum Warning {
    /// URDF elements this version does not convert (for example `gazebo`).
    #[error("dropped {count} <{element}> element(s): not converted in this version")]
    DroppedElement { element: &'static str, count: usize },
    /// A mesh could not be found and was skipped (`--missing-meshes skip`).
    #[error("skipped missing mesh {uri}")]
    MissingMesh { uri: String },
    /// A texture is referenced but not embedded (its filename is kept).
    #[error("texture {filename} is referenced but not embedded")]
    TextureNotEmbedded { filename: String },
    /// Some, but not all, principal moments are zero; KHR reads zero as infinite, so a
    /// tiny positive value was written instead.
    #[error(
        "link '{link}' has a zero principal moment; stored as {} kg·m²",
        crate::urdf_to_glb::ZERO_MOMENT
    )]
    ZeroMoment { link: String },
    /// A mesh in the glb has no data to export.
    #[error("node '{node}' has no mesh data to export")]
    EmptyMesh { node: String },
}
