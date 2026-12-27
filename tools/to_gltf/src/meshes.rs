//! Finding and loading the mesh files a URDF references.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use crate::error::ConvertError;
use crate::geometry::TriMesh;

/// Where `package://NAME/...` URIs point.
#[derive(Clone, Debug, Default)]
pub struct PackageMap {
    packages: HashMap<String, PathBuf>,
}

impl PackageMap {
    /// Explicit `NAME=DIR` mappings win over `ROS_PACKAGE_PATH`.
    #[must_use]
    pub fn new(explicit: &[(String, PathBuf)]) -> Self {
        let mut packages = HashMap::new();
        // ROS_PACKAGE_PATH: colon-separated roots; each package is a directory with a
        // package.xml, at the root itself or one level down.
        if let Ok(paths) = std::env::var("ROS_PACKAGE_PATH") {
            for root in std::env::split_paths(&paths) {
                for dir in std::iter::once(root.clone()).chain(subdirs(&root)) {
                    if dir.join("package.xml").is_file() {
                        if let Some(name) = dir.file_name().and_then(|n| n.to_str()) {
                            packages.entry(name.to_string()).or_insert(dir.clone());
                        }
                    }
                }
            }
        }
        for (name, dir) in explicit {
            packages.insert(name.clone(), dir.clone());
        }
        Self { packages }
    }

    /// Resolve a URDF mesh filename to a path. Relative paths and `file://` are taken
    /// relative to `base` (the URDF's directory).
    ///
    /// # Errors
    ///
    /// [`ConvertError::UnknownPackage`] for an unmapped `package://`.
    pub fn resolve(&self, uri: &str, base: &Path) -> Result<PathBuf, ConvertError> {
        if let Some(rest) = uri.strip_prefix("package://") {
            let (package, path) = rest.split_once('/').unwrap_or((rest, ""));
            let dir = self
                .packages
                .get(package)
                .ok_or_else(|| ConvertError::UnknownPackage {
                    package: package.to_string(),
                    uri: uri.to_string(),
                })?;
            return Ok(dir.join(path));
        }
        let path = Path::new(uri.strip_prefix("file://").unwrap_or(uri));
        Ok(if path.is_absolute() {
            path.to_path_buf()
        } else {
            base.join(path)
        })
    }
}

fn subdirs(root: &Path) -> Vec<PathBuf> {
    std::fs::read_dir(root)
        .map(|entries| {
            entries
                .filter_map(Result::ok)
                .map(|e| e.path())
                .filter(|p| p.is_dir())
                .collect()
        })
        .unwrap_or_default()
}

/// A loaded mesh file: all parts merged, plus the first part's diffuse color, if any.
pub struct LoadedMesh {
    pub mesh: TriMesh,
    pub color: Option<[f32; 4]>,
}

/// Load an STL, COLLADA or OBJ file.
///
/// COLLADA goes through [`crate::collada`], which evaluates units, node transforms and
/// instanced nodes (`mesh-loader` doesn't); STL and OBJ go through `mesh-loader`.
///
/// # Errors
///
/// [`ConvertError::Mesh`] if the file can't be parsed.
pub fn load(path: &Path) -> Result<LoadedMesh, ConvertError> {
    let is_collada = path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("dae"));
    if is_collada {
        let failed = |source: std::io::Error| ConvertError::Mesh {
            path: path.to_path_buf(),
            source,
        };
        let text = std::fs::read_to_string(path).map_err(failed)?;
        return crate::collada::load(&text)
            .map_err(|e| failed(std::io::Error::new(std::io::ErrorKind::InvalidData, e)));
    }
    let scene = mesh_loader::Loader::default()
        .merge_meshes(true)
        .load(path)
        .map_err(|source| ConvertError::Mesh {
            path: path.to_path_buf(),
            source,
        })?;

    let mut mesh = TriMesh::default();
    for part in &scene.meshes {
        let mut piece = TriMesh {
            positions: part.vertices.clone(),
            normals: part.normals.clone(),
            indices: part.faces.iter().flatten().copied().collect(),
        };
        if piece.normals.len() != piece.positions.len() {
            piece.compute_normals();
        }
        mesh.append(&piece);
    }
    let color = scene.materials.iter().find_map(|m| m.color.diffuse);
    Ok(LoadedMesh { mesh, color })
}
