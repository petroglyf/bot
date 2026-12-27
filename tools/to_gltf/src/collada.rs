//! A COLLADA (`.dae`) reader that evaluates the whole scene, which `mesh-loader` doesn't:
//!
//! - **units**: `<unit meter="0.001"/>` scales everything (CAD exports are often mm);
//! - **node transforms**: `<matrix>`, `<translate>`, `<rotate>` and `<scale>`, composed
//!   down the node tree;
//! - **`<instance_node>`**: nodes placed by reference (from `<library_nodes>`), and
//!   every placement of a reused geometry, not just the first.
//!
//! `<up_axis>` is deliberately **ignored**: ROS tools read mesh coordinates as they are,
//! and URDFs (with their visual `<origin>`s) are authored against that. Applying it
//! misassembles real robots such as the myCobot 280, whose meshes mix `Y_UP` and `Z_UP`.
//!
//! Geometry: `<triangles>`, `<polylist>` and `<polygons>` (polygons are fanned into
//! triangles). File normals are used when present, otherwise flat normals are computed.

use std::collections::HashMap;

use nalgebra::{Matrix3, Matrix4, Point3, Unit, Vector3};
use roxmltree::{Document, Node};

use crate::geometry::TriMesh;
use crate::meshes::LoadedMesh;

/// Deepest `<instance_node>` nesting followed (guards against reference cycles).
const MAX_DEPTH: usize = 64;

/// Parse a COLLADA document into one merged mesh, in metres.
///
/// # Errors
///
/// A message if the XML is invalid or the scene references something missing.
pub fn load(text: &str) -> Result<LoadedMesh, String> {
    let doc = Document::parse(text).map_err(|e| e.to_string())?;
    let root = doc.root_element();
    let ids: HashMap<&str, Node> = doc
        .descendants()
        .filter_map(|n| n.attribute("id").map(|id| (id, n)))
        .collect();
    let lookup = |url: &str| -> Result<Node, String> {
        ids.get(url.trim_start_matches('#'))
            .copied()
            .ok_or_else(|| format!("missing element {url}"))
    };

    let unit = child(root, "asset")
        .and_then(|a| child(a, "unit"))
        .and_then(|u| u.attribute("meter"))
        .and_then(|m| m.trim().parse::<f64>().ok())
        .unwrap_or(1.0);

    let mut out = Builder {
        mesh: TriMesh::default(),
        color: None,
        lookup: &lookup,
    };
    let scale = Matrix4::new_scaling(unit);
    let scene = child(root, "scene")
        .and_then(|s| child(s, "instance_visual_scene"))
        .and_then(|i| i.attribute("url"));
    match scene {
        Some(url) => {
            for node in lookup(url)?.children().filter(|c| c.has_tag_name("node")) {
                out.walk(node, &scale, 0)?;
            }
        }
        // No scene: every geometry, as authored.
        None => {
            for geometry in doc.descendants().filter(|n| n.has_tag_name("geometry")) {
                out.geometry(geometry, None, &scale)?;
            }
        }
    }
    if out.mesh.normals.len() != out.mesh.positions.len() {
        out.mesh.normals.clear();
        out.mesh.compute_normals();
    }
    Ok(LoadedMesh {
        mesh: out.mesh,
        color: out.color,
    })
}

fn child<'a, 'i>(node: Node<'a, 'i>, name: &str) -> Option<Node<'a, 'i>> {
    node.children().find(|c| c.has_tag_name(name))
}

fn numbers(node: Node) -> Vec<f64> {
    node.text()
        .unwrap_or_default()
        .split_whitespace()
        .filter_map(|v| v.parse().ok())
        .collect()
}

fn indices(node: Node) -> Vec<usize> {
    node.text()
        .unwrap_or_default()
        .split_whitespace()
        .filter_map(|v| v.parse().ok())
        .collect()
}

/// A node's own transform: its transform elements composed in document order.
#[allow(clippy::many_single_char_names)] // x, y, z: vector components
fn local_transform(node: Node) -> Matrix4<f64> {
    let mut m = Matrix4::identity();
    for c in node.children().filter(Node::is_element) {
        let v = numbers(c);
        match (c.tag_name().name(), v.as_slice()) {
            ("matrix", v) if v.len() == 16 => m *= Matrix4::from_row_slice(v),
            ("translate", &[x, y, z]) => m *= Matrix4::new_translation(&Vector3::new(x, y, z)),
            ("scale", &[x, y, z]) => m *= Matrix4::new_nonuniform_scaling(&Vector3::new(x, y, z)),
            ("rotate", &[x, y, z, deg]) => {
                if let Some(axis) = Unit::try_new(Vector3::new(x, y, z), 1e-12) {
                    m *= Matrix4::from_axis_angle(&axis, deg.to_radians());
                }
            }
            _ => {} // instance elements, children, and rare <lookat>/<skew>
        }
    }
    m
}

/// A `<source>`'s values with their stride.
struct Source {
    values: Vec<f64>,
    stride: usize,
}

impl Source {
    fn read(node: Node) -> Self {
        let values = child(node, "float_array").map(numbers).unwrap_or_default();
        let stride = child(node, "technique_common")
            .and_then(|t| child(t, "accessor"))
            .and_then(|a| a.attribute("stride"))
            .and_then(|s| s.parse().ok())
            .unwrap_or(3);
        Self { values, stride }
    }

    fn vec3(&self, i: usize) -> Option<Vector3<f64>> {
        let at = i.checked_mul(self.stride)?;
        let v = self.values.get(at..at + 3)?;
        Some(Vector3::new(v[0], v[1], v[2]))
    }
}

struct Builder<'l, 'a, 'i> {
    mesh: TriMesh,
    color: Option<[f32; 4]>,
    lookup: &'l dyn Fn(&str) -> Result<Node<'a, 'i>, String>,
}

impl<'a, 'i> Builder<'_, 'a, 'i> {
    fn walk(
        &mut self,
        node: Node<'a, 'i>,
        parent: &Matrix4<f64>,
        depth: usize,
    ) -> Result<(), String> {
        if depth > MAX_DEPTH {
            return Err("<instance_node> references nest too deeply (a cycle?)".into());
        }
        let m = parent * local_transform(node);
        for c in node.children().filter(Node::is_element) {
            match c.tag_name().name() {
                "node" => self.walk(c, &m, depth + 1)?,
                "instance_node" => {
                    if let Some(url) = c.attribute("url") {
                        self.walk((self.lookup)(url)?, &m, depth + 1)?;
                    }
                }
                "instance_geometry" => {
                    if let Some(url) = c.attribute("url") {
                        self.geometry((self.lookup)(url)?, Some(c), &m)?;
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// Append one placement of `geometry`, transformed by `m`. `instance` (the
    /// `<instance_geometry>`) binds its materials.
    fn geometry(
        &mut self,
        geometry: Node<'a, 'i>,
        instance: Option<Node<'a, 'i>>,
        m: &Matrix4<f64>,
    ) -> Result<(), String> {
        let Some(mesh) = child(geometry, "mesh") else {
            return Ok(()); // splines, convex meshes: nothing to draw
        };
        let normal_m: Matrix3<f64> = m
            .fixed_view::<3, 3>(0, 0)
            .into_owned()
            .try_inverse()
            .map_or_else(Matrix3::identity, |inv| inv.transpose());

        for primitive in mesh
            .children()
            .filter(|c| matches!(c.tag_name().name(), "triangles" | "polylist" | "polygons"))
        {
            if self.color.is_none() {
                self.color = primitive
                    .attribute("material")
                    .and_then(|symbol| self.material_color(instance, symbol));
            }
            let (positions, normals, offsets, stride) = self.inputs(mesh, primitive)?;
            let corners: Vec<Vec<usize>> = match primitive.tag_name().name() {
                "polygons" => primitive
                    .children()
                    .filter(|c| c.has_tag_name("p"))
                    .map(indices)
                    .collect(),
                kind => {
                    let p = child(primitive, "p").map(indices).unwrap_or_default();
                    let counts: Vec<usize> = if kind == "polylist" {
                        child(primitive, "vcount").map(indices).unwrap_or_default()
                    } else {
                        vec![3; p.len() / (3 * stride).max(1)]
                    };
                    let mut at = 0;
                    counts
                        .iter()
                        .map(|&n| {
                            let polygon = p.get(at..at + n * stride).unwrap_or_default().to_vec();
                            at += n * stride;
                            polygon
                        })
                        .collect()
                }
            };
            for polygon in corners {
                let n = polygon.len() / stride;
                for k in 1..n.saturating_sub(1) {
                    for corner in [0, k, k + 1] {
                        self.corner(
                            &polygon[corner * stride..],
                            &positions,
                            normals.as_ref(),
                            offsets,
                            m,
                            &normal_m,
                        )?;
                    }
                }
            }
        }
        Ok(())
    }

    /// The position and (optional) normal sources of a primitive, their offsets into
    /// each index tuple, and the tuple length.
    #[allow(clippy::type_complexity)]
    fn inputs(
        &self,
        mesh: Node<'a, 'i>,
        primitive: Node<'a, 'i>,
    ) -> Result<(Source, Option<Source>, (usize, Option<usize>), usize), String> {
        let mut stride = 1;
        let mut position = None;
        let mut normal = None;
        for input in primitive.children().filter(|c| c.has_tag_name("input")) {
            let offset: usize = input
                .attribute("offset")
                .and_then(|o| o.parse().ok())
                .unwrap_or(0);
            stride = stride.max(offset + 1);
            let source = input.attribute("source").unwrap_or_default();
            match input.attribute("semantic") {
                Some("VERTEX") => {
                    // <vertices> holds POSITION (and sometimes NORMAL) for this index.
                    let vertices = (self.lookup)(source)?;
                    for v in vertices.children().filter(|c| c.has_tag_name("input")) {
                        let src =
                            Source::read((self.lookup)(v.attribute("source").unwrap_or_default())?);
                        match v.attribute("semantic") {
                            Some("POSITION") => position = Some((src, offset)),
                            Some("NORMAL") => normal = Some((src, offset)),
                            _ => {}
                        }
                    }
                }
                Some("NORMAL") => normal = Some((Source::read((self.lookup)(source)?), offset)),
                _ => {}
            }
        }
        let _ = mesh;
        let (positions, p_offset) = position.ok_or("a primitive has no positions")?;
        let (normals, n_offset) = normal.map_or((None, None), |(s, o)| (Some(s), Some(o)));
        Ok((positions, normals, (p_offset, n_offset), stride))
    }

    fn corner(
        &mut self,
        tuple: &[usize],
        positions: &Source,
        normals: Option<&Source>,
        (p_offset, n_offset): (usize, Option<usize>),
        m: &Matrix4<f64>,
        normal_m: &Matrix3<f64>,
    ) -> Result<(), String> {
        let p = positions
            .vec3(tuple[p_offset])
            .ok_or("a position index is out of range")?;
        let p = m.transform_point(&Point3::from(p));
        #[allow(clippy::cast_possible_truncation)] // glTF stores f32
        self.mesh
            .positions
            .push([p.x as f32, p.y as f32, p.z as f32]);
        if let (Some(src), Some(offset)) = (normals, n_offset) {
            if let Some(n) = src.vec3(tuple[offset]) {
                let n = (normal_m * n)
                    .try_normalize(1e-12)
                    .unwrap_or_else(Vector3::z);
                #[allow(clippy::cast_possible_truncation)]
                self.mesh.normals.push([n.x as f32, n.y as f32, n.z as f32]);
            }
        }
        let index = u32::try_from(self.mesh.indices.len()).map_err(|_| "mesh too large")?;
        self.mesh.indices.push(index);
        Ok(())
    }

    /// The diffuse color bound to material `symbol` on this instance, if any.
    fn material_color(&self, instance: Option<Node<'a, 'i>>, symbol: &str) -> Option<[f32; 4]> {
        let bound = instance?.descendants().find(|n| {
            n.has_tag_name("instance_material") && n.attribute("symbol") == Some(symbol)
        })?;
        let material = (self.lookup)(bound.attribute("target")?).ok()?;
        let effect = (self.lookup)(child(material, "instance_effect")?.attribute("url")?).ok()?;
        let color = effect
            .descendants()
            .find(|n| n.has_tag_name("diffuse"))
            .and_then(|d| child(d, "color"))
            .map(numbers)?;
        #[allow(clippy::cast_possible_truncation)]
        match *color.as_slice() {
            [r, g, b, a] => Some([r as f32, g as f32, b as f32, a as f32]),
            [r, g, b] => Some([r as f32, g as f32, b as f32, 1.0]),
            _ => None,
        }
    }
}

#[cfg(test)]
#[allow(clippy::float_cmp)] // the expected coordinates are exact
mod tests {
    use super::*;

    /// One unit triangle, placed twice through a library node (translated and scaled),
    /// in millimetres, plus a quad as a polylist.
    const DAE: &str = r##"<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit meter="0.001"/><up_axis>Y_UP</up_axis></asset>
  <library_effects><effect id="fx"><profile_COMMON><technique sid="t"><phong>
    <diffuse><color>1 0.5 0 1</color></diffuse></phong></technique></profile_COMMON></effect></library_effects>
  <library_materials><material id="mat"><instance_effect url="#fx"/></material></library_materials>
  <library_geometries>
    <geometry id="tri"><mesh>
      <source id="tri-pos"><float_array count="9">0 0 0 10 0 0 0 10 0</float_array>
        <technique_common><accessor source="#tri-pos-array" count="3" stride="3"/></technique_common></source>
      <vertices id="tri-v"><input semantic="POSITION" source="#tri-pos"/></vertices>
      <triangles count="1" material="m"><input semantic="VERTEX" source="#tri-v" offset="0"/><p>0 1 2</p></triangles>
    </mesh></geometry>
    <geometry id="quad"><mesh>
      <source id="q-pos"><float_array count="12">0 0 0 1 0 0 1 1 0 0 1 0</float_array>
        <technique_common><accessor source="#q" count="4" stride="3"/></technique_common></source>
      <vertices id="q-v"><input semantic="POSITION" source="#q-pos"/></vertices>
      <polylist count="1"><input semantic="VERTEX" source="#q-v" offset="0"/><vcount>4</vcount><p>0 1 2 3</p></polylist>
    </mesh></geometry>
  </library_geometries>
  <library_nodes>
    <node id="part"><instance_geometry url="#tri"><bind_material><technique_common>
      <instance_material symbol="m" target="#mat"/></technique_common></bind_material></instance_geometry></node>
  </library_nodes>
  <library_visual_scenes><visual_scene id="scene">
    <node id="a"><translate>100 0 0</translate><instance_node url="#part"/></node>
    <node id="b"><scale>2 2 2</scale><instance_node url="#part"/></node>
    <node id="c"><instance_geometry url="#quad"/></node>
  </visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>"##;

    #[test]
    fn evaluates_units_transforms_and_instanced_nodes() {
        let loaded = load(DAE).unwrap();
        let p = &loaded.mesh.positions;
        // Two triangles from the library node, then the quad fanned into two.
        assert_eq!(p.len(), 3 + 3 + 6);
        assert_eq!(loaded.mesh.indices.len(), p.len());
        assert_eq!(p[1], [0.11, 0.0, 0.0], "translated 100 mm, in metres");
        assert_eq!(p[4], [0.02, 0.0, 0.0], "scaled 2x, in metres");
        assert_eq!(p[3 + 3 + 2], [0.001, 0.001, 0.0], "quad corner, mm → m");
        assert_eq!(
            loaded.color,
            Some([1.0, 0.5, 0.0, 1.0]),
            "diffuse through the binding"
        );
        assert_eq!(loaded.mesh.normals.len(), p.len(), "flat normals computed");
    }

    #[test]
    fn up_axis_is_ignored_as_in_ros() {
        let z_up = DAE.replace("Y_UP", "Z_UP");
        assert_eq!(
            load(DAE).unwrap().mesh.positions,
            load(&z_up).unwrap().mesh.positions
        );
    }
}
