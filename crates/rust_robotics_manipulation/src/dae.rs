//! Reads the triangles of a COLLADA file.

use std::collections::HashMap;

use nalgebra::{Matrix4, Point3, Rotation3, Translation3, Unit, Vector3};
use roxmltree::{Document, Node};
use rust_robotics_core::{RoboticsError, RoboticsResult};

type Triangle = [Vector3<f64>; 3];

/// Nodes may refer to others; no deeper than that.
const DEPTH: usize = 64;

fn invalid(what: impl Into<String>) -> RoboticsError {
    RoboticsError::InvalidParameter(what.into())
}

fn numbers<T: std::str::FromStr>(node: Node) -> RoboticsResult<Vec<T>> {
    let words = node.text().unwrap_or_default().split_whitespace();
    let all = words.map(|w| w.parse().map_err(|_| invalid(format!("bad number '{w}'"))));
    all.collect()
}

fn child<'a, 'b>(node: Node<'a, 'b>, tag: &str) -> Option<Node<'a, 'b>> {
    node.children().find(|n| n.has_tag_name_of(tag))
}

/// Tag names whatever the namespace of the document.
trait Tag {
    fn has_tag_name_of(&self, tag: &str) -> bool;
}

impl Tag for Node<'_, '_> {
    fn has_tag_name_of(&self, tag: &str) -> bool {
        self.is_element() && self.tag_name().name() == tag
    }
}

struct Reader<'a, 'b> {
    ids: HashMap<&'a str, Node<'a, 'b>>,
}

impl<'a, 'b> Reader<'a, 'b> {
    fn target(&self, node: Node<'a, 'b>, attribute: &str) -> RoboticsResult<Node<'a, 'b>> {
        let url = node.attribute(attribute).unwrap_or_default();
        let found = self.ids.get(url.strip_prefix('#').unwrap_or(url));
        found
            .copied()
            .ok_or_else(|| invalid(format!("nothing is called '{url}'")))
    }

    /// The points of a `<source>`.
    fn points(&self, source: Node<'a, 'b>) -> RoboticsResult<Vec<Vector3<f64>>> {
        let array = child(source, "float_array").ok_or_else(|| invalid("no coordinates"))?;
        let values: Vec<f64> = numbers(array)?;
        let accessor = source.descendants().find(|n| n.has_tag_name_of("accessor"));
        let number = |name, default| -> usize {
            let text = accessor.and_then(|a| a.attribute(name));
            text.and_then(|t| t.parse().ok()).unwrap_or(default)
        };
        let (stride, offset) = (number("stride", 3).max(3), number("offset", 0));
        let points = values.get(offset..).unwrap_or(&[]).chunks(stride);
        let whole = points.filter(|p| p.len() >= 3);
        Ok(whole.map(|p| Vector3::new(p[0], p[1], p[2])).collect())
    }

    fn geometry(&self, geometry: Node<'a, 'b>) -> RoboticsResult<Vec<Triangle>> {
        let mut triangles = Vec::new();
        let Some(mesh) = child(geometry, "mesh") else {
            return Ok(triangles);
        };
        for surface in mesh.children().filter(Node::is_element) {
            let kind = surface.tag_name().name();
            if !["triangles", "polylist", "polygons", "tristrips", "trifans"].contains(&kind) {
                continue;
            }
            let inputs = || surface.children().filter(|n| n.has_tag_name_of("input"));
            let offset = |n: Node| -> usize {
                let text = n.attribute("offset");
                text.and_then(|t| t.parse().ok()).unwrap_or(0)
            };
            let stride = inputs().map(offset).max().unwrap_or(0) + 1;
            let Some(input) = inputs().find(|n| n.attribute("semantic") == Some("VERTEX")) else {
                continue;
            };
            let vertices = self.target(input, "source")?;
            let position = vertices.children().find(|n| {
                n.has_tag_name_of("input") && n.attribute("semantic") == Some("POSITION")
            });
            let position = position.ok_or_else(|| invalid("vertices without positions"))?;
            let points = self.points(self.target(position, "source")?)?;
            let at = offset(input);
            let sizes: Option<Vec<usize>> = child(surface, "vcount").map(numbers).transpose()?;
            for list in surface.children().filter(|n| n.has_tag_name_of("p")) {
                let list: Vec<usize> = numbers(list)?;
                let corners = list.chunks(stride).filter_map(|c| c.get(at));
                let corners: Option<Vec<Vector3<f64>>> =
                    corners.map(|&k| points.get(k).copied()).collect();
                let corners = corners.ok_or_else(|| invalid("a corner that is not there"))?;
                let mut fan = |face: &[Vector3<f64>]| {
                    for k in 2..face.len() {
                        triangles.push([face[0], face[k - 1], face[k]]);
                    }
                };
                match (kind, &sizes) {
                    ("triangles", _) => corners.chunks(3).for_each(fan),
                    ("polylist", Some(sizes)) => {
                        let mut left = &corners[..];
                        for &size in sizes {
                            if size > left.len() {
                                return Err(invalid("a face without all of its corners"));
                            }
                            let (face, rest) = left.split_at(size);
                            fan(face);
                            left = rest;
                        }
                    }
                    ("tristrips", _) => {
                        for (k, t) in corners.windows(3).enumerate() {
                            triangles.push(match k % 2 {
                                0 => [t[0], t[1], t[2]],
                                _ => [t[1], t[0], t[2]],
                            });
                        }
                    }
                    _ => fan(&corners),
                }
            }
        }
        Ok(triangles)
    }

    fn walk(
        &self,
        node: Node<'a, 'b>,
        outer: &Matrix4<f64>,
        depth: usize,
        all: &mut Vec<Triangle>,
    ) -> RoboticsResult<()> {
        if depth > DEPTH {
            return Err(invalid("nodes that contain themselves"));
        }
        let mut pose = *outer;
        for step in node.children().filter(Node::is_element) {
            let name = step.tag_name().name();
            if !["matrix", "translate", "rotate", "scale"].contains(&name) {
                continue;
            }
            let v: Vec<f64> = numbers(step)?;
            pose *= match (name, &v[..]) {
                ("matrix", v) if v.len() == 16 => Matrix4::from_row_slice(v),
                ("translate", &[x, y, z]) => Translation3::new(x, y, z).to_homogeneous(),
                ("scale", &[x, y, z]) => Matrix4::new_nonuniform_scaling(&Vector3::new(x, y, z)),
                ("rotate", &[x, y, z, angle]) => {
                    match Unit::try_new(Vector3::new(x, y, z), 1e-12) {
                        Some(axis) => {
                            Rotation3::from_axis_angle(&axis, angle.to_radians()).to_homogeneous()
                        }
                        None => Matrix4::identity(),
                    }
                }
                _ => return Err(invalid(format!("a <{name}> of {} numbers", v.len()))),
            };
        }
        for part in node.children().filter(Node::is_element) {
            match part.tag_name().name() {
                "node" => self.walk(part, &pose, depth + 1, all)?,
                "instance_node" => self.walk(self.target(part, "url")?, &pose, depth + 1, all)?,
                "instance_geometry" => {
                    let triangles = self.geometry(self.target(part, "url")?)?;
                    let placed = |p: &Vector3<f64>| pose.transform_point(&Point3::from(*p)).coords;
                    all.extend(triangles.iter().map(|t| t.each_ref().map(placed)));
                }
                _ => {}
            }
        }
        Ok(())
    }
}

pub(crate) fn triangles(text: &str) -> RoboticsResult<Vec<Triangle>> {
    let document = Document::parse(text).map_err(|e| invalid(format!("invalid XML: {e}")))?;
    let root = document.root_element();
    let with_id = document.descendants();
    let ids = with_id.filter_map(|n| Some((n.attribute("id")?, n)));
    let reader = Reader { ids: ids.collect() };
    let unit = root.descendants().find(|n| n.has_tag_name_of("unit"));
    let unit: f64 = match unit.and_then(|n| n.attribute("meter")) {
        Some(text) => text
            .trim()
            .parse()
            .map_err(|_| invalid(format!("bad unit '{text}'")))?,
        None => 1.0,
    };
    let mut all = Vec::new();
    let scenes = root
        .descendants()
        .filter(|n| n.has_tag_name_of("visual_scene"));
    for scene in scenes {
        reader.walk(scene, &Matrix4::new_scaling(unit), 0, &mut all)?;
    }
    if all.is_empty() {
        return Err(invalid("no surfaces"));
    }
    Ok(all)
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = r##"<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
 <asset><unit name="centimeter" meter="0.01"/><up_axis>Y_UP</up_axis></asset>
 <library_geometries><geometry id="g"><mesh>
  <source id="p"><float_array id="a" count="12">0 0 0 1 0 0 1 1 0 0 1 0</float_array>
   <technique_common><accessor source="#a" count="4" stride="3"/></technique_common></source>
  <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
  <polylist count="1"><input semantic="NORMAL" source="#n" offset="1"/>
   <input semantic="VERTEX" source="#v" offset="0"/><vcount>4</vcount>
   <p>0 0 1 0 2 0 3 0</p></polylist>
  <triangles count="1"><input semantic="VERTEX" source="#v" offset="0"/><p>0 1 2</p></triangles>
 </mesh></geometry></library_geometries>
 <library_visual_scenes><visual_scene id="s">
  <node><translate>10 0 0</translate><rotate>0 0 1 90</rotate>
   <node><matrix>2 0 0 0 0 2 0 0 0 0 2 0 0 0 0 1</matrix><instance_geometry url="#g"/></node>
  </node>
 </visual_scene></library_visual_scenes>
</COLLADA>"##;

    #[test]
    fn surfaces_are_where_the_scene_puts_them() {
        let all = triangles(FILE).unwrap();
        assert_eq!(all.len(), 3);
        // (1, 0, 0), twice as large, turned to y, moved by 10 cm.
        assert!((all[0][1] - Vector3::new(0.1, 0.02, 0.0)).norm() < 1e-12);
        assert!((all[1][2] - Vector3::new(0.08, 0.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn broken_files_are_told() {
        for (from, to) in [
            ("url=\"#g\"", "url=\"#h\""),
            ("<vcount>4<", "<vcount>5<"),
            ("<p>0 1 2<", "<p>0 1 9<"),
            ("0 0 1 90<", "0 0 1<"),
            ("<instance_geometry url=\"#g\"/>", ""),
        ] {
            assert!(FILE.contains(from));
            assert!(triangles(&FILE.replace(from, to)).is_err(), "{to}");
        }
    }
}
