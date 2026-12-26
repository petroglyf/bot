//! `<encoder>`: a URDF extension for motor encoders.
//!
//! URDF has no element for encoders, so `to_gltf` reads (and writes back) one inside
//! `<joint>`:
//!
//! ```xml
//! <joint name="shoulder" type="revolute">
//!   ...
//!   <encoder range="4096" zero_deg="180" direction="-1"/>
//! </joint>
//! ```
//!
//! - `range` (required): counts per full turn (360°).
//! - `zero_deg` (default 0): the encoder's angle, in degrees, at the joint's zero pose.
//! - `direction` (default 1): `-1` when the encoder counts down as the joint turns
//!   positively about its axis.
//!
//! Other URDF tools ignore the element. It is stored in `UNSTR_robotics` (see
//! [`crate::ext::unstr::Encoder`]).

use std::collections::HashMap;
use std::fmt::Write as _;
use std::hash::BuildHasher;

use crate::error::ConvertError;
use crate::ext::unstr::Encoder;

/// Every `<joint>`'s `<encoder>`, by joint name.
///
/// # Errors
///
/// [`ConvertError::Xml`] if the text isn't XML, or [`ConvertError::BadEncoder`] for a
/// missing or invalid attribute.
pub fn read_encoders(urdf: &str) -> Result<HashMap<String, Encoder>, ConvertError> {
    let doc = roxmltree::Document::parse(urdf)?;
    let mut encoders = HashMap::new();
    for joint in doc
        .root_element()
        .children()
        .filter(|n| n.has_tag_name("joint"))
    {
        let Some(element) = joint.children().find(|n| n.has_tag_name("encoder")) else {
            continue;
        };
        let name = joint.attribute("name").unwrap_or_default().to_string();
        let bad = |reason: String| ConvertError::BadEncoder {
            joint: name.clone(),
            reason,
        };
        let number = |attr: &str| -> Result<Option<f64>, ConvertError> {
            element
                .attribute(attr)
                .map(|v| {
                    v.trim()
                        .parse::<f64>()
                        .ok()
                        .filter(|x| x.is_finite())
                        .ok_or_else(|| bad(format!("{attr}=\"{v}\" is not a number")))
                })
                .transpose()
        };
        let range = number("range")?.ok_or_else(|| bad("missing range".into()))?;
        if range <= 0.0 {
            return Err(bad(format!("range must be positive, not {range}")));
        }
        let zero_deg = number("zero_deg")?.unwrap_or(0.0);
        let direction = match element.attribute("direction").map(str::trim) {
            None | Some("1" | "+1") => 1,
            Some("-1") => -1,
            Some(d) => return Err(bad(format!("direction must be 1 or -1, not {d}"))),
        };
        encoders.insert(
            name,
            Encoder {
                range,
                zero_deg,
                direction,
            },
        );
    }
    Ok(encoders)
}

/// `urdf` (as written by `urdf-rs`) with an `<encoder>` element added to each joint in
/// `encoders`. Joints that aren't found are left alone.
#[must_use]
pub fn with_encoders<S: BuildHasher>(urdf: &str, encoders: &HashMap<String, Encoder, S>) -> String {
    let mut out = urdf.to_string();
    // Sorted, so the output doesn't depend on hash order.
    let mut names: Vec<&String> = encoders.keys().collect();
    names.sort();
    for name in names {
        let e = &encoders[name];
        let needle = format!("name=\"{}\"", escape(name));
        let Some(start) = find_joint(&out, &needle) else {
            continue;
        };
        let Some(close) = out[start..].find("</joint>").map(|i| start + i) else {
            continue;
        };
        // Match the indentation of the closing tag's line.
        let line_start = out[..close].rfind('\n').map_or(0, |i| i + 1);
        let indent = &out[line_start..close];
        let mut element = String::new();
        let _ = writeln!(
            element,
            "  <encoder range=\"{}\" zero_deg=\"{}\" direction=\"{}\"/>",
            e.range, e.zero_deg, e.direction
        );
        let element = format!("{indent}{element}");
        out.insert_str(line_start, &element);
    }
    out
}

/// Byte offset of the `<joint ...>` start tag that carries `name_attr`.
fn find_joint(xml: &str, name_attr: &str) -> Option<usize> {
    let mut from = 0;
    while let Some(i) = xml[from..].find("<joint").map(|i| from + i) {
        let tag_end = xml[i..].find('>').map_or(xml.len(), |e| i + e);
        if xml[i..tag_end].contains(name_attr) {
            return Some(i);
        }
        from = tag_end;
    }
    None
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('"', "&quot;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

#[cfg(test)]
mod tests {
    use super::*;

    const URDF: &str = r#"<robot name="r">
  <link name="a"/><link name="b"/>
  <joint name="j" type="revolute">
    <parent link="a"/><child link="b"/>
    <encoder range="4096" zero_deg="180" direction="-1"/>
  </joint>
</robot>"#;

    #[test]
    fn reads_and_writes_back() {
        let encoders = read_encoders(URDF).unwrap();
        let e = encoders["j"];
        assert_eq!((e.range, e.zero_deg, e.direction), (4096.0, 180.0, -1));

        let plain = URDF.replace(
            "    <encoder range=\"4096\" zero_deg=\"180\" direction=\"-1\"/>\n",
            "",
        );
        let restored = with_encoders(&plain, &encoders);
        assert_eq!(read_encoders(&restored).unwrap(), encoders);
        assert!(restored.contains(
            "    <encoder range=\"4096\" zero_deg=\"180\" direction=\"-1\"/>\n  </joint>"
        ));
    }

    #[test]
    fn defaults_and_errors() {
        let minimal = URDF.replace(" zero_deg=\"180\" direction=\"-1\"", "");
        let e = read_encoders(&minimal).unwrap()["j"];
        assert_eq!((e.zero_deg, e.direction), (0.0, 1));

        for (bad, reason) in [
            (
                URDF.replace("direction=\"-1\"", "direction=\"2\""),
                "direction",
            ),
            (URDF.replace("range=\"4096\"", "range=\"0\""), "positive"),
            (URDF.replace("range=\"4096\" ", ""), "missing range"),
        ] {
            match read_encoders(&bad) {
                Err(ConvertError::BadEncoder { joint, reason: why }) => {
                    assert_eq!(joint, "j");
                    assert!(why.contains(reason), "{why}");
                }
                other => panic!("expected BadEncoder, got {other:?}"),
            }
        }
    }
}
