use crate::{EngineError, Sexp};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

type Result<T> = std::result::Result<T, EngineError>;

fn atom(value: impl ToString) -> Sexp {
    Sexp::Atom(value.to_string())
}

fn node(name: &str, fields: impl IntoIterator<Item = Sexp>) -> Sexp {
    Sexp::List(std::iter::once(atom(name)).chain(fields).collect())
}

fn string<'a>(v: &'a Value, key: &str) -> Result<&'a str> {
    v[key]
        .as_str()
        .ok_or_else(|| EngineError::new(format!("invalid component {key}")))
}

fn nm(v: &Value) -> Result<f64> {
    v.as_i64()
        .filter(|n| n.unsigned_abs() <= 1_000_000_000_000)
        .map(|n| n as f64 / 1e6)
        .ok_or_else(|| EngineError::new("invalid native coordinate or dimension"))
}

fn dimension(v: &Value, key: &str) -> Result<f64> {
    let n = nm(&v[key])?;
    if n <= 0.0 {
        return Err(EngineError::new(format!("nonpositive {key}")));
    }
    Ok(n)
}

fn degrees(v: &Value) -> Result<f64> {
    v.as_u64()
        .filter(|&a| a < 360_000_000)
        .map(|a| a as f64 / 1e6)
        .ok_or_else(|| EngineError::new("invalid native rotation"))
}

fn back(v: &Value) -> Result<bool> {
    match string(v, "side")? {
        "front" => Ok(false),
        "back" => Ok(true),
        _ => Err(EngineError::new("invalid board side")),
    }
}

fn xy(v: &Value, flip: bool) -> Result<[f64; 2]> {
    let y = nm(&v["y_nm"])?;
    Ok([nm(&v["x_nm"])?, if flip { -y } else { y }])
}

#[derive(Clone, Copy)]
struct Pose {
    back: bool,
    angle: f64,
}

impl Pose {
    // The engine rotates local XY but expects absolute, counterclockwise pad and text angles.
    fn at(self, v: &Value, key: &str) -> Result<Sexp> {
        let [x, y] = xy(&v[key], self.back)?;
        let local = degrees(&v["rotation_udeg"])?;
        Ok(node(
            "at",
            [
                atom(x),
                atom(y),
                atom(self.angle + if self.back { local } else { -local }),
            ],
        ))
    }
}

struct Board<'a> {
    root: &'a Value,
    layers: &'a BTreeMap<String, String>,
    nets: &'a BTreeMap<String, usize>,
    notes: BTreeSet<&'static str>,
}

fn drill_size(shape: &Value) -> Result<(f64, f64, f64)> {
    match string(shape, "kind")? {
        "round" => {
            let d = dimension(shape, "diameter_nm")?;
            Ok((d, d, 0.0))
        }
        "slot" => {
            let w = dimension(shape, "width_nm")?;
            let l = dimension(shape, "length_nm")?;
            if l <= w {
                return Err(EngineError::new("slot length must exceed width"));
            }
            Ok((l, w, degrees(&shape["rotation_udeg"])?))
        }
        _ => Err(EngineError::new("invalid drill shape")),
    }
}

fn drill_node(w: f64, h: f64, offset: [f64; 2], angle: f64) -> Sexp {
    let mut fields = if w == h {
        vec![atom(w)]
    } else {
        vec![atom("oval"), atom(w), atom(h)]
    };
    if offset != [0.0; 2] {
        fields.push(node("offset", offset.map(atom)));
    }
    if angle != 0.0 {
        fields.push(node("tokito_rotation", [atom(angle)]));
    }
    node("drill", fields)
}

fn drill_type(d: &Value) -> Result<&'static str> {
    match d["plated"].as_bool() {
        Some(true) => Ok("thru_hole"),
        Some(false) => Ok("np_thru_hole"),
        None => Err(EngineError::new("missing drill plating")),
    }
}

impl Board<'_> {
    fn pad(&mut self, id: &str, p: &Value, pose: Pose) -> Result<Sexp> {
        let s = &p["shape"];
        let kind = string(s, "kind")?;
        let mut fields = vec![atom(string(p, "number")?)];
        let d = &p["drill"];
        fields.push(atom(if d.is_null() { "smd" } else { drill_type(d)? }));
        let shape = match kind {
            "rectangle" => "rect",
            "rounded_rectangle" => "roundrect",
            "circle" => "circle",
            "oval" => "oval",
            "polygon" | "chamfered_rectangle" => {
                self.notes.insert("Polygon and chamfered pad geometry unavailable in engine rendering; pad identity retained");
                "custom"
            }
            _ => return Err(EngineError::new("unknown native pad shape")),
        };
        fields.extend([atom(shape), node("uuid", [atom(id)]), pose.at(p, "center")?]);
        if kind != "polygon" {
            let (w, h) = if kind == "circle" {
                let d = dimension(s, "diameter_nm")?;
                (d, d)
            } else {
                (dimension(s, "width_nm")?, dimension(s, "height_nm")?)
            };
            fields.push(node("size", [atom(w), atom(h)]));
            if shape == "roundrect" {
                let ratio = dimension(s, "radius_nm")? / w.min(h);
                if ratio > 0.5 {
                    return Err(EngineError::new("pad radius exceeds half its short side"));
                }
                fields.push(node("roundrect_rratio", [atom(ratio)]));
            }
        } else {
            let vertices = s["vertices"]
                .as_array()
                .filter(|v| (3..=100_000).contains(&v.len()))
                .ok_or_else(|| EngineError::new("invalid pad polygon"))?;
            let mut pts = Vec::new();
            for v in vertices {
                pts.push(node("xy", xy(v, pose.back)?.map(atom)))
            }
            fields.push(node("primitives", [node("gr_poly", [node("pts", pts)])]));
        }
        if !d.is_null() {
            let (mut w, mut h, a) = drill_size(&d["shape"])?;
            let offset = xy(&d["offset"], pose.back)?;
            if a % 180.0 == 90.0 {
                std::mem::swap(&mut w, &mut h)
            }
            // The pad pose already includes placement. Mirror the relative axis once.
            let angle = if a % 90.0 == 0.0 {
                0.0
            } else {
                if pose.back { a } else { -a }
            };
            fields.push(drill_node(w, h, offset, angle));
        }
        let mut layers = Vec::new();
        for layer in p["layers"]
            .as_array()
            .ok_or_else(|| EngineError::new("missing pad layers"))?
        {
            let name = layer
                .as_str()
                .and_then(|k| self.layers.get(k))
                .ok_or_else(|| EngineError::new("unknown pad copper layer"))?;
            layers.push(atom(name));
        }
        match p.get("all_copper_layers") {
            Some(Value::Bool(true)) => layers = self.layers.values().map(atom).collect(),
            Some(Value::Bool(false)) | None => {}
            _ => return Err(EngineError::new("invalid all_copper_layers flag")),
        }
        if let Some(technical) = p.get("technical_layers") {
            for l in technical
                .as_array()
                .ok_or_else(|| EngineError::new("invalid technical layers"))?
            {
                layers.push(atom(match l.as_str() {
                    Some("front_mask") => "F.Mask",
                    Some("back_mask") => "B.Mask",
                    Some("front_paste") => "F.Paste",
                    Some("back_paste") => "B.Paste",
                    _ => return Err(EngineError::new("unknown pad technical layer")),
                }));
            }
        }
        if layers.is_empty() {
            return Err(EngineError::new("pad without layers"));
        }
        fields.push(node("layers", layers));
        if !p["net"].is_null() {
            let key = string(p, "net")?;
            let n = self
                .nets
                .get(key)
                .ok_or_else(|| EngineError::new("unknown pad net"))?;
            fields.push(node(
                "net",
                [atom(n), atom(string(&self.root["nets"], key)?)],
            ));
        }
        if p.get("aperture_overrides").is_some()
            || !p["zone_connection"].is_null()
            || p["heatsink"] == true
        {
            self.notes
                .insert("Native aperture, zone or heatsink pad overrides omitted");
        }
        Ok(node("pad", fields))
    }

    fn artwork(&mut self, c: &Value, a: &Value, pose: Pose) -> Result<Option<Sexp>> {
        let rear = back(a)? ^ pose.back;
        let layer = match string(a, "layer")? {
            "silkscreen" => {
                if rear {
                    "B.SilkS"
                } else {
                    "F.SilkS"
                }
            }
            "fabrication" => {
                if rear {
                    "B.Fab"
                } else {
                    "F.Fab"
                }
            }
            "courtyard" => {
                if rear {
                    "B.CrtYd"
                } else {
                    "F.CrtYd"
                }
            }
            "drawing_guide" => {
                self.notes.insert("Footprint drawing guides omitted");
                return Ok(None);
            }
            _ => return Err(EngineError::new("invalid footprint artwork layer")),
        };
        let s = &a["shape"];
        let filled = a["filled"] == true;
        let width = nm(&a["stroke_nm"])?;
        if width < 0.0 || (!filled && width == 0.0) {
            return Err(EngineError::new("invalid artwork stroke"));
        }
        let point = |key: &str, v: &Value| -> Result<Sexp> {
            Ok(node(key, xy(&v[key], pose.back)?.map(atom)))
        };
        let mut fields = Vec::new();
        let head = match string(s, "kind")? {
            "edge" => {
                let e = &s["edge"];
                fields.push(point("start", e)?);
                let head = match string(e, "kind")? {
                    "line" => "fp_line",
                    "arc" => {
                        fields.push(point("mid", e)?);
                        "fp_arc"
                    }
                    _ => return Err(EngineError::new("invalid artwork edge")),
                };
                fields.push(point("end", e)?);
                head
            }
            "rectangle" => {
                fields.extend([point("start", s)?, point("end", s)?]);
                "fp_rect"
            }
            "circle" => {
                let [x, y] = xy(&s["center"], pose.back)?;
                fields.extend([
                    node("center", [atom(x), atom(y)]),
                    node("end", [atom(x + dimension(s, "radius_nm")?), atom(y)]),
                ]);
                "fp_circle"
            }
            "polygon" => {
                let mut points = Vec::new();
                for p in s["points"]
                    .as_array()
                    .filter(|v| (3..=100_000).contains(&v.len()))
                    .ok_or_else(|| EngineError::new("invalid artwork polygon"))?
                {
                    points.push(node("xy", xy(p, pose.back)?.map(atom)));
                }
                fields.push(node("pts", points));
                "fp_poly"
            }
            "text" => {
                let t = &s["text"];
                if t["hidden"] == true {
                    return Ok(None);
                }
                let content = &t["content"];
                let value = match string(content, "kind")? {
                    "reference" => string(c, "reference")?,
                    "value" => c["footprint_text_value"].as_str().unwrap_or_default(),
                    "literal" => string(content, "value")?,
                    _ => return Err(EngineError::new("invalid footprint text")),
                };
                self.notes.insert(
                    "Footprint text alignment, mirroring and upright rules are not rendered",
                );
                let size = node(
                    "size",
                    [
                        atom(dimension(t, "width_nm")?),
                        atom(dimension(t, "height_nm")?),
                    ],
                );
                fields.extend([
                    atom("user"),
                    atom(value),
                    pose.at(t, "anchor")?,
                    node(
                        "effects",
                        [node("font", [size, node("thickness", [atom(width)])])],
                    ),
                ]);
                "fp_text"
            }
            _ => return Err(EngineError::new("invalid footprint artwork")),
        };
        if head != "fp_text" {
            fields.push(node("stroke", [node("width", [atom(width)])]));
        }
        if filled {
            fields.push(node("fill", [atom("solid")]));
            if head != "fp_poly" {
                self.notes
                    .insert("Non-polygon artwork fills are not rendered");
            }
        }
        fields.push(node("layer", [atom(layer)]));
        Ok(Some(node(head, fields)))
    }
}

fn model(m: &Value) -> Result<Sexp> {
    let digest = string(m, "sha256")?;
    if digest.len() != 64
        || !digest
            .bytes()
            .all(|b| b.is_ascii_hexdigit() && !b.is_ascii_uppercase())
    {
        return Err(EngineError::new("invalid native model digest"));
    }
    let t = &m["transform"];
    let mut fields = vec![atom(format!("sha256:{digest}"))];
    // Native model axes are right/down/in. Engine model axes are right/up/out
    // and its rotation fields are applied with a negative sign.
    for (key, name) in [
        ("translation_nm", "offset"),
        ("rotation_udeg", "rotate"),
        ("scale_ppm", "scale"),
    ] {
        let values = t[key]
            .as_array()
            .filter(|v| v.len() == 3)
            .ok_or_else(|| EngineError::new("invalid model transform"))?;
        let mut xyz = Vec::new();
        for (i, v) in values.iter().enumerate() {
            let sign = if i == 0 { 1.0 } else { -1.0 };
            xyz.push(atom(match key {
                "translation_nm" => sign * nm(v)?,
                "rotation_udeg" => -sign * degrees(v)?,
                _ => {
                    v.as_u64()
                        .filter(|&n| (1..=u32::MAX as u64).contains(&n))
                        .ok_or_else(|| EngineError::new("invalid native model scale"))?
                        as f64
                        / 1e6
                }
            }));
        }
        fields.push(node(name, [node("xyz", xyz)]));
    }
    Ok(node("model", fields))
}

fn objects<'a>(v: &'a Value, key: &str) -> Result<impl Iterator<Item = (&'a String, &'a Value)>> {
    let map = v
        .get(key)
        .map(|m| {
            m.as_object()
                .ok_or_else(|| EngineError::new(format!("invalid {key} map")))
        })
        .transpose()?;
    Ok(map.into_iter().flatten())
}

pub(super) fn append(
    root: &Value,
    out: &mut Vec<Sexp>,
    layers: &BTreeMap<String, String>,
    nets: &BTreeMap<String, usize>,
    diagnostics: &mut Vec<String>,
) -> Result<()> {
    let mut board = Board {
        root,
        layers,
        nets,
        notes: BTreeSet::new(),
    };
    for (id, c) in objects(root, "components")? {
        let reference = string(c, "reference")?;
        let p = &c["placement"];
        if p.is_null() {
            diagnostics.push(format!(
                "Unplaced component {reference} omitted from board projection"
            ));
            continue;
        }
        let pose = Pose {
            back: back(p)?,
            angle: -degrees(&p["rotation_udeg"])?,
        };
        let [x, y] = xy(&p["position"], false)?;
        let mut fields = vec![
            atom(string(c, "footprint")?),
            node("uuid", [atom(id)]),
            node("layer", [atom(if pose.back { "B.Cu" } else { "F.Cu" })]),
            node("at", [atom(x), atom(y), atom(pose.angle)]),
            node("property", [atom("Reference"), atom(reference)]),
        ];
        if p["locked"] == true {
            fields.push(node("locked", [atom("yes")]))
        }
        if let Some(value) = c["footprint_text_value"].as_str() {
            fields.push(node("property", [atom("Value"), atom(value)]));
        }
        for (pad_id, pad) in objects(c, "pads")? {
            fields.push(
                board
                    .pad(pad_id, pad, pose)
                    .map_err(|e| EngineError::new(format!("{reference} pad {pad_id}: {e}")))?,
            );
        }
        if let Some(art) = c.get("artwork") {
            for a in art
                .as_array()
                .ok_or_else(|| EngineError::new("invalid footprint artwork list"))?
            {
                if let Some(graphic) = board.artwork(c, a, pose)? {
                    fields.push(graphic)
                }
            }
        }
        for (_, m) in objects(c, "models")? {
            fields.push(model(m)?);
            board
                .notes
                .insert("Model assets require the extracted project root for digest verification");
        }
        out.push(node("footprint", fields));
    }
    let mut loose = Vec::new();
    for (id, hole) in objects(root, "holes")? {
        let [x, y] = xy(&hole["center"], false)?;
        let d = &hole["drill"];
        let [dx, dy] = xy(&d["offset"], false)?;
        let (w, h, angle) = drill_size(&d["shape"])?;
        loose.push(node(
            "pad",
            [
                atom(""),
                atom(drill_type(d)?),
                atom(if w == h { "circle" } else { "oval" }),
                node("uuid", [atom(id)]),
                node("at", [atom(x + dx), atom(y + dy), atom(-angle)]),
                node("size", [atom(w), atom(h)]),
                drill_node(w, h, [0.0; 2], 0.0),
                node("layers", layers.values().map(atom)),
            ],
        ));
    }
    for (id, pad) in objects(root, "standalone_pads")? {
        let mut p = pad.clone();
        if !p.is_object() {
            return Err(EngineError::new("invalid standalone pad"));
        }
        p["center"] = pad["position"].clone();
        p["number"] = Value::String(pad["label"].as_str().unwrap_or_default().into());
        loose.push(board.pad(
            id,
            &p,
            Pose {
                back: false,
                angle: 0.0,
            },
        )?);
    }
    if !loose.is_empty() {
        let mut fields = vec![
            atom("Tokito:BoardFeatures"),
            node("layer", [atom("F.Cu")]),
            node("at", [atom(0), atom(0)]),
            node(
                "attr",
                [atom("exclude_from_pos_files"), atom("exclude_from_bom")],
            ),
        ];
        fields.extend(loose);
        out.push(node("footprint", fields));
        board.notes.insert("Board holes and standalone pads grouped in a synthetic footprint excluded from placement and BOM");
    }
    diagnostics.extend(board.notes.into_iter().map(str::to_owned));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn project(root: &Value) -> Result<Vec<Sexp>> {
        let mut out = Vec::new();
        append(
            root,
            &mut out,
            &BTreeMap::from([("back".into(), "B.Cu".into())]),
            &BTreeMap::from([("ground".into(), 7)]),
            &mut Vec::new(),
        )?;
        Ok(out)
    }

    #[test]
    fn mirrors_local_y_once_and_preserves_physical_layers_and_literal_reference() {
        let reference = "R1\") (pad injected)";
        let root = json!({"nets":{"ground":"GND"},"components":{"c":{
            "reference":reference,"footprint":"test",
            "placement":{"position":{"x_nm":1000000,"y_nm":2000000},"side":"back","rotation_udeg":90000000},
            "pads":{"p":{"number":"1","center":{"x_nm":3000000,"y_nm":4000000},"rotation_udeg":30000000,
                "shape":{"kind":"rounded_rectangle","width_nm":1000000,"height_nm":2000000,"radius_nm":100000},
                "layers":["back"],"technical_layers":["back_mask"],"net":"ground"}}
        }}});
        let out = project(&root).unwrap();
        let f = &out[0];
        assert_eq!(f.child("property").unwrap().value_at(2), Some(reference));
        assert_eq!(f.children("pad").count(), 1);
        assert_eq!(f.child("at").unwrap().value_at(3), Some("-90"));
        let p = f.child("pad").unwrap();
        let at = p.child("at").unwrap();
        assert_eq!(
            (at.value_at(1), at.value_at(2), at.value_at(3)),
            (Some("3"), Some("-4"), Some("-60"))
        );
        assert_eq!(p.child("layers").unwrap().value_at(1), Some("B.Cu"));
        assert_eq!(p.child("layers").unwrap().value_at(2), Some("B.Mask"));
        assert_eq!(p.child("net").unwrap().value_at(2), Some("GND"));
        assert_eq!(
            p.child("roundrect_rratio").unwrap().value_at(1),
            Some("0.1")
        );
    }

    fn slot_board(side: &str) -> Value {
        let mut root = json!({
            "schema_version":12,"id":"board","revision":1,"units":"nanometres",
            "metadata":{},"rules":{},"technical_layers":{},"outline":{},"traces":{},
            "nets":{},"zones":{},"holes":{},"vias":{},
            "copper_stack":[
                {"id":"front","name":"F.Cu","copper_thickness_nm":35000,"dielectric_after_nm":700000},
                {"id":"inner","name":"Ground","copper_thickness_nm":35000,"dielectric_after_nm":700000},
                {"id":"back","name":"B.Cu","copper_thickness_nm":35000}
            ],
            "components":{"c":{"reference":"J1","footprint":"test",
                "placement":{"position":{"x_nm":10000000,"y_nm":10000000},"side":side,"rotation_udeg":90000000},
                "pads":{"p":{"number":"1","center":{"x_nm":2000000,"y_nm":1000000},"rotation_udeg":90000000,
                    "shape":{"kind":"rectangle","width_nm":6000000,"height_nm":5000000},
                    "layers":[],"all_copper_layers":true,"technical_layers":["front_mask"],
                    "drill":{"offset":{"x_nm":1000000,"y_nm":500000},"plated":true,
                        "shape":{"kind":"slot","width_nm":1000000,"length_nm":3000000,"rotation_udeg":45000000}}
                }}
            }}
        });
        let points = [(0, 0), (20000000, 0), (20000000, 20000000), (0, 20000000)];
        for (i, (x, y)) in points.into_iter().enumerate() {
            let (u, v) = points[(i + 1) % 4];
            root["outline"][i.to_string()] =
                json!({"kind":"line","start":{"x_nm":x,"y_nm":y},"end":{"x_nm":u,"y_nm":v}});
        }
        root
    }

    #[test]
    fn slot_axis_and_offset_follow_pad_and_side_without_moving_copper() {
        use crate::topology::OutlineShape;
        for (side, pad_x, angle, hole_x, sign) in [
            ("front", 9.0, -180.0, 8.0, -1.0),
            ("back", 11.0, 0.0, 12.0, 1.0),
        ] {
            let root = slot_board(side);
            let board = crate::parse_board(&serde_json::to_vec(&root).unwrap()).unwrap();
            let svg = board
                .svg(crate::SvgSide::Top, Some(&["Ground".into()]))
                .unwrap();
            assert!(svg.contents.contains(r#"data-pad="1""#));
            let expected_rotation = if side == "front" {
                "rotate(45.000000 "
            } else {
                "rotate(-45.000000 "
            };
            assert!(svg.contents.contains(expected_rotation));
            let cut = board.with_through_drills().unwrap();
            let pad = &cut.engineering().pads[0];
            let center = pad.board_position_mm.unwrap();
            assert!((center.x - pad_x).abs() < 1e-9 && (center.y - 12.0).abs() < 1e-9);
            assert_eq!(pad.source_absolute_angle_deg, Some(angle));
            assert!(pad.layers.iter().any(|l| l == "F.Mask"));
            let tips: Vec<_> = cut
                .outline()
                .primitives
                .iter()
                .filter_map(|p| match &p.shape {
                    OutlineShape::Arc { mid, .. } => Some(mid),
                    _ => None,
                })
                .collect();
            assert_eq!(tips.len(), 2);
            for delta in [-1.5, 1.5] {
                let d = delta * std::f64::consts::FRAC_1_SQRT_2;
                assert!(tips.iter().any(
                    |p| (p.x - hole_x - sign * d).abs() < 1e-9 && (p.y - 11.5 + d).abs() < 1e-9
                ));
            }
        }
    }

    #[test]
    fn offset_round_hole_uses_pad_rotation_and_rejects_breakout() {
        let mut root = slot_board("front");
        root["components"]["c"]["pads"]["p"]["drill"]["shape"] =
            json!({"kind":"round","diameter_nm":1000000});
        let drill = |v: &Value| {
            crate::parse_board(&serde_json::to_vec(v).unwrap())
                .unwrap()
                .with_through_drills()
        };
        let cut = drill(&root).unwrap();
        assert!(cut.outline().primitives.iter().any(|p| matches!(
            &p.shape, crate::topology::OutlineShape::Circle { center, .. }
                if (center.x - 8.0).abs() < 1e-9 && (center.y - 11.5).abs() < 1e-9
        )));
        root["components"]["c"]["pads"]["p"]["drill"]["offset"]["x_nm"] = json!(9000000);
        assert!(drill(&root).is_err());
    }

    #[test]
    fn rejects_invalid_native_drill_and_layer_fields() {
        let mut root = slot_board("back");
        let parse = |v: &Value| crate::parse_board(&serde_json::to_vec(v).unwrap());
        root["components"]["c"]["pads"]["p"]["drill"]["offset"]["x_nm"] = json!("bad");
        assert!(parse(&root).is_err());
        let mut root = slot_board("front");
        root["components"]["c"]["pads"]["p"]["drill"]["shape"]["rotation_udeg"] = json!(360000000);
        assert!(parse(&root).is_err());
        let mut root = slot_board("front");
        root["components"]["c"]["pads"]["p"]["all_copper_layers"] = json!("yes");
        assert!(parse(&root).is_err());
    }

    #[test]
    fn offsets_board_slot_before_rotating_and_rejects_zero_width() {
        let mut root = json!({"holes":{"h":{"center":{"x_nm":1000000,"y_nm":0},
            "drill":{"offset":{"x_nm":250000,"y_nm":0},"plated":false,
            "shape":{"kind":"slot","width_nm":500000,"length_nm":1000000,"rotation_udeg":45000000}}}}});
        let out = project(&root).unwrap();
        let p = out[0].child("pad").unwrap();
        assert_eq!(p.value_at(2), Some("np_thru_hole"));
        assert_eq!(p.child("at").unwrap().value_at(1), Some("1.25"));
        assert_eq!(p.child("at").unwrap().value_at(3), Some("-45"));
        assert_eq!(p.child("drill").unwrap().value_at(1), Some("oval"));
        root["holes"]["h"]["drill"]["shape"]["width_nm"] = json!(0);
        assert!(project(&root).is_err());
    }
}
