use crate::{EngineError, Sexp};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

type Result<T> = std::result::Result<T, EngineError>;
type Point = (i64, i64);
const LIMIT: i64 = 1_000_000_000_000;

fn atom(value: impl ToString) -> Sexp {
    Sexp::Atom(value.to_string())
}
fn list(head: &str, children: impl IntoIterator<Item = Sexp>) -> Sexp {
    Sexp::List(std::iter::once(atom(head)).chain(children).collect())
}
fn field(key: &str, value: impl ToString) -> Sexp {
    list(key, [atom(value)])
}
fn mm(n: i64) -> f64 {
    n as f64 / 1_000_000.0
}
fn integer(v: &Value, key: &str, min: i64, max: i64) -> Result<i64> {
    v[key]
        .as_i64()
        .filter(|x| (min..=max).contains(x))
        .ok_or_else(|| EngineError::new(format!("invalid {key}")))
}
fn dimension(v: &Value, key: &str) -> Result<i64> {
    integer(v, key, 1, LIMIT)
}
fn point(v: &Value) -> Result<Point> {
    Ok((
        integer(v, "x_nm", -LIMIT, LIMIT)?,
        integer(v, "y_nm", -LIMIT, LIMIT)?,
    ))
}
fn xy(key: &str, (x, y): Point) -> Sexp {
    list(key, [atom(mm(x)), atom(mm(y))])
}
fn array<'a>(v: &'a Value, key: &str) -> Result<&'a Vec<Value>> {
    v[key]
        .as_array()
        .ok_or_else(|| EngineError::new(format!("expected {key} array")))
}
fn lookup<'a, T>(map: &'a BTreeMap<String, T>, id: &Value, kind: &str) -> Result<&'a T> {
    id.as_str()
        .and_then(|s| map.get(s))
        .ok_or_else(|| EngineError::new(format!("unknown {kind} reference {id}")))
}
fn cross((x, y): Point, (u, v): Point) -> i128 {
    i128::from(x) * i128::from(v) - i128::from(y) * i128::from(u)
}

fn edge(v: &Value, outline: bool, mut fields: Vec<Sexp>) -> Result<Sexp> {
    let a = point(&v["start"])?;
    let b = point(&v["end"])?;
    fields.push(xy("start", a));
    let head = match v["kind"].as_str() {
        Some("line") if a != b => {
            if outline {
                "gr_line"
            } else {
                "segment"
            }
        }
        Some("arc") => {
            let m = point(&v["mid"])?;
            if cross((m.0 - a.0, m.1 - a.1), (b.0 - a.0, b.1 - a.1)) == 0 {
                return Err(EngineError::new("degenerate arc"));
            }
            fields.push(xy("mid", m));
            if outline { "gr_arc" } else { "arc" }
        }
        _ => return Err(EngineError::new("invalid edge")),
    };
    fields.push(xy("end", b));
    Ok(list(head, fields))
}

fn polygon(ring: &Value) -> Result<Sexp> {
    let vertices = ring
        .as_array()
        .filter(|r| (3..=100_000).contains(&r.len()))
        .ok_or_else(|| EngineError::new("invalid zone ring length"))?;
    let mut prev = point(&vertices[vertices.len() - 1])?;
    let mut area = 0;
    let mut pts = Vec::with_capacity(vertices.len());
    for vertex in vertices {
        let p = point(vertex)?;
        if prev == p {
            return Err(EngineError::new("zero-length zone edge"));
        }
        area += cross(prev, p);
        pts.push(xy("xy", p));
        prev = p;
    }
    if area == 0 {
        return Err(EngineError::new("zero-area zone ring"));
    }
    Ok(list("polygon", [list("pts", pts)]))
}

fn zone(
    id: &str,
    v: &Value,
    layers: &BTreeMap<String, String>,
    nets: &BTreeMap<String, usize>,
) -> Result<Sexp> {
    let mut names = BTreeSet::new();
    for layer in array(v, "layers")? {
        if !names.insert(lookup(layers, layer, "layer")?) {
            return Err(EngineError::new("duplicate zone layer"));
        }
    }
    if names.is_empty() {
        return Err(EngineError::new("missing zone layers"));
    }
    let mut fields = vec![
        field("uuid", id),
        list("layers", names.into_iter().map(atom)),
    ];
    let p = &v["purpose"];
    match p["kind"].as_str() {
        Some("copper") => {
            fields.push(field("net", lookup(nets, &p["net"], "net")?));
            fields.push(field(
                "priority",
                integer(p, "priority", i32::MIN.into(), i32::MAX.into())?,
            ));
            let c = &p["connection"];
            match c["kind"].as_str() {
                Some("solid") => fields.push(field("connect_pads", "yes")),
                Some("isolated") => fields.push(field("connect_pads", "no")),
                Some("thermal") => fields.push(list(
                    "fill",
                    [
                        atom("yes"),
                        field("thermal_gap", mm(dimension(c, "gap_nm")?)),
                        field("thermal_bridge_width", mm(dimension(c, "spoke_width_nm")?)),
                    ],
                )),
                _ => return Err(EngineError::new("invalid zone connection")),
            }
        }
        Some("keepout") => {
            let mut rules = Vec::new();
            let mut restricted = false;
            for key in ["tracks", "vias", "pads", "pours", "footprints"] {
                let block = match p.get(key) {
                    None if key == "pads" => false,
                    Some(Value::Bool(b)) => *b,
                    _ => return Err(EngineError::new(format!("invalid keepout {key}"))),
                };
                restricted |= block;
                rules.push(field(
                    if key == "pours" { "copperpour" } else { key },
                    if block { "not_allowed" } else { "allowed" },
                ));
            }
            if !restricted {
                return Err(EngineError::new("empty keepout"));
            }
            fields.push(list("keepout", rules));
        }
        _ => return Err(EngineError::new("invalid zone purpose")),
    }
    fields.push(polygon(&v["boundary"])?);
    for ring in array(v, "cutouts")? {
        fields.push(polygon(ring)?);
    }
    Ok(list("zone", fields))
}

pub(super) fn append(
    root: &Value,
    out: &mut Vec<Sexp>,
    layers: &BTreeMap<String, String>,
    nets: &BTreeMap<String, usize>,
    diagnostics: &mut Vec<String>,
) -> Result<()> {
    let mut copper = 0;
    for key in ["outline", "traces", "vias", "zones"] {
        let objects = root[key]
            .as_object()
            .ok_or_else(|| EngineError::new(format!("expected {key} map")))?;
        for (id, v) in objects {
            let build = || -> Result<Sexp> {
                let uuid = field("uuid", id);
                match key {
                    "outline" => edge(
                        v,
                        true,
                        vec![uuid, field("layer", "Edge.Cuts"), field("width", 0.05)],
                    ),
                    "traces" => edge(
                        &v["centerline"],
                        false,
                        vec![
                            uuid,
                            field("width", mm(dimension(v, "width_nm")?)),
                            field("layer", lookup(layers, &v["layer"], "layer")?),
                            field("net", lookup(nets, &v["net"], "net")?),
                        ],
                    ),
                    "vias" => {
                        let stack = array(root, "copper_stack")?;
                        let index = |key: &str| {
                            stack
                                .iter()
                                .position(|l| l["id"] == v[key])
                                .ok_or_else(|| EngineError::new(format!("unknown via {key}")))
                        };
                        let start = index("start_layer")?;
                        let end = index("end_layer")?;
                        let size = dimension(v, "diameter_nm")?;
                        let drill = dimension(v, "drill_nm")?;
                        if start >= end || drill >= size {
                            return Err(EngineError::new("invalid via span or drill"));
                        }
                        let mut fields = Vec::new();
                        if start != 0 || end + 1 != stack.len() {
                            fields.push(atom("blind"))
                        }
                        fields.extend([
                            uuid,
                            xy("at", point(&v["center"])?),
                            field("size", mm(size)),
                            field("drill", mm(drill)),
                            list(
                                "layers",
                                [
                                    atom(lookup(layers, &v["start_layer"], "layer")?),
                                    atom(lookup(layers, &v["end_layer"], "layer")?),
                                ],
                            ),
                            field("net", lookup(nets, &v["net"], "net")?),
                        ]);
                        Ok(list("via", fields))
                    }
                    "zones" => zone(id, v, layers, nets),
                    _ => unreachable!(),
                }
            };
            out.push(build().map_err(|e| EngineError::new(format!("{key}.{id}: {e}")))?);
            if key == "zones" && v["purpose"]["kind"] == "copper" {
                copper += 1
            }
        }
    }
    if copper > 0 {
        diagnostics.push(format!("{copper} native copper zones retain boundaries and cutouts only. Derived fills are unavailable and were not rendered."))
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn project(root: &Value) -> Result<(Vec<Sexp>, Vec<String>)> {
        let mut out = Vec::new();
        let mut diagnostics = Vec::new();
        let layers = BTreeMap::from([
            ("a".into(), "F.Cu".into()),
            ("b".into(), "In1.Cu".into()),
            ("c".into(), "B.Cu".into()),
        ]);
        append(
            root,
            &mut out,
            &layers,
            &BTreeMap::from([("n".into(), 7)]),
            &mut diagnostics,
        )?;
        Ok((out, diagnostics))
    }

    fn board() -> Value {
        json!({
            "copper_stack":[{"id":"a"},{"id":"b"},{"id":"c"}],
            "outline":{"edge":{"kind":"line","start":{"x_nm":0,"y_nm":0},"end":{"x_nm":1000000,"y_nm":0}}},
            "traces":{"track":{"layer":"a","net":"n","width_nm":125000,"centerline":{
                "kind":"arc","start":{"x_nm":0,"y_nm":0},"mid":{"x_nm":1000000,"y_nm":-1000000},"end":{"x_nm":2000000,"y_nm":0}}}},
            "vias":{"v":{"center":{"x_nm":0,"y_nm":0},"start_layer":"a","end_layer":"b","net":"n","diameter_nm":400000,"drill_nm":200000}},
            "holes":{},"zones":{}
        })
    }

    #[test]
    fn routed_arc_and_blind_via_keep_geometry_and_net() {
        let (nodes, notes) = project(&board()).unwrap();
        assert!(notes.is_empty());
        assert_eq!(nodes[0].head(), Some("gr_line"));
        assert_eq!(nodes[1].head(), Some("arc"));
        assert_eq!(nodes[1].child("mid").unwrap().value_at(2), Some("-1"));
        assert_eq!(nodes[1].child("width").unwrap().value_at(1), Some("0.125"));
        assert_eq!(nodes[1].child("net").unwrap().value_at(1), Some("7"));
        assert_eq!(nodes[2].value_at(1), Some("blind"));
        assert_eq!(
            nodes[2].child("layers").unwrap().value_at(2),
            Some("In1.Cu")
        );
    }

    #[test]
    fn rejects_invalid_geometry_and_references() {
        for (path, value) in [
            ("/traces/track/net", json!("unknown")),
            ("/traces/track/layer", json!("unknown")),
            ("/traces/track/width_nm", json!(0)),
            ("/traces/track/centerline/mid/y_nm", json!(0)),
            ("/vias/v/drill_nm", json!(400000)),
            ("/vias/v/start_layer", json!("c")),
        ] {
            let mut root = board();
            *root.pointer_mut(path).unwrap() = value;
            assert!(project(&root).is_err(), "{path}");
        }
    }

    #[test]
    fn zone_retains_cutout_without_inventing_fills() {
        let mut root = board();
        root["zones"]["z"] = json!({"layers":["a","c"],
            "boundary":[{"x_nm":0,"y_nm":0},{"x_nm":100,"y_nm":0},{"x_nm":0,"y_nm":100}],
            "cutouts":[[{"x_nm":1,"y_nm":1},{"x_nm":1,"y_nm":5},{"x_nm":5,"y_nm":1}]],
            "purpose":{"kind":"copper","net":"n","priority":1,"connection":{"kind":"solid"}}});
        let (nodes, notes) = project(&root).unwrap();
        let zone = nodes.last().unwrap();
        assert_eq!(zone.children("polygon").count(), 2);
        assert!(zone.child("filled_polygon").is_none());
        assert!(notes.iter().any(|n| n.contains("fills")));
    }
}
