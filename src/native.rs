//! Read-only projection of the board member of a Tokito Desktop project.
//! Preserve original values separately from the normalized millimetre tree.
mod components;
mod copper;

use crate::{Board, EngineError, MAX_INPUT_BYTES, Sexp, project_board};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

fn atom(value: impl ToString) -> Sexp {
    Sexp::Atom(value.to_string())
}
fn invalid(what: &str) -> EngineError {
    EngineError::new(format!("Invalid Tokito board: {what}"))
}

pub(super) fn parse(path: &Path, bytes: &[u8], file_backed: bool) -> Result<Board, EngineError> {
    if bytes.len() > MAX_INPUT_BYTES {
        return Err(invalid("input exceeds the reader limit"));
    }
    let text = std::str::from_utf8(bytes).map_err(|_| invalid("expected UTF-8 JSON"))?;
    let root: Value = crate::strict_json::parse(text).map_err(|e| invalid(&e.to_string()))?;
    let version = root["schema_version"]
        .as_u64()
        .filter(|v| (1..=12).contains(v))
        .ok_or_else(|| invalid("unsupported or missing schema_version"))?;
    if root["units"] != "nanometres"
        || root["revision"].as_u64().is_none()
        || root["id"].as_str().is_none_or(str::is_empty)
    {
        return Err(invalid(
            "expected a board identity, revision and nanometre units",
        ));
    }
    for key in [
        "metadata",
        "technical_layers",
        "outline",
        "nets",
        "components",
        "traces",
        "vias",
        "holes",
        "zones",
        "rules",
    ] {
        if !root[key].is_object() {
            return Err(invalid(&format!("missing or malformed {key}")));
        }
    }
    let stack = root["copper_stack"]
        .as_array()
        .filter(|s| !s.is_empty())
        .ok_or_else(|| invalid("missing copper stack"))?;
    let mut layers = BTreeMap::new();
    let mut names = BTreeSet::new();
    let mut thickness = 0u64;
    let mut rows = vec![atom("layers")];
    for (index, layer) in stack.iter().enumerate() {
        let name = layer["name"]
            .as_str()
            .filter(|s| !s.is_empty())
            .ok_or_else(|| invalid("missing layer name"))?;
        let id = layer["id"]
            .as_str()
            .filter(|s| !s.is_empty())
            .ok_or_else(|| invalid("missing layer id"))?;
        if !names.insert(name) || layers.insert(id.to_owned(), name.to_owned()).is_some() {
            return Err(invalid("duplicate layer"));
        }
        let copper = layer["copper_thickness_nm"]
            .as_u64()
            .filter(|n| *n > 0)
            .ok_or_else(|| invalid("invalid copper thickness"))?;
        let dielectric = match (&layer["dielectric_after_nm"], index + 1 == stack.len()) {
            (Value::Null, true) => 0,
            (v, false) => v
                .as_u64()
                .filter(|n| *n > 0)
                .ok_or_else(|| invalid("invalid dielectric thickness"))?,
            _ => return Err(invalid("dielectric after final layer")),
        };
        thickness = thickness
            .checked_add(copper)
            .and_then(|n| n.checked_add(dielectric))
            .ok_or_else(|| invalid("stack thickness overflow"))?;
        rows.push(Sexp::List(vec![atom(index), atom(name), atom("signal")]));
    }
    let mut nodes = vec![
        atom("tokito_pcb"),
        Sexp::List(vec![atom("version"), atom(version)]),
        Sexp::List(vec![
            atom("general"),
            Sexp::List(vec![atom("thickness"), atom(thickness as f64 / 1e6)]),
        ]),
        Sexp::List(rows),
    ];
    let mut nets = BTreeMap::new();
    for (i, (id, v)) in root["nets"].as_object().unwrap().iter().enumerate() {
        let name = v.as_str().ok_or_else(|| invalid("invalid net name"))?;
        nets.insert(id.clone(), i + 1);
        nodes.push(Sexp::List(vec![atom("net"), atom(i + 1), atom(name)]));
    }
    let mut diagnostics = Vec::new();
    components::append(&root, &mut nodes, &layers, &nets, &mut diagnostics)?;
    copper::append(&root, &mut nodes, &layers, &nets, &mut diagnostics)?;
    if root["footprint_keepouts"]
        .as_object()
        .is_some_and(|m| !m.is_empty())
    {
        diagnostics.push("Footprint keepouts retained in Tokito JSON only".to_owned());
    }
    let mut board = project_board(path, bytes, file_backed, Sexp::List(nodes), version, false)?;
    board.native_json = Some(root.into());
    board.diagnostics.extend(diagnostics);
    Ok(board)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GlbExportOptions, parse_board};
    use serde_json::json;

    fn example() -> Value {
        let mut board = json!({
            "schema_version":12,"id":"ae2aba22-7737-4e68-9aff-a48153130a30","revision":4,
            "units":"nanometres","metadata":{"title":"Control"},"rules":{},
            "copper_stack":[
                {"id":"front","name":"F.Cu","copper_thickness_nm":35000,"dielectric_after_nm":1530000},
                {"id":"back","name":"B.Cu","copper_thickness_nm":35000,"dielectric_after_nm":null}
            ],
            "technical_layers":{},"components":{},"outline":{},"traces":{},"nets":{},"zones":{},"holes":{},"vias":{}
        });
        let points = [
            (0, 0),
            (20_000_000, 0),
            (20_000_000, 10_000_000),
            (0, 10_000_000),
        ];
        for (i, (x, y)) in points.into_iter().enumerate() {
            let (end_x, end_y) = points[(i + 1) % 4];
            board["outline"][i.to_string()] = json!({"kind":"line","start":{"x_nm":x,"y_nm":y},"end":{"x_nm":end_x,"y_nm":end_y}});
        }
        board
    }

    #[test]
    fn native_board_keeps_source_identity_through_export() {
        let original = example();
        let bytes = serde_json::to_vec_pretty(&original).unwrap();
        let board = parse_board(&bytes).unwrap();
        assert_eq!(board.tokito_document(), Some(&original));
        assert_eq!(board.source().sha256, crate::sha256_hex(&bytes));
        assert_eq!(board.thickness_mm(), Some(1.6));
        let inspection: Value = serde_json::from_str(&board.inspection_json()).unwrap();
        assert_eq!(inspection["format"], "tokito_pcb");
        assert_eq!(inspection["counts"]["edge_cuts_items"], 4);
        let glb = board
            .export_glb(GlbExportOptions {
                allow_partial: true,
            })
            .unwrap();
        let n = u32::from_le_bytes(glb.bytes[12..16].try_into().unwrap()) as usize;
        let doc: Value = serde_json::from_slice(&glb.bytes[20..20 + n]).unwrap();
        let source = &doc["asset"]["extras"]["tokito"]["source"];
        assert_eq!(source["format"], "tokito_pcb");
        assert_eq!(source["formatVersion"], 12);
        assert_eq!(source["sha256"], board.source().sha256);
    }

    #[test]
    fn read_project_member_and_keep_package_verification_separate() {
        let dir = std::env::temp_dir().join(format!(
            "tokito-native-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&dir).unwrap();
        let member = dir.join("pcb_document.json");
        let json = example().to_string();
        std::fs::write(&member, &json).unwrap();
        let board = crate::load_board_input(&dir).unwrap();
        assert_eq!(board.source().path, member);
        assert_eq!(board.source_format(), "tokito_pcb");
        assert!(board.build_package(dir.join("package")).is_err());
        std::fs::write(dir.join("manifest.json"), "{}").unwrap();
        assert!(crate::load_board_input(&dir).is_err());
        let duplicate = json.replacen('{', r#"{"components":{},"#, 1);
        assert!(parse_board(duplicate.as_bytes()).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn refuse_unknown_schema_units_or_incomplete_stack() {
        for (key, v) in [
            ("schema_version", json!(13)),
            ("units", json!("mm")),
            ("copper_stack", json!([])),
            ("nets", Value::Null),
        ] {
            let mut data = example();
            data[key] = v;
            assert!(parse_board(&serde_json::to_vec(&data).unwrap()).is_err());
        }
    }
}
