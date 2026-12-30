use serde::Deserialize;
use std::path::Path;
use tokito_pcb::{load_board, topology::OutlineShape};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Reference {
    board: String,
    version: u64,
    pads: usize,
    stl: [f64; 3],
    placement: (String, f64, f64, f64, String),
    hits: Vec<[f64; 3]>,
    #[serde(default)]
    slots: Vec<[f64; 5]>,
}

#[test]
fn kicad_6_to_10_match_position_and_excellon_exports() {
    let cases: Vec<Reference> =
        serde_json::from_str(include_str!("fixtures/compatibility/kicad-10.0.8.json")).unwrap();
    assert_eq!(
        cases.iter().map(|c| c.version).collect::<Vec<_>>(),
        [20211014, 20221018, 20240108, 20241229, 20260206]
    );

    for case in cases {
        let name = &case.board;
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures/compatibility")
            .join(format!("{name}.kicad_pcb"));
        let board = load_board(path).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(board.source().format_version, case.version, "{name}");
        let data = board.engineering();
        assert_eq!(data.pads.len(), case.pads, "{name}");
        let [component] = data.components.as_slice() else {
            panic!("{name}: expected one footprint")
        };
        let (reference, x, y, rotation, side) = case.placement;
        let layer = match side.as_str() {
            "top" => "F.Cu",
            "bottom" => "B.Cu",
            _ => panic!("{name}: invalid side {side}"),
        };
        assert_eq!(component.reference.as_ref(), Some(&reference), "{name}");
        assert_eq!(component.layer.as_deref(), Some(layer), "{name}");
        let pose = component.source_board_pose;
        let at = pose.position_mm.unwrap();
        assert_eq!(
            [at.x, -at.y, pose.rotation_deg.unwrap()],
            [x, y, rotation],
            "{name}"
        );

        let drilled = board
            .drilled_outline()
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(
            drilled.contours.len(),
            board.outline().contours.len() + case.hits.len() + case.slots.len(),
            "{name}"
        );
        let mut hits = case.hits;
        let mut slots = case.slots;
        let first = board.outline().primitives.len();
        for contour in &drilled.contours {
            let shapes: Vec<_> = contour
                .edges
                .iter()
                .filter(|edge| edge.primitive_index >= first)
                .map(|edge| &drilled.primitives[edge.primitive_index].shape)
                .collect();
            if shapes.is_empty() {
                continue;
            }
            assert_eq!(shapes.len(), contour.edges.len());
            if let [OutlineShape::Circle { center, radius_mm }] = shapes[..] {
                let idx = hits
                    .iter()
                    .position(|[x, y, d]| {
                        near(center, *x, *y) && (d - 2.0 * radius_mm).abs() <= TOL
                    })
                    .unwrap_or_else(|| panic!("{name}: unexpected round drill {center:?}"));
                hits.swap_remove(idx);
            } else {
                let idx = slots
                    .iter()
                    .position(|slot| matches_slot(&shapes, *slot))
                    .unwrap_or_else(|| panic!("{name}: unexpected slot {shapes:?}"));
                slots.swap_remove(idx);
            }
        }
        assert!(
            hits.is_empty() && slots.is_empty(),
            "{name}: missing hits {hits:?}, slots {slots:?}"
        );
        check_shell(name, board.with_through_drills().unwrap(), case.stl);
    }
}

// Metric Excellon rounds coordinates independently to 0.001 mm.
const TOL: f64 = 0.000501;
fn near(p: &tokito_pcb::topology::Point2, x: f64, y: f64) -> bool {
    (p.x - x).abs() <= TOL && (-p.y - y).abs() <= TOL
}

fn matches_slot(edges: &[&OutlineShape], [x, y, u, v, d]: [f64; 5]) -> bool {
    // Project each edge into the G85 tool frame. Check both tangent segments
    // and both outward semicircles, independent of winding and start vertex.
    let length = (u - x).hypot(v - y);
    let (dx, dy) = ((u - x) / length, (v - y) / length);
    let r = d / 2.;
    let mut used = [false; 4];
    for edge in edges {
        let index = match edge {
            OutlineShape::Line { start, end } => [1., -1.].iter().position(|sign| {
                let (a, b) = (-dy * r * sign, dx * r * sign);
                (near(start, x + a, y + b) && near(end, u + a, v + b))
                    || (near(end, x + a, y + b) && near(start, u + a, v + b))
            }),
            OutlineShape::Arc { start, mid, end } => [(x, y, -1.), (u, v, 1.)]
                .iter()
                .position(|&(a, b, sign)| {
                    near(mid, a + sign * r * dx, b + sign * r * dy)
                        && [1., -1.].iter().any(|s| {
                            near(start, a - s * r * dy, b + s * r * dx)
                                && near(end, a + s * r * dy, b - s * r * dx)
                        })
                })
                .map(|i| i + 2),
            _ => None,
        };
        let Some(i) = index else { return false };
        if used[i] {
            return false;
        }
        used[i] = true;
    }
    used.iter().all(|b| *b)
}

fn check_shell(name: &str, board: tokito_pcb::PhysicalBoardDocument, [w, h, area]: [f64; 3]) {
    let scene = board
        .export_glb(tokito_pcb::GlbExportOptions {
            allow_partial: true,
        })
        .unwrap();
    let doc = gltf::Gltf::from_slice(&scene.bytes).unwrap();
    let primitive = doc.meshes().next().unwrap().primitives().next().unwrap();
    assert!(primitive.indices().is_none());
    let pos = primitive.get(&gltf::Semantic::Positions).unwrap();
    let view = pos.view().unwrap();
    assert_eq!(view.stride().unwrap_or(12), 12);
    assert_eq!(pos.count() % 3, 0);
    let offset = view.offset() + pos.offset();
    let bytes = &doc.blob.as_ref().unwrap()[offset..offset + pos.count() * 12];
    let mut bounds = [(f64::INFINITY, f64::NEG_INFINITY); 2];
    let mut cap = 0.;
    for tri in bytes.chunks_exact(36) {
        let point = |i: usize| {
            let coord =
                |j: usize| f64::from(f32::from_le_bytes(tri[j..j + 4].try_into().unwrap())) * 1000.;
            [coord(i), coord(i + 4), coord(i + 8)]
        };
        let [a, b, c] = [point(0), point(12), point(24)];
        for p in [a, b, c] {
            for (range, t) in bounds.iter_mut().zip([p[0], p[2]]) {
                range.0 = range.0.min(t);
                range.1 = range.1.max(t);
            }
        }
        if a[1] > 0. && a[1] == b[1] && a[1] == c[1] {
            cap += ((b[2] - a[2]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[2] - a[2])) / 2.;
        }
    }
    // The reference STL approximates the encoder's 24 mm circle with 30 edges.
    let round = name == "encoder-10";
    for ((lo, hi), extent) in bounds.into_iter().zip([w, h]) {
        assert!(
            (hi - lo - extent).abs() < if round { 0.14 } else { 0.025 },
            "{name}: span {} vs {extent}",
            hi - lo
        );
    }
    // Independent analytic checks avoid treating a faceted STL as exact.
    let pi = std::f64::consts::PI;
    let expected = match name {
        "header-6" => 150. - pi * (3. * 0.5 * 0.5 + 0.15 * 0.15),
        "probe-7" => 200. + pi * (12.5 - 2. * 0.4 * 0.4),
        "terminal-8" => 320. - pi * 1.6 * 1.6 - 2. * (2. + pi * 0.5 * 0.5),
        "bypass-9" => 96. - pi * 0.125 * 0.125,
        "encoder-10" => pi * (144. - 9. - 3. * 0.45 * 0.45),
        _ => panic!("missing analytic area for {name}"),
    };
    assert!(
        (cap - expected).abs() < if round { 0.6 } else { 0.25 },
        "{name}: cap {cap} vs analytic {expected}"
    );
    // The 10.0.8 terminal STL contains one slot. Its drill file has two.
    // Check the discrepancy explicitly instead of accepting a missing GLB cut.
    let area = if name == "terminal-8" {
        area - (2. + pi * 0.25)
    } else {
        area
    };
    assert!(
        (cap - area).abs() < if round { 3.5 } else { 0.4 },
        "{name}: cap {cap} vs {area}"
    );
}

/// Hashes of the complete, sorted position exports produced with KiCad CLI 10.0.8.
/// The larger source boards are separate from the redistributable test coupons.
#[test]
#[ignore = "set TOKITO_COMPAT_BOARDS to the directory described in docs/compatibility.md"]
fn external_boards_match_kicad_placements() {
    use sha2::{Digest, Sha256};
    use tokito_pcb::pos_export::{PositionExportOptions, PositionUnits};

    let dir = std::env::var_os("TOKITO_COMPAT_BOARDS").expect("set TOKITO_COMPAT_BOARDS");
    let pinned = include_str!("fixtures/compatibility/placements.tsv");
    for line in pinned.lines().skip(1) {
        let fields: Vec<_> = line.split('\t').collect();
        let [name, input, count, expected] = fields[..] else {
            panic!("invalid corpus row")
        };
        let board =
            load_board(Path::new(&dir).join(name)).unwrap_or_else(|e| panic!("{name}: {e}"));
        let output = board
            .export_pos_csv(PositionExportOptions {
                units: PositionUnits::Millimetres,
                ..Default::default()
            })
            .unwrap();
        assert_eq!(output.source_sha256, input, "{name}: different input");
        assert_eq!(output.row_count, count.parse::<usize>().unwrap(), "{name}");
        let mut rows: Vec<_> = output.csv.lines().collect();
        rows.sort_unstable();
        let actual = Sha256::digest((rows.join("\n") + "\n").as_bytes());
        assert_eq!(
            format!("{actual:x}"),
            expected,
            "{name}: placement mismatch"
        );
    }
}

#[test]
fn native_seed_has_a_closed_four_by_three_mm_outline() {
    let board =
        tokito_pcb::parse_board(include_bytes!("fixtures/compatibility/native-12.json")).unwrap();
    assert!(board.outline().is_valid());
    assert_eq!(board.outline().contours[0].signed_area_mm2.abs(), 12.);
    assert_eq!(board.thickness_mm(), Some(1.6));
}
