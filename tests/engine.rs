use std::path::Path;
use tokito_pcb::{
    GlbExportOptions, load_board,
    model_resolver::{ModelResolver, ModelResolverConfig},
    parse_board,
};
#[test]
fn application_can_assemble_the_same_document_from_memory_and_disk() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/blink");
    let bytes = include_bytes!("../examples/blink/blink.kicad_pcb");
    let board = parse_board(bytes).unwrap();
    let disk = load_board(root.join("blink.kicad_pcb")).unwrap();
    assert_eq!(board.source().sha256, disk.source().sha256);
    assert_eq!(board.engineering().components.len(), 8);
    assert_eq!(board.engineering().pads.len(), 24);
    assert!(
        board
            .build_package("unused")
            .unwrap_err()
            .to_string()
            .contains("file-backed")
    );
    let mut config = ModelResolverConfig::new(&root);
    config.library_roots.push(root.join("models"));
    let resolver = ModelResolver::new(config).unwrap();
    let mut first_export = None;
    for input in [board, disk] {
        let scene = input
            .export_glb_with_models(&resolver, GlbExportOptions::default())
            .unwrap();
        assert_eq!(scene.report.component_models_emitted, 8);
        assert!(!scene.report.partial_export);
        let glb = gltf::Gltf::from_slice(&scene.bytes).unwrap();
        assert!(glb.meshes().count() >= 9);
        if let Some(bytes) = &first_export {
            assert!(
                bytes == &scene.bytes,
                "GLB depends on where the board was loaded"
            );
        } else {
            first_export = Some(scene.bytes);
        }
    }
}

#[test]
fn footprint_rotation_and_back_mirroring_keep_glb_dimensions_in_metres() {
    use tokito_pcb::component_pose::{
        BoardSide, KicadStepPlacement, ModelTransformMm, place_model_point_in_glb_m,
    };

    for angle in [-450.0_f64, -37.5, 0.0, 30.0, 90.0, 180.0, 270.0, 360.0] {
        for (side, sign) in [(BoardSide::Front, 1.0), (BoardSide::Back, -1.0)] {
            let placement = KicadStepPlacement {
                board_position_mm: [112.0, 89.0],
                board_origin_mm: [100.0, 70.0],
                footprint_rotation_deg: angle,
                side,
                front_copper_surface_z_mm: 0.8,
                back_copper_surface_z_mm: -0.8,
                model: ModelTransformMm {
                    scale: [2.0, 0.5, 1.0],
                    rotation_deg: [0.0; 3],
                    offset_mm: [1.0, 1.0, 0.0],
                },
            };
            let [x, y, z] = place_model_point_in_glb_m([1.0, 6.0, 2.0], placement).unwrap();
            // Recover local coordinates by undoing the footprint's rotation.
            // The source point becomes (3, 4, 2) mm before side placement.
            let (sin, cos) = angle.to_radians().sin_cos();
            let dx = x * 1000.0 - 12.0;
            let dz = z * 1000.0 + 19.0;
            let local = [dx * cos + dz * sin, dz * cos - dx * sin, y * 1000.0];
            // This imported model has a 0.05 mm standoff above the copper.
            for (actual, expected) in local.into_iter().zip([3.0, sign * 4.0, sign * 2.85]) {
                assert!(
                    (actual - expected).abs() < 1e-10,
                    "{side:?} {angle}°: {actual} != {expected}"
                );
            }
        }
    }
}

fn check_fab_filter(count: usize) {
    use std::{fmt::Write, time::Instant};
    use tokito_pcb::{SvgExportOptions, SvgSide};

    let mut source = String::from(
        r#"(kicad_pcb (version 20240108) (generator "tokito-pcb")
        (general (thickness 1.6))
        (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user) (49 "F.Fab" user))
        (gr_rect (start 0 0) (end 202 202) (stroke (width 0.05) (type default))
                 (fill none) (layer "Edge.Cuts"))"#,
    );
    for i in 0..count {
        let x = (i % 100) * 2 + 1;
        let y = (i / 100) * 2 + 1;
        let attr = if i % 2 == 0 {
            "(attr smd dnp)"
        } else {
            "(attr smd)"
        };
        writeln!(
            source,
            r#"(footprint "Test:Part" (layer "F.Cu") (at {x} {y})
               (uuid "00000000-0000-4000-8000-{i:012x}") {attr}
               (property "Reference" "R{i}" (at 0 0) (layer "F.SilkS") (hide yes))
               (fp_line (start 0 0) (end 1 0) (stroke (width 0.1) (type default)) (layer "F.Fab")))"#
        ).unwrap();
    }
    source.push(')');
    let board = parse_board(source.as_bytes()).unwrap();
    assert_eq!(board.engineering().components.len(), count);
    let layers = [String::from("F.Fab")];
    let all = board.svg(SvgSide::Top, Some(&layers)).unwrap();
    assert_eq!(all.rendered_items, count);
    let start = Instant::now();
    let filtered = board
        .svg_with_options(
            SvgSide::Top,
            Some(&layers),
            SvgExportOptions {
                hide_dnp_footprints_on_fab_layers: true,
            },
        )
        .unwrap();
    let elapsed = start.elapsed();
    assert_eq!(filtered.rendered_items, count / 2);
    let expected_ids = (1..count)
        .step_by(2)
        .map(|i| format!("00000000-0000-4000-8000-{i:012x}"));
    let rendered_ids = filtered
        .contents
        .split("data-component-id=\"")
        .skip(1)
        .map(|s| s.split_once('"').unwrap().0);
    assert!(rendered_ids.eq(expected_ids));
    eprintln!(
        "{count} footprints, {} retained, filtered SVG in {elapsed:?}",
        filtered.rendered_items
    );
}

#[test]
fn fab_filter_keeps_populated_footprints_in_source_order() {
    check_fab_filter(8);
}

#[test]
#[ignore = "10,000-component filtered SVG benchmark. Run with --ignored --nocapture"]
fn filtered_svg_10k() {
    check_fab_filter(10_000);
}

#[test]
fn blink_placements_match_the_portable_inventory() {
    use sha2::{Digest, Sha256};
    let board = parse_board(include_bytes!("../examples/blink/blink.kicad_pcb")).unwrap();
    let csv = board.placements_csv().unwrap();
    assert_eq!(
        format!("{:x}", Sha256::digest(csv.as_bytes())),
        "66a5afdb713d650b56f832d73b5b98a74192f53054124e4ce91147c0465cbd8c"
    );
}

#[test]
fn incomplete_documents_are_rejected_before_export() {
    use tokito_pcb::io::{
        model_mesh::{MeshLimits, ModelUnits, parse_vrml_mesh},
        parse_document,
        step_geometry::parse_step_mesh,
    };
    let sexp = br#"(kicad_pcb (version 20240108) (general (thickness 1.6)))"#;
    let json = br#"{"schema_version":12,"components":{},"outline":{}}"#;
    for end in 0..sexp.len() {
        let error = parse_document(&sexp[..end]).unwrap_err();
        assert!(error.byte_offset() <= end);
    }
    for end in 0..json.len() {
        assert!(parse_board(&json[..end]).is_err());
    }
    let step = include_bytes!("fixtures/declared-mm-triangle.step");
    let wrl = include_bytes!("../examples/blink/models/green.wrl");
    for n in 0..=32 {
        assert!(parse_step_mesh(&step[..n]).is_err());
        assert!(
            parse_vrml_mesh(&wrl[..n], ModelUnits::Millimetres, MeshLimits::default()).is_err()
        );
    }
}

#[test]
fn blink_positions_match_kicad_10_0_8() {
    // Reference generated with kicad-cli pcb export pos --side both --units mm --format csv.
    use tokito_pcb::pos_export::{PositionExportOptions, PositionUnits};
    let board = parse_board(include_bytes!("../examples/blink/blink.kicad_pcb")).unwrap();
    let export = board
        .export_pos_csv(PositionExportOptions {
            units: PositionUnits::Millimetres,
            ..Default::default()
        })
        .unwrap();
    assert_eq!(export.csv, include_str!("fixtures/blink-pos-mm.csv"));
}
