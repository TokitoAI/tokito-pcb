use super::materials::{projected_vrml_material, vrml_shininess_to_roughness};
use super::*;
use crate::GlbExportOptions;
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};
static NEXT: AtomicU64 = AtomicU64::new(0);

#[test]
fn material_projection_preserves_opacity_emission_and_raw_phong_metadata() {
    let source = crate::model_mesh::MeshMaterial {
        diffuse_color: [0.1, 0.2, 0.3],
        specular_color: [0.7, 0.6, 0.5],
        emissive_color: [0.02, 0.03, 0.04],
        ambient_intensity: 0.4,
        shininess: 0.8,
        transparency: 0.25,
    };
    let projected = projected_vrml_material(Some(&source), false);
    assert_eq!(
        projected["pbrMetallicRoughness"]["baseColorFactor"],
        json!([0.1, 0.2, 0.3, 0.75])
    );
    assert_eq!(projected["emissiveFactor"], json!([0.02, 0.03, 0.04]));
    assert_eq!(projected["alphaMode"], "BLEND");
    assert_eq!(projected["doubleSided"], true);
    let exponent = 0.8_f64 * 128.0;
    let expected_roughness = (2.0 / (exponent + 2.0)).sqrt();
    assert!(
        (projected["pbrMetallicRoughness"]["roughnessFactor"]
            .as_f64()
            .unwrap()
            - expected_roughness)
            .abs()
            < 1e-15
    );
    assert_eq!(
        projected["extensions"]["KHR_materials_specular"]["specularColorFactor"],
        json!([0.7, 0.6, 0.5])
    );
    assert_eq!(
        projected["extras"]["tokito"]["roughnessProjection"]["sourcePhongExponent"],
        json!(102.4)
    );
    assert_eq!(
        projected["extras"]["tokito"]["sourceVrmlMaterial"]["shininess"],
        0.8
    );
    assert_eq!(
        projected["extras"]["tokito"]["sourceVrmlMaterial"]["specularColor"],
        json!([0.7, 0.6, 0.5])
    );
    let fallback = projected_vrml_material(None, true);
    assert_eq!(
        fallback["pbrMetallicRoughness"]["baseColorFactor"],
        json!([0.8, 0.8, 0.8, 1.0])
    );
    assert_eq!(
        fallback["extras"]["tokito"]["authoredMaterialPresent"],
        false
    );
    assert_eq!(fallback["doubleSided"], false);
    assert_eq!(
        fallback["extensions"]["KHR_materials_specular"]["specularColorFactor"],
        json!([0.0, 0.0, 0.0])
    );
    assert_eq!(
        fallback["pbrMetallicRoughness"]["roughnessFactor"],
        json!(vrml_shininess_to_roughness(
            crate::model_mesh::MeshMaterial::default().shininess
        ))
    );
}

#[test]
fn vrml_shininess_maps_to_bounded_monotonic_display_roughness() {
    let levels = [0.0, 0.25, 0.7, 1.0].map(vrml_shininess_to_roughness);
    assert_eq!(levels[0], 1.0);
    assert!(levels.iter().all(|value| (0.0..=1.0).contains(value)));
    assert!(levels.windows(2).all(|pair| pair[0] > pair[1]));
    assert!((levels[3] - (2.0_f64 / 130.0).sqrt()).abs() < 1e-15);
}

#[test]
fn chord_area_bound_matches_independent_regular_polygon_and_shrinks() {
    for sweep in [PI, -PI, TAU, -TAU] {
        let radius = 3.0;
        let mut previous = f64::INFINITY;
        for segments in [8, 16, 64, 256] {
            // Sector area minus the sum of triangular wedges, independently
            // evaluated without the stable-series helper used by the bound.
            let analytic = 0.5 * radius * radius * sweep.abs();
            let polygon =
                0.5 * radius * radius * segments as f64 * (sweep.abs() / segments as f64).sin();
            let bound = curve_chord_area_loss(radius, sweep, segments);
            assert!((bound - (analytic - polygon)).abs() < 1e-12);
            assert!(bound > 0.0 && bound < previous);
            previous = bound;
        }
    }
    assert!((curve_chord_area_loss(1.0, PI, 16) - 0.0100737506658704).abs() < 1e-14);
}

#[test]
fn circular_contour_bound_covers_only_chord_loss_and_join_budget() {
    let b = board(
        r#"(gr_circle (center 0 0) (end 3 0) (layer Edge.Cuts) (uuid circle))"#,
        "",
    );
    let contour = &b.outline().contours[0];
    let n = curve_segments(3.0, TAU, b.outline().join_tolerance_mm).unwrap();
    let actual_loss = PI * 9.0 - 0.5 * n as f64 * 9.0 * (TAU / n as f64).sin();
    let bound = contour_area_error_bound(contour, &b.outline).unwrap();
    let join_budget = TAU * 3.0 * b.outline().join_tolerance_mm;
    assert!((bound - actual_loss - join_budget).abs() < 1e-12);
    assert!(bound < 0.2);
    export_board_shell(&b, true).unwrap();
}

struct Temp(PathBuf);
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}

fn board(outline: &str, footprint: &str) -> PhysicalBoardDocument {
    let n = NEXT.fetch_add(1, Ordering::Relaxed);
    let time = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("clock")
        .as_nanos();
    let file = Temp(std::env::temp_dir().join(format!(
        "tokito-shell-{}-{time}-{n}.kicad_pcb",
        std::process::id()
    )));
    let text = format!(
        "(kicad_pcb (version 20240108) (general (thickness 1.6)) (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal) (44 \"Edge.Cuts\" user)) {outline} {footprint})"
    );
    fs::write(&file.0, text).expect("write test board");
    super::super::load_board(&file.0).expect("parse test board")
}

#[test]
fn explicit_chaining_preserves_source_and_accounts_for_join_displacement() {
    let outline = r#"(gr_line (start 0 0) (end 10 0) (layer Edge.Cuts) (uuid a))
        (gr_line (start 10.005 0) (end 10 10) (layer Edge.Cuts) (uuid b))
        (gr_line (start 10 10) (end 0 10) (layer Edge.Cuts) (uuid c))
        (gr_line (start 0 10) (end 0 0) (layer Edge.Cuts) (uuid d))"#;
    let original = board(outline, "");
    let hash = original.source().sha256.to_owned();
    let primitives = original.outline().primitives.clone();
    assert!(export_board_shell(&original, true).is_err());
    let tight = board(outline, "")
        .with_outline_chaining_tolerance(0.001)
        .unwrap();
    assert!(!tight.outline().is_valid());
    let chained = original.with_outline_chaining_tolerance(0.01).unwrap();
    assert!(
        chained.outline().is_valid(),
        "{:?}",
        chained.outline().diagnostics
    );
    assert_eq!(chained.source().sha256, hash);
    assert_eq!(chained.outline().primitives, primitives);
    let export = export_board_shell(&chained, true).unwrap();
    assert_eq!(export.report.outline_chaining_tolerance_mm, 0.01);
    assert!(!export.report.whole_board_digital_twin_complete);
    let tess = extras(&export.bytes)["asset"]["extras"]["tokito"]["tessellation"].clone();
    assert_eq!(tess["maxJoinDisplacementMm"], 0.005);
    assert_eq!(tess["sourceGeometryEdited"], false);
    assert!(
        board(outline, "")
            .with_outline_chaining_tolerance(0.1)
            .is_err()
    );
}

#[test]
fn chaining_does_not_bypass_crossings_and_reserves_curve_error_budget() {
    let crossing = r#"(gr_line (start 0 0) (end 10 10) (layer Edge.Cuts) (uuid a))
        (gr_line (start 10 10) (end 0 10) (layer Edge.Cuts) (uuid b))
        (gr_line (start 0 10) (end 10 0) (layer Edge.Cuts) (uuid c))
        (gr_line (start 10 0) (end 0 0) (layer Edge.Cuts) (uuid d))"#;
    assert!(
        board(crossing, "")
            .with_outline_chaining_tolerance(0.01)
            .is_err()
    );
    assert!(
        curve_segments(1.55, PI / 2., 0.01).unwrap()
            > curve_segments(1.55, PI / 2., 0.000001).unwrap()
    );
    assert!(curve_segments(1.55, PI / 2., 0.1).is_err());
}

fn rect(a: f64, b: f64, c: f64, d: f64, id: &str) -> String {
    format!(
        "(gr_line (start {a} {b}) (end {c} {b}) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"{id}-a\")) \
    (gr_line (start {c} {b}) (end {c} {d}) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"{id}-b\")) \
    (gr_line (start {c} {d}) (end {a} {d}) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"{id}-c\")) \
    (gr_line (start {a} {d}) (end {a} {b}) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"{id}-d\"))"
    )
}
fn footprint() -> &'static str {
    "(footprint \"R:R_0603\" (layer \"F.Cu\") (at 5 5) (uuid \"component-1\") \
    (property \"Reference\" \"R1\" (at 5 5 0) (layer \"F.SilkS\")) \
    (property \"Value\" \"1k\" (at 5 5 0) (layer \"F.Fab\")) \
    (model \"R_0603.step\" (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0))))"
}
fn extras(bytes: &[u8]) -> Value {
    let glb = Glb::from_slice(bytes).expect("GLB framing");
    serde_json::from_slice(&glb.json).expect("GLB JSON")
}

#[test]
fn component_glb_serialization_preserves_three_distinct_corner_normals() {
    let part = crate::component_pose::PlacedModelMeshPart {
        source_shape_ordinal: 0,
        positions_m: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        triangles: vec![[0, 1, 2]],
        flat_normals: vec![[0.0, 0.0, 1.0]],
        corner_normals: vec![[
            [0.0, 0.0, 1.0],
            [0.0, 1.0, 0.0],
            [0.0, 2.0f64.sqrt().recip(), 2.0f64.sqrt().recip()],
        ]],
        material: None,
        source_crease_angle_radians: 0.5,
        solid: true,
    };
    let mesh = mesh_from_component_part(&part).expect("smoothed triangle mesh");
    assert_eq!(
        mesh.positions,
        vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]
    );
    assert_eq!(
        mesh.normals,
        vec![
            0.0,
            0.0,
            1.0,
            0.0,
            1.0,
            0.0,
            0.0,
            2.0f32.sqrt().recip(),
            2.0f32.sqrt().recip(),
        ]
    );
}

#[test]
fn artwork_uses_saved_pad_angles_and_outward_normals_on_both_faces() {
    let board = board(
        &rect(0.0, 0.0, 10.0, 10.0, "outer"),
        r#"(footprint "Back" (layer "B.Cu") (at 5 5 90)
              (pad "1" smd rect (at 1 0 90) (size 2 1) (layers "B.Cu" "B.Mask"))
              (pad "2" smd rect (at 0 0) (size 2 1) (layers "F.Cu" "F.Mask"))
              (pad "3" smd rect (at 0 0) (size 9 9) (layers "F.Cu")))
            (segment (start 2 3) (end 4 3) (width 0.3) (layer "F.Cu") (net 0))
            (gr_line (start 2 3) (end 4 3) (stroke (width 0.2) (type default))
              (layer "B.SilkS"))"#,
    );
    let artwork = artwork::collect(&board, (5.0, 5.0), 1.6).expect("artwork geometry");
    assert_eq!(artwork.len(), 3);
    let pads = &artwork[0].mesh;
    assert_eq!(artwork[0].material["name"], "Exposed pad metal");
    assert_eq!(pads.positions.len(), 8 * 9);
    for (triangle, normals) in pads
        .positions
        .chunks_exact(9)
        .zip(pads.normals.chunks_exact(9))
    {
        let points: Vec<[f64; 3]> = triangle
            .chunks_exact(3)
            .map(|p| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])])
            .collect();
        let normal = cross3(sub3(points[1], points[0]), sub3(points[2], points[0]));
        assert!(normal[1] * f64::from(normals[1]) > 0.0);
    }
    assert_eq!(pads.max[2], 0.002);
    assert_eq!(pads.min[2], -0.0005);
    assert_eq!(artwork[1].material["name"], "Mask-covered traces");
    assert!(artwork[1].mesh.min[1] > 0.0008);
    assert_eq!(artwork[2].material["name"], "Silkscreen");
    assert!(artwork[2].mesh.max[1] < -0.0008);
}

#[test]
fn rectangle_shell_is_self_contained_metre_y_up_glb() {
    let b = board(&rect(0.0, 0.0, 10.0, 20.0, "outer"), "");
    assert!(
        export_board_shell(&b, false).is_err(),
        "partial shell requires explicit opt-in"
    );
    let out = export_board_shell(&b, true).expect("explicit shell-only export");
    assert_eq!(out.report.triangles, 12);
    assert!(out.report.partial_export);
    assert!((out.report.triangulated_outline_area_mm2 - 200.0).abs() < 1e-8);
    let parsed = gltf::Gltf::from_slice(&out.bytes).expect("glTF validation");
    assert_eq!(parsed.document.meshes().count(), 1);
    let receipt = out.report.report_json();
    let parsed_receipt: Value = serde_json::from_str(&receipt).expect("coverage receipt JSON");
    assert_eq!(parsed_receipt["partialExport"], true);
    let extra = extras(&out.bytes)["asset"]["extras"]["tokito"].clone();
    assert_eq!(extra["coordinateFrame"]["units"], "m");
    assert_eq!(extra["coordinateFrame"]["upAxis"], "Y");
    assert_eq!(extra["coordinateFrame"]["boardPlane"], "XZ");
    assert_eq!(extra["coordinateFrame"]["boardTopYMetres"], 0.0008);
    assert_eq!(extra["coordinateFrame"]["boardBottomYMetres"], -0.0008);
    assert_eq!(
        extra["coordinateFrame"]["sourceOriginMm"],
        json!([5.0, 10.0])
    );
    let document = extras(&out.bytes);
    let assert_vec3_close = |value: &Value, expected: [f64; 3]| {
        let actual = value.as_array().expect("VEC3 accessor bounds");
        for (actual, expected) in actual.iter().zip(expected) {
            assert!((actual.as_f64().expect("numeric bound") - expected).abs() < 1e-9);
        }
    };
    assert_vec3_close(&document["accessors"][0]["min"], [-0.005, -0.0008, -0.01]);
    assert_vec3_close(&document["accessors"][0]["max"], [0.005, 0.0008, 0.01]);
}

#[test]
fn shell_split_preserves_triangle_count_winding_and_dimensions() {
    let b = board(&rect(0.0, 0.0, 10.0, 20.0, "outer"), "");
    let rings = polygonize_outline(b.outline()).unwrap();
    let triangulation = triangulate(&rings, b.outline()).unwrap();
    let shell = extrude_shell(
        &rings,
        &triangulation.points,
        &triangulation.triangles,
        1.6,
        b.outline(),
    )
    .unwrap();
    let shell_triangles = shell.positions.len() / 9;
    let (mask, laminate) = split_shell_faces(&shell).expect("shell split");
    let mask_triangles = mask.positions.len() / 9;
    let laminate_triangles = laminate.positions.len() / 9;
    assert_eq!(mask_triangles + laminate_triangles, shell_triangles);
    assert!(mask_triangles > 0 && laminate_triangles > 0);
    // Caps carry ±Y normals; walls carry normals confined to the XZ plane.
    for face in mask.normals.chunks_exact(9) {
        assert_eq!(face[0], 0.0);
        assert_eq!(face[2], 0.0);
        assert!((face[1].abs() - 1.0).abs() < 1e-6);
    }
    for face in laminate.normals.chunks_exact(9) {
        assert_eq!(face[1], 0.0);
        assert!(face[0] != 0.0 || face[2] != 0.0);
    }
    // Winding is preserved: each triangle's cross product matches its normal.
    let faces = mask
        .positions
        .chunks_exact(9)
        .zip(mask.normals.chunks_exact(9))
        .chain(
            laminate
                .positions
                .chunks_exact(9)
                .zip(laminate.normals.chunks_exact(9)),
        );
    for (positions, normals) in faces {
        let point = |index: usize| {
            let base = index * 3;
            [
                f64::from(positions[base]),
                f64::from(positions[base + 1]),
                f64::from(positions[base + 2]),
            ]
        };
        let cross = cross3(sub3(point(1), point(0)), sub3(point(2), point(0)));
        let normal = [
            f64::from(normals[0]),
            f64::from(normals[1]),
            f64::from(normals[2]),
        ];
        let dot = cross
            .iter()
            .zip(normal)
            .map(|(left, right)| left * right)
            .sum::<f64>();
        assert!(dot > 0.0);
    }
    // Dimensions: the partitions stay within the source shell bounds, and
    // the caps span the full board plane while the walls span the thickness.
    for part in [&mask, &laminate] {
        for axis in 0..3 {
            assert!(part.min[axis] >= shell.min[axis]);
            assert!(part.max[axis] <= shell.max[axis]);
        }
    }
    assert!((mask.max[1] - shell.max[1]).abs() < 1e-9);
    assert!((mask.min[1] - shell.min[1]).abs() < 1e-9);
    assert!((mask.max[0] - shell.max[0]).abs() < 1e-9);
    assert!((mask.min[0] - shell.min[0]).abs() < 1e-9);
    assert!((laminate.max[1] - shell.max[1]).abs() < 1e-9);
    assert!((laminate.min[1] - shell.min[1]).abs() < 1e-9);
}

#[test]
fn assembly_shell_splits_solder_mask_caps_from_fr4_walls() {
    let b = board(&rect(0.0, 0.0, 10.0, 10.0, "outer"), "");
    let resolver = ModelResolver::new(crate::model_resolver::ModelResolverConfig::new(
        std::env::temp_dir(),
    ))
    .expect("resolver config");
    let export = export_board_assembly(&b, &resolver, true, &ModelAssemblyFilter::default())
        .expect("assembly GLB export");
    let document = extras(&export.bytes);
    let shell_mesh = &document["meshes"][0];
    assert_eq!(shell_mesh["name"], "Board shell");
    let primitives = shell_mesh["primitives"]
        .as_array()
        .expect("shell primitives");
    assert_eq!(
        primitives.len(),
        2,
        "shell splits into solder-mask and FR4-laminate primitives"
    );

    let mask_material = primitives[0]["material"].as_u64().unwrap() as usize;
    let laminate_material = primitives[1]["material"].as_u64().unwrap() as usize;
    assert_eq!(
        document["materials"][mask_material]["name"],
        "Board solder mask"
    );
    assert_eq!(
        document["materials"][laminate_material]["name"],
        "Board FR4 laminate"
    );

    let mask_pbr = &document["materials"][mask_material]["pbrMetallicRoughness"];
    let mask_color = &mask_pbr["baseColorFactor"];
    let (mask_r, mask_g, mask_b) = (
        mask_color[0].as_f64().unwrap(),
        mask_color[1].as_f64().unwrap(),
        mask_color[2].as_f64().unwrap(),
    );
    assert!(
        mask_g > mask_r && mask_g > mask_b,
        "solder mask is deep green"
    );
    assert!(mask_g < 0.15 && mask_r < 0.05 && mask_b < 0.05);
    assert_eq!(mask_pbr["metallicFactor"].as_f64().unwrap(), 0.0);
    // Glossy epoxy: lower roughness plus a subtle clearcoat sheen.
    assert!(mask_pbr["roughnessFactor"].as_f64().unwrap() < 0.6);
    assert_eq!(
        document["materials"][mask_material]["extensions"]["KHR_materials_clearcoat"]
            ["clearcoatFactor"]
            .as_f64()
            .unwrap(),
        0.5
    );

    let laminate_pbr = &document["materials"][laminate_material]["pbrMetallicRoughness"];
    let laminate_color = &laminate_pbr["baseColorFactor"];
    let (laminate_r, laminate_g, laminate_b) = (
        laminate_color[0].as_f64().unwrap(),
        laminate_color[1].as_f64().unwrap(),
        laminate_color[2].as_f64().unwrap(),
    );
    assert!(laminate_r > laminate_b, "FR4 laminate is warm");
    assert!(
        laminate_r > laminate_g * 0.9,
        "FR4 laminate is warm tan, not green"
    );
    assert_eq!(laminate_pbr["metallicFactor"].as_f64().unwrap(), 0.0);

    // The two primitives together reproduce the exact shell triangle count.
    let vertex_total = primitives
        .iter()
        .map(|primitive| {
            let accessor = primitive["attributes"]["POSITION"].as_u64().unwrap() as usize;
            document["accessors"][accessor]["count"].as_u64().unwrap() as usize
        })
        .sum::<usize>();
    assert_eq!(vertex_total, export.report.triangles * 3);
    gltf::Gltf::from_slice(&export.bytes).expect("assembly GLB validates");
}

#[test]
fn hole_is_triangulated_and_extruded_as_a_cutout() {
    let outline = format!(
        "{} {}",
        rect(0.0, 0.0, 10.0, 10.0, "outer"),
        rect(4.0, 4.0, 6.0, 6.0, "hole")
    );
    let b = board(&outline, "");
    let out = export_board_shell(&b, true).expect("explicit board-with-hole export");
    assert_eq!(out.report.triangles, 32);
    assert!((out.report.triangulated_outline_area_mm2 - 96.0).abs() < 1e-8);
    gltf::Gltf::from_slice(&out.bytes).expect("cutout GLB validates");
}

#[test]
fn full_circle_outline_obeys_chord_error_budget() {
    let b = board(
        "(gr_circle (center 0 0) (end 10 0) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"circle\"))",
        "",
    );
    let out = export_board_shell(&b, true).expect("explicit circular shell export");
    assert!(out.report.polygonized_vertices >= 64);
    assert_eq!(out.report.max_curve_chord_error_mm, MAX_CHORD_ERROR_MM);
    assert!((out.report.exact_outline_area_mm2 - PI * 100.0).abs() < 1e-8);
    gltf::Gltf::from_slice(&out.bytes).expect("curved GLB validates");
}

#[test]
fn rejects_mesh_positions_that_exceed_f32_precision_budget() {
    let b = board(&rect(-1_000_000.0, -10.0, 999_999.0, 10.0, "large"), "");
    let error = export_board_shell(&b, true).expect_err("large coordinates lose mesh precision");
    assert!(error.to_string().contains("f32 position-error budget"));
}

#[test]
fn step_precision_filter_omits_only_subresolution_collapsed_faces() {
    let mut mesh = crate::component_pose::PlacedModelMesh {
        parts: vec![crate::component_pose::PlacedModelMeshPart {
            source_shape_ordinal: 3,
            positions_m: vec![
                [0.0, 0.0, 0.0],
                [0.001, 0.0, 0.0],
                [0.0, 0.001, 0.0],
                [0.001, 0.001, 0.0],
                [0.001 + 1e-12, 0.001, 0.0],
                [0.001, 0.001 + 1e-12, 0.0],
            ],
            triangles: vec![[0, 1, 2], [3, 4, 5]],
            flat_normals: vec![[0.0, 0.0, 1.0]; 2],
            corner_normals: vec![[[0.0, 0.0, 1.0]; 3]; 2],
            material: None,
            source_crease_angle_radians: 0.0,
            solid: true,
        }],
        diagnostics: Vec::new(),
    };

    assert_eq!(
        filter_step_faces_below_glb_precision(&mut mesh, [0.0; 3])
            .expect("only the collapsed micro-face is omitted"),
        1
    );
    assert_eq!(mesh.parts[0].triangles, vec![[0, 1, 2]]);
    assert_eq!(mesh.parts[0].flat_normals.len(), 1);
    assert_eq!(mesh.parts[0].corner_normals.len(), 1);
    validate_component_mesh_for_glb(&mesh).expect("remaining STEP faces meet GLB float32 checks");
}

#[test]
fn step_precision_filter_rejects_faces_outside_position_error_budget() {
    let mut mesh = crate::component_pose::PlacedModelMesh {
        parts: vec![crate::component_pose::PlacedModelMeshPart {
            source_shape_ordinal: 8,
            positions_m: vec![
                [1000.0, 0.0, 0.0],
                [1000.001, 0.0, 0.0],
                [1000.0, 0.001, 0.0],
            ],
            triangles: vec![[0, 1, 2]],
            flat_normals: vec![[0.0, 0.0, 1.0]],
            corner_normals: vec![[[0.0, 0.0, 1.0]; 3]],
            material: None,
            source_crease_angle_radians: 0.0,
            solid: true,
        }],
        diagnostics: Vec::new(),
    };

    let error = filter_step_faces_below_glb_precision(&mut mesh, [0.0; 3])
        .expect_err("a measurable f32 position loss must fail closed");
    assert!(error.to_string().contains("f32 position error"));
    assert_eq!(mesh.parts[0].triangles.len(), 1);
}

#[test]
fn step_precision_filter_bounds_composed_world_space_error() {
    let mut mesh = crate::component_pose::PlacedModelMesh {
        parts: vec![crate::component_pose::PlacedModelMeshPart {
            source_shape_ordinal: 9,
            positions_m: vec![
                [16.0000008, 0.0, 0.0],
                [16.002, 0.0, 0.0],
                [16.0000008, 0.002, 0.0],
            ],
            triangles: vec![[0, 1, 2]],
            flat_normals: vec![[0.0, 0.0, 1.0]],
            corner_normals: vec![[[0.0, 0.0, 1.0]; 3]],
            material: None,
            source_crease_angle_radians: 0.0,
            solid: false,
        }],
        diagnostics: Vec::new(),
    };

    let error = filter_step_faces_below_glb_precision(&mut mesh, [16.0000008, 0.0, 0.0])
        .expect_err("combined local-position and node rounding must stay within the world budget");
    assert!(error.to_string().contains("composed world-space f32 error"));
}

#[test]
fn step_precision_filter_omits_faces_that_collapse_after_node_translation() {
    let mut mesh = crate::component_pose::PlacedModelMesh {
        parts: vec![crate::component_pose::PlacedModelMeshPart {
            source_shape_ordinal: 10,
            positions_m: vec![
                [0.0, 0.0, 0.0],
                [0.0000005, 0.0, 0.0],
                [0.0, 0.001, 0.0],
                [0.002, 0.002, 0.0],
                [0.003, 0.002, 0.0],
                [0.002, 0.003, 0.0],
            ],
            triangles: vec![[0, 1, 2], [3, 4, 5]],
            flat_normals: vec![[0.0, 0.0, 1.0]; 2],
            corner_normals: vec![[[0.0, 0.0, 1.0]; 3]; 2],
            material: None,
            source_crease_angle_radians: 0.0,
            solid: false,
        }],
        diagnostics: Vec::new(),
    };

    assert_eq!(
        filter_step_faces_below_glb_precision(&mut mesh, [16.0000002, 0.0, 0.0])
            .expect("only the face collapsed by the composed node transform is omitted"),
        1
    );
    assert_eq!(mesh.parts[0].triangles, vec![[3, 4, 5]]);
}

#[test]
fn absolute_model_paths_are_redacted_from_coverage_metadata() {
    for path in [
        "C:/Users/Private/R_0603.step",
        "\\\\workstation\\private\\R_0603.step",
        "/home/private/R_0603.step",
        "${KIPRJMOD}/Models/R_0603.step",
    ] {
        let (reported, redacted) = report_model_path(path);
        if path.starts_with("${") {
            assert!(!redacted);
            assert_eq!(reported, path);
        } else {
            assert!(redacted);
            assert!(reported.contains("R_0603.step"));
            assert!(!reported.contains("Private"));
        }
    }
}

#[test]
fn reversed_arc_contour_is_tessellated_and_extruded() {
    let outline = "(gr_line (start -10 5) (end -10 -5) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"a\")) \
    (gr_line (start -10 -5) (end 0 -5) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"b\")) \
    (gr_arc (start 0 5) (mid 5 0) (end 0 -5) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"c\")) \
    (gr_line (start 0 5) (end -10 5) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"d\"))";
    let b = board(outline, "");
    assert!(
        b.outline().is_valid(),
        "synthetic reversed-arc contour validates"
    );
    let out = export_board_shell(&b, true).expect("explicit curved shell export");
    let expected = 100.0 + 25.0 * PI / 2.0;
    assert!((out.report.exact_outline_area_mm2 - expected).abs() < 1e-7);
    assert!(out.report.polygonized_vertices > 4);
    gltf::Gltf::from_slice(&out.bytes).expect("reversed-arc GLB validates");
}

#[test]
fn component_models_require_explicit_partial_export_flag() {
    let b = board(&rect(0.0, 0.0, 10.0, 10.0, "outer"), footprint());
    assert!(
        export_board_shell(&b, false)
            .expect_err("default must refuse")
            .to_string()
            .contains("allow_partial=true")
    );
    let out = export_board_shell(&b, true).expect("explicitly allowed shell");
    assert!(out.report.partial_export);
    assert_eq!(out.report.component_count, 1);
    assert_eq!(out.report.component_models_emitted, 0);
    assert_eq!(out.report.component_models_unresolved, 1);
    assert_eq!(out.report.model_references, 1);
    assert_eq!(out.report.model_references_unresolved, 1);
    assert_eq!(out.report.unresolved_components_total, 1);
    assert!(!out.report.unresolved_components_truncated);
    let item = &out.report.unresolved_components[0];
    assert_eq!(item.reference.as_deref(), Some("R1"));
    assert_eq!(item.uuid.as_deref(), Some("component-1"));
    assert_eq!(item.model_paths, vec!["R_0603.step"]);
    assert_eq!(
        item.reason,
        "component_geometry_not_emitted_by_board_shell_only_export"
    );
    assert_eq!(item.no_model_reference_reason, None);
    let glb_coverage = extras(&out.bytes)["asset"]["extras"]["tokito"]["coverage"].clone();
    assert_eq!(glb_coverage["unresolvedComponentsTotal"], 1);
    assert_eq!(
        glb_coverage["unresolvedComponents"][0]["modelPaths"][0],
        "R_0603.step"
    );
    let receipt: Value =
        serde_json::from_str(&out.report.report_json()).expect("coverage report JSON");
    assert_eq!(receipt["coverage"]["unresolvedComponentsTotal"], 1);
    assert_eq!(receipt["coverage"]["unresolvedComponentsTruncated"], false);
    assert_eq!(
        receipt["coverage"]["unresolvedComponents"][0]["reference"],
        "R1"
    );
    assert_eq!(
        receipt["coverage"]["unresolvedComponents"][0]["uuid"],
        "component-1"
    );
    assert_eq!(
        receipt["coverage"]["unresolvedComponents"][0]["sourceOrdinal"],
        item.source_ordinal
    );
    assert_eq!(
        receipt["coverage"]["unresolvedComponents"][0]["modelPaths"][0],
        "R_0603.step"
    );
    assert_eq!(
        receipt["coverage"]["unresolvedComponents"][0]["reason"],
        "component_geometry_not_emitted_by_board_shell_only_export"
    );
    assert_eq!(
        extras(&out.bytes)["asset"]["extras"]["tokito"]["coverage"]["componentModelCoverageComplete"],
        false
    );
    gltf::Gltf::from_slice(&out.bytes).expect("partial GLB validates");
}

#[test]
fn selected_export_keeps_unknown_owner_model_in_unresolved_coverage() {
    let mut b = board(&rect(0.0, 0.0, 10.0, 10.0, "outer"), footprint());
    b.engineering.models[0].source.component_ordinal = Some(usize::MAX);
    let filter = ModelAssemblyFilter::exact_component_references(&b, &["R1".to_owned()])
        .expect("known unique reference");
    let resolver = crate::model_resolver::ModelResolver::new(
        crate::model_resolver::ModelResolverConfig::new(std::env::temp_dir()),
    )
    .expect("resolver config");

    let refused = b
        .export_glb_with_models_filtered(&resolver, GlbExportOptions::default(), &filter)
        .expect_err("unknown model ownership must make filtered export partial");
    assert!(refused.to_string().contains("1 model reference(s)"));

    let export = b
        .export_glb_with_models_filtered(
            &resolver,
            GlbExportOptions {
                allow_partial: true,
            },
            &filter,
        )
        .expect("explicit partial export");
    assert!(export.report.partial_export);
    assert_eq!(export.report.source_model_references, 1);
    assert_eq!(export.report.model_references, 1);
    assert_eq!(export.report.filtered_model_references, 0);
    assert_eq!(export.report.model_references_unresolved, 1);
    let coverage = extras(&export.bytes)["asset"]["extras"]["tokito"]["coverage"].clone();
    assert_eq!(coverage["unresolvedModelsTotal"], 1);
    assert_eq!(
        coverage["unresolvedModels"][0]["status"],
        "missing_owning_component"
    );
}

#[test]
fn component_without_source_model_is_reported_without_disk_claims() {
    let without_model = footprint().replace(
        "(model \"R_0603.step\" (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0)))",
        "",
    );
    let b = board(&rect(0.0, 0.0, 10.0, 10.0, "outer"), &without_model);
    let out = export_board_shell(&b, true).expect("explicit shell-only export");
    let item = &out.report.unresolved_components[0];
    assert_eq!(item.model_reference_count, 0);
    assert!(item.model_paths.is_empty());
    assert_eq!(
        item.reason,
        "component_geometry_not_emitted_by_board_shell_only_export"
    );
    assert_eq!(
        item.no_model_reference_reason,
        Some("no_source_model_reference_in_imported_data")
    );
    let report = out.report.report_json();
    assert!(report.contains("no_source_model_reference_in_imported_data"));
    assert!(!report.contains("file_missing"));
    assert!(!report.contains("sourcePath"));
}

#[test]
fn absolute_source_model_paths_are_redacted_in_report_and_glb() {
    let absolute_footprint = footprint().replace("R_0603.step", "C:/Users/Private/R_0603.step");
    let b = board(&rect(0.0, 0.0, 10.0, 10.0, "outer"), &absolute_footprint);
    let out = export_board_shell(&b, true).expect("explicit shell-only export");
    let report = out.report.report_json();
    let glb_json = extras(&out.bytes).to_string();
    for output in [report, glb_json] {
        assert!(!output.contains("C:/Users/Private"));
        assert!(output.contains("absolute path redacted; file: R_0603.step"));
        assert!(output.contains("modelPathsRedacted"));
    }
}

#[test]
fn unresolved_component_list_is_bounded_and_reports_truncation() {
    let footprints = (0..=MAX_COVERAGE_COMPONENTS)
        .map(|index| {
            footprint()
                .replace("R1", &format!("R{index}"))
                .replace("component-1", &format!("component-{index}"))
        })
        .collect::<Vec<_>>()
        .join(" ");
    let b = board(&rect(0.0, 0.0, 10.0, 10.0, "outer"), &footprints);
    let out = export_board_shell(&b, true).expect("explicit shell-only export");
    assert_eq!(out.report.component_count, MAX_COVERAGE_COMPONENTS + 1);
    assert_eq!(
        out.report.unresolved_components.len(),
        MAX_COVERAGE_COMPONENTS
    );
    assert!(out.report.unresolved_components_truncated);
    let receipt: Value = serde_json::from_str(&out.report.report_json()).expect("coverage JSON");
    assert_eq!(
        receipt["coverage"]["unresolvedComponentsTotal"],
        MAX_COVERAGE_COMPONENTS + 1
    );
    assert_eq!(receipt["coverage"]["unresolvedComponentsTruncated"], true);
    assert_eq!(
        receipt["coverage"]["unresolvedComponents"]
            .as_array()
            .unwrap()
            .len(),
        MAX_COVERAGE_COMPONENTS
    );
}

#[test]
fn board_shell_glb_supports_more_than_65535_vertices() {
    // 1,000 circular holes -> 9,004 polygon points, 11,002 cap tris,
    // 40,012 total tris, 120,036 GLB vertices (> u16::MAX = 65,535).
    let side = 32usize; // 1,024 holes
    let w = side as f64 + 4.0;
    let mut outline = rect(0.0, 0.0, w, w, "outer");
    for row in 0..side {
        for col in 0..side {
            let cx = 2.5 + col as f64;
            let cy = 2.5 + row as f64;
            outline.push_str(&format!(
                " (gr_circle (center {cx} {cy}) (end {} {cy}) (layer \"Edge.Cuts\"))",
                cx + 0.15
            ));
        }
    }
    let b = board(&outline, "");
    let out = export_board_shell(&b, true).expect("large board shell GLB export");
    assert!(out.report.triangles * 3 > usize::from(u16::MAX));
    let parsed = gltf::Gltf::from_slice(&out.bytes).expect("valid glTF with >65535 vertices");
    let pos_accessor = parsed.document.accessors().next().unwrap();
    assert_eq!(pos_accessor.count(), out.report.triangles * 3);
}

#[test]
fn container_len_allows_over_128_mib_and_enforces_4_gib_format_limit() {
    // 200 MiB binary payload (exceeds the removed 128 MiB cap, within GLB 2.0 4 GiB limit).
    let len_200m = container_len(1024, 200 * 1024 * 1024).expect("200 MiB GLB fits in u32");
    assert_eq!(len_200m as usize, 28 + 1024 + 200 * 1024 * 1024);

    // Just under 4 GiB total succeeds.
    let max_aligned = u32::MAX - 3;
    let max_bin = max_aligned as usize - 28 - 100;
    let max_len = container_len(100, max_bin).expect("just under 4 GiB fits in u32");
    assert_eq!(max_len, max_aligned);

    // Crossing 4 GiB total or chunk size fails cleanly instead of truncating u32.
    let err = container_len(100, max_bin + 4).unwrap_err().to_string();
    assert!(err.contains("4 GiB"), "{err}");
    let err_chunk = container_len(100, u32::MAX as usize)
        .unwrap_err()
        .to_string();
    assert!(
        err_chunk.contains("4 GiB") || err_chunk.contains("overflow"),
        "{err_chunk}"
    );

    // Component mesh face emission is no longer capped at the former 1,000,000 vertex limit.
    let mut positions = vec![0.0f32; 1_000_000 * 3];
    let mut normals = vec![0.0f32; 1_000_000 * 3];
    push_face_with_corner_normals(
        &mut positions,
        &mut normals,
        [[0.0, 0.0, 0.0], [0.01, 0.0, 0.0], [0.0, 0.01, 0.0]],
        [[0.0, 0.0, 1.0]; 3],
        [0.0, 0.0, 1.0],
    )
    .expect("vertex emission past 1,000,000 vertices succeeds");
    assert_eq!(positions.len() / 3, 1_000_003);
}
