# Building with Tokito PCB

Load a board once and keep the resulting `PhysicalBoardDocument` in your
application. Use its engineering records for the parts list, its drawing
primitives for the canvas, and its GLB export for the 3D renderer. A selection
in any view can point back to the same source component.

[Open a Desktop project](#native-desktop-projects) · [Convert coordinates](#units-and-coordinate-transforms) · [Resolve models](#sourcing-components-and-3d-models) · [Check export coverage](#glb-export-and-model-coverage) · [Set parser limits](#parser-controls)

## Crate dependency and entry points

Use Rust 1.95 or newer. Add the library to your project’s `Cargo.toml`.

```toml
[dependencies]
tokito-pcb = { version = "0.3.0", default-features = false, features = ["engine"] }
```

The `engine` feature provides the APIs in this guide. The default `cli`
feature also enables `engine`. For [low-level I/O](io.md) alone, keep
`default-features = false` and omit `features`. When migrating from
`tokito-pcb-io`, replace that dependency with `tokito-pcb` and change
`tokito_pcb_io::` imports to `tokito_pcb::io::`.

Choose the entry point that matches your input.

- `parse_board(bytes)` imports an in-memory board without a filesystem read.
- `load_board(path)` reads `pcb_document.json` or a `.kicad_pcb` file.
- `load_board_input(path)` accepts either file, an extracted Desktop project directory or a v0.1 Tokito package directory (verified before import).
- `verify_package(path)` validates and imports a v0.1 Tokito package directory.
- `project_intake::inspect_project(root, selected_filename)` and `project_intake::inspect_project_with_sha256(root, selected_filename, expected_sha256)` perform bounded read-only discovery of immediate top-level `.kicad_pcb` (and `.kicad_sch` inventory) files in a project directory without modifying files.

## Native Desktop projects

Extract the project first. Point the resolver at the folder containing
`pcb_document.json` and `pcb_models_v1/`. A model identifier is a content
digest. The resolver checks the hash before decoding a `.mm.wrl`,
`.deciinch.wrl` or `.step` file. Missing or ambiguous models appear in coverage.

```rust
use tokito_pcb::{EngineError, GlbExportOptions, load_board};
use tokito_pcb::model_resolver::{ModelResolver, ModelResolverConfig};
use std::path::Path;

fn desktop_scene(root: &Path) -> Result<Vec<u8>, EngineError> {
    let root = root.canonicalize().map_err(|e| EngineError::new(e.to_string()))?;
    let board = load_board(root.join("pcb_document.json"))?;
    let resolver = ModelResolver::new(ModelResolverConfig::new(&root))?;
    let scene = board.export_glb_with_models(&resolver, GlbExportOptions::default())?;
    Ok(scene.bytes)
}
```

The native reader is a read-only projection. It preserves JSON values in
`tokito_document()`, including unplaced components, rules and assembly data.
The normalized tree behind `source_node()` uses millimetres. Source hashes
cover the original bytes. Zone boundaries are available without Desktop's
derived copper fill. Check diagnostics for unsupported artwork and pad shapes.
The v0.1 package writer only takes KiCad source files.

## Engineering data, 2D projection, and raw source

A loaded `PhysicalBoardDocument` separates four distinct views of the board so a UI can inspect source semantics without conflating them with display approximations:

| Accessor on `PhysicalBoardDocument` | Return type | Purpose |
| --- | --- | --- |
| `source()` | `SourceMetadata<'_>` | Path, byte length, SHA-256 digest, native schema or KiCad `format_version`, `PhysicalUnits::Millimetres`, and the corresponding Y-down coordinate frame. |
| `thickness_mm()` | `Option<f64>` | Declared board thickness from `(general (thickness ...))`, if finite. |
| `engineering()` | `&document::EngineeringData` | Authoritative source-semantic records (`layers`, `stackup`, `nets`, `components`, `pads`, `track_segments`, `track_arcs`, `vias`, `zones`, `graphics`, `models`, `embedded_files`, `diagnostics`). |
| `geometry()` | `&Geometry` | 2D board-space render projection (`items()`, `outline_bounds()`, `outline_closed()`, `diagnostics()`). Pad and text angles use SVG display sign rather than raw source angles. |
| `outline()` | `&topology::OutlineReport` | Analytic `Edge.Cuts` contour validation (`primitives`, `contours`, `bounds`, `diagnostics`, `join_tolerance_mm`, `is_valid()`). |
| `source_syntax()` / `source_node(&locator)` | `&SourceNode` / `Option<&SourceNode>` | Normalized projection for native boards or parsed S-expression tree for recovering fields outside the typed subset. |

Key engineering-data semantics to respect in UI code:

- **No silent fabrication**: Missing or non-finite coordinates, dimensions, or identifiers remain `None` on typed structs and emit a `document::Diagnostic`. Polygon point lists (`Polygon::points_mm`) keep invalid vertices as `None` slots; do not connect across absent slots.
- **Stable source addressing**: Every typed record carries a `SourceLocator` (`kind`, `ordinal`, `component_ordinal`, `source_uuid: Option<Arc<str>>`, `source_path: Vec<usize>`). `ordinal` is a zero-based child position excluding each S-expression's head atom; `source_uuid` is preserved as text and is never synthesized from an index.
- **Net resolution**: `NetReference` carries the entity's raw `id` and `name`, plus `resolved_name: Option<Arc<str>>` populated only when the board's net table defines a unique matching name. Conflicting or unresolved net IDs leave `resolved_name` as `None` and emit `DiagnosticCode::ConflictingNet` or `DiagnosticCode::UnresolvedNet`.
- **Native DNP vs custom properties**: `Component::is_dnp()` checks KiCad's native `(attr dnp)` attribute only. Custom properties named `DNP` remain inspectable in `Component::properties` but do not trigger native model exclusion filters.
- **Stackup vs drawing layers**: `EngineeringData::layers` is the drawing-layer table; `EngineeringData::stackup` preserves physical stackup order and exposes `outer_copper_planes_mm()`, `physical_extents_mm()`, and `matches_nominal_thickness_mm(nominal)`.

```rust
use std::path::Path;
use tokito_pcb::{EngineError, PhysicalUnits, SourceCoordinateFrame, load_board_input};

fn inspect_board(path: &Path) -> Result<(), EngineError> {
    let board = load_board_input(path)?;
    let meta = board.source();
    assert_eq!(meta.units, PhysicalUnits::Millimetres);
    assert_eq!(meta.coordinate_frame, SourceCoordinateFrame::KiCadBoardYDown);

    let eng = board.engineering();
    println!(
        "sha256={} version={} thickness_mm={:?} components={} pads={} nets={}",
        meta.sha256,
        meta.format_version,
        board.thickness_mm(),
        eng.components.len(),
        eng.pads.len(),
        eng.nets.len(),
    );

    if let Some(stackup) = &eng.stackup {
        if let Ok(planes) = stackup.outer_copper_planes_mm() {
            println!(
                "outer copper Z (board-centred mm): front={:.4}, back={:.4}",
                planes.front_copper_surface_z_mm, planes.back_copper_surface_z_mm
            );
        }
        if let Ok(extents) = stackup.physical_extents_mm() {
            println!(
                "stackup total={:.4} mm, copper_span={:.4} mm, body={:.4} mm",
                extents.declared_total_thickness_mm,
                extents.outer_copper_span_mm,
                extents.body_thickness_mm
            );
        }
    }

    for component in &eng.components {
        let ordinal = component.source.ordinal;
        let pad_count = eng
            .pads
            .iter()
            .filter(|pad| pad.source.component_ordinal == Some(ordinal))
            .count();
        let raw_head = board
            .source_node(&component.source)
            .and_then(|node| node.head())
            .unwrap_or("<missing>");
        println!(
            "{raw_head}#{ordinal} ref={:?} uuid={:?} layer={:?} dnp={} pads={pad_count}",
            component.reference,
            component.source.source_uuid.as_deref(),
            component.layer,
            component.is_dnp(),
        );
    }

    for pad in &eng.pads {
        let net_label = pad
            .net
            .as_ref()
            .and_then(|n| n.resolved_name.as_deref().or(n.name.as_deref()));
        let _ = (pad.number.as_deref(), pad.board_position_mm, net_label);
    }

    Ok(())
}
```

## Units and coordinate transforms

### Source board frame (2D engineering data)

All coordinates in `EngineeringData` and `OutlineReport` are **millimetres** in `TokitoBoardYDown` or `KiCadBoardYDown` (+X right, +Y down). Positive `OutlineContour::signed_area_mm2` is clockwise in this Y-down frame.

- **Footprint pose**: `SourcePose::effective_rotation_deg()` returns `Some(0.0)` when the KiCad `(at x y)` omitted an angle, and `None` when an explicit angle was malformed (`rotation_was_explicit == true`).
- **Component-local to board**: `SourcePose::local_to_board(point)` (calling `document::source_local_to_board`) applies KiCad's serialized transform:
  - `x_board = origin.x + x * cos(θ) + y * sin(θ)`
  - `y_board = origin.y - x * sin(θ) + y * cos(θ)`
  - Back-side footprint children are already mirrored in saved KiCad files; do not apply a second back-side flip.
- **Pad and text angles**: In `EngineeringData`, `Pad::source_absolute_angle_deg` and graphic text angles are board-absolute KiCad angles. In `board.geometry()` (`Shape::Pad`, `Shape::Text`), angles are negated (`-source_angle_deg`) for SVG display sign.
- **Manufacturing POS exports**: `PhysicalBoardDocument::export_pos_csv` and `export_pos_ascii` (`pos_export::PositionExportOptions`) support `PositionUnits::Millimetres` or `PositionUnits::Inches`, optional `use_drill_file_origin` (auxiliary origin with `(0, 0)` fallback), `y_pos = origin_y - source_y`, and optional `bottom_negate_x`.

### Board shell and GLB 3D frame

Exported GLB geometry uses **metres** (`1 mm = 0.001 m`), **right-handed**, **Y-up**, with the board plane in **XZ** and the nominal board slab centered at `Y = 0`:

- Board origin in source millimetres: `origin_mm = [(bounds.min_x + bounds.max_x) * 0.5, (bounds.min_y + bounds.max_y) * 0.5]` from validated `board.outline().bounds`. This value is also embedded in GLB `asset.extras.tokito.coordinateFrame.sourceOriginMm`.
- Nominal slab surfaces in metres:
  - Top surface: `Y = +(thickness_mm * 0.001) / 2.0` (`boardTopYMetres`)
  - Bottom surface: `Y = -(thickness_mm * 0.001) / 2.0` (`boardBottomYMetres`)
- Mapping a board point `(x_mm, y_mm)` at board-centred elevation `z_mm` (+Z out of front face) to GLB metres `[gx, gy, gz]`:
  - `gx = (x_mm - origin_mm[0]) * 0.001`
  - `gy = z_mm * 0.001`
  - `gz = -(y_mm - origin_mm[1]) * 0.001`
- Inverse mapping from a 3D hit point `[gx, gy, gz]` in GLB metres back to source board millimetres:
  - `x_mm = origin_mm[0] + gx * 1000.0`
  - `y_mm = origin_mm[1] - gz * 1000.0`
  - `elevation_mm = gy * 1000.0`

### 3D component model units and placement

- **Model source units**: `model_mesh::ModelUnits::Millimetres` (`1.0 mm`) and `model_mesh::ModelUnits::KiCadLegacyWrlDeciinch` (`2.54 mm`, one deci-inch, used by KiCad's legacy WRL libraries and native VRML assembly).
- **KiCad STEP-compatible placement (`component_pose::KicadStepPlacement`)**: Used by `model_assembly` and `assigned_assembly`. Calls `place_model_point_in_glb_m` / `place_model_mesh_in_glb_m` with explicit stackup outer-copper Z planes (`Stackup::outer_copper_planes_mm()`). Composition order:
  1. Model scale `[sx, sy, sz]` (non-zero finite; negative scale parity composes with the STEP-to-GLB reflection when correcting triangle winding).
  2. Model rotations `-rotation_deg[0]` (X), `-rotation_deg[1]` (Y), `-rotation_deg[2]` (Z).
  3. Model `offset_mm`, plus `component_pose::KICAD_STEP_BOARD_OFFSET_MM` (`0.05` mm clearance), plus `front_copper_surface_z_mm` (front) or `-back_copper_surface_z_mm` (back).
  4. Back-side `180°` rotation about X.
  5. Footprint rotation about Z (`footprint_rotation_deg`).
  6. Translate by `(board_position_mm[0] - board_origin_mm[0], -(board_position_mm[1] - board_origin_mm[1]))` and convert `[step_x, step_z, step_y]` from mm to metres.
- **Native placement without STEP clearance (`component_pose::BoardModelPlacement`)**: `place_board_model(&mesh, pose)` places decoded VRML meshes onto `±0.5 * thickness_mm` without the `0.05` mm KiCad STEP clearance or stackup requirement.

```rust
use tokito_pcb::component_pose::{
    BoardSide, KicadStepPlacement, ModelTransformMm, place_model_point_in_glb_m,
};
use tokito_pcb::document::{Point2, source_local_to_board};
use tokito_pcb::topology::OutlineBounds;
use tokito_pcb::{EngineError, PhysicalBoardDocument};

fn board_origin_mm(bounds: OutlineBounds) -> [f64; 2] {
    [
        (bounds.min_x + bounds.max_x) * 0.5,
        (bounds.min_y + bounds.max_y) * 0.5,
    ]
}

fn board_mm_to_glb_m(point_mm: Point2, elevation_mm: f64, origin_mm: [f64; 2]) -> [f64; 3] {
    [
        (point_mm.x - origin_mm[0]) * 0.001,
        elevation_mm * 0.001,
        -(point_mm.y - origin_mm[1]) * 0.001,
    ]
}

fn glb_m_to_board_mm(glb_m: [f64; 3], origin_mm: [f64; 2]) -> (Point2, f64) {
    let board_xy = Point2 {
        x: origin_mm[0] + glb_m[0] * 1000.0,
        y: origin_mm[1] - glb_m[2] * 1000.0,
    };
    (board_xy, glb_m[1] * 1000.0)
}

fn component_model_origin_in_glb_m(
    board: &PhysicalBoardDocument,
    component_ordinal: usize,
) -> Result<[f64; 3], EngineError> {
    let bounds = board
        .outline()
        .bounds
        .ok_or_else(|| EngineError::new("board outline is not valid"))?;
    let planes = board
        .engineering()
        .stackup
        .as_ref()
        .ok_or_else(|| EngineError::new("board has no physical stackup"))?
        .outer_copper_planes_mm()?;
    let component = board
        .engineering()
        .components
        .iter()
        .find(|c| c.source.ordinal == component_ordinal)
        .ok_or_else(|| EngineError::new("component ordinal not found"))?;

    let pos = component
        .source_board_pose
        .position_mm
        .ok_or_else(|| EngineError::new("component has no finite board position"))?;
    let rot = component
        .source_board_pose
        .effective_rotation_deg()
        .ok_or_else(|| EngineError::new("component has an invalid rotation"))?;
    let side = match component.layer.as_deref() {
        Some("F.Cu") => BoardSide::Front,
        Some("B.Cu") => BoardSide::Back,
        _ => return Err(EngineError::new("component is not on F.Cu or B.Cu")),
    };

    // Example local-to-board conversion for a 1 mm local offset on the footprint:
    let _local_sample = source_local_to_board(Point2 { x: 1.0, y: 0.0 }, pos, rot);

    let placement = KicadStepPlacement {
        board_position_mm: [pos.x, pos.y],
        board_origin_mm: board_origin_mm(bounds),
        footprint_rotation_deg: rot,
        side,
        front_copper_surface_z_mm: planes.front_copper_surface_z_mm,
        back_copper_surface_z_mm: planes.back_copper_surface_z_mm,
        model: ModelTransformMm {
            scale: [1.0, 1.0, 1.0],
            rotation_deg: [0.0, 0.0, 0.0],
            offset_mm: [0.0, 0.0, 0.0],
        },
    };
    place_model_point_in_glb_m([0.0, 0.0, 0.0], placement)
}
```

## Sourcing components and 3D models

`tokito_pcb` never searches arbitrary directories, never follows symlinks or reparse points, and never fetches remote URLs. All model lookup goes through caller-configured offline roots.

### 1. Configuring `ModelResolver`

- `ModelResolverConfig::new(project_root)` initializes an approved project root (`KIPRJMOD` is mapped automatically) and defaults `max_file_bytes` to `64 MiB` (hard ceiling `256 MiB`).
- Add extra lookup directories via `library_roots` and `cache_roots` (exact relative lookup only, no recursive search, at most `64` roots total).
- Map KiCad path variables (such as `KICAD8_3DMODEL_DIR`) in `directory_variables` (at most `64` variables; each target directory must be an existing absolute local path inside an approved root).
- Use `resolver.resolve_board_model(&board, model_ref)` (or `resolve_board_model_with_remaining_batch_bytes(&board, model_ref, remaining)`) rather than `resolver.resolve(model_ref)` whenever the board may contain `kicad-embed://` models. Calling `resolve` on an embedded URI returns `ModelResolutionStatus::EmbeddedContextRequired`.
- `ResolvedModelAsset` exposes `format()` (`ModelAssetFormat::{Step, Wrl, Glb, Gltf}`), `origin()` (`ModelAssetOrigin::LocalFile` or `ModelAssetOrigin::EmbeddedBoard { board_sha256, name }`), `bytes()`, `sha256()`, and `local_path()` (for local UI/debugging only; `ModelResolution::shared_projection()` omits filesystem paths).

The resolver can return bytes for formats the assembler cannot mesh. Automatic assembly accepts the supported VRML97 subset and hash-verified STEP models from native Desktop projects. Other STEP files need explicit assignments. GLB and glTF references can be resolved as assets for your application, but the assembler reports them as `unsupported_asset_format`.

### 2. Filtering and assembling VRML meshes directly

If your Rust renderer uploads vertex buffers directly instead of consuming GLB bytes, call `model_assembly::assemble_supported_vrml_models` or `assemble_supported_vrml_models_with_filter`:

- `ModelAssemblyFilter::component_patterns(&patterns)` matches case-sensitive references with `*` (any sequence) and `?` (one Unicode scalar). An empty slice applies no pattern filter.
- `ModelAssemblyFilter::exact_component_references(&board, &refs)` rejects wildcards, duplicates, unknown references, and ambiguous references.
- Chain `.excluding_dnp()` (native `(attr dnp)` only) and/or `.excluding_unspecified()` (footprints without native `smd` or `through_hole` type).
- Filtered components are excluded before model files are opened from disk.
- Each `AssembledComponentMesh` in `ModelAssembly::emitted` gives you `component_source`, `component_reference`, `component_uuid`, `model_source`, `source_asset_sha256`, and `mesh: component_pose::PlacedModelMesh` (already transformed into GLB metres with `positions_m`, `triangles`, `flat_normals`, `corner_normals`, `material`, and `solid`).
- For standalone VRML inspection or responsive background loading in a UI, `model_mesh::parse_vrml_mesh` enforces untrusted ceilings (`16 MiB`, `200,000` vertices/triangles) while `model_mesh::parse_vrml_mesh_local(bytes, units, &|| cancelled.load(Ordering::Relaxed))` supports cooperative cancellation on trusted local files.

### 3. Explicit model assignments (including bounded STEP candidates)

When a board lacks native VRML references or needs explicit local WRL/STEP bindings without mutating the `.kicad_pcb`:

1. Generate a board-bound JSON template with `model_assignments::assignment_template(&board)` (bound to `board.source().sha256` and exact component ordinals, UUIDs, and references).
2. Populate entries (`population`, `evidence`, and `model` with `path`, `sha256`, `units`: `"millimetres"` | `"kicad-wrl"` | `"step-declared"`, `scale`, `rotationDeg`, `offsetMm`).
3. Parse via `model_assignments::load_model_assignments` or `parse_model_assignments`, validate against the board and resolver via `model_assignments::validate_model_assignments(&board, &doc, &resolver)`, and assemble with `assigned_assembly::assemble_assigned_models(&board, &validated)` or `board.export_glb_with_assignments(&validated, GlbExportOptions { allow_partial: true })`.
4. To synthesize a simple nominal cuboid VRML body bound to board SHA-256 and component identity, use `component_forge::{parse_component_envelope_spec, validate_component_envelope, generate_envelope_wrl}`.

```rust
use std::path::Path;
use tokito_pcb::model_assembly::{ModelAssemblyFilter, assemble_supported_vrml_models_with_filter};
use tokito_pcb::model_assignments::{
    assignment_template, load_model_assignments, validate_model_assignments,
};
use tokito_pcb::model_resolver::{
    ModelAssetOrigin, ModelResolutionStatus, ModelResolver, ModelResolverConfig,
};
use tokito_pcb::{EngineError, GlbExportOptions, PhysicalBoardDocument};

fn build_resolver(project_root: &Path, library_root: &Path) -> Result<ModelResolver, EngineError> {
    let mut config = ModelResolverConfig::new(project_root);
    config.library_roots.push(library_root.to_path_buf());
    config
        .directory_variables
        .insert("KICAD8_3DMODEL_DIR".to_owned(), library_root.to_path_buf());
    config.max_file_bytes = 32 * 1024 * 1024;
    ModelResolver::new(config)
}

fn resolve_and_assemble_models(
    board: &PhysicalBoardDocument,
    resolver: &ModelResolver,
    assignments_path: Option<&Path>,
) -> Result<(), EngineError> {
    // 1. Inspect every source model reference (local or kicad-embed://) with a batch budget.
    let mut remaining_budget = 64 * 1024 * 1024usize;
    for model_ref in &board.engineering().models {
        let res = resolver.resolve_board_model_with_remaining_batch_bytes(
            board,
            model_ref,
            remaining_budget,
        );
        if res.status == ModelResolutionStatus::Resolved {
            if let Some(asset) = &res.asset {
                remaining_budget = remaining_budget.saturating_sub(asset.bytes().len());
                let origin = match asset.origin() {
                    ModelAssetOrigin::LocalFile => "local",
                    ModelAssetOrigin::EmbeddedBoard { .. } => "embedded",
                };
                println!(
                    "resolved model#{} format={} origin={} bytes={}",
                    model_ref.source.ordinal,
                    asset.format().as_str(),
                    origin,
                    asset.bytes().len()
                );
            }
        } else {
            println!(
                "unresolved model#{} status={} diag={:?}",
                model_ref.source.ordinal,
                res.status.as_str(),
                res.diagnostic
            );
        }
    }

    // 2. Assemble the supported VRML subset into PlacedModelMesh parts for direct rendering.
    let filter = ModelAssemblyFilter::component_patterns(&["R*".to_owned(), "U?".to_owned()])?
        .excluding_dnp()
        .excluding_unspecified();
    let assembly = assemble_supported_vrml_models_with_filter(board, resolver, &filter)?;
    println!(
        "direct VRML assembly: emitted={} diagnostics={} truncated={} incomplete_components={}",
        assembly.emitted.len(),
        assembly.diagnostics_total,
        assembly.diagnostics_truncated,
        assembly.incomplete_component_ordinals.len(),
    );

    // 3. Optional explicit assignment workflow (WRL or bounded STEP candidates).
    let _template_json = assignment_template(board)?;
    if let Some(path) = assignments_path {
        let doc = load_model_assignments(path)?;
        let validated = validate_model_assignments(board, &doc, resolver)?;
        let assigned_glb =
            board.export_glb_with_assignments(&validated, GlbExportOptions { allow_partial: true })?;
        println!(
            "assigned GLB bytes={} emitted_components={}",
            assigned_glb.bytes.len(),
            assigned_glb.report["assignments"]["emittedComponentCount"]
        );
    }

    Ok(())
}
```

## Associating UI picks to the original board

### 3D picks from exported GLB scenes

Every assembled component in `export_glb_with_models*` and `export_glb_with_assignments` is emitted as a dedicated glTF node whose metadata binds directly back to `PhysicalBoardDocument`:

- **Board revision check**: `asset.extras.tokito.source.sha256` equals `board.source().sha256`. Verify this before mapping picks from a cached GLB back to a loaded board.
- **Board shell node**: Named `"Board shell"` (`nodes[0]`, `mesh: 0`). In assembly exports, `meshes[0]` also holds planar visualization artwork primitives (exposed SMD pads, mask-covered traces, silkscreen); those primitives do not carry per-entity pick IDs.
- **Component selector node**:
  - `node.name` = `"ref:<REFERENCE>"`
  - `node.extras.tokito`:
    - `"selectorContract": "componentNodePrefix+refdes"`
    - `"componentReference": "<REFERENCE>"`
    - `"componentUuid": "<UUID>"`
    - `"componentSourceOrdinal": <usize>`
    - `"selectable": true`
  - Note: Explicitly assigned STEP nodes also set `node.translation` (`[f32; 3]` in metres) and primitive `extras.tokito.meshCoordinateFrame = "component_local_glb_metres"` so small tessellated features stay inside the float32 position-error budget.
- **Component primitive provenance**: Each primitive under a component mesh sets `primitive.extras.tokito` with `componentReference`, `componentUuid`, `componentSourceOrdinal`, `sourceAssetSha256`, `partOrdinal`, `selectable: false`, and either `modelSourceOrdinal` (VRML assembly) or `manifestSha256`, `manifestEntryIndex`, `modelOrigin: "explicit_assignment"` (assignment export).

Prefer `extras.tokito.componentSourceOrdinal` (cross-checked against `componentUuid` and `componentReference`) rather than parsing `node.name` strings. Once you have the `componentSourceOrdinal`, join all owned pads, models, graphics, zones, and the raw S-expression directly from `board.engineering()` and `board.source_node(&component.source)`.

If a ray hits the `"Board shell"` node instead of a component node, convert the hit point `[gx, gy, gz]` in metres back to source board millimetres with `glb_m_to_board_mm` (above) and query `board.engineering().pads`, `vias`, `track_segments`, and `track_arcs` (filtering by front/back side from the hit normal's Y sign or `gy`).

### 2D picks from `board.geometry()`

Each `tokito_pcb::Item` in `board.geometry().items()` carries:

- `item.component_id: Option<String>` — the owning footprint's source UUID (absent if the footprint had no UUID).
- `item.id: Option<String>` — the entity's own source UUID (pad, track, via, graphic).

Map `component_id` to `board.engineering().components` by matching `component.source.source_uuid.as_deref()`, and guard against duplicate UUIDs by checking whether `board.engineering().diagnostics` contains `DiagnosticCode::DuplicateIdentity`.

### Pre-authored twin bundles and project export bundles

If your UI loads an authored twin bundle (`digital_twin::ValidatedTwin::load` / `from_bytes`) or a `project_bundle` directory (`project_bundle::verify_project_bundle`), use `ValidatedTwin::index_json()` and `ValidatedTwin::select(reference, class)` to map validated `ref:<REF>` selectors and node indices (`selectorNodeIndex`, `renderableNodeIndices`), and `ValidatedTwin::prepare(allow_partial)` when single-mesh subtrees need their selector name placed directly on the renderable mesh node.

```rust
use std::collections::BTreeMap;
use tokito_pcb::document::{Component, ModelReference, Pad};
use tokito_pcb::{EngineError, PhysicalBoardDocument};

struct BoardPickIndex<'a> {
    components_by_ordinal: BTreeMap<usize, &'a Component>,
    pads_by_component: BTreeMap<usize, Vec<&'a Pad>>,
    models_by_component: BTreeMap<usize, Vec<&'a ModelReference>>,
}

impl<'a> BoardPickIndex<'a> {
    fn build(board: &'a PhysicalBoardDocument) -> Self {
        let eng = board.engineering();
        let components_by_ordinal = eng
            .components
            .iter()
            .map(|c| (c.source.ordinal, c))
            .collect();
        let mut pads_by_component: BTreeMap<usize, Vec<&'a Pad>> = BTreeMap::new();
        for pad in &eng.pads {
            if let Some(ordinal) = pad.source.component_ordinal {
                pads_by_component.entry(ordinal).or_default().push(pad);
            }
        }
        let mut models_by_component: BTreeMap<usize, Vec<&'a ModelReference>> = BTreeMap::new();
        for model in &eng.models {
            if let Some(ordinal) = model.source.component_ordinal {
                models_by_component.entry(ordinal).or_default().push(model);
            }
        }
        Self {
            components_by_ordinal,
            pads_by_component,
            models_by_component,
        }
    }

    /// Resolve a glTF node's `extras` JSON (from your host glTF/GLB loader)
    /// back to the authoritative `Component` in `PhysicalBoardDocument`.
    fn resolve_glb_node_extras(
        &self,
        board: &'a PhysicalBoardDocument,
        asset_extras_tokito: &serde_json::Value,
        node_extras: &serde_json::Value,
    ) -> Result<Option<&'a Component>, EngineError> {
        if asset_extras_tokito["source"]["sha256"].as_str() != Some(board.source().sha256) {
            return Err(EngineError::new(
                "GLB source SHA-256 does not match the loaded board document",
            ));
        }
        let tokito = &node_extras["tokito"];
        if tokito["selectable"].as_bool() != Some(true) {
            return Ok(None);
        }
        let ordinal = tokito["componentSourceOrdinal"]
            .as_u64()
            .and_then(|v| usize::try_from(v).ok())
            .ok_or_else(|| EngineError::new("picked node is missing componentSourceOrdinal"))?;
        let uuid = tokito["componentUuid"]
            .as_str()
            .ok_or_else(|| EngineError::new("picked node is missing componentUuid"))?;
        let reference = tokito["componentReference"]
            .as_str()
            .ok_or_else(|| EngineError::new("picked node is missing componentReference"))?;

        let component = self
            .components_by_ordinal
            .get(&ordinal)
            .copied()
            .ok_or_else(|| EngineError::new("picked component ordinal not in board"))?;
        if component.source.source_uuid.as_deref() != Some(uuid)
            || component.reference.as_deref() != Some(reference)
        {
            return Err(EngineError::new(
                "picked node identity disagrees with board engineering record",
            ));
        }
        Ok(Some(component))
    }

    fn pads_for(&self, component: &Component) -> &[&'a Pad] {
        self.pads_by_component
            .get(&component.source.ordinal)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }

    fn models_for(&self, component: &Component) -> &[&'a ModelReference] {
        self.models_by_component
            .get(&component.source.ordinal)
            .map(Vec::as_slice)
            .unwrap_or(&[])
    }
}
```

## GLB export and model coverage

`PhysicalBoardDocument` provides five GLB export methods; all require a valid closed outline (`board.outline().is_valid()`) and a finite positive `thickness_mm() <= 1000.0`:

| Method | Scope emitted | Partial-export policy | Return type |
| --- | --- | --- | --- |
| `export_glb(GlbExportOptions)` | Nominal board shell only (`scope = "board_shell_only"`), no artwork or components. | Always partial; fails unless `allow_partial: true`. | `Result<GlbExport, EngineError>` |
| `export_glb_with_models(&resolver, GlbExportOptions)` | Shell + planar artwork + supported VRML97 models for all components. | Fails if any component/model is unresolved unless `allow_partial: true`. | `Result<GlbExport, EngineError>` |
| `export_glb_with_model_options(&resolver, GlbModelExportOptions)` | Same as above with optional `exclude_dnp: true`. | Fails on unresolved selected components/models unless `allow_partial: true`. | `Result<GlbModelExport, EngineError>` |
| `export_glb_with_models_filtered(&resolver, GlbExportOptions, &ModelAssemblyFilter)` | Same as above with pattern, DNP, and/or footprint-type filtering. | Fails on unresolved selected components/models unless `allow_partial: true`. | `Result<GlbModelExport, EngineError>` |
| `export_glb_with_assignments(&validated, GlbExportOptions)` | Shell + planar artwork + explicitly assigned WRL and/or bounded STEP candidate meshes. | Always requires `allow_partial: true` (assignments are unqualified claims). | `Result<AssignedGlbExport, EngineError>` |

### Reading `GlbCoverageReport` in a UI

Every `GlbExport` and `GlbModelExport` returns a typed `GlbCoverageReport` (also embedded under `asset.extras.tokito.coverage` in the GLB and serializable via `report.report_json()`, or `GlbModelExport::report_json()` which includes `dnpFilter` and `componentsIncluded` when DNP filtering was enabled):

- **Completeness flags**:
  - `shell_geometry_complete`: `true` when the board shell extruded cleanly within area and float32 bounds.
  - `whole_board_digital_twin_complete`: always `false` (model presence never certifies copper geometry, physical fit, or optical/AR registration).
  - `partial_export`: `true` whenever `component_models_unresolved != 0 || model_references_unresolved != 0` (and always `true` for board-shell-only and assignment exports).
- **Filter accounting**: Compare `source_component_count`, `selected_component_count`, `filtered_component_count`, `excluded_dnp_component_count`, and `unspecified_filter: Option<FootprintTypeFilterCoverage>`. Do **not** sum `excluded_dnp_component_count` and `unspecified_filter.components_excluded` because a footprint can be both DNP and type-unspecified; `overlap_with_dnp_components` records the overlap.
- **Unresolved components and models**:
  - `unresolved_components: Vec<UnresolvedComponentCoverage>` (capped at `500`; check `unresolved_components_total` and `unresolved_components_truncated`). Each entry includes `reference`, `uuid`, `source_ordinal`, `model_paths` (capped at `16` paths / `256` chars; absolute paths are redacted to `<absolute path redacted; file: ...>`), `reason`, and `no_model_reference_reason`.
  - `unresolved_models` (capped at `2,048`; check `unresolved_models_total` and `unresolved_models_truncated`). Its element fields (`component_reference`, `component_uuid`, `source_kind`, `source_ordinal`, `source_identity`, `status`) are public for direct iteration, while the element struct type name itself is not re-exported at the crate root.
- **Materials in GLB**:
  - VRML97 `Material` nodes are projected to glTF PBR (`pbrMetallicRoughness` + `KHR_materials_specular`, with `roughnessFactor = sqrt(2 / (shininess * 128 + 2))`, `alphaMode = "BLEND"` when `transparency > 0`, `doubleSided = !solid`). Original VRML Phong fields are preserved in `material.extras.tokito.sourceVrmlMaterial`.
  - Assigned STEP candidates use source RGB/alpha with neutral `roughnessFactor = 0.72` and `doubleSided = !solid`.

```rust
use tokito_pcb::model_assembly::ModelAssemblyFilter;
use tokito_pcb::model_resolver::ModelResolver;
use tokito_pcb::{EngineError, GlbExportOptions, PhysicalBoardDocument};

fn export_glb_with_coverage_summary(
    board: &PhysicalBoardDocument,
    resolver: &ModelResolver,
) -> Result<Vec<u8>, EngineError> {
    let filter = ModelAssemblyFilter::default()
        .excluding_dnp()
        .excluding_unspecified();

    let export = board.export_glb_with_models_filtered(
        resolver,
        GlbExportOptions {
            allow_partial: true,
        },
        &filter,
    )?;

    let r = &export.report;
    println!(
        "scope={} partial={} shell_complete={} twin_complete={}",
        r.scope, r.partial_export, r.shell_geometry_complete, r.whole_board_digital_twin_complete
    );
    println!(
        "components: source={} selected={} emitted={} unresolved={}",
        r.source_component_count,
        r.selected_component_count,
        r.component_models_emitted,
        r.component_models_unresolved
    );
    println!(
        "models: selected={} emitted={} unresolved={}",
        r.selected_model_references, r.model_references_emitted, r.model_references_unresolved
    );

    if let Some(type_filter) = &r.unspecified_filter {
        println!(
            "excluded unspecified={} (overlap with DNP={})",
            type_filter.components_excluded, type_filter.overlap_with_dnp_components
        );
    }

    for missing in &r.unresolved_components {
        println!(
            "unresolved component {} ref={:?} reason={} no_ref={:?}",
            missing.source_identity,
            missing.reference,
            missing.reason,
            missing.no_model_reference_reason
        );
    }
    for model in &r.unresolved_models {
        println!(
            "unresolved model {} on {:?}: {}",
            model.source_identity, model.component_reference, model.status
        );
    }
    if r.unresolved_components_truncated || r.unresolved_models_truncated {
        println!(
            "coverage lists truncated (components total={}, models total={})",
            r.unresolved_components_total, r.unresolved_models_total
        );
    }

    let _receipt_json = export.report_json();
    Ok(export.bytes)
}
```

## Errors, diagnostics, and omissions

### Hard errors (`EngineError`) vs non-fatal diagnostics

`tokito_pcb` uses `EngineError` (implementing `Display` and `std::error::Error`) for fail-closed conditions, and keeps non-fatal source issues as structured diagnostics so UIs can still open and inspect imperfect boards:

- **Hard import failures**: Input missing or wrong extension (expected `.json` or `.kicad_pcb`), file larger than `256 MiB`, unmaterialized Git LFS pointer, invalid UTF-8 / S-expression syntax or token/node/depth limit (`5,000,000` tokens, `2,000,000` nodes, depth `512`), or KiCad format version outside the reviewed range `20211014..=20260206`.
- **Hard export failures**:
  - Invalid/open physical outline (`!board.outline().is_valid()`).
  - Missing, non-finite, non-positive, or `> 1000 mm` board thickness on GLB export.
  - `allow_partial: false` when exporting board-shell-only GLB, assigned GLB, or an assembly with any unresolved selected component/model.
  - Missing, malformed, or duplicate source UUIDs when applying `--no-dnp` / `excluding_dnp()`, `excluding_unspecified()`, `SvgExportOptions { hide_dnp_footprints_on_fab_layers: true }`, or `placements_csv()`.
  - `with_outline_chaining_tolerance(tol)` rejects any tolerance outside `{topology::JOIN_TOLERANCE_MM (1e-6), 0.001, 0.01}` mm and refuses to run if any outline diagnostic is not `OutlineDiagnosticCode::OpenContour`.
- **Non-fatal diagnostics to surface in UI**:
  - `board.engineering().diagnostics` (`document::DiagnosticCode`, capped at `500`; check `diagnostics_truncated`).
  - `board.outline().diagnostics` (`topology::OutlineDiagnosticCode`, capped at `200`). When `!outline.is_valid()`, `outline.bounds` is `None` and `outline.contours` is empty, while `outline.primitives` and `outline.diagnostics` remain populated for UI highlighting.
  - `board.geometry().diagnostics()` (strings, capped at `500`).
  - `ModelAssembly::diagnostics` (`ModelAssemblyStatus`, capped at `2,048`; `incomplete_component_ordinals` stays exact even when diagnostics truncate).

### Known omissions and scope boundaries

Show users which features made it into the scene before they rely on a measurement.

- **Partial engine declaration**: `board.geometry_complete()` and `GlbCoverageReport::whole_board_digital_twin_complete` are always `false`. No KiCad DRC, copper-pour solving, schematic-to-PCB synthesis, or board STEP export is performed.
- **Board shell.** The default shell extrudes the validated outline to the nominal board thickness (chord error ≤ 0.01 mm, f32 vertex position error ≤ 1 µm). Use [through-hole export](#through-holes-and-board-walls) to cut supported pad drills and vias. The mesh omits plated barrels and separate copper and mask thicknesses.
- **GLB planar artwork subset**: Assembly GLBs add planar visualization geometry only for drill-less non-custom SMD pads (`rect`, `circle`, `oval`, `roundrect`), `F.Cu`/`B.Cu` `TrackSegment`s, and unfilled `F.SilkS`/`B.SilkS` lines, rectangles, and circles. Through-hole/NPTH pads, vias, `TrackArc`s, copper `Zone`s, filled silkscreen shapes, and silkscreen text are omitted from GLB artwork (though they remain available in `board.engineering()`, `board.geometry()`, and `board.svg(...)`).
- **Native 3D model subset**: `export_glb_with_models*` and `model_assembly` support native Desktop STEP files and bounded VRML97 (`#VRML V2.0 utf8`, `Group`/`Transform`/`DEF`/`USE`/`Shape`/`IndexedFaceSet` triangles and planar polygons, `Coordinate`/`Normal` `DEF`/`USE`, `creaseAngle`, `Material`). Textures, `Inline`, scripts, and general VRML nodes are rejected. VRML limits per model are `16 MiB`, `500,000` tokens, depth `16`, `10,000` shapes, `200,000` vertices, and `200,000` triangles; aggregate assembly geometry is capped at `250,000` triangles. GLB and glTF component references are not meshed in this path.
- **Assigned STEP candidate subset**: For imported KiCad boards, supply STEP candidates through `model_assignments` with `units: "step-declared"`. The assignment path allows `32 MiB` and `250,000` triangles per model, with `128 MiB` across assignment assets. Native Desktop boards can resolve STEP files directly by digest. Missing/mixed STEP units and reader warnings fail closed. During GLB export, STEP triangles whose minimum altitude is `<= 2 µm` and collapse/invert under float32 quantization may be omitted, marking affected parts `solid = false` and reporting the count in `stepPrecisionDroppedTriangleCount` and `geometryDiagnostics`.
- **Uninterpreted legacy/custom constructs**:
  - `ModelReference::legacy_at` (`(at (xyz ...))`) is retained in `EngineeringData` but rejected during VRML assembly (`ModelAssemblyStatus::LegacyAtUnsupported`) rather than guessing its units.
  - Legacy start/end/angle arcs are retained with `source_angle_deg` without fabricating a midpoint and fail `Edge.Cuts` validation if used on the outline.
  - Legacy `(module ...)`-owned `Edge.Cuts` fail physical outline validation.
  - `Zone::cached_fill_polygons` are source caches only; legacy `fill_segments` are not solved into polygons.
  - Custom pad primitives are counted in `Pad::custom_primitive_count` without evaluating their geometry.

```rust
use tokito_pcb::topology::OutlineDiagnosticCode;
use tokito_pcb::{EngineError, PhysicalBoardDocument};

fn prepare_outline_for_export(
    board: PhysicalBoardDocument,
) -> Result<PhysicalBoardDocument, EngineError> {
    if !board.engineering().diagnostics.is_empty() {
        println!(
            "engineering diagnostics: {} (truncated={})",
            board.engineering().diagnostics.len(),
            board.engineering().diagnostics_truncated
        );
    }

    if board.outline().is_valid() {
        return Ok(board);
    }

    // Read-only comparison (accepts 0.001, 0.01, or 0.1 mm) before opting into chaining.
    let comparison = board.outline().compare_chaining(0.01)?;
    let only_open_contours = board
        .outline()
        .diagnostics
        .iter()
        .all(|d| d.code == OutlineDiagnosticCode::OpenContour);

    if only_open_contours && comparison["allEndpointsHaveUniqueMatch"] == true {
        // Explicit opt-in without mutating saved source bytes (accepts 1e-6, 0.001, or 0.01 mm).
        let chained = board.with_outline_chaining_tolerance(0.01)?;
        if chained.outline().is_valid() {
            return Ok(chained);
        }
        return Err(EngineError::new(
            "outline remains invalid even after 0.01 mm endpoint chaining",
        ));
    }

    let summary = board
        .outline()
        .diagnostics
        .iter()
        .map(|d| format!("{:?}: {}", d.code, d.message))
        .collect::<Vec<_>>()
        .join("; ");
    Err(EngineError::new(format!("invalid board outline: {summary}")))
}
```

## Through holes and board walls

The default outline follows `Edge.Cuts`. For a drilled shell, call
`board.drilled_outline()?` and pass that report to `io::board_shell::board_shell`,
or use the consuming builder before GLB export.

```rust
use tokito_pcb::{EngineError, GlbExportOptions, PhysicalBoardDocument};

fn drilled_glb(board: PhysicalBoardDocument) -> Result<Vec<u8>, EngineError> {
    let drilled = board.with_through_drills()?;
    let shell = drilled.export_glb(GlbExportOptions { allow_partial: true })?;
    Ok(shell.bytes)
}
```

For an assembly, call `export_glb_with_models` on the drilled document instead.
Apply any endpoint chaining tolerance before drilling. The operation checks
that each round hole or slot forms a separate interior contour. It rejects
intersecting holes and edge breakouts. Native Tokito pads support drill offsets
and independent slot rotation. Explicit offsets in imported `.kicad_pcb` files
are rejected. Blind and
micro vias do not create through cuts. The operation only changes the substrate
projection. It does not clip surface artwork or add a plated barrel.

## Parser controls

For S-expression boards, call `parse_kicad_with_limits(bytes, limits)` with
`io::ParseLimits { max_nodes: 100_000, ..Default::default() }`, for example.
Input bytes, tokens, nodes and nesting depth can each be tightened. The parser
reads each token once and retains the syntax tree. These limits do not cap
total process memory or apply to native JSON, asset decoding or rendering.

For a syntax failure, `EngineError::parse_error()` exposes a stable code and
zero-based byte offset. Semantic and I/O failures may have no parser error.
`io::parse_document_with_atom_spans` also returns each atom's original byte range
and quote flag in source order. Use this when literal syntax matters.

## Model directory access

Keep model roots in trusted directories. The resolver checks the opened file
before and after reading. On Unix it also compares device and inode. These
checks do not isolate a directory tree controlled by a concurrent writer.

## Placement CSV

Use `board.placements_csv_for_spreadsheet()` for manual spreadsheet review.
Keep `board.placements_csv()` for machine-readable inventory.
