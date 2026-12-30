//! Bounded STEP-to-mesh candidate import for explicitly assigned component models.
//!
//! The output reuses the common placement and GLB pipeline, but this adapter
//! does not establish B-rep closure, source-face completeness, model-to-part
//! fit, or physical qualification. Reader warnings and ambiguous units fail
//! closed; supported output remains an unqualified visualization candidate.

use crate::io::model_mesh::{
    CancelCheck, MeshMaterial, ModelMesh, ModelMeshPart, ModelUnits, try_push,
};
use crate::io::{EngineError, step_unit_preflight};
use oxideav_ifc::{StepFile, StepLimits, Transform, parse_step_with_limits};
use oxideav_step::{GeometryLimits, ReadOptions, Tolerance, model_from_file};
use serde_json::Value;
use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

pub const MAX_STEP_BYTES: usize = 32 * 1024 * 1024;
const MAX_STEP_INSTANCES: usize = 250_000;
const MAX_STEP_TRIANGLES: usize = 250_000;
const MAX_STEP_CURVE_SAMPLES: usize = 16_384;
const MAX_STEP_DEPTH: usize = 48;
const MAX_STEP_SHAPES: usize = 20_000;
const MAX_STEP_VERTICES: usize = 200_000;
const MAX_STEP_OCCURRENCES: usize = 100_000;
/// Cancellation is polled once per this many items in long loops.
const CANCEL_POLL_MASK: usize = 0x3ff;

fn never_cancelled() -> bool {
    false
}

/// Count budgets for one decode. `BOUNDED` is the untrusted-input profile.
#[derive(Clone, Copy)]
struct StepBudgets {
    max_input_len: usize,
    instances: usize,
    triangles: usize,
    shapes: usize,
    vertices: usize,
    occurrences: usize,
}
impl StepBudgets {
    const BOUNDED: Self = Self {
        max_input_len: MAX_STEP_BYTES,
        instances: MAX_STEP_INSTANCES,
        triangles: MAX_STEP_TRIANGLES,
        shapes: MAX_STEP_SHAPES,
        vertices: MAX_STEP_VERTICES,
        occurrences: MAX_STEP_OCCURRENCES,
    };
    /// Shared geometry and tessellation can produce many triangles per input byte.
    fn local(input_len: usize) -> Self {
        Self {
            max_input_len: input_len,
            instances: input_len,
            triangles: usize::MAX,
            shapes: usize::MAX,
            vertices: usize::MAX,
            occurrences: usize::MAX,
        }
    }
    fn parse_limits(self) -> StepLimits {
        // Newer IFC readers expose a non-exhaustive limits type.
        let mut limits = StepLimits::default();
        limits.max_input_len = self.max_input_len;
        limits.max_instances = self.instances;
        limits.max_depth = MAX_STEP_DEPTH;
        limits.max_string_len = 1024 * 1024;
        limits
    }
}

/// Budgets plus the caller's cancellation hook for one decode.
struct StepRun<'a> {
    budgets: StepBudgets,
    cancel: CancelCheck<'a>,
}
impl StepRun<'static> {
    fn bounded() -> Self {
        Self {
            budgets: StepBudgets::BOUNDED,
            cancel: &never_cancelled,
        }
    }
}
impl StepRun<'_> {
    fn check_cancelled(&self) -> Result<(), EngineError> {
        if (self.cancel)() {
            Err(fail("decoding cancelled"))
        } else {
            Ok(())
        }
    }
}

#[derive(Clone, Debug)]
pub struct ParsedStepMesh {
    pub mesh: ModelMesh,
    pub source_unit_metres: f64,
    pub diagnostics: Vec<String>,
}

#[derive(Default)]
struct ColourGroup {
    positions: Vec<[f64; 3]>,
    triangles: Vec<[u32; 3]>,
    face_ids: Vec<Option<u64>>,
}

#[derive(Clone, Copy)]
struct FaceCorner {
    face: u64,
    vertex: u32,
    triangle: usize,
    corner: u8,
}

type GeneratedNormals = (Vec<[f64; 3]>, Vec<[[f64; 3]; 3]>);

fn fail(message: impl Into<String>) -> EngineError {
    EngineError::new(format!("STEP model: {}", message.into()))
}

/// Reserve exact capacity fallibly so exhaustion is an error instead of an abort.
fn try_vec_with_capacity<T>(capacity: usize) -> Result<Vec<T>, EngineError> {
    let mut values = Vec::new();
    values
        .try_reserve_exact(capacity)
        .map_err(|_| fail("allocation failed"))?;
    Ok(values)
}

#[cfg(test)]
fn parse_limits() -> StepLimits {
    StepBudgets::BOUNDED.parse_limits()
}

/// Parse declared STEP geometry under strict unit, resource and warning gates.
/// Lengths are converted to common model millimetres once, then placement is
/// handled by the existing board-coordinate transformer.
pub fn parse_step_mesh(bytes: &[u8]) -> Result<ParsedStepMesh, EngineError> {
    if bytes.is_empty() || bytes.len() > MAX_STEP_BYTES {
        return Err(fail("input is empty or exceeds the 32 MiB reader cap"));
    }
    decode_step(bytes, &StepRun::bounded())
}

/// Decode a trusted local STEP file without the 32 MiB / 250k-triangle
/// untrusted caps. Do not use for network or archive input; use
/// [`parse_step_mesh`].
///
/// Unit, warning, transform, colour, index and `u32` range gates are unchanged,
/// and assembly depth, curve sampling and string length keep their fixed caps.
/// Instanced output can exceed the input size. `cancel` is polled before and
/// between decode phases, at occurrence walker entry, per shape, across
/// geometry/repair/normal loops and before returning; it cannot interrupt the
/// reader's parse or tessellation calls.
pub fn parse_step_mesh_local(
    bytes: &[u8],
    cancel: CancelCheck<'_>,
) -> Result<ParsedStepMesh, EngineError> {
    decode_step(
        bytes,
        &StepRun {
            budgets: StepBudgets::local(bytes.len()),
            cancel,
        },
    )
}

fn decode_step(bytes: &[u8], run: &StepRun<'_>) -> Result<ParsedStepMesh, EngineError> {
    let budgets = run.budgets;
    if bytes.is_empty() || bytes.len() > budgets.max_input_len {
        return Err(fail("input is empty or exceeds the reader byte cap"));
    }
    run.check_cancelled()?;
    if bytes.starts_with(b"version https://git-lfs.github.com/spec/v1") {
        return Err(fail("Git LFS pointer is not materialized"));
    }

    let limits = budgets.parse_limits();
    let options = ReadOptions {
        parse_limits: limits.clone(),
        geometry_limits: GeometryLimits {
            max_triangles: budgets.triangles,
            max_curve_samples: MAX_STEP_CURVE_SAMPLES,
        },
        tolerance: Tolerance {
            relative: 1e-3,
            absolute: Some(1e-6),
            max_angle: 2.0 * std::f64::consts::PI / 48.0,
        },
        keep_invisible: false,
    };
    let (model, source, source_unit_metres) = {
        let parsed_file = parse_step_with_limits(bytes, &limits)
            .map_err(|_| fail("ISO 10303-21 structure rejected by bounded parser"))?;
        run.check_cancelled()?;
        let audit = step_unit_preflight::inspect(&parsed_file);
        let source_unit_metres = one_declared_length_scale(&audit)?;
        run.check_cancelled()?;
        let model = model_from_file(&parsed_file, &options)
            .map_err(|_| fail("STEP geometry could not be tessellated within bounded profile"))?;
        run.check_cancelled()?;
        (model, parsed_file, source_unit_metres)
    };
    if !reader_units_match(model.length_unit_metres, source_unit_metres) {
        return Err(fail(
            "reader length unit disagrees with audited STEP contexts",
        ));
    }
    if !model.warnings.is_empty() {
        return Err(fail("reader reported unsupported or incomplete geometry"));
    }
    if model.roots.is_empty() {
        return Err(fail("STEP model has no root product occurrences"));
    }

    let mut diagnostics = vec![
        "STEP reader tessellation is a visualization candidate; physical fit and solid closure are unverified".to_owned(),
    ];
    if !model.occurrence_colours.is_empty() {
        diagnostics.push(
            "STEP occurrence-specific style overrides are not applied to component instances"
                .into(),
        );
    }
    let mut parts = Vec::new();
    let mut active_parts = BTreeSet::new();
    let mut occurrence_count = 0usize;
    let mut shape_count = 0usize;
    let mut expanded_vertices = 0usize;
    let mut emitted_vertices = 0usize;
    let mut expanded_triangles = 0usize;
    let mut repaired_faces = 0usize;
    for root in &model.roots {
        run.check_cancelled()?;
        validate_transform(root.transform)?;
        flatten_occurrence(
            &model,
            &source,
            run,
            root.part,
            root.transform,
            0,
            &mut active_parts,
            &mut occurrence_count,
            &mut shape_count,
            &mut expanded_vertices,
            &mut emitted_vertices,
            &mut expanded_triangles,
            &mut repaired_faces,
            &mut parts,
            &mut diagnostics,
        )?;
    }
    if parts.is_empty() {
        return Err(fail("STEP roots contain no retained triangle geometry"));
    }
    if repaired_faces > 0 {
        diagnostics.push(format!(
            "Retessellated {repaired_faces} planar STEP face occurrence(s) with generated zero-area or numerically unstable triangles; original vertex IDs and directed boundary segments retained"
        ));
    }
    run.check_cancelled()?;
    let mesh = ModelMesh {
        source_units: ModelUnits::Millimetres,
        root_shape_count: shape_count,
        material_definitions: BTreeMap::new(),
        parts,
        diagnostics: diagnostics.clone(),
    };
    Ok(ParsedStepMesh {
        mesh,
        source_unit_metres,
        diagnostics,
    })
}

fn one_declared_length_scale(audit: &Value) -> Result<f64, EngineError> {
    if audit.get("analysisComplete") != Some(&Value::Bool(true))
        || audit.get("lengthUnitsResolved") != Some(&Value::Bool(true))
    {
        return Err(fail(
            "STEP length-unit context audit failed or was incomplete",
        ));
    }
    let scales = audit
        .get("distinctMetresPerUnit")
        .and_then(Value::as_array)
        .ok_or_else(|| fail("STEP unit audit omitted resolved scale list"))?;
    if scales.len() != 1 {
        return Err(fail(
            "mixed or absent STEP length-unit scales are unsupported",
        ));
    }
    let scale = scales[0]
        .as_f64()
        .filter(|value| value.is_finite() && *value > 0.0 && *value <= 1e6)
        .ok_or_else(|| fail("STEP declared length scale is invalid"))?;
    Ok(scale)
}

fn reader_units_match(reader: f64, audited: f64) -> bool {
    if !reader.is_finite() || reader <= 0.0 || !audited.is_finite() || audited <= 0.0 {
        return false;
    }
    let relative_error = (reader - audited).abs() / audited;
    relative_error.is_finite() && relative_error <= 1e-12
}

#[allow(clippy::too_many_arguments)]
fn flatten_occurrence(
    model: &oxideav_step::StepModel,
    source: &StepFile,
    run: &StepRun<'_>,
    part_index: usize,
    world: Transform,
    depth: usize,
    active_parts: &mut BTreeSet<usize>,
    occurrence_count: &mut usize,
    shape_count: &mut usize,
    expanded_vertices: &mut usize,
    emitted_vertices: &mut usize,
    expanded_triangles: &mut usize,
    repaired_faces: &mut usize,
    output: &mut Vec<ModelMeshPart>,
    diagnostics: &mut Vec<String>,
) -> Result<(), EngineError> {
    run.check_cancelled()?;
    if depth > MAX_STEP_DEPTH {
        return Err(fail("assembly occurrence depth cap exceeded"));
    }
    *occurrence_count = occurrence_count
        .checked_add(1)
        .filter(|count| *count <= run.budgets.occurrences)
        .ok_or_else(|| fail("assembly occurrence cap exceeded"))?;
    if !active_parts.insert(part_index) {
        return Err(fail("cyclic STEP part occurrence graph"));
    }
    let part = model
        .parts
        .get(part_index)
        .ok_or_else(|| fail("STEP occurrence references missing part"))?;
    for shape in &part.shapes {
        run.check_cancelled()?;
        *shape_count = shape_count
            .checked_add(1)
            .filter(|count| *count <= run.budgets.shapes)
            .ok_or_else(|| fail("STEP shape cap exceeded"))?;
        let next_vertices = expanded_vertices
            .checked_add(shape.mesh.positions.len())
            .filter(|count| *count <= run.budgets.vertices)
            .ok_or_else(|| fail("expanded STEP source-vertex cap exceeded"))?;
        let next_triangles = expanded_triangles
            .checked_add(shape.mesh.triangles.len())
            .filter(|count| *count <= run.budgets.triangles)
            .ok_or_else(|| fail("expanded STEP triangle cap exceeded"))?;
        *expanded_vertices = next_vertices;
        *expanded_triangles = next_triangles;
        let mut local_positions = try_vec_with_capacity(shape.mesh.positions.len())?;
        for (position_index, position) in shape.mesh.positions.iter().enumerate() {
            if position_index & CANCEL_POLL_MASK == 0 {
                run.check_cancelled()?;
            }
            let transformed = world.apply(*position);
            let millimetres =
                transformed.map(|coordinate| coordinate * model.length_unit_metres * 1000.0);
            if !millimetres.iter().all(|coordinate| coordinate.is_finite()) {
                return Err(fail(
                    "STEP occurrence transform produced non-finite coordinates",
                ));
            }
            try_push(&mut local_positions, millimetres)?;
        }
        if !shape.triangle_colours.is_empty()
            && shape.triangle_colours.len() != shape.mesh.triangles.len()
        {
            return Err(fail(
                "STEP triangle colour array does not match triangle count",
            ));
        }
        if !shape.triangle_faces.is_empty()
            && shape.triangle_faces.len() != shape.mesh.triangles.len()
        {
            diagnostics.push("STEP triangle face provenance count does not match triangle count; flat normals used".into());
        }
        let triangles = repaired_triangles(source, shape, run, repaired_faces)?;
        let mut staged_triangles = try_vec_with_capacity(triangles.len())?;
        for (triangle_index, triangle) in triangles.iter().enumerate() {
            if triangle_index & CANCEL_POLL_MASK == 0 {
                run.check_cancelled()?;
            }
            if triangle
                .iter()
                .any(|index| *index as usize >= local_positions.len())
            {
                return Err(fail("STEP triangle index is outside its position array"));
            }
            let source_colour = shape
                .triangle_colours
                .get(triangle_index)
                .copied()
                .flatten()
                .or(shape.colour);
            validate_colour(source_colour)?;
            triangle_cross(
                local_positions[triangle[0] as usize],
                local_positions[triangle[1] as usize],
                local_positions[triangle[2] as usize],
            )?;
            let key = source_colour.map(|colour| colour.map(f32::to_bits));
            try_push(&mut staged_triangles, (key, triangle_index))?;
        }
        if !staged_triangles.is_empty() {
            run.check_cancelled()?;
            staged_triangles.sort_unstable();
            let mut remap = try_vec_with_capacity(local_positions.len())?;
            for position_index in 0..local_positions.len() {
                if position_index & CANCEL_POLL_MASK == 0 {
                    run.check_cancelled()?;
                }
                try_push(&mut remap, (0usize, 0u32))?;
            }
            let mut group_generation = 0usize;
            let mut group_start = 0usize;
            while group_start < staged_triangles.len() {
                run.check_cancelled()?;
                let key = staged_triangles[group_start].0;
                let mut group_end = group_start + 1;
                while group_end < staged_triangles.len() && staged_triangles[group_end].0 == key {
                    if group_end & CANCEL_POLL_MASK == 0 {
                        run.check_cancelled()?;
                    }
                    group_end += 1;
                }
                group_generation = group_generation
                    .checked_add(1)
                    .ok_or_else(|| fail("STEP colour group count overflow"))?;
                let group_triangles = group_end - group_start;
                let mut group = ColourGroup {
                    positions: Vec::new(),
                    triangles: try_vec_with_capacity(group_triangles)?,
                    face_ids: try_vec_with_capacity(group_triangles)?,
                };
                for (offset, &(_, triangle_index)) in
                    staged_triangles[group_start..group_end].iter().enumerate()
                {
                    if offset & CANCEL_POLL_MASK == 0 {
                        run.check_cancelled()?;
                    }
                    let triangle = triangles[triangle_index];
                    let mut remapped = [0u32; 3];
                    for (corner, &source_index) in triangle.iter().enumerate() {
                        let slot = &mut remap[source_index as usize];
                        remapped[corner] = if slot.0 == group_generation {
                            slot.1
                        } else {
                            *emitted_vertices = emitted_vertices
                                .checked_add(1)
                                .filter(|count| *count <= run.budgets.vertices)
                                .ok_or_else(|| fail("expanded STEP render-vertex cap exceeded"))?;
                            let next = u32::try_from(group.positions.len())
                                .map_err(|_| fail("STEP grouped vertex index exceeds GLB range"))?;
                            try_push(&mut group.positions, local_positions[source_index as usize])?;
                            *slot = (group_generation, next);
                            next
                        };
                    }
                    try_push(&mut group.triangles, remapped)?;
                    try_push(
                        &mut group.face_ids,
                        shape
                            .triangle_faces
                            .get(triangle_index)
                            .copied()
                            .filter(|id| *id != 0),
                    )?;
                }
                let colour = key.map(|bits| bits.map(f32::from_bits));
                let (flat_normals, corner_normals) = generated_normals(&group, run)?;
                let material = colour.map(|rgba| MeshMaterial {
                    diffuse_color: [rgba[0] as f64, rgba[1] as f64, rgba[2] as f64],
                    specular_color: [0.0; 3],
                    emissive_color: [0.0; 3],
                    ambient_intensity: 0.2,
                    shininess: 0.2,
                    transparency: 1.0 - rgba[3] as f64,
                });
                let source_shape_ordinal = output.len();
                try_push(
                    output,
                    ModelMeshPart {
                        source_shape_ordinal,
                        positions_mm: group.positions,
                        triangles: group.triangles,
                        flat_normals,
                        corner_normals,
                        material,
                        source_crease_angle_radians: 0.0,
                        solid: false,
                    },
                )?;
                group_start = group_end;
            }
        }
    }
    for child in &part.children {
        run.check_cancelled()?;
        let child_world = world.compose(&child.transform);
        validate_transform(child_world)?;
        flatten_occurrence(
            model,
            source,
            run,
            child.part,
            child_world,
            depth + 1,
            active_parts,
            occurrence_count,
            shape_count,
            expanded_vertices,
            emitted_vertices,
            expanded_triangles,
            repaired_faces,
            output,
            diagnostics,
        )?;
    }
    active_parts.remove(&part_index);
    run.check_cancelled()?;
    Ok(())
}

fn repaired_triangles<'a>(
    source: &StepFile,
    shape: &'a oxideav_step::Shape,
    run: &StepRun<'_>,
    repaired_faces: &mut usize,
) -> Result<Cow<'a, [[u32; 3]]>, EngineError> {
    let positions = &shape.mesh.positions;
    let triangles = &shape.mesh.triangles;
    let face_error = || fail("STEP geometry contains an unrepaired degenerate triangle");
    let mut affected_faces = Vec::new();
    for (i, &[a, b, c]) in triangles.iter().enumerate() {
        if i & CANCEL_POLL_MASK == 0 {
            run.check_cancelled()?;
        }
        let point = |i: u32| {
            positions
                .get(i as usize)
                .copied()
                .ok_or_else(|| fail("STEP triangle index is outside its position array"))
        };
        let [a, b, c] = [point(a)?, point(b)?, point(c)?];
        let zero = raw_triangle_cross(a, b, c)? == [0.0; 3];
        if zero || cross_cancels_at_roundoff(a, b, c) {
            if shape.triangle_faces.len() != triangles.len() {
                if zero {
                    return Err(face_error());
                }
                continue;
            }
            let face = shape.triangle_faces[i];
            if !source_single_planar_edge_loop(source, face) {
                if zero {
                    return Err(fail(format!(
                        "STEP geometry contains a degenerate triangle on face #{face} outside the supported planar B-rep repair profile"
                    )));
                }
                continue;
            }
            try_push(&mut affected_faces, face)?;
        }
    }
    if affected_faces.is_empty() {
        return Ok(Cow::Borrowed(triangles));
    }
    run.check_cancelled()?;
    affected_faces.sort_unstable();
    affected_faces.dedup();
    let mut affected_indices = Vec::new();
    for (index, face) in shape.triangle_faces.iter().enumerate() {
        if index & CANCEL_POLL_MASK == 0 {
            run.check_cancelled()?;
        }
        if affected_faces.binary_search(face).is_ok() {
            try_push(&mut affected_indices, (*face, index))?;
        }
    }
    run.check_cancelled()?;
    affected_indices.sort_unstable();
    let mut result = try_vec_with_capacity(triangles.len())?;
    for (index, &triangle) in triangles.iter().enumerate() {
        if index & CANCEL_POLL_MASK == 0 {
            run.check_cancelled()?;
        }
        try_push(&mut result, triangle)?;
    }
    let colour = |i: usize| {
        shape
            .triangle_colours
            .get(i)
            .copied()
            .flatten()
            .or(shape.colour)
            .map(|rgba| rgba.map(f32::to_bits))
    };
    let mut start = 0;
    while start < affected_indices.len() {
        run.check_cancelled()?;
        let face_id = affected_indices[start].0;
        let mut end = start + 1;
        while end < affected_indices.len() && affected_indices[end].0 == face_id {
            if end & CANCEL_POLL_MASK == 0 {
                run.check_cancelled()?;
            }
            end += 1;
        }
        let first_colour = colour(affected_indices[start].1);
        let mut face = try_vec_with_capacity(end - start)?;
        for (offset, &(_, i)) in affected_indices[start..end].iter().enumerate() {
            if offset & CANCEL_POLL_MASK == 0 {
                run.check_cancelled()?;
            }
            if colour(i) != first_colour {
                return Err(fail(format!(
                    "STEP geometry contains a degenerate triangle on face #{face_id} with conflicting per-triangle styles"
                )));
            }
            try_push(&mut face, triangles[i])?;
        }
        let repaired = crate::io::step_planar_repair::repair(positions, &face).ok_or_else(|| {
            fail(format!(
                "STEP geometry contains a degenerate triangle on face #{face_id} whose complete oriented boundary could not be preserved"
            ))
        })?;
        for (&(_, i), triangle) in affected_indices[start..end].iter().zip(repaired) {
            result[i] = triangle;
        }
        *repaired_faces = repaired_faces
            .checked_add(1)
            .ok_or_else(|| fail("repaired STEP face count overflow"))?;
        start = end;
    }
    run.check_cancelled()?;
    Ok(Cow::Owned(result))
}

fn source_single_planar_edge_loop(source: &StepFile, face: u64) -> bool {
    fn prove(source: &StepFile, face: u64) -> Option<()> {
        let face = source.get(face).filter(|e| e.keyword == "ADVANCED_FACE")?;
        let [bound] = face.args.get(1)?.as_list()? else {
            return None;
        };
        let bound = source
            .get(bound.as_reference()?)
            .filter(|e| matches!(e.keyword.as_str(), "FACE_BOUND" | "FACE_OUTER_BOUND"))?;
        let plane = source.get(face.args.get(2)?.as_reference()?)?;
        if plane.keyword != "PLANE" || !matches!(bound.args.get(2)?.as_enum(), Some("T" | "F")) {
            return None;
        }
        let edge_loop = source.get(bound.args.get(1)?.as_reference()?)?;
        if edge_loop.keyword != "EDGE_LOOP" {
            return None;
        }
        let edges = edge_loop.args.get(1)?.as_list()?;
        if edges.is_empty() || edges.len() > 130 {
            return None;
        }
        let mut root = None;
        let mut last = None;
        for edge in edges {
            let directed = source.get(edge.as_reference()?)?;
            if directed.keyword != "ORIENTED_EDGE" {
                return None;
            }
            let edge = source.get(directed.args.get(3)?.as_reference()?)?;
            if edge.keyword != "EDGE_CURVE" {
                return None;
            }
            let a = edge.args.get(1)?.as_reference()?;
            let b = edge.args.get(2)?.as_reference()?;
            if [a, b]
                .iter()
                .any(|&id| source.get(id).is_none_or(|e| e.keyword != "VERTEX_POINT"))
            {
                return None;
            }
            let (a, b) = match directed.args.get(4)?.as_enum()? {
                "T" => (a, b),
                "F" => (b, a),
                _ => return None,
            };
            if last.is_some_and(|id| id != a) {
                return None;
            }
            root.get_or_insert(a);
            last = Some(b);
        }
        (root == last).then_some(())
    }
    prove(source, face).is_some()
}

fn validate_transform(transform: Transform) -> Result<(), EngineError> {
    if transform
        .cols
        .iter()
        .flatten()
        .chain(transform.translation.iter())
        .any(|value| !value.is_finite())
    {
        return Err(fail("STEP occurrence transform is non-finite"));
    }
    let [x, y, z] = transform.cols;
    let determinant = x[0] * (y[1] * z[2] - z[1] * y[2]) - y[0] * (x[1] * z[2] - z[1] * x[2])
        + z[0] * (x[1] * y[2] - y[1] * x[2]);
    if !determinant.is_finite() || determinant.abs() <= f64::MIN_POSITIVE {
        return Err(fail("STEP occurrence transform is singular or overflowing"));
    }
    Ok(())
}

fn validate_colour(colour: Option<[f32; 4]>) -> Result<(), EngineError> {
    if colour.is_some_and(|rgba| {
        rgba.iter()
            .any(|value| !value.is_finite() || !(0.0..=1.0).contains(value))
    }) {
        return Err(fail(
            "STEP style contains a colour outside finite [0,1] RGBA",
        ));
    }
    Ok(())
}

fn triangle_cross(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Result<[f64; 3], EngineError> {
    let cross = raw_triangle_cross(a, b, c)?;
    let scale = cross.iter().map(|value| value.abs()).fold(0.0, f64::max);
    if scale <= f64::MIN_POSITIVE {
        return Err(fail("STEP geometry contains a degenerate triangle"));
    }
    Ok(cross)
}

fn raw_triangle_cross(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Result<[f64; 3], EngineError> {
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    if u.iter().chain(&v).any(|value| !value.is_finite()) {
        return Err(fail("STEP triangle coordinate difference overflow"));
    }
    let cross = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    if cross.iter().any(|value| !value.is_finite()) {
        return Err(fail("STEP triangle normal overflow"));
    }
    Ok(cross)
}

// A determinant formed by cancelling nearly equal products is not stable
// under metre conversion and board translation. This relative trigger does
// not discard a small triangle: it permits a complete, independently checked
// planar face re-triangulation. Well-conditioned thin triangles never qualify.
fn cross_cancels_at_roundoff(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> bool {
    const ROUNDING: f64 = 16.0 * f64::EPSILON;
    let u: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
    let v: [f64; 3] = std::array::from_fn(|i| c[i] - a[i]);
    [(1, 2), (2, 0), (0, 1)].into_iter().all(|(i, j)| {
        let p = u[i] * v[j];
        let q = u[j] * v[i];
        (p - q).abs() <= p.abs() * ROUNDING + q.abs() * ROUNDING
    })
}

fn generated_normals(
    group: &ColourGroup,
    run: &StepRun<'_>,
) -> Result<GeneratedNormals, EngineError> {
    let triangle_count = group.triangles.len();
    let mut faced_triangles = 0usize;
    for (triangle_index, face) in group.face_ids.iter().enumerate() {
        if triangle_index & CANCEL_POLL_MASK == 0 {
            run.check_cancelled()?;
        }
        if face.is_some() {
            faced_triangles += 1;
        }
    }
    let face_corner_count = faced_triangles
        .checked_mul(3)
        .ok_or_else(|| fail("STEP normal corner count overflow"))?;
    let mut flat = try_vec_with_capacity(triangle_count)?;
    let mut corners = try_vec_with_capacity(triangle_count)?;
    let mut face_corners = try_vec_with_capacity(face_corner_count)?;
    for (triangle_index, triangle) in group.triangles.iter().enumerate() {
        if triangle_index & CANCEL_POLL_MASK == 0 {
            run.check_cancelled()?;
        }
        let cross = triangle_cross(
            group.positions[triangle[0] as usize],
            group.positions[triangle[1] as usize],
            group.positions[triangle[2] as usize],
        )?;
        let magnitude = cross[0].hypot(cross[1]).hypot(cross[2]);
        if !magnitude.is_finite() || magnitude == 0.0 {
            return Err(fail("STEP geometry contains an invalid triangle normal"));
        }
        let flat_normal = cross.map(|value| value / magnitude);
        try_push(&mut flat, flat_normal)?;
        try_push(&mut corners, [flat_normal; 3])?;
        if let Some(face) = group.face_ids[triangle_index] {
            for (corner, &vertex) in triangle.iter().enumerate() {
                try_push(
                    &mut face_corners,
                    FaceCorner {
                        face,
                        vertex,
                        triangle: triangle_index,
                        corner: corner as u8,
                    },
                )?;
            }
        }
    }
    if !face_corners.is_empty() {
        run.check_cancelled()?;
        face_corners
            .sort_unstable_by_key(|entry| (entry.face, entry.vertex, entry.triangle, entry.corner));
        let mut start = 0;
        while start < face_corners.len() {
            let key = (face_corners[start].face, face_corners[start].vertex);
            let mut sum = [0.0; 3];
            let mut end = start;
            while end < face_corners.len()
                && (face_corners[end].face, face_corners[end].vertex) == key
            {
                if end & CANCEL_POLL_MASK == 0 {
                    run.check_cancelled()?;
                }
                let triangle = group.triangles[face_corners[end].triangle];
                let cross = raw_triangle_cross(
                    group.positions[triangle[0] as usize],
                    group.positions[triangle[1] as usize],
                    group.positions[triangle[2] as usize],
                )?;
                for axis in 0..3 {
                    sum[axis] += cross[axis];
                }
                end += 1;
            }
            let magnitude = sum[0].hypot(sum[1]).hypot(sum[2]);
            if magnitude.is_finite() && magnitude != 0.0 {
                let normal = sum.map(|value| value / magnitude);
                for (offset, entry) in face_corners[start..end].iter().enumerate() {
                    if (start + offset) & CANCEL_POLL_MASK == 0 {
                        run.check_cancelled()?;
                    }
                    corners[entry.triangle][entry.corner as usize] = normal;
                }
            }
            start = end;
        }
    }
    run.check_cancelled()?;
    Ok((flat, corners))
}

#[cfg(test)]
mod tests {
    use super::*;
    use oxideav_ifc::Transform;
    use oxideav_step::Occurrence;

    const TRIANGLE: &[u8] = include_bytes!("../../tests/fixtures/declared-mm-triangle.step");

    fn fixture_model() -> oxideav_step::StepModel {
        oxideav_step::read_step(TRIANGLE).expect("checked-in STEP fixture reads")
    }

    fn flatten_for_test(
        model: &oxideav_step::StepModel,
    ) -> Result<Vec<ModelMeshPart>, EngineError> {
        flatten_with_seeded_budgets(model, 0, 0, 0, 0, 0, 0)
    }

    fn flatten_with_seeded_budgets(
        model: &oxideav_step::StepModel,
        depth: usize,
        mut occurrence_count: usize,
        mut shape_count: usize,
        mut expanded_vertices: usize,
        mut emitted_vertices: usize,
        mut expanded_triangles: usize,
    ) -> Result<Vec<ModelMeshPart>, EngineError> {
        let root = model
            .roots
            .first()
            .ok_or_else(|| fail("test fixture has no root"))?;
        let mut parts = Vec::new();
        let source = parse_step_with_limits(TRIANGLE, &parse_limits())
            .expect("checked-in STEP source parses");
        flatten_occurrence(
            model,
            &source,
            &StepRun::bounded(),
            root.part,
            root.transform,
            depth,
            &mut BTreeSet::new(),
            &mut occurrence_count,
            &mut shape_count,
            &mut expanded_vertices,
            &mut emitted_vertices,
            &mut expanded_triangles,
            &mut 0,
            &mut parts,
            &mut Vec::new(),
        )?;
        Ok(parts)
    }

    #[test]
    fn declared_mm_tessellated_surface_is_converted_to_common_mesh_once() {
        let parsed = parse_step_mesh(TRIANGLE).expect("checked-in STEP fixture parses");
        assert_eq!(parsed.source_unit_metres, 0.001);
        assert_eq!(parsed.mesh.root_shape_count, 1);
        assert_eq!(parsed.mesh.parts.len(), 1);
        assert_eq!(parsed.mesh.parts[0].triangles.len(), 2);
        assert!(!parsed.mesh.parts[0].solid);
        let bounds = parsed.mesh.parts[0].positions_mm.iter().fold(
            ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]),
            |mut bounds, point| {
                for (axis, coordinate) in point.iter().copied().enumerate() {
                    bounds.0[axis] = bounds.0[axis].min(coordinate);
                    bounds.1[axis] = bounds.1[axis].max(coordinate);
                }
                bounds
            },
        );
        assert_eq!(bounds.0, [0.0, 0.0, 0.0]);
        assert_eq!(bounds.1, [1.0, 2.0, 0.0]);
        assert_eq!(parsed.mesh.parts[0].corner_normals.len(), 2);
        assert!(
            parsed
                .mesh
                .diagnostics
                .iter()
                .any(|item| item.contains("unverified"))
        );
    }

    #[test]
    fn explicit_zero_area_ap242_triangle_is_not_repaired() {
        let text = std::str::from_utf8(TRIANGLE).unwrap();
        let damaged = text.replace("(0.,2.,0.)", "(2.,0.,0.)");
        assert_ne!(text, damaged);
        let err = parse_step_mesh(damaged.as_bytes()).expect_err("authored triangle must refuse");
        assert!(err.to_string().contains("degenerate triangle"), "{err}");
    }

    #[test]
    fn cancellation_gate_does_not_target_well_conditioned_thin_triangles() {
        assert!(!cross_cancels_at_roundoff(
            [0.0; 3],
            [1.0, 0.0, 0.0],
            [0.0, 1e-100, 0.0]
        ));
        assert!(cross_cancels_at_roundoff(
            [-1.726066017178, 1.125, 0.516066017178],
            [-1.466066017178, 1.125, 0.256066017178],
            [-1.66, 1.125, 0.45],
        ));
    }

    #[test]
    #[ignore = "requires the exact local KiCad STEP files; set TOKITO_STEP_66_FIXTURE_ROOT"]
    fn source_pinned_catalog_breps_preserve_triangle_counts() {
        use crate::io::component_pose::{
            BoardModelPlacement, BoardSide, ModelTransformMm, place_board_model,
        };
        use sha2::{Digest, Sha256};
        let source =
            std::env::var_os("TOKITO_STEP_66_FIXTURE_ROOT").expect("exact STEP fixture root");
        let source = std::path::Path::new(&source);
        for (path, digest, triangles, repaired_faces) in [
            (
                "Button_Switch_SMD/SW_SPST_EVQPE1.step",
                "2a22c786425b098777e6c0efca94de8ab7f521e5e16a17edcc980df423c4d31a",
                112,
                1,
            ),
            (
                "Connector_USB/USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal.step",
                "6338ce740fa231c2d3dcc6384e0576994a47240a312a21413cb85d76990a69a0",
                17942,
                10,
            ),
            (
                "LED_SMD/LED_0603_1608Metric.step",
                "98343205ec260ec165026ba2d44329a23096779ac36c553ea84aa7b370242e6d",
                520,
                3,
            ),
            (
                "Package_QFP/LQFP-100_14x14mm_P0.5mm.step",
                "51720097260ffba41c3062f85f67623721102fa535901c47cb555a1f444feeb3",
                22526,
                100,
            ),
            (
                "Package_TO_SOT_SMD/Texas_DRT-3.step",
                "826a53de4a90e738d560e4a906235ba95541b3da40b62f22d8f9e30fd9f39744",
                184,
                1,
            ),
            (
                "Resistor_SMD/R_0402_1005Metric.step",
                "91507e5af4251cb4ef38e04889c9b98da29904432bd83786bba13ae9b605eacb",
                436,
                2,
            ),
            (
                "Package_LGA/Bosch_LGA-8_2.5x2.5mm_P0.65mm_ClockwisePinNumbering.step",
                "52ce10ea1a6ad1544c3399c9b5fe10717df6e95598d13bdee97aa508af643ef0",
                332,
                0,
            ),
            (
                "Capacitor_SMD/C_0402_1005Metric.step",
                "03e44c4b2b727b8d4b6b1fd598cbd12dd5e614f1dfeefa96a92a07e3a3b312a2",
                620,
                0,
            ),
        ] {
            let bytes = std::fs::read(source.join(path)).unwrap_or_else(|e| panic!("{path}: {e}"));
            assert_eq!(format!("{:x}", Sha256::digest(&bytes)), digest, "{path}");
            let parsed = parse_step_mesh(&bytes).unwrap_or_else(|e| panic!("{path}: {e}"));
            let actual = parsed
                .mesh
                .parts
                .iter()
                .map(|p| p.triangles.len())
                .sum::<usize>();
            assert_eq!(actual, triangles, "{path}");
            for (side, angle) in [(BoardSide::Front, 0.0), (BoardSide::Back, 90.0)] {
                let placed = place_board_model(
                    &parsed.mesh,
                    BoardModelPlacement {
                        position_mm: [11.25, 24.75],
                        origin_mm: [9.0, 20.0],
                        thickness_mm: 1.6,
                        clockwise_deg: angle,
                        side,
                        model: ModelTransformMm {
                            scale: [1.0; 3],
                            rotation_deg: [0.0; 3],
                            offset_mm: [0.0; 3],
                        },
                    },
                )
                .unwrap_or_else(|e| panic!("{path}: {e}"));
                assert_eq!(
                    placed
                        .parts
                        .iter()
                        .map(|p| p.triangles.len())
                        .sum::<usize>(),
                    triangles,
                    "{path}"
                );
            }
            let actual_repair = parsed
                .diagnostics
                .iter()
                .find(|d| d.starts_with("Retessellated "));
            if repaired_faces == 0 {
                assert!(actual_repair.is_none(), "{path}");
            } else {
                assert!(actual_repair.is_some_and(|d| d.starts_with(&format!("Retessellated {repaired_faces} "))), "{path}: {actual_repair:?}");
            }
        }

        let switch =
            std::fs::read_to_string(source.join("Button_Switch_SMD/SW_SPST_EVQPE1.step")).unwrap();
        let broken_loop = switch.replace(
            "#1282 = ORIENTED_EDGE('',*,*,#1139,.T.);",
            "#1282 = ORIENTED_EDGE('',*,*,#1139,.F.);",
        );
        assert_ne!(switch, broken_loop);
        let parsed_source =
            parse_step_with_limits(broken_loop.as_bytes(), &parse_limits()).unwrap();
        assert!(!source_single_planar_edge_loop(&parsed_source, 1278));
    }

    #[test]
    fn declared_unit_is_required_instead_of_reader_default() {
        let missing = TRIANGLE
            .windows(b"GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2))".len())
            .position(|window| window == b"GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2))")
            .expect("fixture unit context");
        let mut changed = TRIANGLE.to_vec();
        changed.splice(
            missing..missing + b"GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2))".len(),
            b"GLOBAL_UNIT_ASSIGNED_CONTEXT((#2))".iter().copied(),
        );
        assert!(parse_step_mesh(&changed).is_err());
    }

    #[test]
    fn tiny_reader_unit_scales_are_compared_relatively() {
        assert!(reader_units_match(1e-15, 1e-15));
        assert!(reader_units_match(1e-15 * (1.0 + 5e-13), 1e-15));
        assert!(!reader_units_match(1e-12, 1e-15));
        assert!(!reader_units_match(1e-15, 1e-12));
        assert!(!reader_units_match(f64::NAN, 1e-3));
    }

    #[test]
    fn input_budget_and_lfs_pointer_are_rejected_before_decode() {
        assert!(parse_step_mesh(b"version https://git-lfs.github.com/spec/v1\n").is_err());
        let empty = parse_step_mesh(b"").expect_err("empty bounded STEP must refuse");
        assert_eq!(
            empty.to_string(),
            "STEP model: input is empty or exceeds the 32 MiB reader cap"
        );
        let oversize = parse_step_mesh(&vec![b' '; MAX_STEP_BYTES + 1])
            .expect_err("oversize bounded STEP must refuse");
        assert_eq!(
            oversize.to_string(),
            "STEP model: input is empty or exceeds the 32 MiB reader cap"
        );
    }

    #[test]
    fn occurrence_and_expanded_geometry_budgets_refuse_at_boundary() {
        let model = fixture_model();
        let cases = [
            (MAX_STEP_DEPTH + 1, 0, 0, 0, 0, 0, "occurrence depth cap"),
            (0, MAX_STEP_OCCURRENCES, 0, 0, 0, 0, "occurrence cap"),
            (0, 0, MAX_STEP_SHAPES, 0, 0, 0, "shape cap"),
            (
                0,
                0,
                0,
                MAX_STEP_VERTICES,
                0,
                0,
                "expanded STEP source-vertex cap",
            ),
            (
                0,
                0,
                0,
                0,
                0,
                MAX_STEP_TRIANGLES,
                "expanded STEP triangle cap",
            ),
            (
                0,
                0,
                0,
                0,
                MAX_STEP_VERTICES,
                0,
                "expanded STEP render-vertex cap",
            ),
        ];
        for (depth, occurrences, shapes, source_vertices, render_vertices, triangles, expected) in
            cases
        {
            let error = flatten_with_seeded_budgets(
                &model,
                depth,
                occurrences,
                shapes,
                source_vertices,
                render_vertices,
                triangles,
            )
            .expect_err(expected);
            assert!(error.to_string().contains(expected), "{error}");
        }
    }

    #[test]
    fn nested_repeated_part_occurrences_compose_transforms_in_parent_order() {
        let mut model = fixture_model();
        let root_part = model.roots[0].part;
        let first_child = model.parts.len();
        model.parts.push(model.parts[root_part].clone());
        let second_child = model.parts.len();
        model.parts.push(model.parts[root_part].clone());
        model.roots[0].transform = Transform {
            translation: [10.0, 1.0, 2.0],
            ..Transform::IDENTITY
        };
        model.parts[root_part].children.push(Occurrence {
            part: first_child,
            id: Some(1),
            name: None,
            transform: Transform {
                cols: [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
                translation: [3.0, 0.0, 0.0],
            },
            placed_by: Some(1),
        });
        model.parts[first_child].children.push(Occurrence {
            part: second_child,
            id: Some(2),
            name: None,
            transform: Transform {
                translation: [0.0, 4.0, 0.0],
                ..Transform::IDENTITY
            },
            placed_by: Some(2),
        });

        let flattened = flatten_for_test(&model).expect("bounded nested instances flatten");
        assert_eq!(flattened.len(), 3);
        let nested_bounds = flattened[2].positions_mm.iter().fold(
            ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]),
            |mut bounds, point| {
                for (axis, coordinate) in point.iter().copied().enumerate() {
                    bounds.0[axis] = bounds.0[axis].min(coordinate);
                    bounds.1[axis] = bounds.1[axis].max(coordinate);
                }
                bounds
            },
        );
        for (actual, expected) in nested_bounds
            .0
            .iter()
            .zip([7.0, 1.0, 2.0])
            .chain(nested_bounds.1.iter().zip([9.0, 2.0, 2.0]))
        {
            assert!((actual - expected).abs() <= 1e-10);
        }
    }

    #[test]
    fn cyclic_part_occurrence_graph_is_rejected() {
        let mut model = fixture_model();
        let root_part = model.roots[0].part;
        let child_part = model.parts.len();
        model.parts.push(model.parts[root_part].clone());
        model.parts[root_part].children.push(Occurrence {
            part: child_part,
            id: Some(1),
            name: None,
            transform: Transform::IDENTITY,
            placed_by: Some(1),
        });
        model.parts[child_part].children.push(Occurrence {
            part: root_part,
            id: Some(2),
            name: None,
            transform: Transform::IDENTITY,
            placed_by: Some(2),
        });
        assert!(flatten_for_test(&model).is_err());
    }

    #[test]
    fn local_entry_matches_bounded_decode_and_scales_budgets_with_input() {
        let bounded = parse_step_mesh(TRIANGLE).expect("fixture parses bounded");
        let local =
            parse_step_mesh_local(TRIANGLE, &never_cancelled).expect("fixture parses local");
        assert_eq!(local.source_unit_metres, bounded.source_unit_metres);
        assert_eq!(local.mesh.parts.len(), bounded.mesh.parts.len());
        assert_eq!(
            local.mesh.parts[0].triangles,
            bounded.mesh.parts[0].triangles
        );
        assert_eq!(
            local.mesh.parts[0].positions_mm,
            bounded.mesh.parts[0].positions_mm
        );

        let large = 48 * 1024 * 1024;
        let budgets = StepBudgets::local(large);
        assert!(budgets.max_input_len > MAX_STEP_BYTES);
        assert_eq!(budgets.max_input_len, large);
        assert_eq!(budgets.triangles, usize::MAX);
        assert_eq!(budgets.vertices, usize::MAX);
        assert_eq!(budgets.instances, large);
        let limits = budgets.parse_limits();
        assert_eq!(limits.max_input_len, large);
        assert_eq!(limits.max_depth, MAX_STEP_DEPTH);
        assert!(parse_step_mesh(&vec![b' '; MAX_STEP_BYTES + 1]).is_err());
    }

    #[test]
    fn local_entry_keeps_input_gates_and_honours_cancellation() {
        assert!(parse_step_mesh_local(b"", &never_cancelled).is_err());
        assert!(
            parse_step_mesh_local(
                b"version https://git-lfs.github.com/spec/v1\n",
                &never_cancelled
            )
            .is_err()
        );
        assert!(parse_step_mesh_local(b"not a step file", &never_cancelled).is_err());
        let total_polls = std::cell::Cell::new(0usize);
        let count_only = || {
            total_polls.set(total_polls.get() + 1);
            false
        };
        parse_step_mesh_local(TRIANGLE, &count_only).expect("fixture parses with counting hook");
        let total = total_polls.get();
        assert!(total >= 10, "expected polls across phases, got {total}");
        for cancel_at in 1..=total {
            let polls = std::cell::Cell::new(0usize);
            let cancel = || {
                let next = polls.get() + 1;
                polls.set(next);
                next >= cancel_at
            };
            let error = parse_step_mesh_local(TRIANGLE, &cancel).unwrap_err();
            assert!(error.to_string().contains("cancelled"), "{error}");
            assert_eq!(polls.get(), cancel_at);
        }
    }

    #[test]
    fn occurrence_walker_polls_cancellation_including_empty_subtrees() {
        let mut model = fixture_model();
        let root_part = model.roots[0].part;
        model.parts[root_part].shapes.clear();
        model.parts[root_part].children.clear();
        let leaf_part = model.parts.len();
        model.parts.push(model.parts[root_part].clone());
        let child_part = model.parts.len();
        model.parts.push(model.parts[root_part].clone());
        for id in 1..=2 {
            model.parts[child_part].children.push(Occurrence {
                part: leaf_part,
                id: Some(id),
                name: None,
                transform: Transform::IDENTITY,
                placed_by: Some(id),
            });
            model.parts[root_part].children.push(Occurrence {
                part: child_part,
                id: Some(id + 2),
                name: None,
                transform: Transform::IDENTITY,
                placed_by: Some(id + 2),
            });
        }
        let source = parse_step_with_limits(TRIANGLE, &parse_limits())
            .expect("checked-in STEP source parses");
        let run_empty = |cancel: CancelCheck<'_>| {
            let mut occurrence_count = 0usize;
            let mut parts = Vec::new();
            let result = flatten_occurrence(
                &model,
                &source,
                &StepRun {
                    budgets: StepBudgets::local(1),
                    cancel,
                },
                root_part,
                Transform::IDENTITY,
                0,
                &mut BTreeSet::new(),
                &mut occurrence_count,
                &mut 0,
                &mut 0,
                &mut 0,
                &mut 0,
                &mut 0,
                &mut parts,
                &mut Vec::new(),
            );
            (result, occurrence_count)
        };

        let total_polls = std::cell::Cell::new(0usize);
        let count_only = || {
            total_polls.set(total_polls.get() + 1);
            false
        };
        let (ok, visited) = run_empty(&count_only);
        ok.expect("empty subtree completes without cancellation");
        assert_eq!(visited, 7);
        let total = total_polls.get();
        assert!(total >= 7, "expected at least one poll per empty node");

        let (entry_err, entry_visited) = run_empty(&|| true);
        assert!(
            entry_err
                .expect_err("entry cancel")
                .to_string()
                .contains("cancelled")
        );
        assert_eq!(entry_visited, 0);

        for cancel_at in [3usize, total] {
            let polls = std::cell::Cell::new(0usize);
            let cancel = || {
                let next = polls.get() + 1;
                polls.set(next);
                next >= cancel_at
            };
            let (err, visited_before_cancel) = run_empty(&cancel);
            assert!(
                err.expect_err("subtree cancel")
                    .to_string()
                    .contains("cancelled")
            );
            assert_eq!(polls.get(), cancel_at);
            if cancel_at < total {
                assert!(visited_before_cancel < 7);
            }
        }
    }

    #[test]
    fn generated_normals_polls_cancellation_and_preserves_face_averaging() {
        let mut group = ColourGroup {
            positions: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            triangles: Vec::new(),
            face_ids: Vec::new(),
        };
        let faced_count = CANCEL_POLL_MASK + 5;
        for index in 0..faced_count {
            if index & 1 == 0 {
                group.triangles.push([0, 1, 2]);
            } else {
                group.triangles.push([0, 2, 3]);
            }
            group.face_ids.push(Some(42));
        }
        group.triangles.push([0, 1, 3]);
        group.face_ids.push(None);

        let total_polls = std::cell::Cell::new(0usize);
        let count_only = || {
            total_polls.set(total_polls.get() + 1);
            false
        };
        let (flat, corners) = generated_normals(
            &group,
            &StepRun {
                budgets: StepBudgets::local(1),
                cancel: &count_only,
            },
        )
        .expect("normals generate cleanly");
        assert_eq!(flat.len(), faced_count + 1);
        assert_eq!(corners.len(), faced_count + 1);
        let diagonal = std::f64::consts::FRAC_1_SQRT_2;
        for (actual, expected) in corners[0][0].iter().zip([diagonal, 0.0, diagonal]) {
            assert!((actual - expected).abs() <= 1e-12);
        }
        assert_eq!(corners[faced_count], [[0.0, -1.0, 0.0]; 3]);

        let total = total_polls.get();
        assert!(
            total >= 8,
            "expected polls across normal passes, got {total}"
        );
        for cancel_at in 1..=total {
            let polls = std::cell::Cell::new(0usize);
            let cancel = || {
                let next = polls.get() + 1;
                polls.set(next);
                next >= cancel_at
            };
            let error = generated_normals(
                &group,
                &StepRun {
                    budgets: StepBudgets::local(1),
                    cancel: &cancel,
                },
            )
            .expect_err("normal generation must honour cancellation");
            assert!(error.to_string().contains("cancelled"), "{error}");
            assert_eq!(polls.get(), cancel_at);
        }
    }

    #[test]
    fn flatten_occurrence_polls_long_geometry_loops_and_groups_colours() {
        let mut model = fixture_model();
        let root_part = model.roots[0].part;
        let shape = &mut model.parts[root_part].shapes[0];
        shape.colour = None;
        shape.mesh.positions.clear();
        shape.mesh.triangles.clear();
        shape.triangle_colours.clear();
        shape.triangle_faces.clear();
        let count = CANCEL_POLL_MASK + 9;
        for index in 0..count {
            let offset = index as f64;
            let base = shape.mesh.positions.len() as u32;
            shape.mesh.positions.extend_from_slice(&[
                [offset, 0.0, 0.0],
                [offset + 1.0, 0.0, 0.0],
                [offset, 1.0, 0.0],
            ]);
            shape.mesh.triangles.push([base, base + 1, base + 2]);
            shape.triangle_colours.push(if index & 1 == 0 {
                Some([1.0, 0.0, 0.0, 1.0])
            } else {
                None
            });
            shape.triangle_faces.push(0);
        }
        let source = parse_step_with_limits(TRIANGLE, &parse_limits())
            .expect("checked-in STEP source parses");
        let run_flatten = |cancel: CancelCheck<'_>| {
            let mut parts = Vec::new();
            let result = flatten_occurrence(
                &model,
                &source,
                &StepRun {
                    budgets: StepBudgets::local(1),
                    cancel,
                },
                root_part,
                Transform::IDENTITY,
                0,
                &mut BTreeSet::new(),
                &mut 0,
                &mut 0,
                &mut 0,
                &mut 0,
                &mut 0,
                &mut 0,
                &mut parts,
                &mut Vec::new(),
            );
            (result, parts)
        };

        let total_polls = std::cell::Cell::new(0usize);
        let count_only = || {
            total_polls.set(total_polls.get() + 1);
            false
        };
        let (ok, parts) = run_flatten(&count_only);
        ok.expect("long geometry flattens cleanly");
        assert_eq!(parts.len(), 2);
        assert!(parts[0].material.is_none());
        assert_eq!(parts[0].triangles.len(), count / 2);
        assert!(parts[1].material.is_some());
        assert_eq!(parts[1].triangles.len(), count - count / 2);
        let total = total_polls.get();
        assert!(total >= 16, "expected polls across long loops, got {total}");

        for cancel_at in [1usize, total / 2, total] {
            let polls = std::cell::Cell::new(0usize);
            let cancel = || {
                let next = polls.get() + 1;
                polls.set(next);
                next >= cancel_at
            };
            let (err, _) = run_flatten(&cancel);
            assert!(
                err.expect_err("long loop cancel")
                    .to_string()
                    .contains("cancelled")
            );
            assert_eq!(polls.get(), cancel_at);
        }
    }

    #[test]
    fn try_vec_with_capacity_rejects_overflow_without_aborting() {
        let error = try_vec_with_capacity::<[f64; 3]>(usize::MAX)
            .expect_err("overflowing capacity must fail fallibly");
        assert!(error.to_string().contains("allocation failed"), "{error}");
    }
}
