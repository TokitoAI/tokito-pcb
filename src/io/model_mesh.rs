//! Bounded, original VRML97 reader for Group/Transform/DEF/USE/Shape triangle
//! and planar polygon IndexedFaceSet meshes, including reusable Coordinate and
//! Normal nodes and explicit vertex/face normals. External resources, STEP,
//! textures, and general VRML evaluation are unsupported.
//! Source coordinates require an explicit unit declaration; output is local millimetres.
use crate::io::EngineError;
use earcut::Earcut;
use std::collections::{BTreeMap, BTreeSet};
mod zero_area;
pub use zero_area::derive_without_zero_area_faces;

const MAX_FACE_VERTICES: usize = 4096;
const MAX_NORMAL_VECTORS: usize = 200_000;
const MAX_NORMAL_CORNERS: usize = 600_000;
/// Deterministic aggregate proxy for quadratic polygon validation/Earcut work.
const MAX_POLYGON_TRIANGULATION_WORK: usize = 8_000_000;
const POLYGON_PLANAR_REL_TOLERANCE: f64 = 1e-8;
const POLYGON_AREA_REL_TOLERANCE: f64 = 1e-8;
const POLYGON_INTERSECTION_EPSILON: f64 = 64.0 * f64::EPSILON;
/// Scene and bracket nesting ceiling for local decoding. Scene nodes are
/// parsed recursively, so this stays finite; the tokenizer rejects deeper
/// bracket nesting before any recursion happens.
const LOCAL_MAX_DEPTH: usize = 64;

/// Cooperative cancellation hook. Returning `true` aborts decoding with an error.
pub type CancelCheck<'a> = &'a dyn Fn() -> bool;
fn never_cancelled() -> bool {
    false
}
/// Cancellation is polled once per this many consumed tokens.
const CANCEL_POLL_MASK: usize = 0x3ff;
fn cancelled() -> EngineError {
    fail("decoding cancelled")
}

/// Caps that are not part of the public `MeshLimits` surface.
#[derive(Debug, Clone, Copy)]
struct Ceilings {
    normal_vectors: usize,
    normal_corners: usize,
    polygon_work: usize,
    face_vertices: usize,
}
impl Ceilings {
    const BOUNDED: Self = Self {
        normal_vectors: MAX_NORMAL_VECTORS,
        normal_corners: MAX_NORMAL_CORNERS,
        polygon_work: MAX_POLYGON_TRIANGULATION_WORK,
        face_vertices: MAX_FACE_VERTICES,
    };
    /// Local polygons poll cancellation during intersection checks.
    fn local() -> Self {
        Self {
            normal_vectors: usize::MAX,
            normal_corners: usize::MAX,
            polygon_work: usize::MAX,
            face_vertices: usize::MAX,
        }
    }
}

/// Reserve before pushing so exhaustion is an error instead of an abort.
pub(crate) fn try_push<T>(values: &mut Vec<T>, value: T) -> Result<(), EngineError> {
    values
        .try_reserve(1)
        .map_err(|_| EngineError::new("mesh decode: allocation failed"))?;
    values.push(value);
    Ok(())
}
fn try_vec_with_capacity<T>(capacity: usize) -> Result<Vec<T>, EngineError> {
    let mut values = Vec::new();
    values
        .try_reserve_exact(capacity)
        .map_err(|_| EngineError::new("mesh decode: allocation failed"))?;
    Ok(values)
}

/// Counts units of work and polls cancellation about once per
/// `CANCEL_POLL_MASK + 1` of them, so loops of any size stay interruptible.
struct CancelPoll<'a> {
    cancel: CancelCheck<'a>,
    work: usize,
}
impl<'a> CancelPoll<'a> {
    fn new(cancel: CancelCheck<'a>) -> Self {
        Self { cancel, work: 0 }
    }
    fn tick(&mut self, units: usize) -> Result<(), EngineError> {
        self.work = self.work.saturating_add(units);
        if self.work > CANCEL_POLL_MASK {
            self.work = 0;
            return self.check();
        }
        Ok(())
    }
    /// Poll now, e.g. around a step that cannot be interrupted once started.
    fn check(&self) -> Result<(), EngineError> {
        if (self.cancel)() {
            return Err(cancelled());
        }
        Ok(())
    }
}

/// Fallible, cancellable copy of a plain-data slice.
fn try_clone_slice<T: Copy>(
    source: &[T],
    poll: &mut CancelPoll<'_>,
) -> Result<Vec<T>, EngineError> {
    let mut copy: Vec<T> = try_vec_with_capacity(source.len())?;
    for chunk in source.chunks(CANCEL_POLL_MASK + 1) {
        poll.tick(chunk.len())?;
        copy.extend_from_slice(chunk);
    }
    Ok(copy)
}

/// Fallible, cancellable `vec![value; len]`.
fn try_filled<T: Copy>(
    len: usize,
    value: T,
    poll: &mut CancelPoll<'_>,
) -> Result<Vec<T>, EngineError> {
    let mut values: Vec<T> = try_vec_with_capacity(len)?;
    while values.len() < len {
        let chunk = (len - values.len()).min(CANCEL_POLL_MASK + 1);
        poll.tick(chunk)?;
        values.resize(values.len() + chunk, value);
    }
    Ok(values)
}

fn try_clone_part(
    part: &ModelMeshPart,
    poll: &mut CancelPoll<'_>,
) -> Result<ModelMeshPart, EngineError> {
    poll.tick(1)?;
    Ok(ModelMeshPart {
        source_shape_ordinal: part.source_shape_ordinal,
        positions_mm: try_clone_slice(&part.positions_mm, poll)?,
        triangles: try_clone_slice(&part.triangles, poll)?,
        flat_normals: try_clone_slice(&part.flat_normals, poll)?,
        corner_normals: try_clone_slice(&part.corner_normals, poll)?,
        material: part.material.clone(),
        source_crease_angle_radians: part.source_crease_angle_radians,
        solid: part.solid,
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModelUnits {
    Millimetres,
    /// KiCad legacy WRL library units: one deci-inch = 2.54 mm.
    KiCadLegacyWrlDeciinch,
}
impl ModelUnits {
    fn scale(self) -> f64 {
        match self {
            Self::Millimetres => 1.0,
            Self::KiCadLegacyWrlDeciinch => 2.54,
        }
    }
}
/// Caller limits may lower the default hard ceilings; increasing them is rejected.
/// Vertex, triangle, and quadratic polygon-triangulation work budgets
/// accumulate across the entire input.
#[derive(Debug, Clone, Copy)]
pub struct MeshLimits {
    pub max_bytes: usize,
    pub max_tokens: usize,
    pub max_depth: usize,
    pub max_shapes: usize,
    pub max_material_definitions: usize,
    pub max_vertices: usize,
    pub max_triangles: usize,
}
impl Default for MeshLimits {
    fn default() -> Self {
        Self {
            max_bytes: 16 * 1024 * 1024,
            max_tokens: 500_000,
            max_depth: 16,
            max_shapes: 10_000,
            max_material_definitions: 1_000,
            max_vertices: 200_000,
            max_triangles: 200_000,
        }
    }
}
impl MeshLimits {
    /// Tokens come from the input, but shared nodes can be instantiated many times.
    fn local_for_input_len(input_len: usize) -> Self {
        Self {
            max_bytes: input_len,
            max_tokens: input_len,
            max_depth: LOCAL_MAX_DEPTH,
            max_shapes: usize::MAX,
            max_material_definitions: usize::MAX,
            max_vertices: usize::MAX,
            max_triangles: usize::MAX,
        }
    }
}
#[derive(Debug, Clone, PartialEq)]
pub struct MeshMaterial {
    pub diffuse_color: [f64; 3],
    pub specular_color: [f64; 3],
    pub emissive_color: [f64; 3],
    pub ambient_intensity: f64,
    pub shininess: f64,
    pub transparency: f64,
}
impl Default for MeshMaterial {
    fn default() -> Self {
        Self {
            diffuse_color: [0.8; 3],
            specular_color: [0.0; 3],
            emissive_color: [0.0; 3],
            ambient_intensity: 0.2,
            shininess: 0.2,
            transparency: 0.0,
        }
    }
}
#[derive(Debug, Clone)]
pub struct ModelMeshPart {
    pub source_shape_ordinal: usize,
    pub positions_mm: Vec<[f64; 3]>,
    /// Source triangle order, with winding normalized to counterclockwise.
    pub triangles: Vec<[u32; 3]>,
    /// One derived unit normal per triangle; these are not smoothed vertex normals.
    pub flat_normals: Vec<[f64; 3]>,
    /// One normal per triangle corner, from explicit VRML97 `Normal` data or
    /// generated using `creaseAngle`. Arrays follow triangle corner order.
    pub corner_normals: Vec<[[f64; 3]; 3]>,
    pub material: Option<MeshMaterial>,
    pub source_crease_angle_radians: f64,
    pub solid: bool,
}
#[derive(Debug, Clone)]
pub struct ModelMesh {
    pub source_units: ModelUnits,
    pub root_shape_count: usize,
    pub material_definitions: BTreeMap<String, MeshMaterial>,
    pub parts: Vec<ModelMeshPart>,
    pub diagnostics: Vec<String>,
}
fn fail(message: impl Into<String>) -> EngineError {
    EngineError::new(format!("VRML mesh: {}", message.into()))
}

fn valid_def_identifier(name: &str) -> bool {
    !name.is_empty()
        && name.as_bytes()[0].is_ascii_alphabetic()
        && name
            .bytes()
            .all(|byte| byte.is_ascii_alphanumeric() || matches!(byte, b'_' | b'-'))
}

/// Parse only the declared bounded VRML97 profile. Group, Transform, DEF and
/// USE scene nodes may contain triangle or planar polygon Shape geometry.
/// Explicit Normal vectors are supported for IndexedFaceSet vertices and
/// faces, including bounded `DEF`/`USE` references. Coordinate and Normal
/// nodes may be reused by later geometry in the same file. Unsupported
/// fields/nodes (including Inline and texture data) are errors. This API
/// performs no filesystem or network access.
pub fn parse_vrml_mesh(
    input: &[u8],
    units: ModelUnits,
    limits: MeshLimits,
) -> Result<ModelMesh, EngineError> {
    parse_mesh_internal(input, units, limits, false)
}

/// Decode a trusted local VRML file without the 16 MiB / 200k-vertex untrusted
/// caps. Do not use for network or archive input; use [`parse_vrml_mesh`].
///
/// Still enforced: UTF-8, VRML97 header, the supported grammar, finite numbers,
/// `u32` and in-range coordinate indices, a finite nesting depth
/// (`LOCAL_MAX_DEPTH`), and fallible allocation.
/// Repeated instances can expand beyond the source size. `cancel` is polled while tokenizing, while parsing
/// and per polygon face; returning `true` aborts with an error.
pub fn parse_vrml_mesh_local(
    input: &[u8],
    units: ModelUnits,
    cancel: CancelCheck<'_>,
) -> Result<ModelMesh, EngineError> {
    decode_mesh(
        input,
        units,
        MeshLimits::local_for_input_len(input.len()),
        Ceilings::local(),
        cancel,
        false,
    )
}

fn parse_mesh_internal(
    input: &[u8],
    units: ModelUnits,
    limits: MeshLimits,
    topology_only: bool,
) -> Result<ModelMesh, EngineError> {
    let ceilings = MeshLimits::default();
    if limits.max_bytes > ceilings.max_bytes
        || limits.max_tokens > ceilings.max_tokens
        || limits.max_depth > ceilings.max_depth
        || limits.max_shapes > ceilings.max_shapes
        || limits.max_material_definitions > ceilings.max_material_definitions
        || limits.max_vertices > ceilings.max_vertices
        || limits.max_triangles > ceilings.max_triangles
    {
        return Err(fail("configured budget exceeds hard ceiling"));
    }
    decode_mesh(
        input,
        units,
        limits,
        Ceilings::BOUNDED,
        &never_cancelled,
        topology_only,
    )
}

fn decode_mesh(
    input: &[u8],
    units: ModelUnits,
    limits: MeshLimits,
    ceilings: Ceilings,
    cancel: CancelCheck<'_>,
    topology_only: bool,
) -> Result<ModelMesh, EngineError> {
    if input.len() > limits.max_bytes {
        return Err(fail("byte budget exceeded"));
    }
    let text = std::str::from_utf8(input).map_err(|_| fail("input is not UTF-8"))?;
    if text.lines().next().map(str::trim_end) != Some("#VRML V2.0 utf8") {
        return Err(fail("expected VRML97 header #VRML V2.0 utf8"));
    }
    let tokens = tokenize_with(text, limits, cancel)?;
    let mut parser = Parser {
        tokens,
        cursor: 0,
        ceilings,
        cancel,
        consumed: 0,
        units,
        limits,
        materials: BTreeMap::new(),
        coordinate_nodes: BTreeMap::new(),
        normal_nodes: BTreeMap::new(),
        reserved_definition_names: BTreeSet::new(),
        scene_definitions: BTreeMap::new(),
        scene_definition_count: 0,
        vertices: 0,
        normal_vectors: 0,
        triangles: 0,
        remaining_polygon_work: ceilings.polygon_work,
        topology_only,
    };
    let mut parts = Vec::new();
    let mut shape_count = 0;
    while parser.cursor < parser.tokens.len() {
        parser.scene_node(0, MeshTransform::identity(), &mut parts, &mut shape_count)?;
    }
    if parts.is_empty() {
        return Err(fail("no nonempty triangle geometry"));
    }
    let diagnostics = vec![
        "Bounded VRML triangle/polygon profile with Group/Transform/DEF/USE scene support; local model geometry is not PCB placement or a complete CAD solid.".into(),
        "VRML97 Coordinate and Normal DEF/USE nodes are expanded within vertex/vector budgets; authored normalIndex mappings are preserved. Generated normals honor creaseAngle across manifold shared edges when authored normals are absent. Textures and external resources remain unsupported.".into(),
    ];
    Ok(ModelMesh {
        source_units: units,
        root_shape_count: shape_count,
        material_definitions: parser.materials,
        parts,
        diagnostics,
    })
}
fn tokenize(text: &str, limits: MeshLimits) -> Result<Vec<&str>, EngineError> {
    tokenize_with(text, limits, &never_cancelled)
}

fn tokenize_with<'t>(
    text: &'t str,
    limits: MeshLimits,
    cancel: CancelCheck<'_>,
) -> Result<Vec<&'t str>, EngineError> {
    let bytes = text.as_bytes();
    let mut tokens = Vec::new();
    let mut stack = Vec::new();
    let mut at = 0;
    while at < bytes.len() {
        let start = at;
        match bytes[at] {
            b'#' => {
                while at < bytes.len() && bytes[at] != b'\n' {
                    at += 1;
                }
                continue;
            }
            b' ' | b'\t' | b'\r' | b'\n' | b',' => {
                at += 1;
                continue;
            }
            b'{' | b'[' => {
                if stack.len() >= limits.max_depth {
                    return Err(fail("depth budget exceeded"));
                }
                stack.push(bytes[at]);
                at += 1;
            }
            b'}' | b']' => {
                let expected = if bytes[at] == b'}' { b'{' } else { b'[' };
                if stack.pop() != Some(expected) {
                    return Err(fail("unbalanced delimiters"));
                }
                at += 1;
            }
            _ => {
                while at < bytes.len()
                    && !matches!(
                        bytes[at],
                        b' ' | b'\t' | b'\r' | b'\n' | b',' | b'#' | b'{' | b'}' | b'[' | b']'
                    )
                {
                    if at - start >= 256 {
                        return Err(fail("token byte budget exceeded"));
                    }
                    if !bytes[at].is_ascii() || bytes[at] == b'"' || bytes[at].is_ascii_control() {
                        return Err(fail("unsupported token or quoted string"));
                    }
                    at += 1;
                }
            }
        }
        if tokens.len() >= limits.max_tokens {
            return Err(fail("token budget exceeded"));
        }
        if tokens.len() & CANCEL_POLL_MASK == 0 && cancel() {
            return Err(cancelled());
        }
        try_push(&mut tokens, &text[start..at])?;
    }
    if !stack.is_empty() {
        return Err(fail("unclosed delimiters"));
    }
    Ok(tokens)
}

/// Explicit, bounded derivation for the flat WRL profile. Original bytes stay
/// untouched. It removes only appearance-only root Shapes whose never-used
/// material is outside the strict parser's numeric ranges. Other unused palette
/// entries, geometry-bearing Shapes and used definitions stay byte-exact.
pub fn derive_without_unused_invalid_materials(
    input: &[u8],
    units: ModelUnits,
) -> Result<(Vec<u8>, serde_json::Value), EngineError> {
    let (derived, mut report) = palette_derivation(input)?;
    let mesh = parse_vrml_mesh(&derived, units, MeshLimits::default())?;
    report["derivedMeshParts"] = serde_json::json!(mesh.parts.len());
    report["derivedTriangles"] =
        serde_json::json!(mesh.parts.iter().map(|p| p.triangles.len()).sum::<usize>());
    Ok((derived, report))
}

fn palette_derivation(input: &[u8]) -> Result<(Vec<u8>, serde_json::Value), EngineError> {
    let limits = MeshLimits::default();
    if input.len() > limits.max_bytes {
        return Err(fail("byte budget exceeded"));
    }
    let text = std::str::from_utf8(input).map_err(|_| fail("input is not UTF-8"))?;
    if text.lines().next().map(str::trim_end) != Some("#VRML V2.0 utf8") {
        return Err(fail("expected VRML97 header"));
    }
    let tokens = tokenize(text, limits)?;
    let mut defined = BTreeSet::new();
    let mut used = BTreeSet::new();
    for (i, token) in tokens.iter().enumerate() {
        if *token == "DEF" {
            let id = *tokens.get(i + 1).ok_or_else(|| fail("missing DEF name"))?;
            if tokens.get(i + 2) != Some(&"Material") || !defined.insert(id) {
                return Err(fail("derivation requires unique Material definitions"));
            }
            if defined.len() > limits.max_material_definitions {
                return Err(fail("material definition budget exceeded"));
            }
        } else if *token == "USE" {
            used.insert(*tokens.get(i + 1).ok_or_else(|| fail("missing USE name"))?);
        }
    }
    if !used.is_subset(&defined) {
        return Err(fail("undefined USE in source"));
    }
    let mut cursor = 0;
    let mut shapes = 0;
    let mut spans = Vec::new();
    let mut removals = Vec::new();
    while cursor < tokens.len() {
        if shapes >= limits.max_shapes {
            return Err(fail("shape budget exceeded"));
        }
        let start = cursor;
        if tokens.get(start) != Some(&"Shape") || tokens.get(start + 1) != Some(&"{") {
            return Err(fail("derivation requires flat root Shapes"));
        }
        cursor += 2;
        let mut depth = 1;
        while depth > 0 {
            match *tokens
                .get(cursor)
                .ok_or_else(|| fail("unclosed root Shape"))?
            {
                "{" => depth += 1,
                "}" => depth -= 1,
                _ => (),
            }
            cursor += 1;
        }
        let shape = &tokens[start..cursor];
        let prefix = [
            "Shape",
            "{",
            "appearance",
            "Appearance",
            "{",
            "material",
            "DEF",
        ];
        if shape.starts_with(&prefix)
            && shape.len() >= 13
            && shape[8..10] == ["Material", "{"]
            && shape[shape.len() - 3..] == ["}", "}", "}"]
            && !used.contains(shape[7])
        {
            // Strict grammar for an unused numeric Material definition. No
            // geometry, ROUTE, nested node or unknown field can disappear.
            let mut at = 10;
            let end = shape.len() - 3;
            let mut fields = BTreeSet::new();
            let mut values_supported = true;
            while at < end {
                let field = shape[at];
                at += 1;
                let count = match field {
                    "ambientIntensity" | "shininess" | "transparency" => 1,
                    "diffuseColor" | "specularColor" | "emissiveColor" => 3,
                    _ => return Err(fail("unsupported unused palette field")),
                };
                if !fields.insert(field) || at + count > end {
                    return Err(fail("malformed unused palette Material"));
                }
                for token in &shape[at..at + count] {
                    let value = token
                        .parse::<f64>()
                        .map_err(|_| fail("unused palette value must be numeric"))?;
                    values_supported &= value.is_finite() && (0.0..=1.0).contains(&value);
                }
                at += count;
            }
            if !values_supported {
                let begin = shape[0].as_ptr() as usize - text.as_ptr() as usize;
                let finish = shape.last().unwrap().as_ptr() as usize - text.as_ptr() as usize + 1;
                spans.push((begin, finish));
                removals.push(serde_json::json!({"materialDef":shape[7],"sourceRootShapeOrdinal":shapes,"startByte":begin,"endByteExclusive":finish,"removedBytesSha256":crate::io::sha256_hex(&input[begin..finish]),"useCount":0}));
            }
        }
        shapes += 1;
    }
    if spans.is_empty() {
        return Err(fail("no unused out-of-range palette Material Shapes"));
    }
    let mut derived = Vec::with_capacity(input.len());
    let mut begin = 0;
    for (start, end) in &spans {
        derived.extend_from_slice(&input[begin..*start]);
        begin = *end;
    }
    derived.extend_from_slice(&input[begin..]);
    let report = serde_json::json!({"schema":"tokito.vrml-unused-invalid-material-derivation.v1","sourceSha256":crate::io::sha256_hex(input),"derivedSha256":crate::io::sha256_hex(&derived),"sourceBytes":input.len(),"derivedBytes":derived.len(),"removedPaletteShapes":removals,"retainedBytesUnchanged":true,"geometryModified":false,"usedMaterialDefinitionsModified":false,"physicalFitVerified":false,"placementVerified":false,"cadSolidVerified":false});
    Ok((derived, report))
}

struct Parser<'a> {
    tokens: Vec<&'a str>,
    cursor: usize,
    ceilings: Ceilings,
    cancel: CancelCheck<'a>,
    consumed: usize,
    units: ModelUnits,
    limits: MeshLimits,
    materials: BTreeMap<String, MeshMaterial>,
    coordinate_nodes: BTreeMap<String, Vec<[f64; 3]>>,
    normal_nodes: BTreeMap<String, Vec<[f64; 3]>>,
    reserved_definition_names: BTreeSet<String>,
    scene_definitions: BTreeMap<String, SceneDefinition>,
    scene_definition_count: usize,
    vertices: usize,
    normal_vectors: usize,
    triangles: usize,
    remaining_polygon_work: usize,
    topology_only: bool,
}

#[derive(Clone)]
struct SceneDefinition {
    shape_start_ordinal: usize,
    shape_count: usize,
    parts: Vec<ModelMeshPart>,
}

fn sum_definition_parts(
    definition: &SceneDefinition,
    count: impl Fn(&ModelMeshPart) -> usize,
    overflow: &'static str,
    poll: &mut CancelPoll<'_>,
) -> Result<usize, EngineError> {
    let mut total = 0usize;
    for part in &definition.parts {
        poll.tick(1)?;
        total = total
            .checked_add(count(part))
            .ok_or_else(|| fail(overflow))?;
    }
    Ok(total)
}

/// Copy a definition's parts into `parts` for one instance, renumbering shape
/// ordinals from `instance_shape_start` and applying `transform`. Callers
/// validate every budget first; the copy and transform allocate fallibly and
/// poll cancellation.
fn instantiate_definition(
    definition: &SceneDefinition,
    instance_shape_start: usize,
    transform: MeshTransform,
    topology_only: bool,
    poll: &mut CancelPoll<'_>,
    parts: &mut Vec<ModelMeshPart>,
) -> Result<(), EngineError> {
    parts
        .try_reserve(definition.parts.len())
        .map_err(|_| EngineError::new("mesh decode: allocation failed"))?;
    for source in &definition.parts {
        let relative_ordinal = source
            .source_shape_ordinal
            .checked_sub(definition.shape_start_ordinal)
            .ok_or_else(|| fail("invalid scene USE shape accounting"))?;
        let shape_ordinal = instance_shape_start
            .checked_add(relative_ordinal)
            .ok_or_else(|| fail("scene USE shape ordinal overflow"))?;
        let mut part = try_clone_part(source, poll)?;
        part.source_shape_ordinal = shape_ordinal;
        transform_part(&mut part, transform, topology_only, poll)?;
        try_push(parts, part)?;
    }
    Ok(())
}

/// Affine transform in millimetres. `compose` returns `self * inner`, so the
/// inner node is applied first, matching nested VRML Transform semantics.
#[derive(Clone, Copy)]
struct MeshTransform {
    linear: [[f64; 3]; 3],
    translation: [f64; 3],
    reverses_winding: bool,
}
impl MeshTransform {
    fn identity() -> Self {
        Self {
            linear: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation: [0.0; 3],
            reverses_winding: false,
        }
    }
    fn is_identity(self) -> bool {
        self.linear == Self::identity().linear
            && self.translation == [0.0; 3]
            && !self.reverses_winding
    }
    fn apply(self, point: [f64; 3]) -> [f64; 3] {
        let mut result = self.translation;
        for (row, value) in result.iter_mut().enumerate() {
            for (column, coordinate) in point.iter().enumerate() {
                *value += self.linear[row][column] * coordinate;
            }
        }
        result
    }
    fn compose(self, inner: Self) -> Self {
        let mut linear = [[0.0; 3]; 3];
        for (row, values) in linear.iter_mut().enumerate() {
            for (column, value) in values.iter_mut().enumerate() {
                for middle in 0..3 {
                    *value += self.linear[row][middle] * inner.linear[middle][column];
                }
            }
        }
        let mut translation = self.translation;
        for (row, value) in translation.iter_mut().enumerate() {
            for column in 0..3 {
                *value += self.linear[row][column] * inner.translation[column];
            }
        }
        Self {
            linear,
            translation,
            reverses_winding: self.reverses_winding ^ inner.reverses_winding,
        }
    }
    fn from_vrml(
        translation: [f64; 3],
        rotation: [f64; 4],
        scale: [f64; 3],
        scale_orientation: [f64; 4],
        center: [f64; 3],
    ) -> Result<Self, EngineError> {
        if scale.contains(&0.0) {
            return Err(fail("Transform scale components must be nonzero"));
        }
        // ISO/IEC 14772-1:1997 defines T * C * R * SR * S * -SR * -C.
        // Rotations are active column-vector matrices; the inverse of a valid
        // rotation matrix is its transpose.
        let base_rotation = rotation_matrix(rotation, "rotation")?;
        let scale_orientation_matrix = rotation_matrix(scale_orientation, "scaleOrientation")?;
        let scale_orientation_inverse = transpose_matrix(scale_orientation_matrix);
        let scale_matrix = [
            [scale[0], 0.0, 0.0],
            [0.0, scale[1], 0.0],
            [0.0, 0.0, scale[2]],
        ];
        let oriented_scale = multiply_matrices(
            multiply_matrices(scale_orientation_matrix, scale_matrix)?,
            scale_orientation_inverse,
        )?;
        let linear = multiply_matrices(base_rotation, oriented_scale)?;
        let mut offset = translation;
        for row in 0..3 {
            offset[row] += center[row];
            for column in 0..3 {
                offset[row] -= linear[row][column] * center[column];
            }
        }
        if offset.iter().any(|value| !value.is_finite()) {
            return Err(fail("Transform translation overflow"));
        }
        Ok(Self {
            linear,
            translation: offset,
            reverses_winding: scale.iter().filter(|axis| axis.is_sign_negative()).count() % 2 == 1,
        })
    }
}

fn rotation_matrix(rotation: [f64; 4], name: &str) -> Result<[[f64; 3]; 3], EngineError> {
    let [axis_x, axis_y, axis_z, angle] = rotation;
    let axis_length = axis_x.hypot(axis_y).hypot(axis_z);
    if !axis_length.is_finite() || axis_length == 0.0 {
        return Err(fail(format!("Transform {name} axis must be nonzero")));
    }
    let [x, y, z] = [
        axis_x / axis_length,
        axis_y / axis_length,
        axis_z / axis_length,
    ];
    let (sin, cos) = angle.sin_cos();
    let one_minus_cos = 1.0 - cos;
    let matrix = [
        [
            cos + x * x * one_minus_cos,
            x * y * one_minus_cos - z * sin,
            x * z * one_minus_cos + y * sin,
        ],
        [
            y * x * one_minus_cos + z * sin,
            cos + y * y * one_minus_cos,
            y * z * one_minus_cos - x * sin,
        ],
        [
            z * x * one_minus_cos - y * sin,
            z * y * one_minus_cos + x * sin,
            cos + z * z * one_minus_cos,
        ],
    ];
    if matrix.iter().flatten().any(|value| !value.is_finite()) {
        return Err(fail("Transform rotation matrix overflow"));
    }
    Ok(matrix)
}

fn multiply_matrices(
    left: [[f64; 3]; 3],
    right: [[f64; 3]; 3],
) -> Result<[[f64; 3]; 3], EngineError> {
    let mut result = [[0.0; 3]; 3];
    for (row, values) in result.iter_mut().enumerate() {
        for (column, value) in values.iter_mut().enumerate() {
            for middle in 0..3 {
                *value += left[row][middle] * right[middle][column];
            }
            if !value.is_finite() {
                return Err(fail("Transform matrix overflow"));
            }
        }
    }
    Ok(result)
}

fn transpose_matrix(matrix: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|row| std::array::from_fn(|column| matrix[column][row]))
}

impl<'a> Parser<'a> {
    fn take(&mut self) -> Result<&'a str, EngineError> {
        let value = self
            .tokens
            .get(self.cursor)
            .copied()
            .ok_or_else(|| fail("unexpected end"))?;
        self.cursor += 1;
        self.consumed = self.consumed.wrapping_add(1);
        if self.consumed & CANCEL_POLL_MASK == 0 && (self.cancel)() {
            return Err(cancelled());
        }
        Ok(value)
    }
    fn expect(&mut self, expected: &'static str) -> Result<(), EngineError> {
        let actual = self.take()?;
        if actual != expected {
            return Err(fail(format!("expected {expected}")));
        }
        Ok(())
    }
    fn closing(&mut self, close: &str) -> bool {
        if self.tokens.get(self.cursor) == Some(&close) {
            self.cursor += 1;
            true
        } else {
            false
        }
    }
    fn number(&mut self) -> Result<f64, EngineError> {
        let token = self.take()?;
        let value: f64 = token.parse().map_err(|_| fail("invalid number"))?;
        if !value.is_finite() {
            return Err(fail("nonfinite number"));
        }
        Ok(value)
    }
    fn unit_number(&mut self) -> Result<f64, EngineError> {
        let value = self.number()?;
        if !(0.0..=1.0).contains(&value) {
            return Err(fail("material value outside [0,1]"));
        }
        Ok(value)
    }
    fn color(&mut self) -> Result<[f64; 3], EngineError> {
        Ok([
            self.unit_number()?,
            self.unit_number()?,
            self.unit_number()?,
        ])
    }
    fn boolean(&mut self) -> Result<bool, EngineError> {
        match self.take()? {
            "TRUE" => Ok(true),
            "FALSE" => Ok(false),
            _ => Err(fail("expected TRUE or FALSE")),
        }
    }
    fn vector3(&mut self) -> Result<[f64; 3], EngineError> {
        let values = [self.number()?, self.number()?, self.number()?];
        let values = values.map(|value| value * self.units.scale());
        if values.iter().any(|value| !value.is_finite()) {
            return Err(fail("Transform unit conversion overflow"));
        }
        Ok(values)
    }
    fn scene_node(
        &mut self,
        depth: usize,
        transform: MeshTransform,
        parts: &mut Vec<ModelMeshPart>,
        shape_count: &mut usize,
    ) -> Result<(), EngineError> {
        if depth > self.limits.max_depth {
            return Err(fail("scene node depth budget exceeded"));
        }
        let node = self.take()?;
        if node == "DEF" {
            let name = self.take()?.to_owned();
            if !valid_def_identifier(&name) {
                return Err(fail("unsupported scene DEF identifier"));
            }
            if !self.reserved_definition_names.insert(name.clone()) {
                return Err(fail("duplicate VRML DEF identifier"));
            }
            if self.scene_definition_count >= self.limits.max_shapes {
                return Err(fail("scene definition budget exceeded"));
            }
            let shape_start_ordinal = *shape_count;
            let mut definition_parts = Vec::new();
            self.scene_node(
                depth + 1,
                MeshTransform::identity(),
                &mut definition_parts,
                shape_count,
            )?;
            let definition_shape_count = shape_count
                .checked_sub(shape_start_ordinal)
                .ok_or_else(|| fail("invalid scene definition shape accounting"))?;
            let mut poll = CancelPoll::new(self.cancel);
            let definition = self
                .scene_definitions
                .entry(name)
                .or_insert(SceneDefinition {
                    shape_start_ordinal,
                    shape_count: definition_shape_count,
                    parts: definition_parts,
                });
            self.scene_definition_count += 1;
            instantiate_definition(
                definition,
                shape_start_ordinal,
                transform,
                self.topology_only,
                &mut poll,
                parts,
            )?;
            return Ok(());
        }
        if node == "USE" {
            let name = self.take()?;
            let mut poll = CancelPoll::new(self.cancel);
            // Borrow the definition: every budget is checked from its counts
            // before any of its geometry is copied.
            let definition = self
                .scene_definitions
                .get(name)
                .ok_or_else(|| fail("undefined scene USE"))?;
            let additional_vertices = sum_definition_parts(
                definition,
                |part| part.positions_mm.len(),
                "scene USE vertex count overflow",
                &mut poll,
            )?;
            self.vertices = self
                .vertices
                .checked_add(additional_vertices)
                .filter(|total| *total <= self.limits.max_vertices)
                .ok_or_else(|| fail("vertex budget exceeded by scene USE"))?;
            let additional_triangles = sum_definition_parts(
                definition,
                |part| part.triangles.len(),
                "scene USE triangle count overflow",
                &mut poll,
            )?;
            self.triangles = self
                .triangles
                .checked_add(additional_triangles)
                .filter(|total| *total <= self.limits.max_triangles)
                .ok_or_else(|| fail("triangle budget exceeded by scene USE"))?;
            let instance_shape_start = *shape_count;
            let next_shape_count = shape_count
                .checked_add(definition.shape_count)
                .filter(|total| *total <= self.limits.max_shapes)
                .ok_or_else(|| fail("shape budget exceeded by scene USE"))?;
            instantiate_definition(
                definition,
                instance_shape_start,
                transform,
                self.topology_only,
                &mut poll,
                parts,
            )?;
            *shape_count = next_shape_count;
            return Ok(());
        }
        match node {
            "Shape" => {
                if *shape_count >= self.limits.max_shapes {
                    return Err(fail("shape budget exceeded"));
                }
                let ordinal = *shape_count;
                *shape_count += 1;
                if let Some(mut part) = self.shape(ordinal)? {
                    let mut poll = CancelPoll::new(self.cancel);
                    transform_part(&mut part, transform, self.topology_only, &mut poll)?;
                    try_push(parts, part)?;
                }
                Ok(())
            }
            "Group" => {
                self.expect("{")?;
                let mut seen = BTreeSet::new();
                while !self.closing("}") {
                    match self.field(&mut seen)? {
                        "children" => self.children(depth, transform, parts, shape_count)?,
                        _ => return Err(fail("unsupported Group field")),
                    }
                }
                Ok(())
            }
            "Transform" => {
                self.expect("{")?;
                let mut seen = BTreeSet::new();
                let mut translation = [0.0; 3];
                let mut rotation = [0.0, 0.0, 1.0, 0.0];
                let mut scale = [1.0; 3];
                let mut scale_orientation = [0.0, 0.0, 1.0, 0.0];
                let mut center = [0.0; 3];
                let mut child_parts = Vec::new();
                while !self.closing("}") {
                    match self.field(&mut seen)? {
                        "translation" => translation = self.vector3()?,
                        "rotation" => {
                            rotation = [
                                self.number()?,
                                self.number()?,
                                self.number()?,
                                self.number()?,
                            ]
                        }
                        "scale" => scale = [self.number()?, self.number()?, self.number()?],
                        "scaleOrientation" => {
                            scale_orientation = [
                                self.number()?,
                                self.number()?,
                                self.number()?,
                                self.number()?,
                            ]
                        }
                        "center" => center = self.vector3()?,
                        "children" => self.children(
                            depth,
                            MeshTransform::identity(),
                            &mut child_parts,
                            shape_count,
                        )?,
                        _ => return Err(fail("unsupported Transform field")),
                    }
                }
                let local = MeshTransform::from_vrml(
                    translation,
                    rotation,
                    scale,
                    scale_orientation,
                    center,
                )?;
                let composed = transform.compose(local);
                let mut poll = CancelPoll::new(self.cancel);
                parts
                    .try_reserve(child_parts.len())
                    .map_err(|_| EngineError::new("mesh decode: allocation failed"))?;
                for mut part in child_parts {
                    transform_part(&mut part, composed, self.topology_only, &mut poll)?;
                    try_push(parts, part)?;
                }
                Ok(())
            }
            _ => Err(fail("unsupported scene node")),
        }
    }
    fn children(
        &mut self,
        parent_depth: usize,
        transform: MeshTransform,
        parts: &mut Vec<ModelMeshPart>,
        shape_count: &mut usize,
    ) -> Result<(), EngineError> {
        self.expect("[")?;
        while !self.closing("]") {
            self.scene_node(parent_depth + 1, transform, parts, shape_count)?;
        }
        Ok(())
    }
    fn field(&mut self, seen: &mut BTreeSet<String>) -> Result<&'a str, EngineError> {
        let field = self.take()?;
        if !seen.insert(field.to_string()) {
            return Err(fail("duplicate field"));
        }
        Ok(field)
    }
    fn shape(&mut self, ordinal: usize) -> Result<Option<ModelMeshPart>, EngineError> {
        self.expect("{")?;
        let mut seen = BTreeSet::new();
        let mut material = None;
        let mut geometry = None;
        while !self.closing("}") {
            match self.field(&mut seen)? {
                "appearance" => material = self.appearance()?,
                "geometry" => geometry = Some(self.geometry(ordinal)?),
                _ => return Err(fail("unsupported Shape field")),
            }
        }
        if let Some(mut part) = geometry {
            part.material = material;
            Ok(Some(part))
        } else {
            Ok(None)
        }
    }
    fn appearance(&mut self) -> Result<Option<MeshMaterial>, EngineError> {
        self.expect("Appearance")?;
        self.expect("{")?;
        let mut seen = BTreeSet::new();
        let mut material = None;
        while !self.closing("}") {
            match self.field(&mut seen)? {
                "material" => material = Some(self.material()?),
                _ => return Err(fail("unsupported Appearance field")),
            }
        }
        Ok(material)
    }
    fn material(&mut self) -> Result<MeshMaterial, EngineError> {
        let node = self.take()?;
        if node == "USE" {
            let name = self.take()?;
            return self
                .materials
                .get(name)
                .cloned()
                .ok_or_else(|| fail("undefined material USE"));
        }
        let definition = if node == "DEF" {
            let name = self.take()?;
            if !valid_def_identifier(name) {
                return Err(fail("unsupported material DEF identifier"));
            }
            if self.materials.contains_key(name) {
                return Err(fail("duplicate material DEF"));
            }
            if !self.reserved_definition_names.insert(name.to_owned()) {
                return Err(fail("duplicate VRML DEF identifier"));
            }
            if self.materials.len() >= self.limits.max_material_definitions {
                return Err(fail("material definition budget exceeded"));
            }
            self.expect("Material")?;
            Some(name.to_string())
        } else if node == "Material" {
            None
        } else {
            return Err(fail("unsupported material node"));
        };
        self.expect("{")?;
        let mut seen = BTreeSet::new();
        let mut material = MeshMaterial::default();
        while !self.closing("}") {
            match self.field(&mut seen)? {
                "diffuseColor" => material.diffuse_color = self.color()?,
                "specularColor" => material.specular_color = self.color()?,
                "emissiveColor" => material.emissive_color = self.color()?,
                "ambientIntensity" => material.ambient_intensity = self.unit_number()?,
                "shininess" => material.shininess = self.unit_number()?,
                "transparency" => material.transparency = self.unit_number()?,
                _ => return Err(fail("unsupported Material field")),
            }
        }
        if let Some(name) = definition {
            self.materials.insert(name, material.clone());
        }
        Ok(material)
    }
    fn coordinates(&mut self) -> Result<Vec<[f64; 3]>, EngineError> {
        let node = self.take()?;
        if node == "USE" {
            let name = self.take()?;
            let points = self
                .coordinate_nodes
                .get(name)
                .ok_or_else(|| fail("undefined Coordinate USE"))?;
            self.vertices = self
                .vertices
                .checked_add(points.len())
                .filter(|total| *total <= self.limits.max_vertices)
                .ok_or_else(|| fail("vertex budget exceeded by Coordinate USE"))?;
            return try_clone_slice(points, &mut CancelPoll::new(self.cancel));
        }
        let definition = if node == "DEF" {
            let name = self.take()?.to_owned();
            self.reserve_geometry_definition(&name)?;
            self.expect("Coordinate")?;
            Some(name)
        } else if node == "Coordinate" {
            None
        } else {
            return Err(fail("coord must be Coordinate, DEF Coordinate, or USE"));
        };
        self.expect("{")?;
        self.expect("point")?;
        self.expect("[")?;
        let mut positions = Vec::new();
        while !self.closing("]") {
            if self.vertices >= self.limits.max_vertices {
                return Err(fail("vertex budget exceeded"));
            }
            let point = [
                self.number()? * self.units.scale(),
                self.number()? * self.units.scale(),
                self.number()? * self.units.scale(),
            ];
            if point.iter().any(|v| !v.is_finite()) {
                return Err(fail("unit conversion overflow"));
            }
            try_push(&mut positions, point)?;
            self.vertices += 1;
        }
        self.expect("}")?;
        if let Some(name) = definition {
            let copy = try_clone_slice(&positions, &mut CancelPoll::new(self.cancel))?;
            self.coordinate_nodes.insert(name, copy);
        }
        Ok(positions)
    }
    fn indices(&mut self) -> Result<Vec<Vec<u32>>, EngineError> {
        self.expect("[")?;
        let mut faces = Vec::new();
        let mut face = Vec::new();
        while !self.closing("]") {
            let token = self.take()?;
            let index: i64 = token
                .parse()
                .map_err(|_| fail("coordIndex must contain integers"))?;
            if index == -1 {
                if face.len() < 3 {
                    return Err(fail(
                        "IndexedFaceSet face must contain at least three vertices (triangular minimum)",
                    ));
                }
                try_push(&mut faces, std::mem::take(&mut face))?;
            } else {
                if index < 0 || index > u32::MAX as i64 {
                    return Err(fail("invalid coordinate index"));
                }
                if face.len() >= self.ceilings.face_vertices {
                    return Err(fail("polygon face vertex budget exceeded"));
                }
                try_push(&mut face, index as u32)?;
            }
        }
        if !face.is_empty() {
            return Err(fail("face missing -1 terminator"));
        }
        Ok(faces)
    }
    fn integer_values(&mut self, field: &str) -> Result<Vec<i64>, EngineError> {
        self.expect("[")?;
        let mut values = Vec::new();
        while !self.closing("]") {
            let token = self.take()?;
            let value: i64 = token
                .parse()
                .map_err(|_| fail(format!("{field} must contain integers")))?;
            try_push(&mut values, value)?;
        }
        Ok(values)
    }
    fn normal_node(&mut self) -> Result<Option<Vec<[f64; 3]>>, EngineError> {
        let node = self.take()?;
        if node == "NULL" {
            return Ok(None);
        }
        if node == "USE" {
            let name = self.take()?;
            let vectors = self
                .normal_nodes
                .get(name)
                .ok_or_else(|| fail("undefined Normal USE"))?;
            self.normal_vectors = self
                .normal_vectors
                .checked_add(vectors.len())
                .filter(|total| *total <= self.ceilings.normal_vectors)
                .ok_or_else(|| fail("normal vector budget exceeded by Normal USE"))?;
            return try_clone_slice(vectors, &mut CancelPoll::new(self.cancel)).map(Some);
        }
        let definition = if node == "DEF" {
            let name = self.take()?.to_owned();
            self.reserve_geometry_definition(&name)?;
            self.expect("Normal")?;
            Some(name)
        } else if node == "Normal" {
            None
        } else {
            return Err(fail("normal must be NULL, Normal, DEF Normal, or USE"));
        };
        self.expect("{")?;
        let mut seen = BTreeSet::new();
        let mut vectors = None;
        while !self.closing("}") {
            match self.field(&mut seen)? {
                "vector" => {
                    self.expect("[")?;
                    let mut values = Vec::new();
                    while !self.closing("]") {
                        if self.normal_vectors >= self.ceilings.normal_vectors {
                            return Err(fail("normal vector budget exceeded"));
                        }
                        let source = [self.number()?, self.number()?, self.number()?];
                        let length = source[0].hypot(source[1]).hypot(source[2]);
                        // VRML97 requires unit normals. A small tolerance admits
                        // decimal rounding while refusing silently repaired data.
                        if !length.is_finite() || (length - 1.0).abs() > 1e-3 {
                            return Err(fail("Normal vector must have unit length"));
                        }
                        try_push(&mut values, normalize_vector(source)?)?;
                        self.normal_vectors += 1;
                    }
                    vectors = Some(values);
                }
                _ => return Err(fail("unsupported Normal field")),
            }
        }
        let vectors = vectors.ok_or_else(|| fail("missing Normal vector field"))?;
        if vectors.is_empty() {
            return Err(fail("Normal vector field is empty"));
        }
        if let Some(name) = definition {
            let copy = try_clone_slice(&vectors, &mut CancelPoll::new(self.cancel))?;
            self.normal_nodes.insert(name, copy);
        }
        Ok(Some(vectors))
    }
    fn reserve_geometry_definition(&mut self, name: &str) -> Result<(), EngineError> {
        if !valid_def_identifier(name) {
            return Err(fail("unsupported geometry DEF identifier"));
        }
        if self.reserved_definition_names.contains(name) {
            return Err(fail("duplicate VRML DEF identifier"));
        }
        if self
            .coordinate_nodes
            .len()
            .checked_add(self.normal_nodes.len())
            .is_none_or(|count| count >= self.limits.max_shapes)
        {
            return Err(fail("geometry node definition budget exceeded"));
        }
        self.reserved_definition_names.insert(name.to_owned());
        Ok(())
    }
    fn geometry(&mut self, ordinal: usize) -> Result<ModelMeshPart, EngineError> {
        self.expect("IndexedFaceSet")?;
        self.expect("{")?;
        let mut seen = BTreeSet::new();
        let mut positions = None;
        let mut faces = None;
        let mut normal_vectors = None;
        let mut normal_indices = None;
        let mut normal_per_vertex = true;
        let mut crease_angle = 0.0;
        let mut ccw = true;
        let mut solid = true;
        while !self.closing("}") {
            match self.field(&mut seen)? {
                "coord" => positions = Some(self.coordinates()?),
                "coordIndex" => faces = Some(self.indices()?),
                "normal" => normal_vectors = self.normal_node()?,
                "normalIndex" => normal_indices = Some(self.integer_values("normalIndex")?),
                "normalPerVertex" => normal_per_vertex = self.boolean()?,
                "creaseAngle" => {
                    crease_angle = self.number()?;
                    if crease_angle < 0.0 {
                        return Err(fail("negative creaseAngle"));
                    }
                }
                "ccw" => ccw = self.boolean()?,
                "solid" => solid = self.boolean()?,
                _ => return Err(fail("unsupported IndexedFaceSet field")),
            }
        }
        let positions = positions.ok_or_else(|| fail("missing Coordinate points"))?;
        let faces = faces.ok_or_else(|| fail("missing coordIndex"))?;
        let triangle_budget = self
            .limits
            .max_triangles
            .checked_sub(self.triangles)
            .ok_or_else(|| fail("triangle budget exceeded"))?;
        let triangulated = triangulate_indexed_faces(
            &faces,
            &positions,
            triangle_budget,
            &mut self.remaining_polygon_work,
            self.cancel,
        )?;
        let mut triangles = triangulated.triangles;
        self.triangles = self
            .triangles
            .checked_add(triangles.len())
            .filter(|total| *total <= self.limits.max_triangles)
            .ok_or_else(|| fail("triangle budget exceeded"))?;
        if positions.is_empty() || triangles.is_empty() {
            return Err(fail("empty mesh geometry"));
        }
        let mut normals = try_vec_with_capacity(triangles.len())?;
        for triangle in &mut triangles {
            if normals.len() & CANCEL_POLL_MASK == 0 && (self.cancel)() {
                return Err(cancelled());
            }
            if triangle
                .iter()
                .any(|&index| index as usize >= positions.len())
            {
                return Err(fail("coordinate index out of range"));
            }
            if !ccw {
                triangle.swap(1, 2);
            }
            normals.push(if self.topology_only {
                [0.0, 0.0, 1.0]
            } else {
                normal(
                    positions[triangle[0] as usize],
                    positions[triangle[1] as usize],
                    positions[triangle[2] as usize],
                )?
            });
        }
        let corner_normals = if let Some(normal_vectors) = normal_vectors {
            explicit_corner_normals(
                &normal_vectors,
                normal_per_vertex,
                normal_indices.as_deref(),
                &faces,
                (&triangles, &triangulated.source_faces),
                self.ceilings.normal_corners,
                self.cancel,
            )?
        } else if normal_indices
            .as_ref()
            .is_some_and(|indices| !indices.is_empty())
        {
            return Err(fail("normalIndex requires a Normal node"));
        } else if self.topology_only {
            let mut poll = CancelPoll::new(self.cancel);
            let mut flat_corners = try_vec_with_capacity(normals.len())?;
            for normal in &normals {
                poll.tick(1)?;
                flat_corners.push([*normal; 3]);
            }
            flat_corners
        } else {
            generate_corner_normals(
                &positions,
                &triangles,
                &normals,
                crease_angle,
                self.ceilings.normal_corners,
                self.cancel,
            )?
        };
        Ok(ModelMeshPart {
            source_shape_ordinal: ordinal,
            positions_mm: positions,
            triangles,
            flat_normals: normals,
            corner_normals,
            material: None,
            source_crease_angle_radians: crease_angle,
            solid,
        })
    }
}

/// Triangulate each VRML IndexedFaceSet polygon independently. The earcut
/// output is admitted only when it preserves the projected source area and
/// every source polygon is planar within a scale-relative bound.
struct TriangulatedFaces {
    triangles: Vec<[u32; 3]>,
    source_faces: Vec<usize>,
}

fn explicit_corner_normals(
    normals: &[[f64; 3]],
    per_vertex: bool,
    indices: Option<&[i64]>,
    faces: &[Vec<u32>],
    (triangles, triangle_faces): (&[[u32; 3]], &[usize]),
    max_corners: usize,
    cancel: CancelCheck<'_>,
) -> Result<Vec<[[f64; 3]; 3]>, EngineError> {
    if triangles.len() != triangle_faces.len() {
        return Err(fail(
            "explicit normal mapping received inconsistent triangle faces",
        ));
    }
    let corner_count = triangles
        .len()
        .checked_mul(3)
        .filter(|count| *count <= max_corners)
        .ok_or_else(|| fail("explicit normal corner budget exceeded"))?;
    if normals.is_empty() {
        return Err(fail("Normal vector field is empty"));
    }

    let mut poll = CancelPoll::new(cancel);
    let supplied = indices.unwrap_or_default();
    // Without `normalIndex`, per-vertex normals reuse the coordinate indices
    // directly instead of copying every face.
    let mapped_vertex_faces: Vec<Vec<u32>>;
    let (normal_faces_per_vertex, normal_faces_per_face): (Option<&[Vec<u32>]>, Option<Vec<u32>>) =
        if per_vertex {
            if supplied.is_empty() {
                (Some(faces), None)
            } else {
                let mut result: Vec<Vec<u32>> = try_vec_with_capacity(faces.len())?;
                let mut cursor = 0usize;
                for face in faces {
                    poll.tick(face.len().saturating_add(1))?;
                    let end = cursor
                        .checked_add(face.len())
                        .ok_or_else(|| fail("normalIndex length overflow"))?;
                    let raw = supplied.get(cursor..end).ok_or_else(|| {
                        fail("normalIndex has fewer vertex entries than coordIndex")
                    })?;
                    let mut mapped: Vec<u32> = try_vec_with_capacity(raw.len())?;
                    for index in raw {
                        mapped.push(
                            u32::try_from(*index).map_err(|_| fail("invalid normalIndex entry"))?,
                        );
                    }
                    if supplied.get(end) != Some(&-1) {
                        return Err(fail(
                            "normalIndex face markers must match coordIndex exactly",
                        ));
                    }
                    cursor = end + 1;
                    result.push(mapped);
                }
                if cursor != supplied.len() {
                    return Err(fail("normalIndex face count does not match coordIndex"));
                }
                mapped_vertex_faces = result;
                (Some(mapped_vertex_faces.as_slice()), None)
            }
        } else if supplied.is_empty() {
            let mut values: Vec<u32> = try_vec_with_capacity(faces.len())?;
            for face in 0..faces.len() {
                poll.tick(1)?;
                values.push(
                    u32::try_from(face).map_err(|_| fail("normal face index exceeds u32 range"))?,
                );
            }
            (None, Some(values))
        } else {
            if supplied.len() != faces.len() {
                return Err(fail(
                    "normalIndex must contain exactly one entry per source face",
                ));
            }
            let mut values: Vec<u32> = try_vec_with_capacity(supplied.len())?;
            for index in supplied {
                poll.tick(1)?;
                values.push(u32::try_from(*index).map_err(|_| fail("invalid normalIndex entry"))?);
            }
            if values.iter().any(|index| *index as usize >= normals.len()) {
                return Err(fail("normalIndex is out of range"));
            }
            (None, Some(values))
        };

    let mut output = try_vec_with_capacity(corner_count / 3)?;
    for (triangle, &face_ordinal) in triangles.iter().zip(triangle_faces) {
        let face = faces
            .get(face_ordinal)
            .ok_or_else(|| fail("triangle references an absent source face"))?;
        // Each corner scans its source face for its vertex ordinal.
        poll.tick(face.len().saturating_mul(3).saturating_add(1))?;
        let mut triangle_normals = [[0.0; 3]; 3];
        for (corner, &coordinate_index) in triangle.iter().enumerate() {
            let normal_index = if per_vertex {
                let vertex_ordinal = face
                    .iter()
                    .position(|&index| index == coordinate_index)
                    .ok_or_else(|| fail("triangle corner is absent from its source face"))?;
                *normal_faces_per_vertex
                    .ok_or_else(|| fail("missing per-vertex normal mapping"))?
                    .get(face_ordinal)
                    .ok_or_else(|| fail("missing per-vertex normal mapping"))?
                    .get(vertex_ordinal)
                    .ok_or_else(|| fail("normalIndex face has too few entries"))?
            } else {
                *normal_faces_per_face
                    .as_ref()
                    .ok_or_else(|| fail("missing per-face normal mapping"))?
                    .get(face_ordinal)
                    .ok_or_else(|| fail("missing per-face normal mapping"))?
            };
            triangle_normals[corner] = *normals
                .get(normal_index as usize)
                .ok_or_else(|| fail("normalIndex is out of range"))?;
        }
        output.push(triangle_normals);
    }
    Ok(output)
}

fn triangulate_indexed_faces(
    faces: &[Vec<u32>],
    positions: &[[f64; 3]],
    max_triangles: usize,
    remaining_polygon_work: &mut usize,
    cancel: CancelCheck<'_>,
) -> Result<TriangulatedFaces, EngineError> {
    let mut triangles = Vec::new();
    let mut source_faces = Vec::new();
    for (face_ordinal, face) in faces.iter().enumerate() {
        if face_ordinal & CANCEL_POLL_MASK == 0 && cancel() {
            return Err(cancelled());
        }
        if face.len() < 3 {
            return Err(fail("polygon face vertex budget exceeded"));
        }
        let required = face
            .len()
            .checked_sub(2)
            .ok_or_else(|| fail("invalid polygon face size"))?;
        if triangles
            .len()
            .checked_add(required)
            .is_none_or(|count| count > max_triangles)
        {
            return Err(fail("triangle budget exceeded"));
        }
        if face.len() == 3 {
            let triangle = [face[0], face[1], face[2]];
            if triangle[0] == triangle[1]
                || triangle[1] == triangle[2]
                || triangle[2] == triangle[0]
            {
                return Err(fail(
                    "polygon face repeats a coordinate index; triangular/polygon topology must use distinct indices",
                ));
            }
            if triangle
                .iter()
                .any(|index| *index as usize >= positions.len())
            {
                return Err(fail("coordinate index out of range"));
            }
            try_push(&mut triangles, triangle)?;
            try_push(&mut source_faces, face_ordinal)?;
            continue;
        }
        // Account for both the non-adjacent edge intersection scan and the
        // triangulator's quadratic worst-case work before doing either.
        let polygon_work = face
            .len()
            .checked_mul(face.len())
            .and_then(|work| work.checked_mul(2))
            .ok_or_else(|| fail("polygon triangulation work budget exceeded"))?;
        *remaining_polygon_work = remaining_polygon_work
            .checked_sub(polygon_work)
            .ok_or_else(|| fail("polygon triangulation work budget exceeded"))?;

        let mut seen = BTreeSet::new();
        let points = face
            .iter()
            .map(|&index| {
                if !seen.insert(index) {
                    return Err(fail(
                        "polygon face repeats a coordinate index; triangular/polygon topology must use distinct indices",
                    ));
                }
                positions
                    .get(index as usize)
                    .copied()
                    .ok_or_else(|| fail("coordinate index out of range"))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let normal = polygon_plane_normal(&points)?;
        let anchor = points[0];
        let mut local_scale = 0.0_f64;
        let relative_points = points
            .iter()
            .map(|point| {
                let delta = [
                    point[0] - anchor[0],
                    point[1] - anchor[1],
                    point[2] - anchor[2],
                ];
                if delta.iter().any(|value| !value.is_finite()) {
                    return Err(fail("polygon coordinate difference overflow"));
                }
                local_scale =
                    local_scale.max(delta.iter().map(|value| value.abs()).fold(0.0, f64::max));
                Ok(delta)
            })
            .collect::<Result<Vec<_>, _>>()?;
        if !local_scale.is_finite() || local_scale == 0.0 {
            return Err(fail("degenerate polygon face"));
        }
        let planarity_tolerance = (local_scale * POLYGON_PLANAR_REL_TOLERANCE).max(1e-10);
        for delta in &relative_points {
            let distance = delta[0] * normal[0] + delta[1] * normal[1] + delta[2] * normal[2];
            if !distance.is_finite() || distance.abs() > planarity_tolerance {
                return Err(fail("non-planar IndexedFaceSet polygon"));
            }
        }

        let drop_axis = (0..3)
            .max_by(|left, right| normal[*left].abs().total_cmp(&normal[*right].abs()))
            .ok_or_else(|| fail("cannot select polygon projection plane"))?;
        let axes = match drop_axis {
            0 => [1, 2],
            1 => [0, 2],
            _ => [0, 1],
        };
        let projected = relative_points
            .iter()
            .map(|point| [point[axes[0]] / local_scale, point[axes[1]] / local_scale])
            .collect::<Vec<_>>();
        validate_simple_polygon(&projected, cancel)?;
        let mut signed_area = 0.0;
        for index in 0..projected.len() {
            let current = projected[index];
            let next = projected[(index + 1) % projected.len()];
            if current == next {
                return Err(fail("polygon face has a repeated projected point"));
            }
            signed_area += current[0] * next[1] - current[1] * next[0];
        }
        signed_area *= 0.5;
        if !signed_area.is_finite() || signed_area.abs() <= f64::EPSILON {
            return Err(fail("degenerate projected polygon face"));
        }

        let mut local_triangles = Vec::<u32>::new();
        Earcut::<f64>::new().earcut(projected.iter().copied(), &[], &mut local_triangles);
        if local_triangles.len() != required * 3 {
            return Err(fail("polygon triangulation did not preserve face topology"));
        }
        let mut triangulated_area = 0.0;
        for triangle in local_triangles.chunks_exact_mut(3) {
            let indices = [
                triangle[0] as usize,
                triangle[1] as usize,
                triangle[2] as usize,
            ];
            if indices.iter().any(|index| *index >= projected.len())
                || indices[0] == indices[1]
                || indices[1] == indices[2]
                || indices[2] == indices[0]
            {
                return Err(fail("polygon triangulator returned an invalid index"));
            }
            let a = projected[indices[0]];
            let b = projected[indices[1]];
            let c = projected[indices[2]];
            let twice_area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            if !twice_area.is_finite() || twice_area.abs() <= f64::EPSILON {
                return Err(fail("polygon triangulator returned a degenerate triangle"));
            }
            triangulated_area += twice_area.abs() * 0.5;
            if twice_area.is_sign_positive() != signed_area.is_sign_positive() {
                triangle.swap(1, 2);
            }
            try_push(
                &mut triangles,
                [face[indices[0]], face[indices[1]], face[indices[2]]],
            )?;
            try_push(&mut source_faces, face_ordinal)?;
        }
        let area_tolerance = (signed_area.abs() * POLYGON_AREA_REL_TOLERANCE).max(1e-12);
        if (triangulated_area - signed_area.abs()).abs() > area_tolerance {
            return Err(fail(
                "polygon triangulation area does not match source face",
            ));
        }
    }
    Ok(TriangulatedFaces {
        triangles,
        source_faces,
    })
}

/// Refuse non-simple polygon rings before tessellation. Non-adjacent edges may
/// not cross or touch; adjacent collinear edges may meet at their shared
/// vertex, but may not overlap beyond it.
fn validate_simple_polygon(
    points: &[[f64; 2]],
    cancel: CancelCheck<'_>,
) -> Result<(), EngineError> {
    if points.len() < 3 {
        return Err(fail("polygon face must contain at least three points"));
    }
    for (left, a) in points.iter().enumerate() {
        if cancel() {
            return Err(cancelled());
        }
        let left_next = (left + 1) % points.len();
        let b = points[left_next];
        for right in left + 1..points.len() {
            if right & CANCEL_POLL_MASK == 0 && cancel() {
                return Err(cancelled());
            }
            let right_next = (right + 1) % points.len();
            let c = points[right];
            let d = points[right_next];
            let adjacent = left_next == right || right_next == left;
            if adjacent {
                let (shared, first_other, second_other) = if left_next == right {
                    (b, *a, d)
                } else {
                    (*a, c, b)
                };
                let first = [first_other[0] - shared[0], first_other[1] - shared[1]];
                let second = [second_other[0] - shared[0], second_other[1] - shared[1]];
                let cross = first[0] * second[1] - first[1] * second[0];
                let dot = first[0] * second[0] + first[1] * second[1];
                if cross.abs() <= POLYGON_INTERSECTION_EPSILON && dot > 0.0 {
                    return Err(fail("polygon ring has overlapping adjacent edges"));
                }
                continue;
            }
            if segments_intersect_or_touch(*a, b, c, d) {
                return Err(fail("self-intersecting or self-touching polygon ring"));
            }
        }
    }
    Ok(())
}

fn segments_intersect_or_touch(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let ab_c = orient2(a, b, c);
    let ab_d = orient2(a, b, d);
    let cd_a = orient2(c, d, a);
    let cd_b = orient2(c, d, b);
    let sign = |value: f64| {
        if value > POLYGON_INTERSECTION_EPSILON {
            1
        } else if value < -POLYGON_INTERSECTION_EPSILON {
            -1
        } else {
            0
        }
    };
    let (ab_c, ab_d, cd_a, cd_b) = (sign(ab_c), sign(ab_d), sign(cd_a), sign(cd_b));
    if ab_c * ab_d < 0 && cd_a * cd_b < 0 {
        return true;
    }
    (ab_c == 0 && point_on_segment(c, a, b))
        || (ab_d == 0 && point_on_segment(d, a, b))
        || (cd_a == 0 && point_on_segment(a, c, d))
        || (cd_b == 0 && point_on_segment(b, c, d))
}

fn orient2(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn point_on_segment(point: [f64; 2], start: [f64; 2], end: [f64; 2]) -> bool {
    point[0] >= start[0].min(end[0]) - POLYGON_INTERSECTION_EPSILON
        && point[0] <= start[0].max(end[0]) + POLYGON_INTERSECTION_EPSILON
        && point[1] >= start[1].min(end[1]) - POLYGON_INTERSECTION_EPSILON
        && point[1] <= start[1].max(end[1]) + POLYGON_INTERSECTION_EPSILON
}

fn polygon_plane_normal(points: &[[f64; 3]]) -> Result<[f64; 3], EngineError> {
    let origin = *points.first().ok_or_else(|| fail("empty polygon face"))?;
    for first in 1..points.len().saturating_sub(1) {
        let u = [
            points[first][0] - origin[0],
            points[first][1] - origin[1],
            points[first][2] - origin[2],
        ];
        if u.iter().any(|value| !value.is_finite()) {
            return Err(fail("polygon coordinate difference overflow"));
        }
        for point in points.iter().skip(first + 1) {
            let v = [
                point[0] - origin[0],
                point[1] - origin[1],
                point[2] - origin[2],
            ];
            if v.iter().any(|value| !value.is_finite()) {
                return Err(fail("polygon coordinate difference overflow"));
            }
            let scale = u
                .iter()
                .chain(&v)
                .map(|value| value.abs())
                .fold(0.0, f64::max);
            if scale == 0.0 {
                continue;
            }
            let u = u.map(|value| value / scale);
            let v = v.map(|value| value / scale);
            let cross = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            let length = cross[0].hypot(cross[1]).hypot(cross[2]);
            if length.is_finite() && length > 0.0 {
                return Ok([cross[0] / length, cross[1] / length, cross[2] / length]);
            }
        }
    }
    Err(fail("degenerate polygon face"))
}

fn transform_part(
    part: &mut ModelMeshPart,
    transform: MeshTransform,
    topology_only: bool,
    poll: &mut CancelPoll<'_>,
) -> Result<(), EngineError> {
    if transform.is_identity() {
        return Ok(());
    }
    for position in &mut part.positions_mm {
        poll.tick(1)?;
        *position = transform.apply(*position);
        if position.iter().any(|value| !value.is_finite()) {
            return Err(fail("transformed coordinate overflow"));
        }
    }
    if transform.reverses_winding {
        for triangle in &mut part.triangles {
            poll.tick(1)?;
            triangle.swap(1, 2);
        }
        for normals in &mut part.corner_normals {
            poll.tick(1)?;
            normals.swap(1, 2);
        }
    }
    for normals in &mut part.corner_normals {
        poll.tick(3)?;
        for value in normals {
            *value = transform_normal(transform.linear, *value)?;
        }
    }
    part.flat_normals.clear();
    part.flat_normals
        .try_reserve(part.triangles.len())
        .map_err(|_| EngineError::new("mesh decode: allocation failed"))?;
    for triangle in &part.triangles {
        poll.tick(1)?;
        part.flat_normals.push(if topology_only {
            [0.0, 0.0, 1.0]
        } else {
            normal(
                part.positions_mm[triangle[0] as usize],
                part.positions_mm[triangle[1] as usize],
                part.positions_mm[triangle[2] as usize],
            )?
        });
    }
    Ok(())
}

/// Generate VRML97 default normals. Adjacent triangle corners are joined only
/// through a two-use, oppositely oriented edge whose geometric-normal angle is
/// strictly below `crease_angle`. Corner-angle weighting avoids making the
/// result depend on how an otherwise planar polygon was triangulated.
fn generate_corner_normals(
    positions: &[[f64; 3]],
    triangles: &[[u32; 3]],
    flat_normals: &[[f64; 3]],
    crease_angle: f64,
    max_corners: usize,
    cancel: CancelCheck<'_>,
) -> Result<Vec<[[f64; 3]; 3]>, EngineError> {
    if triangles.len() != flat_normals.len() {
        return Err(fail(
            "normal generation received inconsistent triangle geometry",
        ));
    }
    let corner_count = triangles
        .len()
        .checked_mul(3)
        .filter(|count| *count <= max_corners)
        .ok_or_else(|| fail("normal generation corner budget exceeded"))?;
    if !crease_angle.is_finite() || crease_angle < 0.0 {
        return Err(fail("invalid IndexedFaceSet creaseAngle"));
    }
    let mut poll = CancelPoll::new(cancel);
    let mut corner_normals: Vec<[[f64; 3]; 3]> = try_vec_with_capacity(triangles.len())?;
    for normal in flat_normals {
        poll.tick(1)?;
        corner_normals.push([*normal; 3]);
    }
    if crease_angle == 0.0 || triangles.len() < 2 {
        return Ok(corner_normals);
    }

    #[derive(Clone, Copy)]
    struct EdgeUse {
        low: u32,
        high: u32,
        triangle: usize,
        low_corner: usize,
        high_corner: usize,
        forward: bool,
    }
    let edge_count = triangles
        .len()
        .checked_mul(3)
        .ok_or_else(|| fail("normal edge count overflow"))?;
    let mut edges = try_vec_with_capacity(edge_count)?;
    for (triangle_index, triangle) in triangles.iter().enumerate() {
        poll.tick(3)?;
        for corner in 0..3 {
            let next = (corner + 1) % 3;
            let start = triangle[corner];
            let end = triangle[next];
            if start as usize >= positions.len() || end as usize >= positions.len() {
                return Err(fail("normal generation coordinate index is out of range"));
            }
            let forward = start < end;
            edges.push(EdgeUse {
                low: start.min(end),
                high: start.max(end),
                triangle: triangle_index,
                low_corner: triangle_index * 3 + if forward { corner } else { next },
                high_corner: triangle_index * 3 + if forward { next } else { corner },
                forward,
            });
        }
    }
    // The sort cannot be interrupted, so poll on both sides of it.
    poll.check()?;
    edges.sort_unstable_by_key(|edge| (edge.low, edge.high, edge.triangle));
    poll.check()?;

    let mut parent: Vec<usize> = try_vec_with_capacity(corner_count)?;
    for corner in 0..corner_count {
        poll.tick(1)?;
        parent.push(corner);
    }
    let mut rank = try_filled(corner_count, 0u8, &mut poll)?;
    let mut begin = 0;
    while begin < edges.len() {
        let mut end = begin + 1;
        while end < edges.len()
            && (edges[end].low, edges[end].high) == (edges[begin].low, edges[begin].high)
        {
            poll.tick(1)?;
            end += 1;
        }
        poll.tick(1)?;
        if end - begin == 2 {
            let a = edges[begin];
            let b = edges[begin + 1];
            if a.triangle != b.triangle && a.forward != b.forward {
                let dot = flat_normals[a.triangle]
                    .iter()
                    .zip(flat_normals[b.triangle])
                    .map(|(left, right)| left * right)
                    .sum::<f64>()
                    .clamp(-1.0, 1.0);
                if dot.acos() < crease_angle {
                    disjoint_join(&mut parent, &mut rank, a.low_corner, b.low_corner);
                    disjoint_join(&mut parent, &mut rank, a.high_corner, b.high_corner);
                }
            }
        }
        // Non-manifold edges are intentionally left hard; they do not provide
        // an unambiguous pair of adjacent faces for generated smooth normals.
        begin = end;
    }

    let mut sums = try_filled(corner_count, [0.0f64; 3], &mut poll)?;
    for (triangle_index, triangle) in triangles.iter().enumerate() {
        poll.tick(3)?;
        for corner in 0..3 {
            let previous = positions[triangle[(corner + 2) % 3] as usize];
            let current = positions[triangle[corner] as usize];
            let next = positions[triangle[(corner + 1) % 3] as usize];
            let weight = corner_angle(previous, current, next)?;
            let root = disjoint_root(&mut parent, triangle_index * 3 + corner);
            for axis in 0..3 {
                sums[root][axis] += flat_normals[triangle_index][axis] * weight;
            }
        }
    }
    for (triangle_index, normals) in corner_normals.iter_mut().enumerate() {
        poll.tick(3)?;
        for (corner, normal) in normals.iter_mut().enumerate() {
            let root = disjoint_root(&mut parent, triangle_index * 3 + corner);
            *normal = normalize_vector(sums[root])?;
        }
    }
    Ok(corner_normals)
}

fn disjoint_root(parent: &mut [usize], index: usize) -> usize {
    if parent[index] != index {
        parent[index] = disjoint_root(parent, parent[index]);
    }
    parent[index]
}

fn disjoint_join(parent: &mut [usize], rank: &mut [u8], left: usize, right: usize) {
    let left = disjoint_root(parent, left);
    let right = disjoint_root(parent, right);
    if left == right {
        return;
    }
    if rank[left] < rank[right] {
        parent[left] = right;
    } else if rank[left] > rank[right] {
        parent[right] = left;
    } else {
        parent[right] = left;
        rank[left] = rank[left].saturating_add(1);
    }
}

fn corner_angle(previous: [f64; 3], current: [f64; 3], next: [f64; 3]) -> Result<f64, EngineError> {
    let mut left: [f64; 3] = std::array::from_fn(|axis| previous[axis] - current[axis]);
    let mut right: [f64; 3] = std::array::from_fn(|axis| next[axis] - current[axis]);
    if left.iter().chain(&right).any(|value| !value.is_finite()) {
        return Err(fail("normal generation coordinate difference overflow"));
    }
    let scale = left
        .iter()
        .chain(&right)
        .map(|value| value.abs())
        .fold(0.0f64, f64::max);
    if scale == 0.0 || !scale.is_finite() {
        return Err(fail("normal generation encountered a zero-length edge"));
    }
    for axis in 0..3 {
        left[axis] /= scale;
        right[axis] /= scale;
    }
    let cross = [
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    ];
    let cross_length = cross[0].hypot(cross[1]).hypot(cross[2]);
    let dot = left
        .iter()
        .zip(right)
        .map(|(left, right)| left * right)
        .sum::<f64>();
    let angle = cross_length.atan2(dot);
    if !angle.is_finite() || angle <= 0.0 {
        return Err(fail(
            "normal generation encountered an invalid corner angle",
        ));
    }
    Ok(angle)
}

fn normalize_vector(vector: [f64; 3]) -> Result<[f64; 3], EngineError> {
    if vector.iter().any(|value| !value.is_finite()) {
        return Err(fail("generated normal contains a non-finite value"));
    }
    let scale = vector
        .iter()
        .map(|value| value.abs())
        .fold(0.0f64, f64::max);
    if scale == 0.0 {
        return Err(fail("generated normal is degenerate"));
    }
    let scaled = vector.map(|value| value / scale);
    let length = scaled[0].hypot(scaled[1]).hypot(scaled[2]);
    if !length.is_finite() || length == 0.0 {
        return Err(fail("generated normal is degenerate"));
    }
    Ok(scaled.map(|value| value / length))
}

/// Apply the inverse-transpose affine linear transform required for normals.
fn transform_normal(matrix: [[f64; 3]; 3], vector: [f64; 3]) -> Result<[f64; 3], EngineError> {
    let scale = matrix
        .iter()
        .flatten()
        .map(|value| value.abs())
        .fold(0.0f64, f64::max);
    if !scale.is_finite() || scale == 0.0 || vector.iter().any(|value| !value.is_finite()) {
        return Err(fail("normal transform is invalid"));
    }
    let m = matrix.map(|row| row.map(|value| value / scale));
    let cofactor = [
        [
            m[1][1] * m[2][2] - m[1][2] * m[2][1],
            m[1][2] * m[2][0] - m[1][0] * m[2][2],
            m[1][0] * m[2][1] - m[1][1] * m[2][0],
        ],
        [
            m[0][2] * m[2][1] - m[0][1] * m[2][2],
            m[0][0] * m[2][2] - m[0][2] * m[2][0],
            m[0][1] * m[2][0] - m[0][0] * m[2][1],
        ],
        [
            m[0][1] * m[1][2] - m[0][2] * m[1][1],
            m[0][2] * m[1][0] - m[0][0] * m[1][2],
            m[0][0] * m[1][1] - m[0][1] * m[1][0],
        ],
    ];
    let det = m[0][0] * cofactor[0][0] + m[0][1] * cofactor[0][1] + m[0][2] * cofactor[0][2];
    if !det.is_finite() || det == 0.0 {
        return Err(fail("normal transform matrix is singular"));
    }
    let transformed = std::array::from_fn(|row| {
        cofactor[row]
            .iter()
            .zip(vector)
            .map(|(cofactor, value)| cofactor * value)
            .sum::<f64>()
            / det
    });
    normalize_vector(transformed)
}

fn normal(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Result<[f64; 3], EngineError> {
    let mut u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let mut v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let scale = u
        .iter()
        .chain(v.iter())
        .map(|x| x.abs())
        .fold(0.0_f64, f64::max);
    if !scale.is_finite() || scale == 0.0 {
        return Err(fail("degenerate or overflowing triangle"));
    }
    for i in 0..3 {
        u[i] /= scale;
        v[i] /= scale;
    }
    let cross = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let length = cross[0].hypot(cross[1]).hypot(cross[2]);
    if !length.is_finite() || length == 0.0 {
        return Err(fail("degenerate triangle"));
    }
    Ok([cross[0] / length, cross[1] / length, cross[2] / length])
}

#[cfg(test)]
mod derivation_tests {
    use super::*;

    const TRIANGLE: &str = "Shape { geometry IndexedFaceSet { coord Coordinate { point [0 0 0, 1 0 0, 0 1 0] } coordIndex [0, 1, 2, -1] solid TRUE } }";

    #[test]
    fn polygon_work_budget_is_shared_across_indexed_face_sets() {
        let positions = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let face = vec![vec![0, 1, 2, 3]];
        let mut remaining_work = 63;

        let first =
            triangulate_indexed_faces(&face, &positions, 2, &mut remaining_work, &never_cancelled)
                .unwrap();
        assert_eq!(first.triangles.len(), 2);
        assert_eq!(remaining_work, 31);

        // A second individually affordable face set is rejected because both
        // sets share the parser's one input-wide quadratic-work budget.
        assert!(
            triangulate_indexed_faces(&face, &positions, 2, &mut remaining_work, &never_cancelled)
                .is_err()
        );
    }

    fn sample(invalid: &str, uses: &str) -> Vec<u8> {
        format!("#VRML V2.0 utf8\nShape {{ appearance Appearance {{ material DEF VALID Material {{ diffuseColor 0.2 0.3 0.4 }} }} geometry IndexedFaceSet {{ coord Coordinate {{ point [0 0 0, 1 0 0, 0 1 0] }} coordIndex [0, 1, 2, -1] solid TRUE }} }}\nShape {{ appearance Appearance {{ material DEF UNUSED Material {{ diffuseColor 0.2 0.3 0.4 }} }} }}\nShape {{ appearance Appearance {{ material DEF BAD Material {{ ambientIntensity {invalid} }} }} }}\n{uses}\n{TRIANGLE}\n").into_bytes()
    }
    #[test]
    fn removes_only_unused_out_of_range_palette_preserves_valid_palette_and_geometry() {
        let input = sample(
            "2.0",
            "Shape { appearance Appearance { material USE VALID } }",
        );
        let (output, report) =
            derive_without_unused_invalid_materials(&input, ModelUnits::Millimetres).unwrap();
        let text = std::str::from_utf8(&output).unwrap();
        assert!(text.contains("DEF VALID"));
        assert!(text.contains("DEF UNUSED"));
        assert!(!text.contains("DEF BAD"));
        assert_eq!(report["removedPaletteShapes"].as_array().unwrap().len(), 1);
        assert_eq!(report["geometryModified"], false);
        assert_eq!(report["derivedMeshParts"], 2);
    }
    #[test]
    fn used_invalid_material_and_unsupported_material_node_refuse() {
        let used = sample(
            "2.0",
            "Shape { appearance Appearance { material USE BAD } }",
        );
        assert!(derive_without_unused_invalid_materials(&used, ModelUnits::Millimetres).is_err());
        let unsupported=b"#VRML V2.0 utf8\nShape { appearance Appearance { texture ImageTexture { url \"x\" } } }";
        assert!(
            derive_without_unused_invalid_materials(unsupported, ModelUnits::Millimetres).is_err()
        );
    }
}

#[cfg(test)]
mod local_decode_tests {
    use super::*;
    use std::cell::Cell;
    use std::fmt::Write;

    const SIXTEEN_MIB: usize = 16 * 1024 * 1024;

    const HEADER: &str = "#VRML V2.0 utf8\n";

    /// One Shape holding a `side` x `side` vertex grid of CCW triangle pairs.
    /// `coord_def` goes before `Coordinate`, e.g. `"DEF C "`.
    fn grid_shape(side: usize, coord_def: &str) -> String {
        let mut text =
            format!("Shape {{ geometry IndexedFaceSet {{ coord {coord_def}Coordinate {{ point [\n");
        for y in 0..side {
            for x in 0..side {
                writeln!(text, "{x}.125 {y}.25 0.5,").unwrap();
            }
        }
        text.push_str("] }\ncoordIndex [\n");
        for y in 0..side - 1 {
            for x in 0..side - 1 {
                let a = y * side + x;
                let (b, c) = (a + 1, a + side);
                let d = c + 1;
                writeln!(text, "{a},{b},{c},-1,{b},{d},{c},-1,").unwrap();
            }
        }
        text.push_str("]\nsolid FALSE\n} }\n");
        text
    }

    fn grid_wrl(side: usize) -> String {
        format!("{HEADER}{}", grid_shape(side, ""))
    }

    fn local(input: &str) -> Result<ModelMesh, EngineError> {
        parse_vrml_mesh_local(input.as_bytes(), ModelUnits::Millimetres, &never_cancelled)
    }

    #[test]
    fn valid_wrl_over_sixteen_mib_decodes_locally_and_stays_refused_when_bounded() {
        let side = 520;
        let text = grid_wrl(side);
        assert!(text.len() > SIXTEEN_MIB, "fixture is {} bytes", text.len());

        let bounded = parse_vrml_mesh(
            text.as_bytes(),
            ModelUnits::Millimetres,
            MeshLimits::default(),
        )
        .unwrap_err();
        assert!(bounded.to_string().contains("byte budget exceeded"));

        let mesh = local(&text).expect("valid >16 MiB WRL decodes through the local entry point");
        assert_eq!(mesh.parts.len(), 1);
        let part = &mesh.parts[0];
        assert_eq!(part.positions_mm.len(), side * side);
        assert_eq!(part.triangles.len(), 2 * (side - 1) * (side - 1));
        assert_eq!(part.flat_normals.len(), part.triangles.len());
        assert_eq!(part.corner_normals.len(), part.triangles.len());
        assert!(
            part.triangles
                .iter()
                .flatten()
                .all(|&index| (index as usize) < part.positions_mm.len())
        );
    }

    #[test]
    fn local_decode_keeps_malformed_input_and_index_checks() {
        let head = "#VRML V2.0 utf8\nShape { geometry IndexedFaceSet { coord Coordinate { point [0 0 0, 1 0 0, 0 1 0] } ";
        let tail = " } }";
        let cases = [
            ("coordIndex [0, 1, 7, -1]", "coordinate index out of range"),
            (
                "coordIndex [0, 1, 4294967296, -1]",
                "invalid coordinate index",
            ),
            ("coordIndex [0, 1, -2, -1]", "invalid coordinate index"),
            ("coordIndex [0, 1, 2]", "face missing -1 terminator"),
            ("coordIndex [0, 1, 1, -1]", "repeats a coordinate index"),
            (
                "coordIndex [0, 1, x, -1]",
                "coordIndex must contain integers",
            ),
        ];
        for (index, message) in cases {
            let error = local(&format!("{head}{index}{tail}")).unwrap_err();
            assert!(error.to_string().contains(message), "{index}: {error}");
        }
        assert!(local("#VRML V2.0 utf8\nShape { geometry IndexedFaceSet { coord Coordinate { point [0 0 nan, 1 0 0, 0 1 0] } coordIndex [0,1,2,-1] } }").is_err());
        assert!(local("#VRML V3.0 utf8\n").is_err());
        assert!(
            parse_vrml_mesh_local(&[0xff, 0xfe], ModelUnits::Millimetres, &never_cancelled)
                .is_err()
        );
        assert!(local(&format!("{head}coordIndex [0, 1, 2, -1]{tail} }}")).is_err());
    }

    #[test]
    fn local_decode_stays_depth_safe() {
        let depth = 5_000;
        let nested = format!(
            "#VRML V2.0 utf8\n{}{}",
            "Group { children [ ".repeat(depth),
            "] } ".repeat(depth)
        );
        let error = local(&nested).unwrap_err();
        assert!(error.to_string().contains("depth"), "{error}");
    }

    #[test]
    fn local_polygon_above_old_face_limit_is_cancellable() {
        let mut text = String::from(
            "#VRML V2.0 utf8\nShape { geometry IndexedFaceSet { coord Coordinate { point [",
        );
        for i in 0..=MAX_FACE_VERTICES {
            let a = std::f64::consts::TAU * i as f64 / (MAX_FACE_VERTICES + 1) as f64;
            write!(text, "{} {} 0, ", a.cos(), a.sin()).unwrap();
        }
        text.push_str("] } coordIndex [");
        for i in 0..=MAX_FACE_VERTICES {
            write!(text, "{i}, ").unwrap();
        }
        text.push_str("-1] } }");
        assert!(
            parse_vrml_mesh(
                text.as_bytes(),
                ModelUnits::Millimetres,
                MeshLimits::default()
            )
            .is_err()
        );
        assert_eq!(
            local(&text).unwrap().parts[0].triangles.len(),
            MAX_FACE_VERTICES - 1
        );
        assert!(
            validate_simple_polygon(&[[0.0, 0.0]; 3], &|| true)
                .unwrap_err()
                .to_string()
                .contains("cancelled")
        );
    }

    #[test]
    fn local_decode_preserves_reused_coordinates() {
        let uses = 800;
        let mut text = String::from(
            "#VRML V2.0 utf8\nShape { geometry IndexedFaceSet { coord DEF C Coordinate { point [\n",
        );
        for index in 0..100 {
            writeln!(text, "{index} 0 0, {index} 1 0, {index} 0 1,").unwrap();
        }
        text.push_str("] } coordIndex [0, 1, 2, -1] } }\n");
        for _ in 0..uses {
            text.push_str(
                "Shape { geometry IndexedFaceSet { coord USE C coordIndex [0, 1, 2, -1] } }\n",
            );
        }
        assert_eq!(local(&text).unwrap().parts.len(), uses + 1);
        assert!(
            parse_vrml_mesh(
                text.as_bytes(),
                ModelUnits::Millimetres,
                MeshLimits::default()
            )
            .is_err()
        );
    }

    #[test]
    fn cancellation_stops_tokenizing_and_parsing() {
        let text = grid_wrl(30);
        let error =
            parse_vrml_mesh_local(text.as_bytes(), ModelUnits::Millimetres, &|| true).unwrap_err();
        assert!(error.to_string().contains("cancelled"), "{error}");

        // Let every tokenizer poll pass, then cancel while parsing.
        let tokens = tokenize(&text, MeshLimits::default()).unwrap().len();
        let tokenizer_polls = tokens.div_ceil(CANCEL_POLL_MASK + 1);
        assert!(tokens > 4 * (CANCEL_POLL_MASK + 1));
        let polls = Cell::new(0usize);
        let cancel = || {
            polls.set(polls.get() + 1);
            polls.get() > tokenizer_polls
        };
        let error =
            parse_vrml_mesh_local(text.as_bytes(), ModelUnits::Millimetres, &cancel).unwrap_err();
        assert!(error.to_string().contains("cancelled"), "{error}");
        assert!(polls.get() > tokenizer_polls);

        let never = parse_vrml_mesh_local(text.as_bytes(), ModelUnits::Millimetres, &|| false);
        assert!(never.is_ok());
    }

    /// Cancellation polls used by a complete, uncancelled local decode of `body`.
    fn polls_for(body: &str) -> usize {
        let polls = Cell::new(0usize);
        let cancel = || {
            polls.set(polls.get() + 1);
            false
        };
        parse_vrml_mesh_local(
            format!("{HEADER}{body}").as_bytes(),
            ModelUnits::Millimetres,
            &cancel,
        )
        .expect("fixture decodes");
        polls.get()
    }

    /// Decode with explicit limits, cancelling once more than `cancel_after`
    /// polls have been made. Returns the result and the polls made.
    fn decode_counting(
        body: &str,
        limits: MeshLimits,
        ceilings: Ceilings,
        cancel_after: usize,
    ) -> (Result<ModelMesh, EngineError>, usize) {
        let polls = Cell::new(0usize);
        let cancel = || {
            polls.set(polls.get() + 1);
            polls.get() > cancel_after
        };
        let text = format!("{HEADER}{body}");
        let result = decode_mesh(
            text.as_bytes(),
            ModelUnits::Millimetres,
            limits,
            ceilings,
            &cancel,
            false,
        );
        (result, polls.get())
    }

    /// `reused` adds one reuse of what `defined` declares. Its budget error must
    /// come from the counts alone: if the reuse were copied first, the extra
    /// copy polls would trip cancellation before the budget message.
    fn assert_refused_before_copy(
        defined: &str,
        reused: &str,
        limits: MeshLimits,
        ceilings: Ceilings,
        message: &str,
    ) {
        let (baseline, polls) = decode_counting(defined, limits, ceilings, usize::MAX);
        baseline.expect("the definition alone fits the budget");
        let (refused, _) = decode_counting(reused, limits, ceilings, polls + 1);
        let error = refused.unwrap_err().to_string();
        assert!(error.contains(message), "{error}");
    }

    #[test]
    fn scene_instances_copy_and_transform_with_cancellation_polls() {
        const EXTRA: usize = 10;
        let shape = grid_shape(60, "");
        let plain = polls_for(&shape);
        let defined = polls_for(&format!("DEF D {shape}"));
        assert!(defined >= plain + EXTRA, "DEF copy: {defined} vs {plain}");
        let used = polls_for(&format!("DEF D {shape} USE D"));
        assert!(used >= defined + EXTRA, "USE copy: {used} vs {defined}");
        let grouped = polls_for(&format!("Group {{ children [ {shape} ] }}"));
        let moved = polls_for(&format!(
            "Transform {{ translation 1 0 0 children [ {shape} ] }}"
        ));
        assert!(moved >= grouped + EXTRA, "transform: {moved} vs {grouped}");
        let used_moved = polls_for(&format!(
            "DEF D {shape} Transform {{ translation 1 0 0 children [ USE D ] }}"
        ));
        assert!(
            used_moved >= used + EXTRA,
            "USE transform: {used_moved} vs {used}"
        );
    }

    #[test]
    fn coordinate_and_normal_reuse_copies_with_cancellation_polls() {
        const EXTRA: usize = 5;
        let side = 100;
        let plain = polls_for(&grid_shape(side, ""));
        let defined = grid_shape(side, "DEF C ");
        let defined_polls = polls_for(&defined);
        assert!(
            defined_polls >= plain + EXTRA,
            "Coordinate DEF copy: {defined_polls} vs {plain}"
        );
        let reused = polls_for(&format!(
            "{defined}Shape {{ geometry IndexedFaceSet {{ coord USE C coordIndex [0, 1, {side}, -1] }} }}"
        ));
        assert!(
            reused >= defined_polls + EXTRA,
            "Coordinate USE copy: {reused} vs {defined_polls}"
        );

        let vectors = "0 0 1,\n".repeat(10_000);
        let triangle = |normal: &str| {
            format!(
                "Shape {{ geometry IndexedFaceSet {{ coord Coordinate {{ point [0 0 0, 1 0 0, 0 1 0] }} coordIndex [0, 1, 2, -1] normal {normal} }} }}\n"
            )
        };
        let inline = polls_for(&triangle(&format!("Normal {{ vector [{vectors}] }}")));
        let defined = triangle(&format!("DEF N Normal {{ vector [{vectors}] }}"));
        let defined_polls = polls_for(&defined);
        assert!(
            defined_polls >= inline + EXTRA,
            "Normal DEF copy: {defined_polls} vs {inline}"
        );
        let reused = polls_for(&format!("{defined}{}", triangle("USE N")));
        assert!(
            reused >= defined_polls + EXTRA,
            "Normal USE copy: {reused} vs {defined_polls}"
        );
    }

    #[test]
    fn reuse_budgets_are_checked_before_anything_is_copied() {
        let side = 60;
        let shape = grid_shape(side, "");
        let mesh = local(&format!("{HEADER}{shape}")).unwrap();
        let (vertices, triangles) = (
            mesh.parts[0].positions_mm.len(),
            mesh.parts[0].triangles.len(),
        );

        let defined = format!("DEF D {shape}");
        let reused = format!("{defined} USE D");
        let base = MeshLimits::local_for_input_len(HEADER.len() + reused.len());
        let cases = [
            (
                MeshLimits {
                    max_vertices: vertices,
                    ..base
                },
                "vertex budget exceeded by scene USE",
            ),
            (
                MeshLimits {
                    max_triangles: triangles,
                    ..base
                },
                "triangle budget exceeded by scene USE",
            ),
            (
                MeshLimits {
                    max_shapes: 1,
                    ..base
                },
                "shape budget exceeded by scene USE",
            ),
        ];
        for (limits, message) in cases {
            assert_refused_before_copy(&defined, &reused, limits, Ceilings::local(), message);
        }

        let coordinate = grid_shape(side, "DEF C ");
        let coordinate_reuse = format!(
            "{coordinate}Shape {{ geometry IndexedFaceSet {{ coord USE C coordIndex [0, 1, {side}, -1] }} }}"
        );
        let limits = MeshLimits {
            max_vertices: vertices,
            ..MeshLimits::local_for_input_len(HEADER.len() + coordinate_reuse.len())
        };
        assert_refused_before_copy(
            &coordinate,
            &coordinate_reuse,
            limits,
            Ceilings::local(),
            "vertex budget exceeded by Coordinate USE",
        );

        let vectors = "0 0 1,\n".repeat(1_000);
        let triangle = |normal: &str| {
            format!(
                "Shape {{ geometry IndexedFaceSet {{ coord Coordinate {{ point [0 0 0, 1 0 0, 0 1 0] }} coordIndex [0, 1, 2, -1] normal {normal} }} }}\n"
            )
        };
        let normal_def = triangle(&format!("DEF N Normal {{ vector [{vectors}] }}"));
        let normal_reuse = format!("{normal_def}{}", triangle("USE N"));
        assert_refused_before_copy(
            &normal_def,
            &normal_reuse,
            MeshLimits::local_for_input_len(HEADER.len() + normal_reuse.len()),
            Ceilings {
                normal_vectors: 1_000,
                ..Ceilings::local()
            },
            "normal vector budget exceeded by Normal USE",
        );

        // The bounded entry point keeps its limits and diagnostics.
        let bounded = MeshLimits {
            max_vertices: vertices,
            ..MeshLimits::default()
        };
        let bytes = format!("{HEADER}{reused}");
        parse_vrml_mesh(
            format!("{HEADER}{defined}").as_bytes(),
            ModelUnits::Millimetres,
            bounded,
        )
        .expect("definition alone fits the bounded budget");
        let error = parse_vrml_mesh(bytes.as_bytes(), ModelUnits::Millimetres, bounded)
            .unwrap_err()
            .to_string();
        assert!(
            error.contains("vertex budget exceeded by scene USE"),
            "{error}"
        );
    }

    #[test]
    fn normal_generation_allocates_fallibly_and_cancels_at_every_poll() {
        let side = 40usize;
        let mut positions = Vec::new();
        for y in 0..side {
            for x in 0..side {
                positions.push([x as f64, y as f64, 0.0]);
            }
        }
        let mut triangles = Vec::new();
        for y in 0..side - 1 {
            for x in 0..side - 1 {
                let a = (y * side + x) as u32;
                let (b, c) = (a + 1, a + side as u32);
                triangles.push([a, b, c]);
                triangles.push([b, c + 1, c]);
            }
        }
        let flat = vec![[0.0, 0.0, 1.0]; triangles.len()];
        let run = |cancel_after: usize| {
            let polls = Cell::new(0usize);
            let cancel = || {
                polls.set(polls.get() + 1);
                polls.get() > cancel_after
            };
            let result =
                generate_corner_normals(&positions, &triangles, &flat, 1.0, usize::MAX, &cancel);
            (result, polls.get())
        };

        let (result, total) = run(usize::MAX);
        let normals = result.unwrap();
        assert_eq!(normals.len(), triangles.len());
        assert!(normals.iter().flatten().all(|n| *n == [0.0, 0.0, 1.0]));
        assert!(
            total >= 20,
            "only {total} polls for {} triangles",
            triangles.len()
        );
        for allowed in 0..total {
            let error = run(allowed).0.unwrap_err().to_string();
            assert!(error.contains("cancelled"), "{allowed}/{total}: {error}");
        }

        let budget = generate_corner_normals(
            &positions,
            &triangles,
            &flat,
            1.0,
            triangles.len() * 3 - 1,
            &never_cancelled,
        )
        .unwrap_err();
        assert!(budget.to_string().contains("corner budget exceeded"));
    }

    #[test]
    fn copy_helpers_report_allocation_failure_instead_of_aborting() {
        let error = try_vec_with_capacity::<[f64; 3]>(usize::MAX / 8).unwrap_err();
        assert!(error.to_string().contains("allocation failed"));
        let mut poll = CancelPoll::new(&never_cancelled);
        let error = try_filled(usize::MAX / 8, [0.0f64; 3], &mut poll).unwrap_err();
        assert!(error.to_string().contains("allocation failed"));
        let copied = try_clone_slice(&[[1.0f64; 3]; 5], &mut poll).unwrap();
        assert_eq!(copied, vec![[1.0f64; 3]; 5]);
        assert_eq!(try_filled(3, 7u8, &mut poll).unwrap(), vec![7u8; 3]);
        assert!(
            try_clone_slice(&[0u8; 4], &mut CancelPoll::new(&|| true)).is_ok(),
            "short copies finish before the first poll"
        );
        assert!(
            try_clone_slice(&vec![0u8; 4096], &mut CancelPoll::new(&|| true))
                .unwrap_err()
                .to_string()
                .contains("cancelled")
        );
    }

    #[test]
    fn explicit_normal_mapping_is_unchanged_without_copying_faces() {
        let normals = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
        ];
        let [n0, n1, n2, n3] = normals;
        let faces = vec![vec![0u32, 1, 2, 3]];
        let triangles = vec![[0u32, 1, 2], [0, 2, 3]];
        let sources = vec![0usize, 0];
        let map = |per_vertex: bool, indices: Option<&[i64]>| {
            explicit_corner_normals(
                &normals,
                per_vertex,
                indices,
                &faces,
                (&triangles, &sources),
                usize::MAX,
                &never_cancelled,
            )
        };
        assert_eq!(map(true, None).unwrap(), vec![[n0, n1, n2], [n0, n2, n3]]);
        assert_eq!(
            map(true, Some(&[3i64, 2, 1, 0, -1][..])).unwrap(),
            vec![[n3, n2, n1], [n3, n1, n0]]
        );
        assert_eq!(map(false, None).unwrap(), vec![[n0; 3], [n0; 3]]);
        assert_eq!(
            map(false, Some(&[2i64][..])).unwrap(),
            vec![[n2; 3], [n2; 3]]
        );
        let error = map(true, Some(&[3i64, 2, 1, 0, 0][..])).unwrap_err();
        assert!(error.to_string().contains("face markers must match"));
    }
}
