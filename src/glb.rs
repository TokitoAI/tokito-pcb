//! Pure-Rust GLB export for validated board shells and supported local models.
//! Source: KiCad board files use mm and a saved Y-down frame. Output is metres,
//! right-handed, Y-up, with the board plane in XZ and its slab centered at Y=0.
//! GLB container alignment follows Khronos glTF 2.0:
//! <https://github.com/KhronosGroup/glTF/blob/main/specification/2.0/Specification.adoc>
//! General VRML and glTF/GLB component imports remain unsupported. STEP is
//! supported for native assets and explicitly assigned mesh candidates. Neither
//! export scope claims a complete digital twin or verified phone import.

use super::model_assembly::{
    ModelAssembly, ModelAssemblyFilter, assemble_supported_vrml_models_for_components,
};
use super::model_resolver::ModelResolver;

use super::{EngineError, PhysicalBoardDocument};
use gltf::binary::{Glb, Header};
use serde_json::{Value, json};
use std::borrow::Cow;
use std::collections::BTreeMap;
#[cfg(test)]
use std::f64::consts::{PI, TAU};
use tokito_pcb_io::board_shell::{
    MAX_CHORD_ERROR_MM, MAX_FLOAT_POSITION_ERROR_M, Mesh, cross3, distance3, extrude_shell,
    polygonize_outline, sub3, triangulate,
};
#[cfg(test)]
use tokito_pcb_io::board_shell::{contour_area_error_bound, curve_chord_area_loss, curve_segments};

mod artwork;
mod encoding;
mod materials;

use encoding::{combined_bin, container_len, gltf_assembly_document, gltf_document};

const MM_TO_M: f64 = 0.001;
const GLB_REPORT_VERSION: &str = "1.2.0";
const MAX_THICKNESS_MM: f64 = 1_000.0;

const MAX_COVERAGE_COMPONENTS: usize = 500;
const MAX_COVERAGE_MODELS: usize = 2_048;
const MAX_MODEL_PATHS_PER_COMPONENT: usize = 16;
const MAX_MODEL_PATH_CHARS: usize = 256;

#[derive(Clone, Debug)]
pub struct GlbExport {
    pub bytes: Vec<u8>,
    pub report: GlbCoverageReport,
}

/// Source-model filter evidence on the additive model-assembly API.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DnpFilterCoverage {
    pub applied: bool,
    pub components_excluded: usize,
    pub model_references_excluded: usize,
}

/// Intentional native footprint-type exclusions. These counts may overlap DNP
/// exclusions; the ordinary selected/filtered counters describe their union.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FootprintTypeFilterCoverage {
    pub components_excluded: usize,
    pub model_references_excluded: usize,
    pub overlap_with_dnp_components: usize,
}

impl FootprintTypeFilterCoverage {
    fn as_json(&self) -> Value {
        json!({
            "enabled": true,
            "componentsExcluded": self.components_excluded,
            "modelReferencesExcluded": self.model_references_excluded,
            "overlapWithDnpComponents": self.overlap_with_dnp_components
        })
    }
}

/// Model assembly output with variant-specific exclusion metadata.
#[derive(Clone, Debug)]
pub struct GlbModelExport {
    pub bytes: Vec<u8>,
    pub report: GlbCoverageReport,
    pub dnp_filter: DnpFilterCoverage,
}

impl GlbModelExport {
    /// Stable JSON receipt with intentional DNP exclusions when requested.
    pub fn report_json(&self) -> String {
        let mut value: Value = serde_json::from_str(&self.report.report_json())
            .expect("serialized GLB coverage report is valid JSON");
        if self.dnp_filter.applied {
            value["coverage"]["componentsIncluded"] = json!(self.report.selected_component_count);
            value["coverage"]["dnpFilter"] = json!({
                "enabled": true,
                "componentsExcluded": self.dnp_filter.components_excluded,
                "modelReferencesExcluded": self.dnp_filter.model_references_excluded
            });
        }
        format!(
            "{}\n",
            serde_json::to_string_pretty(&value).expect("finite GLB coverage report")
        )
    }
}

/// Explicit assigned-body export; assignments do not certify engineering fit.
#[derive(Clone, Debug)]
pub struct AssignedGlbExport {
    pub bytes: Vec<u8>,
    pub report: Value,
}

#[derive(Clone, Debug, PartialEq)]
pub struct GlbCoverageReport {
    pub scope: &'static str,
    pub shell_geometry_complete: bool,
    pub whole_board_digital_twin_complete: bool,
    pub partial_export: bool,
    /// Total source-board component population; retained for compatibility.
    pub component_count: usize,
    /// Components admitted by the active model filters.
    pub selected_component_count: usize,
    pub source_component_count: usize,
    pub filtered_component_count: usize,
    pub component_filter: Option<Vec<String>>,
    pub no_dnp: bool,
    pub excluded_dnp_component_count: usize,
    /// Present only when the caller explicitly enabled native type filtering.
    pub unspecified_filter: Option<FootprintTypeFilterCoverage>,
    pub component_models_emitted: usize,
    pub component_models_unresolved: usize,
    pub model_references: usize,
    /// Model references remaining after component/DNP selection.
    pub selected_model_references: usize,
    pub source_model_references: usize,
    pub filtered_model_references: usize,
    pub model_references_emitted: usize,
    pub model_references_unresolved: usize,
    pub polygonized_vertices: usize,
    pub triangles: usize,
    pub exact_outline_area_mm2: f64,
    pub polygonized_outline_area_mm2: f64,
    pub triangulated_outline_area_mm2: f64,
    pub thickness_mm: f64,
    pub max_curve_chord_error_mm: f64,
    pub outline_chaining_tolerance_mm: f64,
    pub unresolved_components: Vec<UnresolvedComponentCoverage>,
    pub unresolved_components_total: usize,
    pub unresolved_components_truncated: bool,
    pub unresolved_models: Vec<UnresolvedModelCoverage>,
    pub unresolved_models_total: usize,
    pub unresolved_models_truncated: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct UnresolvedComponentCoverage {
    pub reference: Option<String>,
    pub uuid: Option<String>,
    pub source_kind: String,
    pub source_ordinal: usize,
    pub source_identity: String,
    pub model_paths: Vec<String>,
    pub model_reference_count: usize,
    pub model_references_without_path: usize,
    pub model_paths_truncated: bool,
    pub model_paths_redacted: bool,
    pub reason: &'static str,
    pub no_model_reference_reason: Option<&'static str>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct UnresolvedModelCoverage {
    pub component_reference: Option<String>,
    pub component_uuid: Option<String>,
    pub source_kind: String,
    pub source_ordinal: usize,
    pub source_identity: String,
    pub status: String,
}

impl GlbCoverageReport {
    /// Stable machine-readable receipt. It omits the local PCB file path but preserves bounded model paths read from the board.
    pub fn report_json(&self) -> String {
        let mut value = json!({
            "reportVersion": GLB_REPORT_VERSION,
            "scope": self.scope,
            "shellGeometryComplete": self.shell_geometry_complete,
            "wholeBoardDigitalTwinComplete": self.whole_board_digital_twin_complete,
            "partialExport": self.partial_export,
            "coverage": {
                "componentCount": self.component_count,
                "selectedComponentCount": self.selected_component_count,
                "sourceComponentCount": self.source_component_count,
                "filteredComponentCount": self.filtered_component_count,
                "componentFilter": &self.component_filter,
                "noDnp": self.no_dnp,
                "excludedDnpComponentCount": self.excluded_dnp_component_count,
                "componentModelsEmitted": self.component_models_emitted,
                "componentModelsUnresolved": self.component_models_unresolved,
                "modelReferences": self.model_references,
                "selectedModelReferences": self.selected_model_references,
                "sourceModelReferences": self.source_model_references,
                "filteredModelReferences": self.filtered_model_references,
                "modelReferencesEmitted": self.model_references_emitted,
                "modelReferencesUnresolved": self.model_references_unresolved,
                "unresolvedComponentsTotal": self.unresolved_components_total,
                "unresolvedComponentsTruncated": self.unresolved_components_truncated,
                "unresolvedComponents": self.unresolved_components.iter().map(|item| json!({
                    "reference": item.reference, "uuid": item.uuid, "sourceKind": item.source_kind,
                    "sourceOrdinal": item.source_ordinal, "sourceIdentity": item.source_identity,
                    "modelPaths": item.model_paths, "modelReferenceCount": item.model_reference_count,
                    "modelReferencesWithoutPath": item.model_references_without_path,
                    "modelPathsTruncated": item.model_paths_truncated,
                    "modelPathsRedacted": item.model_paths_redacted,
                    "reason": item.reason, "noModelReferenceReason": item.no_model_reference_reason
                })).collect::<Vec<_>>(),
                "unresolvedModelsTotal": self.unresolved_models_total,
                "unresolvedModelsTruncated": self.unresolved_models_truncated,
                "unresolvedModels": self.unresolved_models.iter().map(|item| json!({
                    "componentReference": item.component_reference,
                    "componentUuid": item.component_uuid,
                    "sourceKind": item.source_kind,
                    "sourceOrdinal": item.source_ordinal,
                    "sourceIdentity": item.source_identity,
                    "status": item.status
                })).collect::<Vec<_>>()
            },
            "mesh": {
                "polygonizedVertices": self.polygonized_vertices,
                "triangles": self.triangles,
                "exactOutlineAreaMm2": self.exact_outline_area_mm2,
                "polygonizedOutlineAreaMm2": self.polygonized_outline_area_mm2,
                "triangulatedOutlineAreaMm2": self.triangulated_outline_area_mm2,
                "thicknessMm": self.thickness_mm,
                "shellRepresentation": "nominal_thickness_envelope",
                "maxCurveChordErrorMm": self.max_curve_chord_error_mm,
                "outlineChainingToleranceMm": self.outline_chaining_tolerance_mm,
                "maxJoinDisplacementMm":self.outline_chaining_tolerance_mm/2.,
                "sourceGeometryEdited":false
            }
        });
        if let Some(filter) = &self.unspecified_filter {
            value["coverage"]["unspecifiedFilter"] = filter.as_json();
        }
        format!(
            "{}\n",
            serde_json::to_string_pretty(&value).expect("finite GLB coverage report")
        )
    }
}

/// Emits only the physical board shell. Missing component geometry is refused
/// unless the caller explicitly allows a partial export.
pub(crate) fn export_board_shell(
    board: &PhysicalBoardDocument,
    allow_partial: bool,
) -> Result<GlbExport, EngineError> {
    if !board.outline.is_valid() {
        return Err(EngineError::new(
            "GLB shell export requires a valid, closed physical board outline",
        ));
    }
    let thickness = board
        .thickness_mm()
        .filter(|value| value.is_finite() && *value > 0.0 && *value <= MAX_THICKNESS_MM)
        .ok_or_else(|| EngineError::new(
            "GLB shell export requires a finite positive board thickness no greater than 1000 mm",
        ))?;
    let component_count = board.engineering().components.len();
    let model_references = board.engineering().models.len();
    let (unresolved_components, unresolved_components_truncated) =
        unresolved_component_coverage_for(
            board,
            None,
            "component_geometry_not_emitted_by_board_shell_only_export",
        );
    let unresolved_models = unresolved_models_for_shell(board);
    let partial = true;
    if !allow_partial {
        return Err(EngineError::new(format!(
            "board-shell-only GLB is always a partial digital-twin representation and omits {component_count} component model(s) and {model_references} model reference(s); pass allow_partial=true to permit this explicit partial export"
        )));
    }

    let rings = polygonize_outline(&board.outline)?;
    let triangulation = triangulate(&rings, &board.outline)?;
    let mesh = extrude_shell(
        &rings,
        &triangulation.points,
        &triangulation.triangles,
        thickness,
        &board.outline,
    )?;
    let bounds = board
        .outline
        .bounds
        .ok_or_else(|| EngineError::new("validated outline has no bounds"))?;
    let origin = (
        (bounds.min_x + bounds.max_x) / 2.0,
        (bounds.min_y + bounds.max_y) / 2.0,
    );
    let report = GlbCoverageReport {
        scope: "board_shell_only",
        shell_geometry_complete: true,
        whole_board_digital_twin_complete: false,
        partial_export: partial,
        component_count,
        selected_component_count: component_count,
        source_component_count: component_count,
        filtered_component_count: 0,
        component_filter: None,
        no_dnp: false,
        excluded_dnp_component_count: 0,
        unspecified_filter: None,
        component_models_emitted: 0,
        component_models_unresolved: component_count,
        model_references,
        selected_model_references: model_references,
        source_model_references: model_references,
        filtered_model_references: 0,
        model_references_emitted: 0,
        model_references_unresolved: model_references,
        unresolved_components,
        unresolved_components_total: component_count,
        unresolved_components_truncated,
        unresolved_models,
        unresolved_models_total: model_references,
        unresolved_models_truncated: model_references > MAX_COVERAGE_MODELS,
        polygonized_vertices: triangulation.points.len(),
        triangles: mesh.positions.len() / 9,
        exact_outline_area_mm2: triangulation.exact_area_mm2,
        polygonized_outline_area_mm2: triangulation.polygonized_area_mm2,
        triangulated_outline_area_mm2: triangulation.triangle_area_mm2,
        thickness_mm: thickness,
        max_curve_chord_error_mm: MAX_CHORD_ERROR_MM,
        outline_chaining_tolerance_mm: board.outline.join_tolerance_mm,
    };
    let document = gltf_document(&mesh, &report, board, origin)?;
    let json_bytes = serde_json::to_vec(&document)
        .map_err(|error| EngineError::new(format!("cannot serialize GLB JSON: {error}")))?;
    let total_len = container_len(json_bytes.len(), mesh.bin.len())?;
    let glb = Glb {
        header: Header {
            magic: *b"glTF",
            version: 2,
            length: total_len,
        },
        json: Cow::Owned(json_bytes),
        bin: Some(Cow::Owned(mesh.bin)),
    };
    let bytes = glb
        .to_vec()
        .map_err(|error| EngineError::new(format!("cannot encode GLB container: {error}")))?;
    if bytes.len() != total_len as usize {
        return Err(EngineError::new(
            "GLB encoder returned an unexpected container length",
        ));
    }
    gltf::Gltf::from_slice(&bytes).map_err(|error| {
        EngineError::new(format!("generated GLB failed glTF validation: {error}"))
    })?;
    Ok(GlbExport { bytes, report })
}

/// Emit a board shell together with the supported, resolved VRML component
/// meshes. Every output component is a separate glTF node carrying its
/// canonical source identity, so a consumer can select it without parsing a
/// display name. Unhandled source models remain in the coverage report.
pub(crate) fn export_board_assembly(
    board: &PhysicalBoardDocument,
    resolver: &ModelResolver,
    allow_partial: bool,
    filter: &ModelAssemblyFilter,
) -> Result<GlbModelExport, EngineError> {
    if !board.outline.is_valid() {
        return Err(EngineError::new(
            "GLB assembly export requires a valid, closed physical board outline",
        ));
    }
    let thickness = board
        .thickness_mm()
        .filter(|value| value.is_finite() && *value > 0.0 && *value <= MAX_THICKNESS_MM)
        .ok_or_else(|| EngineError::new(
            "GLB assembly export requires a finite positive board thickness no greater than 1000 mm",
        ))?;
    let rings = polygonize_outline(&board.outline)?;
    let triangulation = triangulate(&rings, &board.outline)?;
    let shell = extrude_shell(
        &rings,
        &triangulation.points,
        &triangulation.triangles,
        thickness,
        &board.outline,
    )?;
    // `selection` validates source DNP markers against canonical UUIDs and
    // returns those source ordinals as the authoritative exclusion set.
    let selection = filter.selection(board)?;
    let selected_ordinals = &selection.selected_component_ordinals;
    let assembly =
        assemble_supported_vrml_models_for_components(board, resolver, selected_ordinals);
    let (component_meshes, emitted_components) = component_meshes(&assembly)?;
    let incomplete =
        incomplete_components(board, &assembly, &emitted_components, selected_ordinals);
    let (unresolved_components, unresolved_components_truncated) =
        unresolved_component_coverage_for(
            board,
            Some(&incomplete),
            "component_model_geometry_not_emitted_by_assembly_export",
        );
    let unresolved_models = unresolved_models_for_assembly(board, &assembly);
    let source_model_references = board.engineering().models.len();
    let filtered_model_references = board
        .engineering()
        .models
        .iter()
        .filter(|model| {
            model.source.component_ordinal.is_some_and(|ordinal| {
                board
                    .engineering()
                    .components
                    .iter()
                    .find(|component| component.source.ordinal == ordinal)
                    .is_some_and(|_| !selected_ordinals.contains(&ordinal))
            })
        })
        .count();
    // Unowned/invalid-owner model records stay in selected-scope coverage as
    // unresolved. They are never treated as intentionally filtered away.
    let selected_model_references = source_model_references - filtered_model_references;
    let model_references_emitted = assembly.emitted.len();
    let source_component_count = board.engineering().components.len();
    let component_count = source_component_count;
    let selected_component_count = selected_ordinals.len();
    let filtered_component_count = source_component_count.saturating_sub(selected_component_count);
    let model_references_unresolved =
        selected_model_references.saturating_sub(model_references_emitted);
    let component_models_emitted = emitted_components.len();
    let component_models_unresolved = incomplete.len();
    let partial = component_models_unresolved != 0 || model_references_unresolved != 0;
    if partial && !allow_partial {
        return Err(EngineError::new(format!(
            "assembled GLB has {component_models_unresolved} component(s) and {model_references_unresolved} model reference(s) without supported emitted geometry; pass allow_partial=true to permit this explicit partial export"
        )));
    }
    let bounds = board
        .outline
        .bounds
        .ok_or_else(|| EngineError::new("validated outline has no bounds"))?;
    let origin = (
        (bounds.min_x + bounds.max_x) / 2.0,
        (bounds.min_y + bounds.max_y) / 2.0,
    );
    let report = GlbCoverageReport {
        scope: if component_meshes
            .iter()
            .any(|m| m.source_asset_format == "step")
        {
            if filter.is_active() {
                "board_shell_and_selected_native_models"
            } else {
                "board_shell_and_native_models"
            }
        } else if filter.is_active() {
            "board_shell_and_selected_supported_vrml_models"
        } else {
            "board_shell_and_supported_vrml_models"
        },
        shell_geometry_complete: true,
        // A complete source-model coverage set does not certify artwork,
        // copper, manufacturing, physical fit, or optical registration.
        whole_board_digital_twin_complete: false,
        partial_export: partial,
        component_count,
        selected_component_count,
        source_component_count,
        filtered_component_count,
        component_filter: filter.requested_patterns(),
        no_dnp: filter.excludes_dnp(),
        excluded_dnp_component_count: selection.excluded_dnp_component_count,
        unspecified_filter: filter
            .excludes_unspecified()
            .then(|| FootprintTypeFilterCoverage {
                components_excluded: selection.excluded_unspecified_component_ordinals.len(),
                model_references_excluded: board
                    .engineering()
                    .models
                    .iter()
                    .filter(|model| {
                        model.source.component_ordinal.is_some_and(|ordinal| {
                            selection
                                .excluded_unspecified_component_ordinals
                                .contains(&ordinal)
                        })
                    })
                    .count(),
                overlap_with_dnp_components: selection
                    .excluded_unspecified_component_ordinals
                    .intersection(&selection.excluded_dnp_component_ordinals)
                    .count(),
            }),
        component_models_emitted,
        component_models_unresolved,
        model_references: source_model_references,
        selected_model_references,
        source_model_references,
        filtered_model_references,
        model_references_emitted,
        model_references_unresolved,
        unresolved_components,
        unresolved_components_total: component_models_unresolved,
        unresolved_components_truncated,
        unresolved_models,
        unresolved_models_total: model_references_unresolved,
        unresolved_models_truncated: assembly.diagnostics_truncated
            || model_references_unresolved > MAX_COVERAGE_MODELS,
        polygonized_vertices: triangulation.points.len(),
        triangles: shell.positions.len() / 9,
        exact_outline_area_mm2: triangulation.exact_area_mm2,
        polygonized_outline_area_mm2: triangulation.polygonized_area_mm2,
        triangulated_outline_area_mm2: triangulation.triangle_area_mm2,
        thickness_mm: thickness,
        max_curve_chord_error_mm: MAX_CHORD_ERROR_MM,
        outline_chaining_tolerance_mm: board.outline.join_tolerance_mm,
    };
    let dnp_filter = DnpFilterCoverage {
        applied: filter.excludes_dnp(),
        components_excluded: selection.excluded_dnp_component_count,
        model_references_excluded: board
            .engineering()
            .models
            .iter()
            .filter(|model| {
                model.source.component_ordinal.is_some_and(|ordinal| {
                    selection.excluded_dnp_component_ordinals.contains(&ordinal)
                })
            })
            .count(),
    };
    let artwork = artwork::collect(board, origin, report.thickness_mm)?;
    let (shell_mask, shell_laminate) = split_shell_faces(&shell)?;
    let document = gltf_assembly_document(
        (&shell_mask, &shell_laminate),
        &component_meshes,
        &artwork,
        &report,
        &dnp_filter,
        board,
        origin,
    )?;
    let json_bytes = serde_json::to_vec(&document)
        .map_err(|error| EngineError::new(format!("cannot serialize GLB JSON: {error}")))?;
    let bin = combined_bin(&shell_mask, &shell_laminate, &component_meshes, &artwork)?;
    let total_len = container_len(json_bytes.len(), bin.len())?;
    let glb = Glb {
        header: Header {
            magic: *b"glTF",
            version: 2,
            length: total_len,
        },
        json: Cow::Owned(json_bytes),
        bin: Some(Cow::Owned(bin)),
    };
    let bytes = glb
        .to_vec()
        .map_err(|error| EngineError::new(format!("cannot encode GLB container: {error}")))?;
    gltf::Gltf::from_slice(&bytes).map_err(|error| {
        EngineError::new(format!("generated GLB failed glTF validation: {error}"))
    })?;
    Ok(GlbModelExport {
        bytes,
        report,
        dnp_filter,
    })
}

pub(crate) fn export_assigned_board_assembly(
    board: &PhysicalBoardDocument,
    assignments: &crate::model_assignments::ValidatedModelAssignments,
    allow_partial: bool,
) -> Result<AssignedGlbExport, EngineError> {
    if !allow_partial {
        return Err(EngineError::new(
            "assigned-model export is unqualified and requires explicit allow_partial=true",
        ));
    }
    // Reuse the validated shell metrics, never silently repair invalid contours.
    let mut report = export_board_shell(board, true)?.report;
    let assembly = crate::assigned_assembly::assemble_assigned_models(board, assignments)?;
    let includes_step_candidates = assembly
        .emitted
        .iter()
        .any(|item| item.source_asset_format == "step");
    let mut components = Vec::new();
    let mut emitted = std::collections::BTreeSet::new();
    for item in &assembly.emitted {
        for part in &item.mesh.parts {
            components.push(ComponentMesh {
                mesh: mesh_from_component_part(part)?,
                material: part.material.clone(),
                solid: part.solid,
                reference: item.component_reference.clone(),
                uuid: item.component_uuid.clone(),
                source_ordinal: item.component_source.ordinal,
                source_asset_sha256: item.source_asset_sha256.clone(),
                source_asset_format: item.source_asset_format.clone(),
                translation_m: item.translation_m,
                step_precision_dropped_triangle_count: item.step_precision_dropped_triangle_count,
                geometry_diagnostics: item.mesh.diagnostics.clone(),
                model_source_ordinal: item.manifest_entry_index,
                assignment_origin: Some((
                    assignments.manifest_sha256().to_owned(),
                    item.manifest_entry_index,
                )),
                part_ordinal: part.source_shape_ordinal,
            });
        }
        emitted.insert(item.component_source.ordinal);
    }
    components.sort_by_key(|item| {
        (
            item.source_ordinal,
            item.model_source_ordinal,
            item.part_ordinal,
        )
    });
    let incomplete = board
        .engineering()
        .components
        .iter()
        .filter(|c| !emitted.contains(&c.source.ordinal))
        .map(|c| c.source.ordinal)
        .collect();
    let (unresolved, truncated) = unresolved_component_coverage_for(
        board,
        Some(&incomplete),
        "component_body_not_emitted_by_assignment_export",
    );
    report.scope = if includes_step_candidates {
        "board_shell_and_explicitly_assigned_models"
    } else {
        "board_shell_and_explicitly_assigned_wrl_models"
    };
    report.component_models_emitted = emitted.len();
    report.component_models_unresolved = report.selected_component_count - emitted.len();
    report.unresolved_components = unresolved;
    report.unresolved_components_total = report.component_models_unresolved;
    report.unresolved_components_truncated = truncated;
    // Authored source references were deliberately not attempted in this mode.
    for item in &mut report.unresolved_models {
        item.status = "not_attempted_assignment_only_mode".into();
    }
    let rings = polygonize_outline(&board.outline)?;
    let triangles = triangulate(&rings, &board.outline)?;
    let shell = extrude_shell(
        &rings,
        &triangles.points,
        &triangles.triangles,
        report.thickness_mm,
        &board.outline,
    )?;
    let bounds = board
        .outline
        .bounds
        .ok_or_else(|| EngineError::new("missing outline bounds"))?;
    let origin = (
        (bounds.min_x + bounds.max_x) / 2.0,
        (bounds.min_y + bounds.max_y) / 2.0,
    );
    let artwork = artwork::collect(board, origin, report.thickness_mm)?;
    let (shell_mask, shell_laminate) = split_shell_faces(&shell)?;
    let mut document = gltf_assembly_document(
        (&shell_mask, &shell_laminate),
        &components,
        &artwork,
        &report,
        &DnpFilterCoverage::default(),
        board,
        origin,
    )?;
    document["asset"]["extras"]["tokito"]["format"] =
        json!("tokito.assigned-board-assembly.glb.v1");
    document["asset"]["extras"]["tokito"]["coverage"]["componentModelCoverageComplete"] =
        json!(false);
    document["asset"]["extras"]["tokito"]["assignments"] = assembly.report.clone();
    let json_bytes = serde_json::to_vec(&document)
        .map_err(|error| EngineError::new(format!("cannot encode assignment GLB JSON: {error}")))?;
    let bin = combined_bin(&shell_mask, &shell_laminate, &components, &artwork)?;
    let total_len = container_len(json_bytes.len(), bin.len())?;
    let bytes = Glb {
        header: Header {
            magic: *b"glTF",
            version: 2,
            length: total_len,
        },
        json: Cow::Owned(json_bytes),
        bin: Some(Cow::Owned(bin)),
    }
    .to_vec()
    .map_err(|error| EngineError::new(format!("cannot encode assigned GLB: {error}")))?;
    gltf::Gltf::from_slice(&bytes)
        .map_err(|error| EngineError::new(format!("assigned GLB failed validation: {error}")))?;
    let mut report_json: Value = serde_json::from_str(&report.report_json())
        .map_err(|_| EngineError::new("cannot encode assignment receipt"))?;
    report_json["assignments"] = assembly.report;
    report_json["geometryVerified"] = json!(false);
    report_json["placementVerified"] = json!(false);
    report_json["authoredReferencesAttempted"] = json!(false);
    Ok(AssignedGlbExport {
        bytes,
        report: report_json,
    })
}

#[derive(Clone, Debug)]
struct ComponentMesh {
    mesh: Mesh,
    material: Option<crate::model_mesh::MeshMaterial>,
    solid: bool,
    reference: Option<String>,
    uuid: Option<String>,
    source_ordinal: usize,
    source_asset_sha256: String,
    source_asset_format: String,
    translation_m: Option<[f64; 3]>,
    step_precision_dropped_triangle_count: usize,
    geometry_diagnostics: Vec<String>,
    model_source_ordinal: usize,
    assignment_origin: Option<(String, usize)>,
    part_ordinal: usize,
}

fn component_meshes(
    assembly: &ModelAssembly,
) -> Result<(Vec<ComponentMesh>, std::collections::BTreeSet<usize>), EngineError> {
    let mut result = Vec::new();
    let mut components = std::collections::BTreeSet::new();
    for emitted in &assembly.emitted {
        for part in &emitted.mesh.parts {
            result.push(ComponentMesh {
                mesh: mesh_from_component_part(part)?,
                material: part.material.clone(),
                solid: part.solid,
                reference: emitted.component_reference.clone(),
                uuid: emitted.component_uuid.clone(),
                source_ordinal: emitted.component_source.ordinal,
                source_asset_sha256: emitted.source_asset_sha256.clone(),
                source_asset_format: emitted.source_asset_format.as_str().to_owned(),
                translation_m: None,
                step_precision_dropped_triangle_count: 0,
                geometry_diagnostics: Vec::new(),
                model_source_ordinal: emitted.model_source.ordinal,
                assignment_origin: None,
                part_ordinal: part.source_shape_ordinal,
            });
        }
        components.insert(emitted.component_source.ordinal);
    }
    // The GLB accessors and binary payload must use exactly the same order.
    // Serialization groups by component ordinal; normalize the flat payload
    // list here so combined_bin follows that identical order.
    result.sort_by_key(|item| {
        (
            item.source_ordinal,
            item.model_source_ordinal,
            item.part_ordinal,
        )
    });
    Ok((result, components))
}

fn mesh_from_component_part(
    part: &crate::component_pose::PlacedModelMeshPart,
) -> Result<Mesh, EngineError> {
    if part.corner_normals.len() != part.triangles.len() {
        return Err(EngineError::new(
            "placed component mesh has inconsistent corner normals",
        ));
    }
    let mut positions = Vec::with_capacity(part.triangles.len() * 9);
    let mut normals = Vec::with_capacity(part.triangles.len() * 9);
    for (triangle_index, triangle) in part.triangles.iter().enumerate() {
        let face_normal = part
            .flat_normals
            .get(triangle_index)
            .copied()
            .ok_or_else(|| EngineError::new("placed component mesh has inconsistent normals"))?;
        let point = |index: u32| {
            part.positions_m
                .get(index as usize)
                .copied()
                .ok_or_else(|| EngineError::new("placed component triangle index is out of range"))
        };
        push_face_with_corner_normals(
            &mut positions,
            &mut normals,
            [
                point(triangle[0])?,
                point(triangle[1])?,
                point(triangle[2])?,
            ],
            part.corner_normals[triangle_index],
            face_normal,
        )
        .map_err(|error| {
            EngineError::new(format!(
                "shape {} triangle {triangle_index}: {error}",
                part.source_shape_ordinal
            ))
        })?;
    }
    mesh_from_vectors(positions, normals)
}

fn push_face_with_corner_normals(
    positions: &mut Vec<f32>,
    normals: &mut Vec<f32>,
    points: [[f64; 3]; 3],
    mut corner_normals: [[f64; 3]; 3],
    expected_face_normal: [f64; 3],
) -> Result<(), EngineError> {
    let cross = cross3(sub3(points[1], points[0]), sub3(points[2], points[0]));
    let face_dot = cross
        .iter()
        .zip(expected_face_normal)
        .map(|(left, right)| left * right)
        .sum::<f64>();
    if !face_dot.is_finite() || face_dot <= 0.0 {
        return Err(EngineError::new(
            "mesh contains a degenerate or misoriented face",
        ));
    }
    let mut quantized = [[0.0f64; 3]; 3];
    for (corner, point) in points.iter().enumerate() {
        for axis in 0..3 {
            let value = point[axis] as f32;
            let delta = (value as f64 - point[axis]).abs();
            if !value.is_finite() || delta > MAX_FLOAT_POSITION_ERROR_M {
                return Err(EngineError::new(format!(
                    "f32 position error {delta:.9e} m exceeds {:.9e} m at corner {corner} axis {axis}",
                    MAX_FLOAT_POSITION_ERROR_M
                )));
            }
            quantized[corner][axis] = value as f64;
        }
    }
    let emitted_cross = cross3(
        sub3(quantized[1], quantized[0]),
        sub3(quantized[2], quantized[0]),
    );
    let emitted_dot = emitted_cross
        .iter()
        .zip(expected_face_normal)
        .map(|(left, right)| left * right)
        .sum::<f64>();
    if !emitted_dot.is_finite() || emitted_dot <= 0.0 {
        return Err(EngineError::new(format!(
            "f32 quantization collapsed or inverted a face (source dot {:.9e}, emitted dot {:.9e})",
            face_dot, emitted_dot
        )));
    }
    for normal in &mut corner_normals {
        let length = normal[0].hypot(normal[1]).hypot(normal[2]);
        if !length.is_finite() || length <= 0.0 {
            return Err(EngineError::new("mesh contains an invalid corner normal"));
        }
        *normal = normal.map(|value| value / length);
        if normal
            .iter()
            .any(|value| !value.is_finite() || (*value as f32).is_infinite())
        {
            return Err(EngineError::new(
                "corner normal cannot be represented as f32",
            ));
        }
    }
    for corner_position in &quantized {
        positions.extend(corner_position.iter().map(|value| *value as f32));
    }
    for corner_normal in corner_normals {
        normals.extend(corner_normal.map(|value| value as f32));
    }
    Ok(())
}

fn mesh_from_vectors(positions: Vec<f32>, normals: Vec<f32>) -> Result<Mesh, EngineError> {
    if positions.is_empty()
        || positions.len() != normals.len()
        || !positions.len().is_multiple_of(9)
    {
        return Err(EngineError::new(
            "component mesh has invalid flattened geometry",
        ));
    }
    let mut min = [f32::INFINITY; 3];
    let mut max = [f32::NEG_INFINITY; 3];
    for point in positions.chunks_exact(3) {
        for axis in 0..3 {
            min[axis] = min[axis].min(point[axis]);
            max[axis] = max[axis].max(point[axis]);
        }
    }
    if !min.iter().chain(max.iter()).all(|value| value.is_finite()) {
        return Err(EngineError::new("component mesh bounds are non-finite"));
    }
    let mut bin = Vec::with_capacity(positions.len() * 8);
    for value in positions.iter().chain(&normals) {
        bin.extend_from_slice(&value.to_le_bytes());
    }
    Ok(Mesh {
        positions,
        normals,
        bin,
        min,
        max,
    })
}

/// Partition an extruded board shell into its solder-mask caps (top and bottom
/// faces, normals along ±Y) and its FR4 laminate walls (normals lying in the
/// board XZ plane). The two partitions keep the original per-corner vertex
/// order and winding, so recombining them reproduces the source shell exactly;
/// only the GLB material assignment changes. Each face is classified by its
/// corner normal, which `extrude_shell` writes identically for all three
/// corners of a face.
fn split_shell_faces(shell: &Mesh) -> Result<(Mesh, Mesh), EngineError> {
    if shell.positions.is_empty()
        || shell.positions.len() != shell.normals.len()
        || !shell.positions.len().is_multiple_of(9)
    {
        return Err(EngineError::new(
            "board shell has invalid flattened geometry",
        ));
    }
    let mut mask_positions = Vec::with_capacity(shell.positions.len());
    let mut mask_normals = Vec::with_capacity(shell.normals.len());
    let mut laminate_positions = Vec::with_capacity(shell.positions.len());
    let mut laminate_normals = Vec::with_capacity(shell.normals.len());
    for (face_positions, face_normals) in shell
        .positions
        .chunks_exact(9)
        .zip(shell.normals.chunks_exact(9))
    {
        // The second normal component is ±1 for a cap face and 0 for a wall.
        let cap = face_normals[1] != 0.0;
        if cap {
            mask_positions.extend_from_slice(face_positions);
            mask_normals.extend_from_slice(face_normals);
        } else {
            laminate_positions.extend_from_slice(face_positions);
            laminate_normals.extend_from_slice(face_normals);
        }
    }
    if mask_positions.is_empty() || laminate_positions.is_empty() {
        return Err(EngineError::new(
            "board shell split requires both solder-mask caps and FR4 laminate walls",
        ));
    }
    let mask = mesh_from_vectors(mask_positions, mask_normals)?;
    let laminate = mesh_from_vectors(laminate_positions, laminate_normals)?;
    Ok((mask, laminate))
}

fn incomplete_components(
    board: &PhysicalBoardDocument,
    assembly: &ModelAssembly,
    emitted: &std::collections::BTreeSet<usize>,
    selected_ordinals: &std::collections::BTreeSet<usize>,
) -> std::collections::BTreeSet<usize> {
    board
        .engineering()
        .components
        .iter()
        .filter(|component| {
            selected_ordinals.contains(&component.source.ordinal)
                && (!emitted.contains(&component.source.ordinal)
                    || assembly
                        .incomplete_component_ordinals
                        .contains(&component.source.ordinal))
        })
        .map(|component| component.source.ordinal)
        .collect()
}

fn unresolved_component_coverage_for(
    board: &PhysicalBoardDocument,
    only_ordinals: Option<&std::collections::BTreeSet<usize>>,
    reason: &'static str,
) -> (Vec<UnresolvedComponentCoverage>, bool) {
    let engineering = board.engineering();
    let mut by_owner = BTreeMap::<usize, Vec<&super::document::ModelReference>>::new();
    for model in &engineering.models {
        if let Some(owner) = model.source.component_ordinal {
            by_owner.entry(owner).or_default().push(model);
        }
    }
    let mut items = Vec::with_capacity(engineering.components.len().min(MAX_COVERAGE_COMPONENTS));
    for component in engineering
        .components
        .iter()
        .filter(|component| {
            only_ordinals.is_none_or(|ordinals| ordinals.contains(&component.source.ordinal))
        })
        .take(MAX_COVERAGE_COMPONENTS)
    {
        let models = by_owner
            .get(&component.source.ordinal)
            .map(Vec::as_slice)
            .unwrap_or(&[]);
        let mut model_paths = Vec::new();
        let mut model_references_without_path = 0usize;
        let mut model_paths_truncated = false;
        let mut model_paths_redacted = false;
        for model in models {
            let Some(path) = model.path.as_deref() else {
                model_references_without_path += 1;
                continue;
            };
            if model_paths.len() >= MAX_MODEL_PATHS_PER_COMPONENT {
                model_paths_truncated = true;
                continue;
            }
            let (display_path, redacted) = report_model_path(path);
            model_paths_redacted |= redacted;
            let chars: Vec<char> = display_path
                .chars()
                .take(MAX_MODEL_PATH_CHARS + 1)
                .collect();
            if chars.len() > MAX_MODEL_PATH_CHARS {
                model_paths_truncated = true;
            }
            model_paths.push(chars.into_iter().take(MAX_MODEL_PATH_CHARS).collect());
        }
        let model_reference_count = models.len();
        items.push(UnresolvedComponentCoverage {
            reference: component.reference.clone(),
            uuid: component.source.source_uuid.as_deref().map(str::to_owned),
            source_kind: component.source.kind.clone(),
            source_ordinal: component.source.ordinal,
            source_identity: format!("{}#{}", component.source.kind, component.source.ordinal),
            model_paths,
            model_reference_count,
            model_references_without_path,
            model_paths_truncated,
            model_paths_redacted,
            reason,
            no_model_reference_reason: (model_reference_count == 0)
                .then_some("no_source_model_reference_in_imported_data"),
        });
    }
    (
        items,
        only_ordinals.map_or(engineering.components.len(), |ordinals| ordinals.len())
            > MAX_COVERAGE_COMPONENTS,
    )
}

fn unresolved_models_for_shell(board: &PhysicalBoardDocument) -> Vec<UnresolvedModelCoverage> {
    board
        .engineering()
        .models
        .iter()
        .take(MAX_COVERAGE_MODELS)
        .map(|model| {
            unresolved_model_coverage(board, &model.source, None, "not_attempted_board_shell_only")
        })
        .collect()
}

fn unresolved_models_for_assembly(
    board: &PhysicalBoardDocument,
    assembly: &ModelAssembly,
) -> Vec<UnresolvedModelCoverage> {
    assembly
        .diagnostics
        .iter()
        .take(MAX_COVERAGE_MODELS)
        .map(|diagnostic| {
            unresolved_model_coverage(
                board,
                &diagnostic.model_source,
                diagnostic.component_source.as_ref(),
                diagnostic.status.as_str(),
            )
        })
        .collect()
}

fn unresolved_model_coverage(
    board: &PhysicalBoardDocument,
    source: &super::document::SourceLocator,
    component_source: Option<&super::document::SourceLocator>,
    status: &str,
) -> UnresolvedModelCoverage {
    let component = component_source.and_then(|source| {
        board
            .engineering()
            .components
            .iter()
            .find(|component| component.source.ordinal == source.ordinal)
    });
    UnresolvedModelCoverage {
        component_reference: component.and_then(|item| item.reference.clone()),
        component_uuid: component
            .and_then(|item| item.source.source_uuid.as_deref().map(str::to_owned)),
        source_kind: source.kind.clone(),
        source_ordinal: source.ordinal,
        source_identity: format!("{}#{}", source.kind, source.ordinal),
        status: status.to_owned(),
    }
}

fn report_model_path(path: &str) -> (String, bool) {
    let path_object = std::path::Path::new(path);
    let looks_like_absolute_root = path.starts_with('/') || path.starts_with('\\');
    let looks_like_windows_absolute = path.starts_with("\\\\")
        || path.starts_with("//")
        || path.as_bytes().get(1) == Some(&b':')
            && path
                .as_bytes()
                .get(2)
                .is_some_and(|separator| *separator == b'\\' || *separator == b'/');
    if !path_object.is_absolute() && !looks_like_absolute_root && !looks_like_windows_absolute {
        return (path.to_owned(), false);
    }
    let basename = path
        .rsplit(['\\', '/'])
        .find(|part| !part.is_empty())
        .unwrap_or("<unknown>");
    (format!("<absolute path redacted; file: {basename}>"), true)
}

/// Check the actual GLB conversion before assembly retains a component. A failed
/// model is withheld as a whole; no face is dropped or repaired silently.
pub(crate) fn validate_component_mesh_for_glb(
    mesh: &crate::component_pose::PlacedModelMesh,
) -> Result<(), EngineError> {
    for part in &mesh.parts {
        mesh_from_component_part(part)?;
    }
    Ok(())
}

/// Drop only STEP tessellation faces that become degenerate in GLB float32
/// after component-local vertices and node translation are quantized and
/// composed. Only faces whose minimum altitude is at most twice the declared
/// per-axis position-error budget may be omitted; larger collapsed faces fail
/// closed. The caller records the returned count in export provenance.
pub(crate) fn filter_step_faces_below_glb_precision(
    mesh: &mut crate::component_pose::PlacedModelMesh,
    node_translation_m: [f64; 3],
) -> Result<usize, EngineError> {
    let node_translation_f32 = node_translation_m.map(|value| value as f32);
    for axis in 0..3 {
        let source = node_translation_m[axis];
        let emitted = node_translation_f32[axis];
        let error = (emitted as f64 - source).abs();
        if !source.is_finite() || !emitted.is_finite() || error > MAX_FLOAT_POSITION_ERROR_M {
            return Err(EngineError::new(format!(
                "STEP node translation error {error:.9e} m exceeds the GLB f32 budget on axis {axis}"
            )));
        }
    }
    let mut dropped_total = 0usize;
    for part in &mut mesh.parts {
        if part.corner_normals.len() != part.triangles.len()
            || part.flat_normals.len() != part.triangles.len()
        {
            return Err(EngineError::new(
                "STEP mesh has inconsistent per-triangle normal data",
            ));
        }
        let mut triangles = Vec::with_capacity(part.triangles.len());
        let mut flat_normals = Vec::with_capacity(part.flat_normals.len());
        let mut corner_normals = Vec::with_capacity(part.corner_normals.len());
        for (triangle_index, triangle) in part.triangles.iter().copied().enumerate() {
            let point = |index: u32| {
                part.positions_m
                    .get(index as usize)
                    .copied()
                    .ok_or_else(|| {
                        EngineError::new("STEP mesh triangle index is outside its vertex array")
                    })
            };
            let points = [
                point(triangle[0])?,
                point(triangle[1])?,
                point(triangle[2])?,
            ];
            let source_cross = cross3(sub3(points[1], points[0]), sub3(points[2], points[0]));
            let expected = part.flat_normals[triangle_index];
            let source_dot = source_cross
                .iter()
                .zip(expected)
                .map(|(left, right)| left * right)
                .sum::<f64>();
            if !source_dot.is_finite() || source_dot <= 0.0 {
                return Err(EngineError::new(format!(
                    "STEP shape {} triangle {triangle_index} is degenerate or misoriented before GLB quantization",
                    part.source_shape_ordinal
                )));
            }
            let mut quantized_world = [[0.0f64; 3]; 3];
            for (corner, point) in points.iter().enumerate() {
                for axis in 0..3 {
                    let value = point[axis] as f32;
                    let delta = (value as f64 - point[axis]).abs();
                    if !value.is_finite() || delta > MAX_FLOAT_POSITION_ERROR_M {
                        return Err(EngineError::new(format!(
                            "STEP shape {} triangle {triangle_index} f32 position error {delta:.9e} m exceeds the GLB budget",
                            part.source_shape_ordinal
                        )));
                    }
                    let world_emitted = value + node_translation_f32[axis];
                    quantized_world[corner][axis] = world_emitted as f64;
                    let world_source = point[axis] + node_translation_m[axis];
                    let world_error = (world_emitted as f64 - world_source).abs();
                    if !world_error.is_finite() || world_error > MAX_FLOAT_POSITION_ERROR_M {
                        return Err(EngineError::new(format!(
                            "STEP composed world-space f32 error {world_error:.9e} m exceeds {:.9e} m at triangle {triangle_index} corner {corner} axis {axis}",
                            MAX_FLOAT_POSITION_ERROR_M
                        )));
                    }
                }
            }
            let quantized_cross = cross3(
                sub3(quantized_world[1], quantized_world[0]),
                sub3(quantized_world[2], quantized_world[0]),
            );
            let quantized_dot = quantized_cross
                .iter()
                .zip(expected)
                .map(|(left, right)| left * right)
                .sum::<f64>();
            if !quantized_dot.is_finite() || quantized_dot <= 0.0 {
                let edge_lengths = [
                    distance3(points[0], points[1]),
                    distance3(points[1], points[2]),
                    distance3(points[2], points[0]),
                ];
                let longest_edge = edge_lengths.into_iter().fold(0.0, f64::max);
                let cross_length = source_cross
                    .iter()
                    .map(|value| value * value)
                    .sum::<f64>()
                    .sqrt();
                let minimum_altitude = cross_length / longest_edge;
                if !minimum_altitude.is_finite()
                    || minimum_altitude > 2.0 * MAX_FLOAT_POSITION_ERROR_M
                {
                    return Err(EngineError::new(format!(
                        "STEP shape {} triangle {triangle_index} collapses in GLB float32 but its minimum altitude {minimum_altitude:.9e} m exceeds the bounded omission threshold",
                        part.source_shape_ordinal
                    )));
                }
                dropped_total = dropped_total
                    .checked_add(1)
                    .ok_or_else(|| EngineError::new("STEP dropped-face counter overflow"))?;
                continue;
            }
            triangles.push(triangle);
            flat_normals.push(expected);
            corner_normals.push(part.corner_normals[triangle_index]);
        }
        if triangles.is_empty() {
            return Err(EngineError::new(format!(
                "STEP shape {} has no faces representable in GLB float32",
                part.source_shape_ordinal
            )));
        }
        part.triangles = triangles;
        part.flat_normals = flat_normals;
        part.corner_normals = corner_normals;
    }
    Ok(dropped_total)
}

#[cfg(test)]
mod tests;
