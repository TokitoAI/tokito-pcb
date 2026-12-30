//! Encode assembled glTF nodes, buffer views and GLB container lengths.

use super::materials::{projected_source_material, projected_vrml_material};
use super::*;

pub(super) fn gltf_document(
    mesh: &Mesh,
    report: &GlbCoverageReport,
    board: &PhysicalBoardDocument,
    origin: (f64, f64),
) -> Result<Value, EngineError> {
    let count = mesh.positions.len() / 3;
    debug_assert_eq!(mesh.normals.len(), mesh.positions.len());
    let position_bytes = count
        .checked_mul(12)
        .ok_or_else(|| EngineError::new("position buffer length overflow"))?;
    let normal_bytes = count
        .checked_mul(12)
        .ok_or_else(|| EngineError::new("normal buffer length overflow"))?;
    let source = board.source();
    let document = json!({
        "asset": {
            "version": "2.0", "generator": "Tokito PCB",
            "extras": { "tokito": {
                "format": "tokito.board-shell.glb.v0",
                "scope": report.scope,
                "shellGeometryComplete": report.shell_geometry_complete,
                "wholeBoardDigitalTwinComplete": report.whole_board_digital_twin_complete,
                "partialExport": report.partial_export,
                "source": { "format": board.source_format(), "sha256": source.sha256, "formatVersion": source.format_version },
                "coordinateFrame": {
                    "units": "m", "handedness": "right-handed", "upAxis": "Y", "boardPlane": "XZ",
                    "sourceUnits": "mm", "sourceCoordinateFrame": board.frame_label(),
                    "sourceOriginMm": [origin.0, origin.1],
                    "boardTopYMetres": report.thickness_mm * MM_TO_M / 2.0,
                    "boardBottomYMetres": -report.thickness_mm * MM_TO_M / 2.0
                },
                "shellRepresentation":"nominal_thickness_envelope",
                "physicalLayerGeometryComplete":false,
                "tessellation": { "maxCurveChordErrorMm": report.max_curve_chord_error_mm, "outlineJoinToleranceMm": board.outline.join_tolerance_mm,
                    "maxJoinDisplacementMm":board.outline.join_tolerance_mm/2.,"sourceGeometryEdited":false },
                "coverage": {
                    "componentCount": report.component_count,
                    "selectedComponentCount": report.selected_component_count,
                    "sourceComponentCount": report.source_component_count,
                    "filteredComponentCount": report.filtered_component_count,
                    "componentFilter": &report.component_filter,
                    "noDnp": report.no_dnp,
                    "excludedDnpComponentCount": report.excluded_dnp_component_count,
                    "componentModelsEmitted": report.component_models_emitted,
                    "componentModelsUnresolved": report.component_models_unresolved,
                    "modelReferences": report.model_references,
                    "selectedModelReferences": report.selected_model_references,
                    "sourceModelReferences": report.source_model_references,
                    "filteredModelReferences": report.filtered_model_references,
                    "modelReferencesEmitted": report.model_references_emitted,
                    "modelReferencesUnresolved": report.model_references_unresolved,
                    "unresolvedComponentsTotal": report.unresolved_components_total,
                    "unresolvedComponentsTruncated": report.unresolved_components_truncated,
                    "unresolvedComponents": report.unresolved_components.iter().map(|item| json!({
                        "reference": item.reference, "uuid": item.uuid, "sourceKind": item.source_kind,
                        "sourceOrdinal": item.source_ordinal, "sourceIdentity": item.source_identity,
                        "modelPaths": item.model_paths, "modelReferenceCount": item.model_reference_count,
                        "modelReferencesWithoutPath": item.model_references_without_path,
                        "modelPathsTruncated": item.model_paths_truncated,
                    "modelPathsRedacted": item.model_paths_redacted,
                        "reason": item.reason, "noModelReferenceReason": item.no_model_reference_reason
                    })).collect::<Vec<_>>(),
                    "unresolvedModelsTotal": report.unresolved_models_total,
                    "unresolvedModelsTruncated": report.unresolved_models_truncated,
                    "unresolvedModels": report.unresolved_models.iter().map(|item| json!({
                        "componentReference": item.component_reference,
                        "componentUuid": item.component_uuid,
                        "sourceKind": item.source_kind,
                        "sourceOrdinal": item.source_ordinal,
                        "sourceIdentity": item.source_identity,
                        "status": item.status
                    })).collect::<Vec<_>>(),
                    "componentModelCoverageComplete": report.component_models_unresolved == 0 && report.model_references_unresolved == 0
                },
                "mesh": {
                    "polygonizedVertices": report.polygonized_vertices, "triangles": report.triangles,
                    "exactOutlineAreaMm2": report.exact_outline_area_mm2,
                    "polygonizedOutlineAreaMm2": report.polygonized_outline_area_mm2,
                    "triangulatedOutlineAreaMm2": report.triangulated_outline_area_mm2,
                    "thicknessMm": report.thickness_mm, "boundsMetres": { "min": mesh.min, "max": mesh.max }
                }
            }}
        },
        "scene": 0,
        "scenes": [{ "name": "Tokito board shell", "nodes": [0] }],
        "nodes": [{ "name": "Board shell", "mesh": 0 }],
        "meshes": [{ "name": "Board shell", "primitives": [{
            "attributes": { "POSITION": 0, "NORMAL": 1 }, "material": 0, "mode": 4
        }]}],
        "materials": [{ "name": "Board shell", "pbrMetallicRoughness": {
            "baseColorFactor": [0.36, 0.39, 0.43, 1.0], "metallicFactor": 0.0, "roughnessFactor": 0.82
        }, "doubleSided": false }],
        "buffers": [{ "byteLength": mesh.bin.len() }],
        "bufferViews": [
            { "buffer": 0, "byteOffset": 0, "byteLength": position_bytes, "target": 34962 },
            { "buffer": 0, "byteOffset": position_bytes, "byteLength": normal_bytes, "target": 34962 }
        ],
        "accessors": [
            { "bufferView": 0, "byteOffset": 0, "componentType": 5126, "count": count, "type": "VEC3", "min": mesh.min, "max": mesh.max },
            { "bufferView": 1, "byteOffset": 0, "componentType": 5126, "count": count, "type": "VEC3" }
        ]
    });
    Ok(document)
}

pub(super) fn gltf_assembly_document(
    (shell_mask, shell_laminate): (&Mesh, &Mesh),
    components: &[ComponentMesh],
    artwork: &[artwork::Primitive],
    report: &GlbCoverageReport,
    dnp_filter: &DnpFilterCoverage,
    board: &PhysicalBoardDocument,
    origin: (f64, f64),
) -> Result<Value, EngineError> {
    let source = board.source();
    let mut buffer_views = Vec::with_capacity((components.len() + 1) * 2);
    let mut accessors = Vec::with_capacity((components.len() + 1) * 2);
    let mut meshes = Vec::with_capacity(components.len() + 1);
    let mut nodes = Vec::with_capacity(components.len() + 1);
    let mut byte_offset = 0usize;
    let mut materials = vec![
        json!({"name":"Board solder mask","pbrMetallicRoughness":{"baseColorFactor":[0.008,0.085,0.030,1.0],"metallicFactor":0.0,"roughnessFactor":0.42},"extensions":{"KHR_materials_clearcoat":{"clearcoatFactor":0.5,"clearcoatRoughnessFactor":0.25}},"doubleSided":false}),
        json!({"name":"Board FR4 laminate","pbrMetallicRoughness":{"baseColorFactor":[0.72,0.60,0.40,1.0],"metallicFactor":0.0,"roughnessFactor":0.85},"doubleSided":false}),
        projected_vrml_material(None, true),
    ];
    let mut material_indices = BTreeMap::new();
    material_indices.insert(serde_json::to_string(&materials[2]).unwrap(), 2usize);
    append_gltf_shell_mesh(
        shell_mask,
        shell_laminate,
        &mut buffer_views,
        &mut accessors,
        &mut meshes,
        &mut nodes,
        &mut byte_offset,
    )?;
    for item in artwork {
        let material_index = materials.len();
        materials.push(item.material.clone());
        let primitive = append_gltf_primitive(
            &item.mesh,
            material_index,
            None,
            &mut buffer_views,
            &mut accessors,
            &mut byte_offset,
        )?;
        if let Some(primitives) = meshes[0]["primitives"].as_array_mut() {
            primitives.push(primitive);
        }
    }
    let mut by_component = BTreeMap::<usize, Vec<&ComponentMesh>>::new();
    for component in components {
        by_component
            .entry(component.source_ordinal)
            .or_default()
            .push(component);
    }
    let mut scene_nodes = vec![0usize];
    for (source_ordinal, parts) in by_component {
        let first = parts
            .first()
            .ok_or_else(|| EngineError::new("component group unexpectedly has no mesh parts"))?;
        let reference = first
            .reference
            .as_deref()
            .filter(|reference| !reference.is_empty())
            .ok_or_else(|| EngineError::new("assembled component has no unique reference"))?;
        let uuid = first
            .uuid
            .as_deref()
            .filter(|uuid| !uuid.is_empty())
            .ok_or_else(|| EngineError::new("assembled component has no unique UUID"))?;
        if parts.iter().any(|part| {
            part.reference.as_deref() != Some(reference)
                || part.uuid.as_deref() != Some(uuid)
                || part.source_ordinal != source_ordinal
        }) {
            return Err(EngineError::new(
                "component mesh group contains conflicting source identities",
            ));
        }
        let translation_m = first.translation_m;
        if parts.iter().any(|part| part.translation_m != translation_m) {
            return Err(EngineError::new(
                "component mesh parts have conflicting node translations",
            ));
        }
        let mut primitives = Vec::with_capacity(parts.len());
        for component in parts.iter().copied() {
            let material = projected_source_material(
                component.material.as_ref(),
                component.solid,
                &component.source_asset_format,
            );
            let key =
                serde_json::to_string(&material).map_err(|e| EngineError::new(e.to_string()))?;
            let material_index = if let Some(&index) = material_indices.get(&key) {
                index
            } else {
                if materials.len() >= 4096 {
                    return Err(EngineError::new("assembly material budget exceeded"));
                }
                let index = materials.len();
                materials.push(material);
                material_indices.insert(key, index);
                index
            };
            primitives.push(append_gltf_primitive(
                &component.mesh,
                material_index,
                Some(component_primitive_provenance(component)),
                &mut buffer_views,
                &mut accessors,
                &mut byte_offset,
            )?);
        }
        let mesh_index = meshes.len();
        meshes.push(json!({
            "name": format!("Component {reference}"),
            "primitives": primitives
        }));
        let selector_node = nodes.len();
        let mut selector = json!({
            "name": format!("ref:{reference}"),
            "mesh": mesh_index,
            "extras": { "tokito": {
                "selectorContract": "componentNodePrefix+refdes",
                "componentReference": reference,
                "componentUuid": uuid,
                "componentSourceOrdinal": source_ordinal,
                "selectable": true
            }}
        });
        if let Some(translation) = translation_m {
            let quantized = translation.map(|value| value as f32);
            if translation.iter().zip(quantized).any(|(source, output)| {
                !output.is_finite() || (output as f64 - source).abs() > MAX_FLOAT_POSITION_ERROR_M
            }) {
                return Err(EngineError::new(
                    "component node translation exceeds the GLB f32 error budget",
                ));
            }
            selector["translation"] = json!(quantized);
        }
        nodes.push(selector);
        scene_nodes.push(selector_node);
    }
    let bin_len = byte_offset;
    let mut document = json!({
        "asset": {
            "version": "2.0", "generator": "Tokito PCB",
            "extras": { "tokito": {
                "format": "tokito.board-assembly.glb.v0",
                "scope": report.scope,
                "shellGeometryComplete": report.shell_geometry_complete,
                "wholeBoardDigitalTwinComplete": report.whole_board_digital_twin_complete,
                "partialExport": report.partial_export,
                "source": { "format": board.source_format(), "sha256": source.sha256, "formatVersion": source.format_version },
                "coordinateFrame": {
                    "units": "m", "handedness": "right-handed", "upAxis": "Y", "boardPlane": "XZ",
                    "sourceUnits": "mm", "sourceCoordinateFrame": board.frame_label(),
                    "sourceOriginMm": [origin.0, origin.1],
                    "boardTopYMetres": report.thickness_mm * MM_TO_M / 2.0,
                    "boardBottomYMetres": -report.thickness_mm * MM_TO_M / 2.0
                },
                "shellRepresentation":"nominal_thickness_envelope",
                "physicalLayerGeometryComplete":false,
                "tessellation": { "maxCurveChordErrorMm": report.max_curve_chord_error_mm, "outlineJoinToleranceMm":board.outline.join_tolerance_mm, "maxJoinDisplacementMm":board.outline.join_tolerance_mm/2., "sourceGeometryEdited":false },
                "coverage": {
                    "componentCount": report.component_count,
                    "selectedComponentCount": report.selected_component_count,
                    "sourceComponentCount": report.source_component_count,
                    "filteredComponentCount": report.filtered_component_count,
                    "componentFilter": &report.component_filter,
                    "noDnp": report.no_dnp,
                    "excludedDnpComponentCount": report.excluded_dnp_component_count,
                    "componentModelsEmitted": report.component_models_emitted,
                    "componentModelsUnresolved": report.component_models_unresolved,
                    "modelReferences": report.model_references,
                    "selectedModelReferences": report.selected_model_references,
                    "sourceModelReferences": report.source_model_references,
                    "filteredModelReferences": report.filtered_model_references,
                    "modelReferencesEmitted": report.model_references_emitted,
                    "modelReferencesUnresolved": report.model_references_unresolved,
                    "unresolvedComponentsTotal": report.unresolved_components_total,
                    "unresolvedComponentsTruncated": report.unresolved_components_truncated,
                    "unresolvedModelsTotal": report.unresolved_models_total,
                    "unresolvedModelsTruncated": report.unresolved_models_truncated,
                    "unresolvedModels": report.unresolved_models.iter().map(|item| json!({
                        "componentReference": item.component_reference,
                        "componentUuid": item.component_uuid,
                        "sourceKind": item.source_kind,
                        "sourceOrdinal": item.source_ordinal,
                        "sourceIdentity": item.source_identity,
                        "status": item.status
                    })).collect::<Vec<_>>(),
                    "componentModelCoverageComplete": report.component_models_unresolved == 0 && report.model_references_unresolved == 0
                }
            }}
        },
        "scene": 0,
        "extensionsUsed": ["KHR_materials_specular", "KHR_materials_clearcoat"],
        "scenes": [{ "name": "Tokito board assembly", "nodes": scene_nodes }],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "buffers": [{ "byteLength": bin_len }],
        "bufferViews": buffer_views,
        "accessors": accessors
    });
    if dnp_filter.applied {
        document["asset"]["extras"]["tokito"]["coverage"]["componentsIncluded"] =
            json!(report.selected_component_count);
        document["asset"]["extras"]["tokito"]["coverage"]["dnpFilter"] = json!({
            "enabled": true,
            "componentsExcluded": dnp_filter.components_excluded,
            "modelReferencesExcluded": dnp_filter.model_references_excluded
        });
    }
    if let Some(filter) = &report.unspecified_filter {
        document["asset"]["extras"]["tokito"]["coverage"]["unspecifiedFilter"] = filter.as_json();
    }
    Ok(document)
}

fn component_primitive_provenance(component: &ComponentMesh) -> Value {
    let mut value = json!({ "tokito": {
        "componentReference": component.reference,
        "componentUuid": component.uuid,
        "componentSourceOrdinal": component.source_ordinal,
        "sourceAssetSha256": component.source_asset_sha256,
        "partOrdinal": component.part_ordinal,
        "selectable": false
    }});
    // Keep the established VRML assembly bytes stable. Additional format and
    // qualification metadata is emitted for the newer assignment path only.
    if component.source_asset_format != "wrl" {
        value["tokito"]["sourceAssetFormat"] = json!(component.source_asset_format);
        value["tokito"]["geometryDiagnostics"] = json!(component.geometry_diagnostics);
    }
    if component.translation_m.is_some() {
        value["tokito"]["meshCoordinateFrame"] = json!("component_local_glb_metres");
    }
    if component.step_precision_dropped_triangle_count > 0 {
        value["tokito"]["stepPrecisionDroppedTriangleCount"] =
            json!(component.step_precision_dropped_triangle_count);
    }
    if let Some((manifest, index)) = &component.assignment_origin {
        value["tokito"]["manifestSha256"] = json!(manifest);
        value["tokito"]["manifestEntryIndex"] = json!(index);
        value["tokito"]["modelOrigin"] = json!("explicit_assignment");
    } else {
        value["tokito"]["modelSourceOrdinal"] = json!(component.model_source_ordinal);
    }
    value
}

fn append_gltf_shell_mesh(
    mask: &Mesh,
    laminate: &Mesh,
    buffer_views: &mut Vec<Value>,
    accessors: &mut Vec<Value>,
    meshes: &mut Vec<Value>,
    nodes: &mut Vec<Value>,
    byte_offset: &mut usize,
) -> Result<(), EngineError> {
    // Material index 0 is the solder mask and 1 the FR4 laminate. The shell
    // keeps a single mesh and node, so selectors, transforms and scene
    // membership are unchanged while the exterior splits into two primitives.
    let mask_primitive =
        append_gltf_primitive(mask, 0, None, buffer_views, accessors, byte_offset)?;
    let laminate_primitive =
        append_gltf_primitive(laminate, 1, None, buffer_views, accessors, byte_offset)?;
    let mesh_index = meshes.len();
    meshes.push(json!({
        "name": "Board shell",
        "primitives": [mask_primitive, laminate_primitive]
    }));
    nodes.push(json!({ "name": "Board shell", "mesh": mesh_index }));
    Ok(())
}

fn append_gltf_primitive(
    mesh: &Mesh,
    material: usize,
    extras: Option<Value>,
    buffer_views: &mut Vec<Value>,
    accessors: &mut Vec<Value>,
    byte_offset: &mut usize,
) -> Result<Value, EngineError> {
    if mesh.positions.is_empty()
        || mesh.positions.len() != mesh.normals.len()
        || !mesh.positions.len().is_multiple_of(9)
    {
        return Err(EngineError::new(
            "GLB primitive has invalid triangle geometry",
        ));
    }
    let count = mesh.positions.len() / 3;
    let position_bytes = count
        .checked_mul(12)
        .ok_or_else(|| EngineError::new("position buffer length overflow"))?;
    let normal_bytes = count
        .checked_mul(12)
        .ok_or_else(|| EngineError::new("normal buffer length overflow"))?;
    let position_view = buffer_views.len();
    buffer_views.push(json!({
        "buffer": 0, "byteOffset": *byte_offset, "byteLength": position_bytes, "target": 34962
    }));
    *byte_offset = byte_offset
        .checked_add(position_bytes)
        .ok_or_else(|| EngineError::new("GLB buffer offset overflow"))?;
    let normal_view = buffer_views.len();
    buffer_views.push(json!({
        "buffer": 0, "byteOffset": *byte_offset, "byteLength": normal_bytes, "target": 34962
    }));
    *byte_offset = byte_offset
        .checked_add(normal_bytes)
        .ok_or_else(|| EngineError::new("GLB buffer offset overflow"))?;
    let position_accessor = accessors.len();
    accessors.push(json!({
        "bufferView": position_view, "byteOffset": 0, "componentType": 5126,
        "count": count, "type": "VEC3", "min": mesh.min, "max": mesh.max
    }));
    let normal_accessor = accessors.len();
    accessors.push(json!({
        "bufferView": normal_view, "byteOffset": 0, "componentType": 5126,
        "count": count, "type": "VEC3"
    }));
    let mut primitive = json!({
        "attributes": { "POSITION": position_accessor, "NORMAL": normal_accessor },
        "material": material,
        "mode": 4
    });
    if let Some(extras) = extras {
        primitive["extras"] = extras;
    }
    Ok(primitive)
}

pub(super) fn combined_bin(
    shell_mask: &Mesh,
    shell_laminate: &Mesh,
    components: &[ComponentMesh],
    artwork: &[artwork::Primitive],
) -> Result<Vec<u8>, EngineError> {
    let meshes = std::iter::once(shell_mask)
        .chain(std::iter::once(shell_laminate))
        .chain(artwork.iter().map(|item| &item.mesh))
        .chain(components.iter().map(|component| &component.mesh));
    let capacity = meshes.clone().try_fold(0usize, |total, mesh| {
        total
            .checked_add(mesh.bin.len())
            .ok_or_else(|| EngineError::new("GLB buffer length overflow"))
    })?;
    let mut bin = Vec::with_capacity(capacity);
    for mesh in meshes {
        bin.extend_from_slice(&mesh.bin);
    }
    Ok(bin)
}

pub(super) fn container_len(json_len: usize, bin_len: usize) -> Result<u32, EngineError> {
    let pad = |n: usize| n.checked_add(3).map(|value| value & !3);
    let json = pad(json_len).ok_or_else(|| EngineError::new("JSON chunk length overflow"))?;
    let bin = pad(bin_len).ok_or_else(|| EngineError::new("BIN chunk length overflow"))?;
    let _ = u32::try_from(json)
        .map_err(|_| EngineError::new("GLB JSON chunk exceeds 4 GiB format limit"))?;
    let _ = u32::try_from(bin)
        .map_err(|_| EngineError::new("GLB BIN chunk exceeds 4 GiB format limit"))?;
    let total = 28usize
        .checked_add(json)
        .and_then(|n| n.checked_add(bin))
        .ok_or_else(|| EngineError::new("GLB total length overflow"))?;
    u32::try_from(total).map_err(|_| EngineError::new("GLB container exceeds 4 GiB format limit"))
}
