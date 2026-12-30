//! Map source material properties to glTF display materials.

use super::*;

/// Approximate the exponent of the VRML97 Phong highlight with glTF perceptual
/// roughness. VRML defines its exponent as `shininess * 128`; the mapping below
/// is a display-oriented lobe-width approximation, not a physical material fit.
pub(super) fn vrml_shininess_to_roughness(shininess: f64) -> f64 {
    let phong_exponent = shininess.clamp(0.0, 1.0) * 128.0;
    (2.0 / (phong_exponent + 2.0)).sqrt()
}

pub(super) fn projected_vrml_material(
    source: Option<&crate::model_mesh::MeshMaterial>,
    solid: bool,
) -> Value {
    let fallback = crate::model_mesh::MeshMaterial::default();
    let m = source.unwrap_or(&fallback);
    json!({"name":"VRML Phong display projection",
        "pbrMetallicRoughness":{"baseColorFactor":[m.diffuse_color[0],m.diffuse_color[1],m.diffuse_color[2],1.0-m.transparency],
            "metallicFactor":0.0,"roughnessFactor":vrml_shininess_to_roughness(m.shininess)},
        "extensions":{"KHR_materials_specular":{"specularFactor":1.0,"specularColorFactor":m.specular_color}},
        "emissiveFactor":m.emissive_color,
        "alphaMode":if m.transparency > 0.0 {"BLEND"} else {"OPAQUE"},
        "doubleSided":!solid,
        "extras":{"tokito":{"materialProjection":"diffuse-alpha-emissive plus optional specular color; approximate Phong-exponent-to-perceptual-roughness; not lighting or physical-material equivalence",
            "roughnessProjection":{"source":"VRML97 Material.shininess","sourcePhongExponent":m.shininess*128.0,
                "formula":"sqrt(2 / (sourcePhongExponent + 2))","approximation":"display lobe-width mapping; not a recovered physical roughness"},
            "authoredMaterialPresent":source.is_some(),"sourceVrmlMaterial":{"diffuseColor":m.diffuse_color,
                "specularColor":m.specular_color,"emissiveColor":m.emissive_color,"ambientIntensity":m.ambient_intensity,
                "shininess":m.shininess,"transparency":m.transparency},"sourceSolid":solid}}})
}

pub(super) fn projected_source_material(
    source: Option<&crate::model_mesh::MeshMaterial>,
    solid: bool,
    source_format: &str,
) -> Value {
    if source_format != "step" {
        return projected_vrml_material(source, solid);
    }
    let fallback = crate::model_mesh::MeshMaterial::default();
    let material = source.unwrap_or(&fallback);
    json!({
        "name": "STEP source-color display projection",
        "pbrMetallicRoughness": {
            "baseColorFactor": [material.diffuse_color[0], material.diffuse_color[1], material.diffuse_color[2], 1.0-material.transparency],
            "metallicFactor": 0.0,
            "roughnessFactor": 0.72
        },
        "alphaMode": if material.transparency > 0.0 { "BLEND" } else { "OPAQUE" },
        "doubleSided": !solid,
        "extras": { "tokito": {
            "sourceFormat": "STEP",
            "materialProjection": "source RGB/alpha with neutral display roughness; not recovered physical material properties",
            "authoredSourceColorPresent": source.is_some(),
            "sourceRgb": material.diffuse_color,
            "sourceAlpha": 1.0-material.transparency,
            "sourceSolid": solid
        }}
    })
}
