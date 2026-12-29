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
    for input in [board, disk] {
        let scene = input
            .export_glb_with_models(&resolver, GlbExportOptions::default())
            .unwrap();
        assert_eq!(scene.report.component_models_emitted, 8);
        assert!(!scene.report.partial_export);
        let glb = gltf::Gltf::from_slice(&scene.bytes).unwrap();
        assert!(glb.meshes().count() >= 9);
    }
}
