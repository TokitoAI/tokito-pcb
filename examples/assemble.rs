//! Export the supplied example to a new GLB file with no application runtime.
use std::{io::Write, path::Path};
use tokito_pcb::{
    GlbExportOptions, load_board,
    model_resolver::{ModelResolver, ModelResolverConfig},
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/blink");
    let board = load_board(root.join("blink.kicad_pcb"))?;
    let mut config = ModelResolverConfig::new(&root);
    config.library_roots.push(root.join("models"));
    let resolver = ModelResolver::new(config)?;
    let scene = board.export_glb_with_models(&resolver, GlbExportOptions::default())?;
    std::fs::File::create_new("blink.glb")?.write_all(&scene.bytes)?;
    println!(
        "Wrote blink.glb with {} component models",
        scene.report.component_models_emitted
    );
    Ok(())
}
