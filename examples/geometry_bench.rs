//! One JSON sample per process. Run via scripts/geometry-bench.sh.
use std::{env, error::Error, fmt::Write, fs, time::Instant};
use tokito_pcb::{
    GlbExportOptions,
    model_resolver::{ModelResolver, ModelResolverConfig},
    parse_board,
};

fn generate_board(count: usize) -> String {
    let columns = count.isqrt();
    let width = columns * 4;
    let height = count.div_ceil(columns) * 4;
    let mut source = format!(
        r#"(kicad_pcb (version 20240108) (generator "geometry_bench")
        (general (thickness 1.6))
        (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
        (setup (stackup (layer "F.Cu" (type "copper") (thickness 0.035))
            (layer "dielectric 1" (type "core") (thickness 1.53))
            (layer "B.Cu" (type "copper") (thickness 0.035))))
        (gr_rect (start 0 0) (end {width} {height}) (layer "Edge.Cuts"))"#
    );
    for i in 0..count {
        let x = (i % columns) * 4 + 2;
        let y = (i / columns) * 4 + 2;
        let id = i + 1;
        writeln!(
            source,
            r#"(footprint "Bench:Body" (layer "F.Cu") (at {x} {y})
            (uuid "00000000-0000-4000-8000-{id:012x}")
            (property "Reference" "U{id}") (property "Value" "Body")
            (model "body.wrl" (offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0))))"#
        )
        .unwrap();
    }
    source.push(')');
    source
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = env::args().skip(1);
    let root = args.next().ok_or("missing model directory")?;
    let count = args
        .next()
        .ok_or("missing component count")?
        .parse::<usize>()?;
    let run = args.next().ok_or("missing run number")?.parse::<usize>()?;
    assert!(matches!(count, 100 | 1000 | 10000));
    let source = generate_board(count);
    let mut config = ModelResolverConfig::new(&root);
    config.library_roots.push(root.into());
    let resolver = ModelResolver::new(config)?;

    let start = Instant::now();
    let board = parse_board(source.as_bytes())?;
    let parse_ns = start.elapsed().as_nanos();
    assert_eq!(board.engineering().components.len(), count);

    let start = Instant::now();
    let scene = board.export_glb_with_models(&resolver, GlbExportOptions::default())?;
    let export_ns = start.elapsed().as_nanos();

    // Capture the process high-water mark before allocating a second GLB for validation.
    let status = fs::read_to_string("/proc/self/status")?;
    let peak_rss_kib = status
        .lines()
        .find_map(|line| line.strip_prefix("VmHWM:"))
        .and_then(|value| value.trim().strip_suffix(" kB"))
        .ok_or("missing VmHWM in KiB")?
        .parse::<u64>()?;
    assert_eq!(scene.report.component_models_emitted, count);
    assert_eq!(scene.report.model_references_emitted, count);
    let glb = gltf::Gltf::from_slice(&scene.bytes)?;
    let bin = glb.blob.as_ref().ok_or("missing GLB binary chunk")?;
    assert!(!bin.is_empty());
    assert_eq!(glb.meshes().len(), count + 1);
    let scene_nodes = glb.default_scene().ok_or("missing default scene")?.nodes();
    assert_eq!(
        scene_nodes.filter(|node| node.mesh().is_some()).count(),
        count + 1
    );

    println!(
        "{}",
        serde_json::json!({
            "run": run, "components": count, "board_bytes": source.len(),
            "parse_ns": parse_ns, "export_ns": export_ns, "peak_rss_kib": peak_rss_kib,
            "models_emitted": scene.report.component_models_emitted, "glb_bytes": scene.bytes.len()
        })
    );
    Ok(())
}
