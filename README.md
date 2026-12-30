# Tokito PCB

[![crates.io](https://img.shields.io/crates/v/tokito-pcb.svg)](https://crates.io/crates/tokito-pcb)
[![API](https://docs.rs/tokito-pcb/badge.svg)](https://docs.rs/tokito-pcb)
[![MIT](https://img.shields.io/badge/license-MIT-blue.svg)](https://github.com/TokitoAI/tokito-pcb/blob/main/LICENSE)

**Tokito PCB is a Rust library for reading circuit boards and exporting 2D and 3D geometry.**
Open a Tokito Desktop board or a KiCad file once, then use the same document to
build a parts list, draw copper layers, or place components in a 3D scene.
The engine runs offline, with no editor, account, or graphics context required.

[Quick start](#quick-start) · [3D example](#export-blink-in-3d) · [Supported inputs](#supported-inputs) · [Benchmarks](#geometry-performance) · [Rust API](https://docs.rs/tokito-pcb)

![Angled render of Blink showing the timer, three LED packages, resistors, header, copper tracks and silkscreen](https://raw.githubusercontent.com/TokitoAI/tokito-pcb/main/docs/images/blink.png)

*Blink uses six local models for eight components. Tokito PCB exported the board and
placed each component. Blender supplied the lighting, camera, and backdrop.*

[Download Blink as GLB (1.1 MiB)](https://github.com/TokitoAI/tokito-pcb/releases/download/v0.1.0/blink.glb) · [Browse the board and models](https://github.com/TokitoAI/tokito-pcb/tree/main/examples/blink)

## Quick start

With Rust 1.95 or newer, create a small board inspector. Enable the `engine`
feature for the full library without the command-line client.

```sh
cargo new board-inspector
cd board-inspector
cargo add tokito-pcb@0.3.0 --no-default-features --features engine
```

Replace `src/main.rs` with the following program.

```rust
use tokito_pcb::load_board_input;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args_os().nth(1).ok_or("pass a board path")?;
    let board = load_board_input(path)?;
    let data = board.engineering();

    println!(
        "{} components, {} pads",
        data.components.len(),
        data.pads.len()
    );
    println!("Valid outline: {}", board.outline().is_valid());
    Ok(())
}
```

Run it with a board file or the directory containing an extracted Tokito board.

```sh
cargo run -- /path/to/pcb_document.json
cargo run -- /path/to/board.kicad_pcb
```

With the Blink board, you'll see 8 components, 24 pads, and a valid outline.
If your application already has the board bytes, use `parse_board(bytes)` to
get the same `PhysicalBoardDocument` without reading a file.

## Supported inputs

| Input | What to open | Where 3D models come from |
| --- | --- | --- |
| Tokito Desktop, schemas 1–12 | Extract the project and open the folder containing `pcb_document.json`. | Keep `pcb_models_v1/` beside the JSON. Tokito verifies each WRL or STEP file by its SHA-256 digest. |
| KiCad, format dates `20211014`–`20260206` | Open the `.kicad_pcb` file. | Automatic assembly reads supported VRML models. Use explicit assignments for STEP files. |
| Tokito board package v0.1 | Open the package directory. The engine verifies its contents before import. | Supply model roots or assignments separately. |

The engine reads board data. It leaves project archives, schematic editing,
and rendering to your application.

## Build on the document

| Task | Rust API |
| --- | --- |
| List components, nets, pads, tracks, vias, and zones | `board.engineering()` |
| Inspect the original Tokito JSON, including nanometre coordinates | `board.tokito_document()` |
| Trace a selected item to its source node | `board.source_node(locator)` |
| Check boundary contours, cutouts, and diagnostics | `board.outline()` |
| Draw selected layers | `board.svg(side, layers)` |
| Export placements for software or spreadsheet review | `board.placements_csv()` or `board.placements_csv_for_spreadsheet()` |
| Assemble a scene with local models or reviewed assignments | `export_glb_with_models` or `export_glb_with_assignments` |

The [integration guide](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/integration.md)
covers coordinate transforms, selection, parser limits, and error handling.
For just the syntax tree, outline checks, shell extrusion, or model decoders,
use [`tokito_pcb::io`](https://docs.rs/tokito-pcb/latest/tokito_pcb/io/) with no features enabled.

```sh
cargo add tokito-pcb@0.3.0 --no-default-features
```

The default `cli` feature includes `engine`. All configurations expose `io`.

## Export Blink in 3D

Run the [assembly example](https://github.com/TokitoAI/tokito-pcb/blob/main/examples/assemble.rs)
from a fresh checkout. It uses the included models and writes `blink.glb` in
the repository root. It refuses to overwrite an existing file.

```sh
git clone https://github.com/TokitoAI/tokito-pcb.git
cd tokito-pcb
cargo run --locked --no-default-features --features engine --example assemble
```

Open the GLB in your renderer. Coordinates are in metres, with a right-handed
frame and Y up. For your own boards, read the coverage report alongside the
scene. It distinguishes missing model assignments from references that
couldn't be resolved.

### Jetson Orin Baseboard

![Jetson Orin carrier exported by Tokito PCB and rendered in Blender](https://raw.githubusercontent.com/TokitoAI/tokito-pcb/main/docs/images/orin.png)

*This native Tokito board has 677 footprints. All 278 referenced models
appear in the export. The other 399 footprints have no model assigned.*

[Board design by Antmicro](https://github.com/antmicro/jetson-orin-baseboard) · [Model credits, modifications and Apache 2.0 license](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/images/orin-NOTICE.txt)

### What the export includes

- **Board body.** The default shell follows the validated outline and cutouts.
  Call `board.with_through_drills()?` before export to cut supported through
  vias, round pad holes, and oval slots. Blind-via depths and plated barrels
  are omitted.
- **Surface detail.** The assembly includes supported undrilled pads, straight
  traces, and selected silkscreen graphics. It omits complete copper fills,
  mask expansion, and arbitrary text.
- **Validation.** Check import diagnostics and model coverage before relying
  on the result. Electrical rules, mechanical fit, and fabrication readiness
  require separate checks.

## Optional command-line tools

The `tokito-pcb` package also ships a binary named `tokito-cli`. From the
checkout, inspect Blink and export its top side as SVG.

```sh
cargo install tokito-pcb --locked
tokito-cli pcb inspect examples/blink/blink.kicad_pcb --json
tokito-cli pcb export svg examples/blink/blink.kicad_pcb --side top --output blink.svg
```

See the [command reference](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/commands.md)
for model lookup, footprint tools, package verification, BOM comparisons,
and JSON output.

## Geometry performance

![Median parse time, GLB export time and peak memory for 100, 1,000 and 10,000 components](https://raw.githubusercontent.com/TokitoAI/tokito-pcb/main/docs/images/geometry.svg)

Each bar shows the median of five runs on one Linux CPU. Each chart has its own linear scale.
The boards reuse one 12-triangle model and have no traces or pours. All 15 exports
included every component. Peak memory covers the whole process through export.

[See the measurements and reproduce the benchmark](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/benchmarks.md) · [Raw samples](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/geometry-samples.jsonl)

## How we check geometry

- [Compatibility fixtures](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/compatibility.md) cover five board format revisions. Compare placements, drill paths and board shells with independent KiCad exports.
- [Parser fuzzing](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/fuzzing.md) exercises board, native JSON, STEP and VRML inputs on pull requests and daily.

## Contributing

See [development and checks](https://github.com/TokitoAI/tokito-pcb/blob/main/CONTRIBUTING.md)
and [private security reporting](https://github.com/TokitoAI/tokito-pcb/blob/main/SECURITY.md).
The source and original Blink assets are available under the
[MIT license](https://github.com/TokitoAI/tokito-pcb/blob/main/LICENSE).
Imported boards and models retain their owners’ terms.
