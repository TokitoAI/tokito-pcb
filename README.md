# Tokito PCB

[![crates.io](https://img.shields.io/crates/v/tokito-pcb.svg)](https://crates.io/crates/tokito-pcb)
[![API](https://docs.rs/tokito-pcb/badge.svg)](https://docs.rs/tokito-pcb)
[![MIT](https://img.shields.io/badge/license-MIT-blue.svg)](https://github.com/TokitoAI/tokito-pcb/blob/main/LICENSE)

**A standalone Rust engine for building PCB tools.** Read native Tokito boards or import KiCad files. Inspect
components and copper, draw a layer as SVG, or assemble a 3D scene for your own
renderer. Everything runs locally. You choose the UI, graphics API and event loop.
The engine runs without an editor, browser or account.

![Angled render of Blink showing the timer, three LED packages, resistors, header, copper tracks and silkscreen](https://raw.githubusercontent.com/TokitoAI/tokito-pcb/main/docs/images/blink.png)

*The [Blink example](https://github.com/TokitoAI/tokito-pcb/tree/main/examples/blink) exported as GLB and lit in Blender. The board and all eight component placements come from the supplied files. The camera, lights and backdrop belong to the render.*

[Download the exported Blink model (GLB, 1.1 MiB)](https://github.com/TokitoAI/tokito-pcb/releases/download/v0.1.0/blink.glb)

## Jetson Orin Baseboard

![Jetson Orin carrier exported by Tokito PCB and rendered in Blender](https://raw.githubusercontent.com/TokitoAI/tokito-pcb/main/docs/images/orin.png)

*This assembly started with a native Tokito Desktop board. Tokito PCB exported
all 278 referenced component models. The other 399 footprints have no assigned
model. Blender supplied the camera, lighting and background for both images.*

[Board design by Antmicro](https://github.com/antmicro/jetson-orin-baseboard) · [Model credits, modifications and Apache 2.0 license](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/images/orin-NOTICE.txt)

## Use the engine

Use Rust 1.95 or newer. [Tokito PCB 0.2.1](https://crates.io/crates/tokito-pcb/0.2.1) includes [parser limits and diagnostics](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/integration.md#parser-controls-in-021) and an opt-in spreadsheet export. Use the default placement CSV for manufacturing.

```sh
cargo add tokito-pcb --no-default-features
```

```rust
use tokito_pcb::{EngineError, parse_board};

fn component_count(board_bytes: &[u8]) -> Result<usize, EngineError> {
    let board = parse_board(board_bytes)?;
    Ok(board.engineering().components.len())
}
```

For a Tokito project, extract the project archive and open `pcb_document.json`
with `load_board(path)`. Keep the adjacent `pcb_models_v1/` directory for 3D
assembly. You can also open a `.kicad_pcb` file with the same function. Both entry points return a
`PhysicalBoardDocument`. Keep it in your application and use the same import for
a parts panel, a layer canvas and a 3D scene.

| Goal | API |
| --- | --- |
| Inspect native fields and exact nanometre coordinates | `tokito_document()` returns the original JSON values |
| Populate a parts list or net inspector | `engineering()` exposes components, pads, nets, tracks, arcs, vias, zones and diagnostics |
| Link a selection back to source data | `source_node()` looks up the original node using its source locator |
| Check the board boundary and cutouts | `outline()` returns topology and diagnostics |
| Add supported through holes before exporting | `with_through_drills()?` checks and cuts through vias, circular pad drills and oval slots |
| Draw a board or export placements | `svg()` and `placements_csv()` |
| Import a 3D scene into a renderer | `export_glb_with_models()` returns GLB bytes and a coverage report |
| Provide a reviewed model mapping | `export_glb_with_assignments()` accepts explicit assignments |

[Integration guide](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/integration.md) · [Rust API](https://docs.rs/tokito-pcb) · [Complete assembly example](https://github.com/TokitoAI/tokito-pcb/blob/main/examples/assemble.rs)

## Export the sample board

From a checkout, run the Rust example with a current stable Rust toolchain.

```sh
git clone https://github.com/TokitoAI/tokito-pcb.git
cd tokito-pcb
cargo run --locked --no-default-features --example assemble
```

This creates `blink.glb` in the current directory and refuses to overwrite an
existing file. The [example](https://github.com/TokitoAI/tokito-pcb/blob/main/examples/assemble.rs)
sets a local model search root, imports the PCB, resolves the six reusable VRML
assets and checks the assembly before writing it. The GLB uses metres, a
right-handed coordinate system and Y up. Read the coverage report before
treating any component as present.

## Pick a package

| Install | Use |
| --- | --- |
| `cargo add tokito-pcb --no-default-features` | High-level Rust library, imported as `tokito_pcb`. Omits the command-line frontend and Git dataset dependencies. |
| `cargo add tokito-pcb-io` | [Tokito parsing, outline, extrusion and model decoding](https://docs.rs/tokito-pcb-io), imported as `tokito_pcb_io`. Also available via `tokito_pcb::io`. |
| `cargo install tokito-pcb --locked` | Installs the optional command-line client named `tokito-cli`. The default `cli` feature enables it. |

For example, from the checkout after installing the client, inspect and draw Blink.

```sh
tokito-cli pcb inspect examples/blink/blink.kicad_pcb --json
tokito-cli pcb export svg examples/blink/blink.kicad_pcb --side top --output blink.svg
```

The [command reference](https://github.com/TokitoAI/tokito-pcb/blob/main/docs/commands.md)
covers model lookup, filtering, packages, footprint tools, BOM comparison,
source provenance and JSON reports.

## Fidelity and limits

- Native import reads the PCB member of an extracted project, schemas 1–12.
  Editing a Desktop project, reading schematics and unpacking ZIP files are
  outside this API. The source-and-inventory package is a separate format.
- The importer accepts KiCad PCB format dates from `20211014` through `20260206`.
  It preserves source syntax alongside the supported engineering fields. Check
  diagnostics before relying on a particular feature.
- The assembled GLB combines an extruded outline with supported component meshes
  and surface artwork. Use `board.with_through_drills()?` before export to cut
  supported through-holes and slots into the shell. Supported artwork includes undrilled pad shapes, straight
  traces and selected silk graphics. Fine mask expansion, complete copper pours,
  blind-via depths and arbitrary text are outside this projection.
- Desktop model files are matched by SHA-256 and carry their units in the
  filename. Both WRL and STEP are supported. For imported KiCad boards,
  automatic assembly supports a subset of VRML. STEP needs explicit assignments. Model paths resolve within roots you supply. Missing models are
  reported, and partial exports require explicit permission where applicable.
- A successful export describes geometry. Electrical checks, fabrication
  approval and verification of mechanical fit are separate tasks. Blink is an
  illustration of placement and export.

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
