# Tokito PCB I/O

Use Tokito PCB I/O to parse board S-expressions, check outlines and cutouts,
extrude board shells, or decode VRML and STEP meshes. It runs without a
window or graphics context and requires Rust 1.95 or newer.

For native Tokito projects, typed components, model lookup, and assembled GLB
export, start with [Tokito PCB](https://crates.io/crates/tokito-pcb). It also
exposes this library as `tokito_pcb::io`.

```sh
cargo add tokito-pcb-io
```

```rust
let node = tokito_pcb_io::parse_document(b"(kicad_pcb (version 20240108))").unwrap();
assert_eq!(node.head(), Some("kicad_pcb"));
assert_eq!(node.child("version").unwrap().value_at(1), Some("20240108"));
```

Parsing gives you a syntax tree. Use `topology` for physical boundary checks
and `board_shell` for polygonization, triangulation and extrusion. The
`model_mesh` and `step_geometry` modules expose bounded readers and separate
local decoding paths with cooperative cancellation.

See the [API reference](https://docs.rs/tokito-pcb-io) and
[MIT license](https://github.com/TokitoAI/tokito-pcb/blob/main/LICENSE).

## Syntax limits and source locations

Use a tighter budget when the input is expected to be small. The reader
checks bytes, tokens, nodes and nesting depth while building the tree.
The default limits are ceilings, even when a caller requests higher values.
A node count does not bound the memory used by a single large string.

```rust
use tokito_pcb_io::{ParseLimits, parse_document_with_atom_spans};

let input = br#"(property "Reference" "R1")"#;
let limits = ParseLimits { max_nodes: 8, ..Default::default() };
let (_, atoms) = parse_document_with_atom_spans(input, limits).unwrap();
assert!(atoms[1].quoted);
assert_eq!(&input[atoms[1].start..atoms[1].end], br#""Reference""#);
```

Spans use zero-based byte offsets with an exclusive end. Quoted spans
include both delimiters. Use `parse_document_with_limits` to skip the span
array. For rejected input, inspect `ParseError::code` and `byte_offset`.

These limits apply to S-expressions. Native JSON and model readers enforce
their own input policies.
