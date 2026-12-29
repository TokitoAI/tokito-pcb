# tokito-pcb-io

Low-level Rust primitives for reading KiCad S-expressions, validating board
contours, extruding shells and decoding supported VRML and STEP meshes.
The library has no UI or graphics context requirement.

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

For a typed board document, placement data, model resolution and assembled
GLB export, start with [tokito-pcb](https://crates.io/crates/tokito-pcb).
See the [API reference](https://docs.rs/tokito-pcb-io) and
[MIT license](https://github.com/TokitoAI/tokito-pcb/blob/main/LICENSE).
