# Changelog

## 0.3.0

- Publish a single `tokito-pcb` crate. Replace `tokito-pcb-io` with `tokito-pcb` and import low-level APIs from `tokito_pcb::io`.
- With default features disabled, enable `engine` to keep using the high-level library. The default `cli` feature includes `engine`.

- Extract sweep triangulation, orientation predicates, contour contacts, glTF encoding and material projection into internal modules.
- Check versioned boards against placement, drill and STL references. Add an optional placement comparison for three larger boards.
- Exercise four parsers with libFuzzer and add a repeatable Linux benchmark for parsing and assembled GLB export.

## 2026-12-29 — [tokito-pcb 0.2.1](https://crates.io/crates/tokito-pcb/0.2.1) and [tokito-pcb-io 0.1.2](https://crates.io/crates/tokito-pcb-io/0.1.2)

- Both manifests now declare Rust 1.95, required by the locked IFC dependency. Parsing stops at the first structural error, so malformed trailing tokens report trailing content without scanning the rest of the file.
- Parse S-expressions in one pass with configurable limits, error codes, byte offsets and optional quote spans. Reject octal escapes above 377.
- Index components for filtered SVG and check opened model files before and after reading.
- Add opt-in spreadsheet formatting to placement CSV. Raw exports keep the original fields.
- Use sha2 for all source digests and require serde_json 1.0.157 or later.

## 0.2.0

Read native Tokito Desktop PCB documents and resolve their local WRL and STEP
models by digest. Applications matching source frames and resolution statuses
exhaustively should handle `TokitoBoardYDown` and `DigestMismatch`. The GLB
generator label now reads Tokito PCB.

## 0.1.1

Fresh Rust projects now resolve a shared IFC parser for STEP imports. Both
the existing locked parser and the current parser support the same Tokito
input, instance, nesting and string limits.

## 0.1.0

First public Rust release of `tokito-pcb` and `tokito-pcb-io`.

- Import board files or byte buffers and inspect typed geometry and source nodes.
- Resolve local models and export placement files, SVG layers and assembled GLB.
- Use the engine with default features disabled or install the headless command-line client.
- Build the original eight-component Blink assembly from the included source files.
