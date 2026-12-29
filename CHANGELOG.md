# Changelog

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
