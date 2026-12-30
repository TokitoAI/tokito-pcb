# Parsing and assembled GLB performance

Run the following from the repository root on Linux with the pinned Rust toolchain.

```sh
scripts/geometry-bench.sh 5 > samples.jsonl
```

Each repetition launches a new process per size. The generator puts one
footprint per grid cell at a 4 mm pitch. Each has a unique reference and a
local model pointing at the same 12-triangle VRML body. The board has a
rectangular outline without routes or pours. These samples measure repeated
component placement and mesh emission. Boards with many distinct models,
copper features or complex contours have different costs.

- `parse_ns` measures parsing in-memory board bytes into a document.
- `export_ns` includes model lookup and reading, assembly, and encoding the GLB
  in memory. It excludes writing an output file.
- `peak_rss_kib` is the process high-water mark from Linux `/proc/self/status`
  after export, including input generation, parsing and export. It excludes the
  subsequent GLB validation. It is neither allocated bytes nor a phase delta.

A sample is emitted only after checking the component and model counts and
reading the GLB back with the glTF parser. Each assembly must have one mesh
and one scene node per instance plus the shell. The executable also reports
the input and output sizes. The JSON lines go to stdout and Cargo progress
goes to stderr.

## Reference run

Medians of [five samples per size](geometry-samples.jsonl) on 2026-12-30.
The Linux x86-64 host had four virtual Intel Xeon CPUs at 2.20 GHz.
The release build used Rust 1.96.0 without default features. The command
was pinned to one logical CPU with `taskset -c 3`. Other jobs shared the
host, so use these measurements as a baseline for the workload, not a
performance threshold.

| Components | Parse (ms) | Assembled GLB (ms) | Peak RSS (MiB) | GLB bytes |
| ---: | ---: | ---: | ---: | ---: |
| 100 | 1.51 | 13.80 | 7.8 | 195,924 |
| 1,000 | 15.47 | 144.79 | 34.8 | 1,925,976 |
| 10,000 | 165.82 | 1,665.12 | 304.5 | 19,333,244 |

All 15 exports contained every requested model. At 10,000 components,
assembly and encoding took about ten times as long as parsing. Start there
when profiling similar boards.

To regenerate the README charts from the checked-in samples, run
`scripts/geometry-chart.sh > docs/images/geometry.svg` with Bash, jq and awk.
