# Fuzz the PCB parsers

On Ubuntu 24.04, install Rust through rustup and run these commands from the
repository root. The repository pins stable Rust. Clang supplies libFuzzer.

```sh
sudo apt-get install clang-18 libclang-rt-18-dev
export PATH="/usr/lib/llvm-18/bin:$PATH"
bash fuzz/run.sh board -runs=1000
```

Replace `board` with `json`, `step`, or `vrml` to change parsers. Omit
`-runs=1000` for a five-minute session. Additional libFuzzer flags can override
the defaults of 64 KiB per input, 10 seconds per input and 2048 MiB RSS.

| Target | Entry point | Initial corpus |
| --- | --- | --- |
| board | `parse_kicad_with_limits` with default limits | Blink and all five versioned board fixtures |
| json | `parse_board` for inputs starting with `{` after whitespace | Native board with a two-layer stack |
| step | `io::step_geometry::parse_step_mesh` | Declared millimetre STEP fixture |
| vrml | `model_mesh::parse_vrml_mesh` with default limits | Indexed triangle in millimetres |

The script instruments the Rust library and its target dependencies with LLVM
SanitizerCoverage. It links a standalone Rust callback to libFuzzer. Look for
loaded counters and the `cov:` count in the log. Parse errors are expected.
Panics abort the process, and integer overflow checks stay enabled in release
mode. This configuration does not enable AddressSanitizer.

Pull requests smoke-test all four entry points with 1,000 runs each.

The **Parser fuzzing** workflow runs daily at 03:23 UTC or manually from
GitHub Actions. Each parser has a separate corpus under
`target/fuzz/<target>/corpus/`. Successful jobs cache that directory for the
next run. The workflow uploads any files libFuzzer writes under
`target/fuzz/<target>/artifacts/`, including crash and timeout inputs.

To reproduce a failure, check out the failing revision, extract the artifact
and build the matching target. For example, replay a STEP input with

```sh
bash fuzz/run.sh step -runs=1
target/fuzz/step/fuzz -timeout=10 -rss_limit_mb=2048 /path/to/crash-input
```
