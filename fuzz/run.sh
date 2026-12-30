#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

target=${1:-}
case "$target" in
    board) seed=examples/blink/blink.kicad_pcb ;;
    json) seed=tests/fixtures/compatibility/native-12.json ;;
    step) seed=tests/fixtures/declared-mm-triangle.step ;;
    vrml) seed=fuzz/seeds/triangle.wrl ;;
    *) echo "usage: $0 {board|json|step|vrml} [libFuzzer options]" >&2; exit 2 ;;
esac
shift

out=target/fuzz/$target
mkdir -p "$out"/{corpus,artifacts}
cp "$seed" "$out/corpus/"
if [[ "$target" == board ]]; then
    cp tests/fixtures/compatibility/*.kicad_pcb "$out/corpus/"
fi
host=$(rustc -vV | sed -n 's/^host: //p')
# Explicit --target keeps instrumentation out of host build scripts and proc macros.
flags=(-Cpanic=abort -Coverflow-checks=yes -Cpasses=sancov-module
    -Cllvm-args=-sanitizer-coverage-level=3
    -Cllvm-args=-sanitizer-coverage-inline-8bit-counters
    -Cllvm-args=-sanitizer-coverage-pc-table
    -Cllvm-args=-sanitizer-coverage-trace-compares)
export RUSTFLAGS="${flags[*]}"
cargo build --locked --release --lib --no-default-features --features engine -p tokito-pcb \
    --target "$host" --target-dir target/fuzz/build
lib=target/fuzz/build/$host/release
FUZZ_TARGET="$target" rustc --edition=2024 --crate-type staticlib -O -Cpanic=abort \
    -L "dependency=target/fuzz/build/release/deps" -L "dependency=$lib/deps" --extern "tokito_pcb=$lib/libtokito_pcb.rlib" \
    fuzz/harness.rs -o "$out/harness.a"
clang++ -fsanitize=fuzzer "$out/harness.a" -ldl -lpthread -lm -o "$out/fuzz"
exec "$out/fuzz" "$out/corpus" -artifact_prefix="$out/artifacts/" \
    -max_total_time=300 -max_len=65536 -timeout=10 -rss_limit_mb=2048 \
    -print_final_stats=1 "$@"
