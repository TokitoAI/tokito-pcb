#!/usr/bin/env bash
# Linux. Usage: scripts/geometry-bench.sh [repetitions]
set -euo pipefail
cd "$(dirname "$0")/.."
runs=${1-3}
if (( $# > 1 )) || [[ ! $runs =~ ^[1-9][0-9]*$ ]]; then
    echo "usage: $0 [positive repetition count]" >&2
    exit 2
fi
if [[ ! -r /proc/self/status ]]; then
    echo "Peak RSS requires Linux /proc/self/status" >&2
    exit 1
fi

target=${CARGO_TARGET_DIR:-target}
cargo build --locked --release --no-default-features --features engine --example geometry_bench --target-dir "$target"
root=$(mktemp -d)
trap 'rm -rf -- "$root"' EXIT
cat > "$root/body.wrl" <<'VRML'
#VRML V2.0 utf8
Shape {
  geometry IndexedFaceSet {
    coord Coordinate { point [
      -0.5 -0.25 0, 0.5 -0.25 0, 0.5 0.25 0, -0.5 0.25 0,
      -0.5 -0.25 0.25, 0.5 -0.25 0.25, 0.5 0.25 0.25, -0.5 0.25 0.25
    ] }
    coordIndex [
      3,2,1,0,-1, 4,5,6,7,-1, 0,1,5,4,-1,
      1,2,6,5,-1, 2,3,7,6,-1, 3,0,4,7,-1
    ]
  }
}
VRML

for ((run=1; run<=runs; run++)); do
    for count in 100 1000 10000; do
        "$target/release/examples/geometry_bench" "$root" "$count" "$run"
    done
done
