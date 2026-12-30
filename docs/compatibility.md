# Tokito PCB compatibility

The native Tokito schema 12 fixture is a 4 × 3 mm board. The integration test checks the closed outline, 12 mm² area and 1.6 mm thickness. The same file starts the native JSON fuzz corpus.

## Imported board formats

The boards in `tests/fixtures/compatibility/` are original, hand-authored test
coupons distributed under this repository's MIT license. All footprints, routes
and outlines were drawn for these tests. They contain no customer data,
third-party library assets or external models. The version identifies the
target file format. Only KiCad CLI 10.0.8 was used to read and export them.

| Board | Format | Feature exercised |
| --- | --- | --- |
| header-6 | 20211014 | Legacy reference text and line width, rotated header, routed via |
| probe-7 | 20221018 | Back-side probe pair at −30°, semicircular board end |
| terminal-8 | 20240108 | Reference property, two rotated plated slots and a routed circular cutout |
| bypass-9 | 20241229 | Back-side roundrect SMD pads, short trace and ground via |
| encoder-10 | 20260206 | Circular board, unplated shaft hole and three pins at 45° |

Run `cargo test --no-default-features --features engine --test compatibility` without KiCad installed. The test checks
the format and pad count, then compares footprint poses and physical drill
geometry against the saved export facts. It requires a valid drilled outline.
It does not check DRC, electrical completeness, copper artwork or whether
historical KiCad releases can reopen the files.

## Reproduce the reference data

Run from the repository root with KiCad CLI 10.0.8. Work on copies because
KiCad may write project-local settings next to the input board.

```sh
set -eu
kicad-cli version
out=$(mktemp -d)
cp tests/fixtures/compatibility/*.kicad_pcb "$out/"
for board in "$out"/*.kicad_pcb; do
  kicad-cli pcb export pos --format csv --units mm -o "${board%.kicad_pcb}.csv" "$board"
  kicad-cli pcb export drill --format excellon --drill-origin absolute \
    --excellon-units mm --excellon-oval-format alternate -o "$out/" "$board"
done
cat "$out"/*.csv
grep -h -E '^(T|X)' "$out"/*.drl
```

In `kicad-10.0.8.json`, copy the CSV columns Ref, PosX, PosY, Rot and Side
into `placement`. Read the diameter from each Excellon tool definition
(`T1C0.250` means tool 1 cuts 0.25 mm). For each selected tool, record
`[x, y, diameter]` in `hits` or `[x1, y1, x2, y2, diameter]` in `slots`
for a G85 move. Keep the absolute export coordinates in mm and angles in
degrees. The test negates board Y to match both exports. The placement
values here are exactly representable. Drill comparisons allow half a
0.001 mm output step plus 0.000001 mm for internal coordinate rounding.
The board name, format and pad count come from the input files.

## Larger boards

The optional corpus in `tests/fixtures/compatibility/placements.tsv` pins the
exact input bytes and independent KiCad 10.0.8 placement CSVs for three
larger boards. Supply matching copies of `coldfire.kicad_pcb`,
`rpi_pico.kicad_pcb` and `video.kicad_pcb` in one directory. These third-party
boards are not redistributed here.

```sh
TOKITO_COMPAT_BOARDS=/path/to/boards cargo test --locked --no-default-features --features engine --test compatibility \
  external_boards_match_kicad_placements -- --ignored
```

To regenerate a reference, copy the board into a scratch directory without
project settings and run the following in that directory. Compare the input
hash before comparing the output. The sort removes ordering differences
between the two tools and preserves duplicate rows. The digest includes the
header and final newline. This check covers the complete placement rows,
including coordinates, rotation and side. It does not test the connectivity
of the imported boards.

```sh
board=coldfire.kicad_pcb
sha256sum "$board"
kicad-cli pcb export pos --format csv --units mm -o reference.csv "$board"
LC_ALL=C sort reference.csv | sha256sum
```

## Independent shell checks

Generate a separate board-body mesh for each coupon. With the same scratch
directory as above, run from the repository root.

```sh
for board in "$out"/*.kicad_pcb; do
  kicad-cli pcb export stl --board-only --cut-vias-in-body -o "$board.stl" "$board"
  LC_ALL=C awk -f scripts/stl-reference.awk "$board.stl"
done
```

The three STL numbers are width and height in millimetres and the area of the
upper face in square millimetres. The tests decode the exported GLB vertices
and check plan dimensions, winding-sensitive top area and closed-form area
from the source dimensions. The STL body omits copper thickness, so the tests
compare planar geometry only. The circular encoder uses a coarser 30-edge
outline in the reference STL. Its area is also checked against the analytic
circle minus the four holes.

**Known reference discrepancy.** On the terminal coupon KiCad CLI 10.0.8
emits two G85 slots in Excellon but only one in the STL. The STL has vertices
at the slot centred at Y = −54.5 mm and none at Y = −49.5 mm. The test
subtracts the missing slot area (2 + π/4 mm²) from the reference, verifies
both tool paths including tangent sides and end arcs, and independently
requires the GLB to contain both cuts.
