# Tokito PCB command reference

For shell scripts and one-off exports, install the `tokito-cli` binary from
the `tokito-pcb` package. Rust applications can [call the library directly](integration.md).

## Install and check the CLI

```sh
cargo install tokito-pcb --locked
tokito-cli version
tokito-cli help pcb export glb
```

## Inspect a Tokito Desktop board

Extract the project and change into the folder containing `pcb_document.json`
and `pcb_models_v1/`. The export below allows missing models. Check the
coverage report before using the scene, or remove `--allow-partial` to require
complete model coverage.

```sh
tokito-cli pcb inspect pcb_document.json --json
tokito-cli pcb export glb pcb_document.json --assemble-wrl --project-root "$PWD" --allow-partial --output assembly.glb
```

## Try the Blink example

Run the board examples from the directory containing `examples/`. If you have a
different checkout or board, set these paths to your local inputs. Use fresh output
paths when rerunning commands that create files or directories.

```sh
project="$(pwd)/examples/blink"
board=examples/blink/blink.kicad_pcb
models="$(pwd)/examples/blink/models"
```

Use `tokito-cli help <command> [subcommand ...]` or append `--help` to see
command usage. The leading options `--color auto|always|never` and `--no-color`
control human-readable presentation. `NO_COLOR` disables colour and redirected
output is plain by default.

## Diagnose and inspect a board

```sh
tokito-cli doctor
tokito-cli doctor "$project" --board blink.kicad_pcb --json
tokito-cli project inspect "$project" --json
tokito-cli pcb inspect "$board" --json
tokito-cli pcb validate outline "$board" --json
tokito-cli pcb validate outline "$board" --compare-chaining 0.01 --json
```

| Command | Input and result |
| --- | --- |
| `doctor [PROJECT\|BOARD]` | Summarizes runtime information. With an input, checks source selection, import and the supported outline. Failed checks exit with status 2. Model references are inventoried. |
| `project inspect DIR` | Lists top-level PCB and schematic files and imports the selected PCB. Supply `--board EXACT_FILENAME.kicad_pcb` if more than one PCB exists. Use `--expect-sha256 HEX` to require a particular source revision. Schematics are listed for reference. |
| `pcb inspect BOARD\|PACKAGE` | Reads board metadata, footprint and model-reference inventory, and import diagnostics. |
| `pcb validate outline BOARD\|PACKAGE` | Checks supported `Edge.Cuts` topology. With `--json`, `--compare-chaining 0.001\|0.01\|0.1` reports endpoint candidates at the given millimetre tolerance. The comparison is read-only. |

Where a command accepts `PACKAGE`, use a verified source-and-inventory package
directory created by `package build`. The root aliases `inspect`, `validate`,
`resolve` and `export` omit the `pcb` prefix.

## Export drawings and placement data

```sh
tokito-cli pcb export svg "$board" --output blink-top.svg --side top
tokito-cli pcb export placements "$board" --output blink-placements.csv
tokito-cli pcb export placements "$board" --output review.csv --spreadsheet
tokito-cli pcb export pos "$board" --format csv --output blink-front.csv \
  --side front --units mm --exclude-dnp
tokito-cli pcb export pos "$board" --format ascii --output blink-back.pos \
  --side back --units mm --use-drill-file-origin --bottom-negate-x
```

- **SVG** accepts a board or package. Use `--side top|bottom` and optionally
  `--layers LAYER,...`. The drawing is a partial physical-scale view of supported
  source geometry. `--hide-DNP-footprints-on-fab-layers` hides DNP footprint
  text and graphics on `F.Fab` and `B.Fab`. Pads and other layers retain their
  usual rendering.
- **Placements CSV** takes a board file or verified package and reports raw source-coordinate
  placement and identity rows.
- **POS** accepts a board or package. Select `--format csv|ascii`,
  `--side front|back|both` and `--units in|mm`. The default origin is the
  absolute board origin. `--use-drill-file-origin` uses the auxiliary origin
  with a fallback of `(0, 0)`. POS Y is origin Y minus source Y.
  `--bottom-negate-x` flips bottom-side X after origin translation. Use
  `--smd-only`, `--exclude-fp-th` or `--exclude-dnp` to restrict placements.
  Existing output is protected. POS Gerber and board variants are unsupported.

## Resolve models and export GLB

```sh
tokito-cli pcb resolve models "$board" --project-root "$project" \
  --library-root "$models" --json
tokito-cli pcb resolve models "$board" --project-root "$project" \
  --library-root "$models" --extract-dir blink-assets --allow-partial --json
tokito-cli pcb export glb "$board" --output blink-shell.glb
tokito-cli pcb export glb "$board" --output blink-assembled.glb \
  --assemble-wrl --project-root "$project" --library-root "$models" \
  --component-filter 'R*,D?' --no-dnp --allow-partial --json-report
```

`resolve models` accepts a board or package and requires `--project-root DIR`.
Use `--library-root DIR` for a local model library and `--model-var NAME=DIR`
for explicit variable mappings. `--max-model-bytes N` and
`--max-batch-bytes N` cap asset bytes. With `--extract-dir NEW_DIR`, the CLI
copies resolved STEP, WRL and GLB assets and supported JSON glTF bundles into
an offline directory with `manifest.json`. Complete glTF bundles may include
approved local relative buffers and images. Data URIs stay inline. Remote,
unsafe, missing or unsupported resources make extraction incomplete. Use
`--allow-partial` with extraction only when you can accept omissions. Extraction
preserves asset bytes without decoding or placing geometry.

`export glb` accepts a board or package. The default exports the validated
board shell. `--outline-chaining-tolerance 0.000001|0.001|0.01` sets the
chaining distance in millimetres. `--assemble-wrl` adds components from the
supported VRML97 subset using explicit local roots and mappings. Its optional
filters run before model resolution.

- `--component-filter PATTERN[,PATTERN...]` matches case-sensitive references.
  Quote shell wildcards. `*` matches any sequence and `?` a single Unicode
  scalar. An empty list applies no filter. A filter with no matches gives a shell.
- `--no-dnp` excludes footprints with the native KiCad DNP attribute.
- `--no-unspecified` excludes footprints lacking a native SMD or through-hole type.

Selected models that cannot be assembled require `--allow-partial`. Review
`--json-report` for coverage. Native STEP references, general STEP/B-rep and
glTF/GLB component geometry import, and board STEP export are unsupported.
Explicit assignments provide a separate bounded STEP mesh workflow.

## Inspect and assign explicit models

```sh
# Set model to a local VRML file under the model library.
tokito-cli model inspect "$model" --units kicad-wrl --json
tokito-cli model derive-wrl "$model" --output candidate.wrl --units kicad-wrl \
  --remove-zero-area-faces
tokito-cli model assignments template "$board" --output assignments.json
# Fill in the intended assignments before verifying and exporting.
tokito-cli model assignments verify "$board" --manifest assignments.json \
  --project-root "$project" --json
tokito-cli pcb export glb "$board" --output blink-assigned.glb \
  --model-assignments assignments.json --project-root "$project" \
  --allow-partial --json-report
```

Use `millimetres` for VRML coordinates authored directly in mm or `kicad-wrl`
for legacy KiCad VRML units. Inspection covers bounded VRML97 scene and
triangle-mesh geometry. Derivation writes a fresh candidate and emits a JSON
change report. Enable at least one of `--remove-zero-area-faces` and
`--remove-unused-invalid-materials`.

The assignment template carries exact source identities. Use explicit local
assets with their declared units and verify the edited manifest against the same
board or package. Bounded STEP mesh candidates require `step-declared` units.
Missing or mixed STEP units and unsupported geometry fail validation. Assignment
mode requires `--allow-partial` and is incompatible with `--assemble-wrl` and
its component filters. Review part identity, fit and pose separately.

## Prepare component selectors for your renderer

Start with a matching authored twin GLB, JSON component map and JSON twin
manifest. The CLI validates the three inputs together. A standalone board GLB
lacks the companion identities required for component selection. A project
export bundle has its own manifest and map format.

```sh
# Set twin_glb, twin_map and twin_manifest to a matching authored input set.
tokito-cli twin inspect "$twin_glb" --component-map "$twin_map" \
  --manifest "$twin_manifest"
tokito-cli twin prepare "$twin_glb" --component-map "$twin_map" \
  --manifest "$twin_manifest" --output blink-prepared
```

| Command | Additional arguments and use |
| --- | --- |
| `twin inspect` | Emits the validated twin index as JSON. |
| `twin select` | Pass `--reference REF` for an exact reference or `--class LABEL` for an authored class. Emits JSON. |
| `twin prepare` | Requires `--output NEW_DIR`. Writes a prepared GLB, manifest, component map, selector index and report. |
| `twin audit-population` | Requires `--reference-bom FILE.csv`. Reports coverage gaps and reused-label conflicts against the ESP32 reference CSV. |

`prepare` accepts `--allow-partial` to permit incomplete
selector coverage. Inspect the resulting report before using selection. The
prepared assets are reference candidates. Physical fit, App import
and AR registration require separate validation.

For a complete authored source-candidate profile, use the adapter first. Pass
the matching inputs in the order shown.

```sh
tokito-cli twin adapt-source "$source_glb" --component-map "$source_map" \
  --geometry-index "$geometry_index" --provenance "$provenance" \
  --coverage "$coverage" --board-id blink --board-revision "$revision" \
  --output blink-twin
tokito-cli twin prepare blink-twin/active.digital-twin.glb \
  --component-map blink-twin/component-map.json \
  --manifest blink-twin/active.digital-twin.json --output blink-prepared
```

The optional final `--board-plane-node EXACT_SOURCE_NODE` records bounds for a
named active, nonempty subtree separately from the complete scene.

## Generate and inspect component candidates

```sh
tokito-cli component footprint r0603 --output R_0603_1608Metric.kicad_mod --json
tokito-cli component footprint inspect R_0603_1608Metric.kicad_mod --json
tokito-cli component footprint generate footprint-spec.json \
  --output custom.kicad_mod --json
tokito-cli component model envelope envelope-spec.json --board "$board" \
  --output nominal-body.wrl --json
```

- `r0603` generates a nominal two-terminal SMD footprint with no spec file.
- `inspect` reads direct pad fields and source-declared model paths and
  transforms. Use its diagnostics to find malformed or unsupported fields.
  It leaves paths unresolved and omitted transforms unspecified.
- `generate` reads a versioned JSON spec. The explicit
  `tokito.footprint-definition.v1` schema supports SMD, plated through-hole
  and centered round non-plated holes, including mixed pad technologies.
  Plated drills may be round or oval with an optional offset. Supported graphics
  include lines, rectangles, circles and simple polygons. IPC recipes have
  recipe-specific dimension and tolerance inputs. Custom pad geometry and
  full KiCad semantic or KLC checks are outside this workflow.
- `model envelope` reads a `tokito.component-envelope.v1` JSON spec with
  board and component identity, evidence and body dimensions in mm. It verifies
  the identity against the supplied board or package and writes a rectangular
  VRML body candidate. Terminals and a land pattern require separate inputs.

Use a library spec to create a `.pretty` directory, or run read-only inventory
and audit commands on an existing library.

```sh
tokito-cli component footprint library create library-spec.json \
  --output Blink.pretty --json
tokito-cli component footprint library inspect Blink.pretty --json
tokito-cli component footprint library audit Blink.pretty --json
tokito-cli component footprint library lock Blink.pretty --output blink-library.lock.json
tokito-cli component footprint library verify Blink.pretty \
  --lock blink-library.lock.json --json
```

Inventory reports immediate `.kicad_mod` assets. Audit finds duplicate parsed
names, filename/name mismatches and unparsed assets. The lock covers filenames,
byte lengths and SHA-256 hashes. Creation leaves library registration to the
user. Review geometry and manufacturer land patterns before fabrication.

## Reconcile a BOM

```sh
tokito-cli bom reconcile "$board" --bom reference.csv --format esp32-csv --json
tokito-cli pcb bom reconcile "$board" --bom reference.json --format nxp-json --json
```

Supply a BOM in the named supported profile. Both spellings accept a board or
package. The join uses exact source reference designators and reports identity
or population conflicts. Geometry, placement and revision are outside the join.

## Build and verify bundles and packages

```sh
tokito-cli project build "$project" --board blink.kicad_pcb --output blink-export \
  --assemble-wrl --library-root "$models" --allow-partial --json
tokito-cli project verify blink-export --json

tokito-cli package build "$board" --output blink-package
tokito-cli package verify blink-package --json
tokito-cli pcb inspect blink-package --json
```

`project build` applies the same board selection and optional
`--expect-sha256 HEX` check as `project inspect`. The source-bound export
directory includes a hashed manifest, top and bottom SVG, placement CSV,
outline and inspection JSON, and GLB with coverage and component-map JSON.
`--assemble-wrl` uses the library root and optional `--model-var NAME=DIR`.
Use `--allow-partial` when you accept unresolved model omissions.
`project verify` rechecks paths, payload digests and the imported board identity.

`package build` creates a v0.1 source-and-inventory package from a native board.
`package verify` checks structure, digests and source consistency. Commands
advertising package input can use it in place of the board path. These checks
cover integrity. App admission and physical qualification are separate.

## Inventory and pin offline dataset assets

Set `git_root` to the local Git repository, `revision` to the full commit ID,
and `assets_root` to the directory containing the local payloads. Supply JSON
request files for the assets you intend to include.

```sh
tokito-cli dataset inventory "$git_root" --revision "$revision" --assets-root "$assets_root"
tokito-cli dataset bind "$git_root" --assets-root "$assets_root" \
  --request source-request.json --output source-binding.json
tokito-cli dataset bind-external "$git_root" --assets-root "$assets_root" \
  --request external-request.json --output external-binding.json
tokito-cli dataset lock "$assets_root" --request source-request.json --output dataset.lock.json
tokito-cli dataset verify "$assets_root" --lock dataset.lock.json
```

`inventory` checks local Git source objects at the specified revision and can
compare local materialized assets. `bind` matches selected local payloads to
those source objects. `bind-external` uses a separate external request to match
a local payload against source-pinned hash and size claims without downloading
it. `lock` records identities for explicitly listed local files and
`verify` checks the lock. The lock retains a caller-declared revision.
These checks establish byte identity within their respective scopes. Publisher
identity, CAD geometry and fit require separate evidence.

## Use JSON in scripts

Use `--json` where listed and `--json-report` for GLB export. Twin and dataset
commands emit JSON directly. Specify output paths separately for generated
files such as GLB, CSV or a manifest. For example:

```sh
tokito-cli pcb inspect "$board" --json > blink-inspection.json
tokito-cli pcb export glb "$board" --output blink-reviewed-shell.glb \
  --json-report > blink-glb-report.json
```

JSON output is undecorated. Capture stdout separately from stderr and check the
exit status as well as the report. A command can emit diagnostics in JSON and
return a failing status. Review report coverage before relying on a partial
export. Tokito works from an existing physical PCB. Schematic-to-PCB generation
and full KiCad export parity are outside its scope.

Dataset requests use a canonical HTTPS GitHub repository name as a provenance
label, for example `https://github.com/example/boards`. The tool does not
fetch that URL. A byte match alone cannot authenticate the named publisher.

### Opening placements in a spreadsheet

Use `--spreadsheet` after the output path when inspecting placements from an
untrusted board. It adds a leading apostrophe to formula-like text cells.
Coordinates and angles remain numbers. Spreadsheet importers differ, so import
text columns as text and disable formula evaluation where available.
Use the default output for manufacturing. The spreadsheet flag changes identifiers
and never applies to package inventories or POS files.
