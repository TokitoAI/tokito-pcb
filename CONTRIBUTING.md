# Contributing to Tokito PCB

Use the Rust toolchain pinned in `rust-toolchain.toml`. Run these checks at the repository root.

```sh
cargo fmt --all --check
rustfmt --edition 2024 --check src/engine.rs
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
cargo test -p tokito-pcb --no-default-features --locked
cargo test -p tokito-pcb --no-default-features --locked --features engine
cargo doc --workspace --no-deps --locked
```

For a geometry or export change, include a minimal reproducible board, the expected
coordinates and units, and a regression test. Keep original source identifiers and
coverage diagnostics intact. Use the Blink example for end-to-end assembly.
Some ignored tests need external, separately licensed model collections and
are outside the public test suite.

Keep the engine independent of windowing systems and rendering frameworks.
Put application-specific code in the consuming project. Explain public API
changes and migration steps in your pull request.

Only contribute material you have permission to distribute under MIT. Remove
local paths, lock files and identifying data from fixtures. The
[code of conduct](CODE_OF_CONDUCT.md) applies to all discussions.

## Publishing tokito-pcb

A crate owner registers the GitHub repository `TokitoAI/tokito-pcb`, workflow
`publish.yml` and environment `crates-io` for `tokito-pcb` on crates.io.
Keep the GitHub environment restricted to the `main` branch.

After the version changes and lockfile land on main, run **Publish tokito-pcb**
from GitHub Actions on that branch. The default `verify-only` runs the tests
and builds the package without requesting credentials. Select `tokito-pcb`
to publish the verified version.
The publish job exchanges GitHub's identity for a temporary crates.io token.
No repository secret or local Cargo login is required.
