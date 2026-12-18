#!/bin/sh
# Regenerates THIRD_PARTY_LICENSES.md (shipped in the wheel and the sdist through license-files) from Cargo.lock.
# Needs cargo-about: cargo install cargo-about --locked --features cli
set -eu
cd "$(dirname "$0")/../.."
cargo about generate -m crates/safeshell-py/Cargo.toml tools/licenses/about.hbs -o THIRD_PARTY_LICENSES.md
