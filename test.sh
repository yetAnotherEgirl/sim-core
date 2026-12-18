#!/usr/bin/env bash
# Runs every check on Linux, then the tests as a Windows build through Wine.
# On Windows itself, run the cargo commands directly.
# Needs: rustup target add x86_64-pc-windows-gnu, MinGW-w64 and Wine.
set -euo pipefail
cd "$(dirname "$0")"

cargo fmt --check
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
cargo test --workspace --locked --release

# tests/replay.rs compares hashes with recorded values, so passing on both
# platforms means they agree.
export WINEDEBUG=-all CARGO_TARGET_X86_64_PC_WINDOWS_GNU_RUNNER=wine
cargo test --workspace --locked --release --target x86_64-pc-windows-gnu
