#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WASM_DIR="$SCRIPT_DIR/wasm"
OUT_DIR="$SCRIPT_DIR/pkg"

REQUIRED_WBG="0.2.130"
if ! command -v wasm-bindgen >/dev/null 2>&1; then
  echo "error: wasm-bindgen CLI not found. Install with: cargo install --locked wasm-bindgen-cli --version $REQUIRED_WBG" >&2
  exit 1
fi

ACTUAL_WBG="$(wasm-bindgen --version | awk '{print $2}')"
if [[ "$ACTUAL_WBG" != "$REQUIRED_WBG" ]]; then
  echo "error: wasm-bindgen CLI version mismatch (found $ACTUAL_WBG, expected $REQUIRED_WBG)." >&2
  echo "Install matching version: cargo install --locked wasm-bindgen-cli --version $REQUIRED_WBG" >&2
  exit 1
fi

echo "Building partup-wasm for wasm32-unknown-unknown (release)..."
cargo build \
  --locked \
  --manifest-path "$WASM_DIR/Cargo.toml" \
  --target wasm32-unknown-unknown \
  --release

WASM_FILE="$WASM_DIR/target/wasm32-unknown-unknown/release/partup_wasm.wasm"
mkdir -p "$OUT_DIR"

echo "Generating ES module bindings in $OUT_DIR..."
wasm-bindgen \
  --target web \
  --out-dir "$OUT_DIR" \
  --no-typescript \
  "$WASM_FILE"

echo "Built browser WASM package in $OUT_DIR:"
ls -lh "$OUT_DIR"
