#!/usr/bin/env bash
set -euo pipefail

# Stage only the static runtime assets of the PartUp browser playground into a
# destination directory (for example `site/playground` for GitHub Pages).

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="${1:-$SCRIPT_DIR/../site/playground}"

if [[ ! -f "$SCRIPT_DIR/pkg/partup_wasm.js" || ! -f "$SCRIPT_DIR/pkg/partup_wasm_bg.wasm" ]]; then
  echo "error: web/pkg/ is missing. Run ./web/build.sh before staging." >&2
  exit 1
fi

rm -rf "$DEST"
mkdir -p "$DEST/pkg"

for file in \
  index.html \
  styles.css \
  app.js \
  worker.js \
  viewport.js \
  highlighter.js \
  examples.js \
  share.js \
  webmcp.js
do
  cp "$SCRIPT_DIR/$file" "$DEST/$file"
done

cp "$SCRIPT_DIR/pkg/partup_wasm.js" "$DEST/pkg/partup_wasm.js"
cp "$SCRIPT_DIR/pkg/partup_wasm_bg.wasm" "$DEST/pkg/partup_wasm_bg.wasm"

echo "Staged PartUp playground in $DEST:"
ls -lh "$DEST" "$DEST/pkg"
