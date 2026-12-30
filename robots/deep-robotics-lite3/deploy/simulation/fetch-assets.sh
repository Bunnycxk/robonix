#!/usr/bin/env bash
set -euo pipefail

SIM_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SIM_DIR"

scene="assets/environments/scenesmith_house_187"
viewer="$SIM_DIR/.cache/web3d"

mkdir -p "$viewer"
rm -f "$viewer/main.js" "$viewer/Lite3StateClient.js"
cp -a "$SIM_DIR/web3d/src" "$SIM_DIR/web3d/package.json" "$SIM_DIR/web3d/package-lock.json" "$SIM_DIR/web3d/LICENSE" "$viewer/"
python3 "$SIM_DIR/fetch-hub-assets.py" \
  --asset-id agilex-ranger-piper-mujoco-scenesmith-house-187 \
  --output-dir "$viewer"
cp "$SIM_DIR/$scene/NOTICE.md" "$SIM_DIR/$scene/index.json" \
   "$SIM_DIR/$scene/objects.xml" "$SIM_DIR/$scene/scene.xml" \
   "$SIM_DIR/$scene/spawn.json" "$viewer/$scene/"
cp "$SIM_DIR/web3d/index.html" "$viewer/"
