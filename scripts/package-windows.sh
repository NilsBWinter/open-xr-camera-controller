#!/usr/bin/env bash
# Cross-builds the Windows version on Linux and puts everything it needs into
# dist/windows/Open-XR-Camera-Controller/ (copy that folder to Windows).
# Needs: rustup target x86_64-pc-windows-gnu, mingw-w64, curl, unzip.
set -euo pipefail
cd "$(dirname "$0")/.."

OUT=dist/windows/Open-XR-Camera-Controller
TARGET=x86_64-pc-windows-gnu

# ONNX Runtime for Windows (Microsoft's release; the app loads its DLL at
# start). Must match the API version of the `ort` crate (api-31 → 1.31).
ORT_VERSION=1.31.0
ORT_ZIP=onnxruntime-win-x64-$ORT_VERSION.zip
ORT_SHA256=3958d8a44984160692c1b4ffd0de3cb48f8c39f9d34bb31e433db06e30b82195
ORT_CACHE=target/download/$ORT_ZIP

cargo build --release --target "$TARGET"
scripts/download-models.sh

if [ ! -f "$ORT_CACHE" ]; then
  echo "Downloading ONNX Runtime $ORT_VERSION for Windows -> $ORT_CACHE"
  mkdir -p "$(dirname "$ORT_CACHE")"
  curl -fL --progress-bar -o "$ORT_CACHE.part" \
    "https://github.com/microsoft/onnxruntime/releases/download/v$ORT_VERSION/$ORT_ZIP"
  mv "$ORT_CACHE.part" "$ORT_CACHE"
fi
echo "$ORT_SHA256  $ORT_CACHE" | sha256sum --check --quiet

rm -rf "$OUT"
mkdir -p "$OUT/models" "$OUT/licenses/onnxruntime"
cp "target/$TARGET/release/Open-XR-Camera-Controller.exe" "$OUT/"
cp models/*.onnx "$OUT/models/"
ORT_DIR=onnxruntime-win-x64-$ORT_VERSION
unzip -q -j -o "$ORT_CACHE" "$ORT_DIR/lib/onnxruntime.dll" "$ORT_DIR/lib/onnxruntime_providers_shared.dll" -d "$OUT"
unzip -q -j -o "$ORT_CACHE" "$ORT_DIR/LICENSE" "$ORT_DIR/ThirdPartyNotices.txt" -d "$OUT/licenses/onnxruntime"

echo "Windows package ready: $OUT"
