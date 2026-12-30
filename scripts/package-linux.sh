#!/usr/bin/env bash
# Builds the Linux release package: dist/Open-XR-Camera-Controller-<version>-linux-x64.tar.gz
# with the app, the SteamVR driver, the models and the driver registration
# script. Run by .github/workflows/release.yml; works locally too.
set -euo pipefail
cd "$(dirname "$0")/.."

VERSION=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -1)
NAME=Open-XR-Camera-Controller-$VERSION-linux-x64
OUT=dist/$NAME

cargo build --release
make -C vr-driver
scripts/download-models.sh

rm -rf "$OUT"
mkdir -p "$OUT/models" "$OUT/oxr_camera/bin/linux64" "$OUT/licenses"
cp target/release/Open-XR-Camera-Controller "$OUT/"
cp models/*.onnx "$OUT/models/"
cp vr-driver/oxr_camera/driver.vrdrivermanifest "$OUT/oxr_camera/"
cp vr-driver/oxr_camera/bin/linux64/driver_oxr_camera.so "$OUT/oxr_camera/bin/linux64/"
cp scripts/register-vr-driver.sh "$OUT/"
cp LICENSE "$OUT/licenses/LICENSE"
cp vr-driver/third_party/openvr/LICENSE "$OUT/licenses/openvr-LICENSE"
cp vr-driver/third_party/openvr_samples/LICENSE "$OUT/licenses/openvr_samples-LICENSE"
cat > "$OUT/README.txt" <<'TXT'
Open XR Camera Controller (Linux x64)

1. Close SteamVR, then register the SteamVR driver once:
     ./register-vr-driver.sh          (./register-vr-driver.sh --remove to undo)
2. Start the app from this folder:
     ./Open-XR-Camera-Controller
   The virtual gamepad needs write access to /dev/uinput (Steam's udev rules
   give it to the logged-in user).
3. Voice hints in the headset need espeak-ng and PipeWire (pw-play).

Models: MoveNet Lightning and MediaPipe hand landmarks (Google, Apache-2.0),
ONNX conversions by Xenova and OpenCV Zoo.
TXT

tar -C dist -czf "dist/$NAME.tar.gz" "$NAME"
echo "Package ready: dist/$NAME.tar.gz"
