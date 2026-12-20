#!/usr/bin/env bash
# Downloads the ML models the app needs into ./models (not committed to git).
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p models

# MoveNet SinglePose Lightning (Google, Apache-2.0), ONNX conversion by Xenova.
MOVENET=models/movenet-lightning.onnx
if [ ! -f "$MOVENET" ]; then
  echo "Downloading MoveNet Lightning -> $MOVENET"
  curl -fL --progress-bar -o "$MOVENET.part" \
    https://huggingface.co/Xenova/movenet-singlepose-lightning/resolve/main/onnx/model.onnx
  mv "$MOVENET.part" "$MOVENET"
fi
# MediaPipe hand landmark model (Google, Apache-2.0), ONNX conversion by OpenCV Zoo.
HAND=models/hand-landmark.onnx
if [ ! -f "$HAND" ]; then
  echo "Downloading hand landmark model -> $HAND"
  curl -fL --progress-bar -o "$HAND.part" \
    https://huggingface.co/opencv/handpose_estimation_mediapipe/resolve/main/handpose_estimation_mediapipe_2023feb.onnx
  mv "$HAND.part" "$HAND"
fi
echo "Models ready."
