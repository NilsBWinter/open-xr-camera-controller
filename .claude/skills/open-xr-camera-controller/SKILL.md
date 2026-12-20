---
name: open-xr-camera-controller
description: Project knowledge for the Open XR Camera Controller, a Rust app that reads a webcam, tracks a person's body pose and maps movements to button presses of an emulated gamepad. Use for any work in this repository: adding features, debugging the camera/UI/pose/gamepad pipeline, choosing crates, or planning the next step. Also update this skill whenever a new conclusion about the project is reached.
---

# Open XR Camera Controller

A Rust desktop app: **webcam → body pose estimation → gesture detection → virtual gamepad**.

## How we work

- **Small steps.** The user guides the project: build one step at a time, explain the
  choices and trade-offs, and stop after each step so the user can try it and decide what's next.
  Don't jump ahead to later steps unasked.
- **Keep this skill current.** Whenever a new conclusion is reached (a hardware quirk,
  a crate that did or didn't work, a design decision, a change to the roadmap), update
  this file in the same turn: change the affected section and add a dated line to the
  decision log. Remove anything that has turned out wrong.

## Git workflow & versioning

- **Feature branches:** every roadmap step / feature is built on `feature/<short-name>`
  (fixes: `fix/<short-name>`), branched from `main`. Never commit features directly to `main`.
- **Semantic versioning** (`version` in `Cargo.toml`). While pre-1.0: a new feature
  bumps MINOR (0.1.0 → 0.2.0), a bug fix bumps PATCH (0.2.0 → 0.2.1). 1.0.0 = the full
  camera → gamepad pipeline works and is usable for playing.
- Bump the version on the feature branch as its last commit. After the user has tried
  the step and approves, merge into `main` with `--no-ff` and tag `vX.Y.Z` on the merge commit.
- `Cargo.lock` is committed (this is a binary crate).
- Remote: `origin` on GitHub. Only push, open PRs, or push tags when the user asks.

## Roadmap

| # | Step | Status |
|---|------|--------|
| 1 | UI window that shows the live webcam picture, with a camera picker (v0.1.0, `feature/webcam-viewer`) | built, awaiting user test |
| 2 | Pose estimation (e.g. MoveNet ONNX via `ort`) + skeleton overlay in the UI | next |
| 3 | Gesture detection from keypoints (hand raised, lean, squat, jump, …) with smoothing/debounce | planned |
| 4 | Virtual gamepad via Linux uinput (`evdev` crate), Xbox-style buttons + sticks | planned |
| 5 | Mapping config (TOML) + editing the gesture→button mapping in the UI | planned |

## Architecture

- `src/main.rs`: `eframe`/`egui` app. Toolbar with a camera ComboBox + refresh,
  central panel shows the frame scaled to fit (aspect kept), status bar shows the format and FPS.
- `src/camera.rs`: `list_cameras()` and `CameraWorker`. The worker owns a background
  thread that opens the camera with `nokhwa`, decodes each frame to RGB and stores the
  **newest** frame in `Arc<Mutex<Shared>>` (older ones are dropped, never queued), then calls a
  callback (`ctx.request_repaint()`). Dropping the worker stops and joins the thread,
  which releases the device. Switching cameras = drop the old worker, start a new one.
- Later stages (pose, gestures) should run on the capture/processing thread, not on
  the UI thread, and publish results through the same shared-state pattern.

## Tech choices (and why)

- **UI: `eframe`/`egui`** rather than `minifb`: we will need widgets (camera picker,
  skeleton overlay, mapping editor), and egui is immediate-mode and simple.
- **Camera: `nokhwa` with `input-native`** (V4L2 on Linux). Request
  `RequestedFormatType::Closest(640x480 MJPEG @30)`: pose models need small inputs, and
  decoding full-HD MJPEG per frame wastes CPU.
- **`[profile.dev.package."*"] opt-level = 3`** in Cargo.toml: dependency code (JPEG
  decoding, later the model runtime) is unusably slow unoptimized; our own crate stays a fast debug build.
- Rust edition 2024 (let-chains are available).

## Environment facts (developer machine, Linux)

- Cameras (nokhwa indexes): **0 = "3D Camera: eTronVideo"** (stereo, only 1920x960
  MJPEG/YUYV at 15/30/45/54 fps; probably two 960x960 views side by side),
  **2 = "PC-LM1E Camera"** (normal webcam, 160x120 … 1280x720, 640x480 MJPEG @30).
  Indexes 1 and 3 are V4L metadata nodes: opening them fails with
  "Could not get device property CameraFormat", so `list_cameras()` filters them out.
- `/dev/video*` is accessible to the user (ACL). **`/dev/uinput` is root-only**
  (`crw------- root root`): step 4 needs a udev rule, e.g.
  `KERNEL=="uinput", GROUP="input", MODE="0660"` plus adding the user to `input`
  (or `TAG+="uaccess"`).
- `v4l2-ctl` is not installed; probe formats with nokhwa's `compatible_camera_formats()` instead.

## Gotchas

- An early test capturing the 3D camera at 1920x960@54 MJPEG in a debug build exited with
  code 101 (panic) and no message. It was not investigated further. If it shows up again, check the
  decode path and the stereo camera specifically.
- When testing from a non-interactive shell, run the built binary directly
  (`timeout N ./target/debug/Open-XR-Camera-Controller`) and write output to a file; piping
  `cargo run` through `tail` loses the output when `timeout` kills it.

- **A streaming camera is busy:** `list_cameras()` probes by opening each device, so the
  camera currently in use fails the probe. `App::refresh_devices` re-adds the active device,
  and the selection is stored as a `CameraDevice`, not a list position (a stale position
  caused an index-out-of-bounds panic).
- **eframe/egui 0.38 API:** `eframe::App::ui(&mut self, ui: &mut egui::Ui, frame)` (not
  `update(ctx, …)`); panels are `egui::Panel::top/bottom(..).show(ui, ..)` and
  `egui::CentralPanel::default().show(ui, ..)`. `TopBottomPanel` and `show_inside` are gone or deprecated.
  Older examples online won't compile as written.

## Decision log

- 2026-12-20: Work in small, user-guided steps; first deliverable is a webcam viewer UI.
- 2026-12-20: Chose egui/eframe for UI, nokhwa for capture, background capture thread
  keeping only the newest frame, ~640x480 target resolution.
- 2026-12-20: Git: feature branches + semver (minor per feature while 0.x), tag on merge to main.
- 2026-12-20: Tentative plan for later: MoveNet (17 COCO keypoints) via `ort`, gamepad via `evdev` uinput.
