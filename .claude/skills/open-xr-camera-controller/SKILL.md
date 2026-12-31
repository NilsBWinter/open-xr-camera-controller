---
name: open-xr-camera-controller
description: Project knowledge for the Open XR Camera Controller, a Rust app that reads a webcam, tracks a person's body pose and maps movements to button presses of an emulated gamepad. Use for any work in this repository: adding features, debugging the camera/UI/pose/gamepad pipeline, choosing crates, or planning the next step. Also update this skill whenever a new conclusion about the project is reached.
---

# Open XR Camera Controller

A Rust desktop app: **webcam → body pose estimation → gesture detection → virtual gamepad**.

## Purpose & constraints (drive every design decision)

- **What the app is: a body-tracking input device / interface (API), a replacement for VR
  controllers.** It turns body and hand movements into the *standard input* of existing devices:
  a **gamepad** (e.g. Xbox layout) and **VR controllers (e.g. Valve Index controllers)**, and possibly a
  tracking-data API for other apps. Games/VR apps consume that input unchanged.
- **What the app is NOT: an exercise app.** Do **not** build exercises, repetition counting, scores,
  rehab programs or other activity logic into the app (user decision 2026-12-20). Health/sport/rehab
  gamification is a *use case* realized by games that consume our input. The app's job is generic,
  reliable, low-latency mapping: body → controls.
- Implications: tracking quality, latency and robustness matter. Mappings (which movement drives
  which button/axis/controller pose) are data/config, not hard-coded. Thresholds and ranges must be
  calibratable per person (e.g. limited range of motion). Body data is sensitive: process locally,
  no network calls at runtime except outputs the user configured.
- **Target hardware: low-end** (small computer / mini-PC + webcam). Optimize for low CPU,
  no GPU assumed. Prefer the light model variant, keep the capture resolution low, avoid per-frame
  allocations and redundant copies, and keep the UI optional or cheap (the tracking must not depend on it).
  The developer machine (Ryzen 7 5800XT, 16 threads) is much faster than the target: measure
  with limited threads (e.g. ort intra-op threads = 1–2) or `taskset -c 0,1` before declaring something fast enough.
- **Input devices:** webcam only for now. Later possibly a **depth camera (Orbbec)**. Keep
  the camera layer behind an abstraction so a depth source can be added without touching the
  pose/gesture code, and keep 2D keypoint logic open to an optional depth/z value.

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
- Bump the version on the feature branch as its last commit.
- **When a feature is finished: push the feature branch to `origin` and open a pull request
  to `main`** (`gh pr create --base main`). **Never push to `main` directly**, and don't merge
  PRs yourself unless the user asks. The user reviews/tests and merges on GitHub.
- After a PR is merged: `git switch main && git pull`, tag the merge commit `vX.Y.Z`
  (annotated), and push the tag only (`git push origin vX.Y.Z`). Delete the local feature branch.
- **Signed commits required:** GitHub `main` is protected and only accepts verified signatures.
  The repo-local git config signs every commit/tag with the user's SSH key (`gpg.format=ssh`,
  `user.signingkey=~/.ssh/id_ecdsa.pub`, `commit.gpgsign=true`, `tag.gpgsign=true`, local verification via
  `.git/allowed_signers`). The key must be registered on GitHub as a **Signing key**, and that has to happen
  *before* pushing: GitHub verifies signatures at push time. Never commit with `--no-gpg-sign`.
  If a branch has unsigned commits, re-sign it with `git rebase --force-rebase <base>` and force-push
  **that feature branch only** (`--force-with-lease`).
- `Cargo.lock` is committed (this is a binary crate).
- **Release packages (user request 2026-12-30):** `.github/workflows/release.yml` builds
  `scripts/package-linux.sh` (ubuntu-24.04, tar.gz; not 22.04: ort's prebuilt ONNX Runtime needs glibc 2.38) and `scripts/package-windows.ps1` (windows-latest,
  MSVC, zip); pushing a `vX.Y.Z` tag attaches both to a new GitHub release (`gh release create
  --generate-notes`). Pull requests and manual runs only keep them as workflow artifacts. Packages
  contain the app, the driver folder `oxr_camera/`, the models, the registration script and licenses.
- Remote: `origin` = GitHub `NilsBWinter/open-xr-camera-controller`, `gh` CLI is authenticated.

## Roadmap

| # | Step | Status |
|---|------|--------|
| 1 | UI window that shows the live webcam picture, with a camera picker | done: v0.1.0 (2026-12-20) |
| 2 | Pose estimation: MoveNet Lightning (ONNX via `ort`) + skeleton overlay in the UI | done: v0.2.0 (PR #1) |
| 2a | Performance pass for low-end hardware: ORT threads/spinning, bench tool | done: v0.2.1 (PR #2) |
| 2b | Hand state: open vs. closed per hand (no fine finger tracking needed). Idea: crop around MoveNet wrists → small hand-landmark model (e.g. MediaPipe 21-point) → classify from finger geometry | done: v0.7.0 (`feature/hand-state`): MediaPipe hand landmarks + tracking, `HandOpen` → analog LT/RT; user-tested 2026-12-20. Open: 2c |
| 3.1+3.2 | One Euro keypoint smoothing (tunable in UI) + 2D joint angles (shoulder, elbow, hip, knee × L/R) in side panel and on image (v0.3.0, PR #3) | user-tested 2026-12-20: angles look right; default smoothing OK |
| 3.3 | Generic input-mapping layer: body signals → controls (buttons with hysteresis, axes with range + dead zone), bindings as data, live Controls panel, sideways position + Set center (v0.4.0, PR #4) | user-tested 2026-12-20: arm gestures, position, panel OK |
| 4 | Output: virtual gamepad via Linux uinput (`evdev` crate), Xbox-style buttons + sticks (v0.5.0, PR #5) | done; browser test (controllertest.io) by user 2026-12-20: recognized, X fired |
| 2c | **Hands with arms hanging down** (known limitation of 2b): a lost hanging hand was never found again. Cause: pose crop too big for a fist (not the background). Fix: tighter pose crop + refinement from the failed attempt's landmarks; recorded hanging fists recovered 0% → 88–100%; live both fists found 89–100%, LT/RT 0.9–1.0 | done: v0.12.0 (`feature/hanging-arm-hands`), user-tested 2026-12-21 |
| 4a | Whole-body moves: jump (A), squat (X), step pulses on the left stick, jump lock + step lock (v0.6.0, PR #6) | done; user-tested with signal logs 2026-12-20; game test pending |
| 4b | Menu buttons: Start = both arms raised, held 1 s (generic button hold time); Back = arms crossed at the chest, held 1 s. First real game test (Godot demo) 2026-12-20 found the corrupt-frame freeze (fixed v0.7.1) and the missing Start | done: Start v0.8.0 (`feature/start-gesture`, user-tested in the game), Back v0.9.0 (`feature/back-gesture`) |
| 5 | Output: VR controllers (Valve Index style) via our own SteamVR/OpenVR driver fed by the app over local UDP. User choices 2026-12-21: **support both** headset-on (hands relative to the Index HMD) and no-headset (fixed space); **thin C++ driver**, all logic in Rust | in progress (`feature/vr-driver`) |
| 5a | Driver skeleton: `vr-driver/` C++ driver adds two controllers at a fixed pose; `scripts/register-vr-driver.sh` | done: loads in the snap SteamVR, both controller icons green (user-checked 2026-12-21) |
| 5b | App → driver UDP link: hand positions → controller poses, relative to the HMD (or a fixed head). Part 1: `src/vr.rs` sends both hands (body frame, meters) + velocity to `127.0.0.1:41700`; driver places them at the HMD's raw pose, turned by the saved facing yaw, grip pitched 65° down. Part 2: depth from arm foreshortening with a T-pose **Calibrate** button (7 s countdown, 1 s measure; arm lengths + facing yaw), dead zone, averaged body unit, smoothing, perspective correction; UI: 🥽 VR output, Height, Width, Calibrate, "forward L/R" in the status bar | done, user-tested 2026-12-21: controllers at the sides with hanging arms, facing front, move forward when reaching, no shaking. Forward reach probably short (log: T-pose upper arm 0.44 vs 0.50–0.59 in other poses) |
| 5c | Inputs (user choices 2026-12-21: VR targets in the presets, grip/trigger from finger curl, walk by stepping in place, strafe by side steps). Part 1: `Target::Vr*` (trigger, grip, A, B, system, stick click, stick X/Y per side) in the mapping editor; signals `FingerCurl(finger, side)` + `GripCurl(side)`; built-in preset **"VR"** (`mapping::vr_bindings`: index curl 0.4–0.65 → trigger, grip curl 0.4–0.85 → grip); `vr::vr_inputs` sends them in wire v5; driver creates the Index inputs (trigger/grip value + click/touch/force, a/b/system, thumbstick). Curls smoothed in the `HandTracker` (0.4), duplicate-hand guard, curls 0 while a hand hangs (`relax_hanging`, wrist < −0.7 body units below the shoulder), finger curl blended from 3D joint angles and 2D reach by palm facing. Part 2 (v0.19.0): `Signal::Walk` from `FloorTracker` step detection (one foot > 0.12 body units over its floor and back < 0.05, landing ≤ 0.3 bu sideways from the lift-off, the other foot down; full for 0.7 s after a step, ramp 0.3 s) → left stick Y; `BodyX` (as in the gamepad preset, recenter 0.8) → left stick X | part 1 user-tested 2026-12-30: hanging hands quiet, trigger works with the palm toward the camera; right hand worse than left. Part 2 user-tested 2026-12-30: walking and strafing work, no false walks in 14 min of log; steps slower than ~1/s give short pauses (raise `WALK_HOLD` if that bothers) |
| 5d | Hands instead of controllers (user request 2026-12-21; order agreed: 5b depth → 5d hands → 5c inputs). Part 1: finger curl per finger from the hand model's **3D world landmarks** (joint angles; `Hand::finger_curls`), smoothed, sent in wire v2; driver fills the SteamVR hand skeleton + `/input/finger/*`, presents as Index (`knuckles`). Part 2: palm rotation from the world landmarks (`Hand::palm_rotation`, crop rotation undone, camera → body frame with OpenVR axes); the driver builds the same palm frame (`quat::palm_frame` ↔ `PalmFrame`) from the skeleton in controller space and aligns controller rotation + skeleton wrist to the real palm/wrist (wire v3). Short dropouts (≤ 0.4 s) hold the last position. Prediction: each packet carries the data age (capture → send + "Prediction" setting, default 50 ms; wire v4), driver sets `poseTimeOffset` (≤ 0.25 s) | part 1 + 2 user-tested 2026-12-21 in Aperture Hand Lab: fingers follow (left better than right), rotation works, no flicker after the hold, 50 ms prediction feels best. Open: position "a bit off" (check after a proper camera placement, see 8). **Rotation prediction + smoothing (v0.20.0, `feature/vr-rotation-prediction`):** wire v6 adds the palm's angular velocity per hand (from consecutive smoothed rotations, world frame assumed — the OpenVR header doesn't say; zero on a > 0.7 rad/frame glitch, soft dead zone 1 rad/s, cap 6 rad/s); driver sets `vecAngularVelocity` (turned by the facing yaw). One Euro filters on the VR hand positions (per axis, beta 3) and palm rotations (adaptive nlerp, cutoff driven by the averaged residual turn, beta 0.5); "Smoothing" setting 0–100 % (min cutoff 3 Hz·0.1^s, default 75 %, saved). `WristGuard` keeps each pose wrist on its own track before placing: undoes swaps, drops jumps > 15 bu/s (believed after 0.3 s), drops the wrist that collapsed onto the other hand | user-tested 2026-12-30: first version flipped hands (unfiltered jitter → huge angular velocity), raw palm jitter ~10°/frame at rest; with smoothing "much calmer", 75 % best; no more swaps. Known limit: crossed arms / one hand in front of the other feel "a bit weird" (occlusion, single camera) <br>**Hand position (v0.21.0, `feature/hand-wrist-position`):** up/down + sideways from the pose wrist plus a smoothed offset to the hand model's wrist (follow 0.3/frame while found, fade 0.05/frame when not; the hand model finds a hand in ~½ the frames, the wrists are ~0.08 bu apart, hard switching made the hands hop and the reach spring back "like an elastic band"); the hand wrist must lie ≤ 1.4 forearms from the elbow (else ≤ 0.4 bu from the pose wrist). **Depth stays from the pose wrist** (as calibrated); the hand wrist places the hand only while the pose lost the wrist. Calibrated arm lengths are saved (`vr-arms`) and loaded at start (uncalibrated default arms read stretched in 81 % of frames → no reach). **Reach** scale setting (default 130 %, user-chosen): MoveNet keypoints sit inside the joints, so the calibrated arms are short (max reach 0.45 m for a 1.81 m person, real ~0.6 m). Calibrations vary (forearm 0.39–0.50 bu between two runs) | user-tested 2026-12-30: hand position and one-hand-in-front better, no elastic reach from the start, no left/right difference, Reach 130 %. **Known limit, staggered stance:** one foot forward turns the torso (shoulder width/torso 0.74 → 0.57, nose turn 0.17 > 0.12): the far hand jitters 3–5× more (raw palm turn 600–1200°/s), wrist score 0.66 → 0.45, hands offset, fingers worse. Options: torso-turn compensation, in-headset warnings |
| 6 | Tracking-data API for other apps (e.g. OSC/UDP or WebSocket) | idea |
| 7a | Mapping profiles: TOML files per game, picker + ⟳ reload + "Save copy" in the toolbar, last profile remembered, live switch without reconnecting the gamepad | done: v0.13.0 (`feature/mapping-profiles`), user-tested 2026-12-21 |
| 7b | Mapping editor in the UI + preset management (user request): "✏ Edit" in the Controls panel (target ← signal, Button/Axis, numbers, 🗑, ↺ back to original, + Add, live apply), 💾 Save / Save as new preset… / ↶ Revert; locked "🔒 Default (original)"; ⋯ menu New/Rename/Delete | done: v0.14.0 (`feature/mapping-editor`), user-tested 2026-12-21 |
| 8 | **Placement guide / setup calibration:** help the person stand where tracking works well. Ideas: check that the needed joints are visible with a margin to the frame edges, body height in a good range (not too close/far), roughly centered; show live guidance on the video ("step back", "move left", target outline, green when good); optionally a short setup wizard that also sets the center (`Calibration`) and later per-person ranges . **Addition (user, 2026-12-21):** during VR calibration, show the person when they stand in the best position, square/parallel to the camera (e.g. from left/right shoulder and hip symmetry and depth), since a turned camera or body skews the hands. **Part 1 (v0.18.0 branch `feature/placement-guide`, user choices 2026-12-30: square, distance, centered, gate the calibration):** `placement.rs` `PlacementGuide` checks per frame, with hints in the person's own directions (camera image left = their right): distance (T-pose span 2.65 body units ≤ 90 % of the width, head/hips inside, torso ≥ 15 % of the height), centered (shoulders' midpoint within ±8 % of the width), facing (nose offset from the shoulders' midpoint ≤ 0.12 shoulder widths, the only single-camera cue for the turn direction; to tune). Shown on the video while VR is on; the T-pose countdown (now 3 s) starts once all checks held 1 s. Signal log columns "placement off center/turn". Hints only on screen: a headset wearer can't see them (later: SteamVR overlay or sound) | part 1 user-tested 2026-12-30: all hints point the right way, the gated calibration works <br>**Part 2, voice hints (v0.22.0, `feature/voice-hints`, user choices: spoken, always while VR is on):** `voice.rs` `Voice` speaks `Placement::spoken_hint` (distance + side combined, e.g. "step back and to your right": with one hint at a time a close, off-center person only heard "step back") once a problem lasted 2 s, repeats every 5 s (8 s felt sparse), "good" after 1 s fine; calibration: "T-pose in 3", "2", "1", "hold", "calibrated"/"calibration failed, try again" (no hints during countdown/measuring). `Speaker` worker thread, newest phrase wins. Linux: `espeak-ng --stdout | pw-play --target <sink>`, the sink found in `pw-dump` by the active output route's `device.product.name` "Index HMD" (the Index's DP audio; SteamVR doesn't switch the default output on Linux, the voice played on the PC speakers); fallback `spd-say` (default output). Windows: System.Speech via PowerShell (untested). 🔊 Voice checkbox (saved). App log prints `Voice: <phrase>` | part 2 user-tested 2026-12-30: heard in the headset, all hints incl. combined ones; voice sounds robotic (later: better TTS, e.g. piper). Mark test: lens fine (≤ 5 % size change at the edges); bigger at the edges before = stepping forward while stepping sideways. Head check fixed in v0.22.1: the head top is estimated from the highest eye/ear (else the nose) as 0.6 × its height above the shoulder line above it; without a face point 0.65 body units (was 0.9 ≈ 0.47 m, real ~0.33 m → "step back" too often); user-tested 2026-12-30: no "step back" on the marks anymore |

## Architecture

- `src/main.rs`: `eframe`/`egui` app. Toolbar with a camera ComboBox + refresh,
  central panel shows the frame scaled to fit (aspect kept), status bar shows the format and FPS.
- `src/camera.rs`: `list_cameras()` and `CameraWorker`. The worker owns a background
  thread that opens the camera with `nokhwa`, decodes each frame to RGB and stores the
  **newest** frame in `Arc<Mutex<Shared>>` (older ones are dropped, never queued), then calls a
  callback (`ctx.request_repaint()`). Dropping the worker stops and joins the thread,
  which releases the device. Switching cameras = drop the old worker, start a new one.
- **Terminology:** the UI says **"Preset"** (user's word); code and files say profile (`profile.rs`, `ProfileEntry`,
  `profiles/` folder). The built-in one is shown as "🔒 Default (original)" (`preset_label`) and is never written:
  saving edits of it goes through "Save as new preset…" (name dialog).
- **Mapping editor** (`App::mapping_editor`, `editing`/`unsaved` flags): every change sets `Shared.new_bindings`;
  the capture loop calls `Mapper::set_bindings`, which keeps the floor, locks and (if every binding keeps its signal)
  per-binding state, so dragging a threshold doesn't restart holds; it returns whether the signal-log columns
  changed. While `unsaved`, the preset picker is locked (no silent loss). Number speed by unit: degrees 0.5/whole,
  others 0.01/2 decimals. `switch_kind` converts Button ↔ Axis over the same range. ↺ uses
  `profile::original_kind` (default binding with the same signal and target). Preset dialogs: `PresetDialog`
  shown in an `egui::Modal` (`Id::unique`; `Id::new` is deprecated in egui 0.38).
- `src/profile.rs`: mapping profiles. Built-in "Default" (`default_bindings()`, `path: None`) + `*.toml` in
  `<config>/profiles/`, listed by file stem. Format: `[[binding]]` with `signal = "<key>"`, `target = "<key>"` and
  `button = { on, off, hold }` or `axis = { from, to, bipolar, deadzone, recenter }` (defaults 0/false), optional
  top-level `description`. Keys: `Signal::key()` (`arm_raise.right`, `angle.elbow.left`, `both_arms_raised` …,
  `Signal::all()` lists every signal) and `Target::key()` (`a`, `lb`, `back`, `left_stick_x`, `lt` …,
  `Target::ALL`). Signal/Target deserialize by key with an error listing valid names; `ControlKind` derives serde
  (`#[serde(flatten)]` in `Binding`, integers accepted). Files are written by `to_toml()` (hand-formatted inline
  tables, `{f32}` prints 0.2 not 0.20000000298; header comment explains the format and lists all keys);
  `create`/`rename`/`delete` (refuse the built-in) with `validate_name` (non-empty, ≤ 60 chars, no
  `/ \ : * ? " < > |`, no leading dot, unique ignoring case, "Default" always taken); file = `<name>.toml`, spaces
  allowed. `save()` overwrites a preset file and keeps its `description` (hand-written comments are lost). Profile switch: `App::apply_profile` → `Shared.new_bindings` →
  capture loop builds a new `Mapper` on the next frame (camera and virtual gamepad stay open; the signal log writes a
  new header row). A load error keeps the current mapping and shows red in the status bar.
- **`vr-driver/`** (C++17, built by `make -C vr-driver`, also run by `scripts/register-vr-driver.sh`): SteamVR driver
  `oxr_camera`. `src/driver.cpp` = `HmdDriverFactory` → `Provider` (IServerTrackedDeviceProvider_004) → two
  `Controller`s (ITrackedDeviceServerDriver_005, serials `oxr_camera_left/right`, role hint, render model borrowed
  from `{indexcontroller}valve_controller_knu_1_0_left/right`, **controller type `knuckles` + Valve's input profile
  `{indexcontroller}/input/index_controller_profile.json`** since 5d); poses, hand skeleton
  (`/input/skeleton/left|right`) and `/input/finger/*` pushed in `RunFrame`. Skeleton bones from Valve's
  handskeletonsimulation sample, vendored unchanged in `vr-driver/third_party/openvr_samples/` (BSD, compiled with
  `-w`). Wire format v2 (`src/vr.rs` ↔ `Packet`): per hand valid, fingers_valid, pos, vel, 5 curls. Driver folder
  `vr-driver/oxr_camera/` (`driver.vrdrivermanifest` with `alwaysActivate`, built
  `bin/linux64/driver_oxr_camera.so`, git-ignored). Valve header vendored in `vr-driver/third_party/openvr/`
  (`openvr_driver.h` SDK 2.18.4 + BSD LICENSE), included with `-isystem` (its own warnings). Linked with
  `-static-libstdc++ -static-libgcc`; still needs glibc 2.38 (fine: the Steam snap's base core26 has 2.43). Keep it
  thin: a driver crash takes SteamVR down.
- `src/settings.rs`: settings kept across restarts as plain files in `$XDG_CONFIG_HOME/open-xr-camera-controller/`
  (no serde/eframe persistence needed). `last-profile` = profile name. `last-camera` = name of the camera that last delivered a frame (names, not
  indices: indices change on replug). `startup_order()` puts it first. `App` tries cameras in that order and moves on
  when one fails before its first frame (`fallbacks`, `got_frame`); a camera picked by hand clears the fallbacks and
  shows its error.
- `src/pose.rs`: `PoseEstimator` (MoveNet via `ort`), `Joint` enum (17 COCO joints in
  model order), `BONES`, `Pose`/`Keypoint` in **frame pixel coordinates**. Frames are
  letterboxed (padded to a square, centered, black) then bilinear-resampled to 192x192.
  The model coordinates are mapped back through the same letterbox.
- Pose runs on the capture thread right after decoding, and the `Pose` travels inside `Frame`
  so overlay and image always match. If the model fails to load, video still works and
  `Shared.pose_error` is shown in the status bar.
- `src/smoothing.rs`: `PoseSmoother` = One Euro filter per joint and axis, on coordinates normalized
  by frame height (resolution-independent). Joints below `MIN_SCORE` reset their filter (no dragging
  toward garbage). dt outside 1 ms..0.5 s restarts all filters. Defaults `min_cutoff = 1.0 Hz`, `beta = 5.0`.
  The UI owns the `SmoothingConfig` and pushes it into `Shared` each frame (survives camera switches).
  `Frame` carries `pose` (smoothed: use for everything) and `raw_pose` (debug comparison only).
- `src/angles.rs`: `AngleKind::{Shoulder, Elbow, Hip, Knee}` × `Side::{Left, Right}`, angle at the
  middle joint in degrees (180 = straight), `None` if a joint is below `MIN_SCORE`.
  Shoulder = hip–shoulder–elbow (arm raise vs torso), hip = shoulder–hip–knee.
- `pose::MIN_SCORE` (0.3) is the single visibility threshold used everywhere.
- `src/signals.rs`: `Signal` = generic continuous body measurements: `Angle(kind, side)`,
  `KneesAngle` (avg), `HandHeight(side)` (+ = wrist above shoulder, not in the default mapping),
  `ArmOut(side)` (arm direction vs torso: 1 = horizontal outward, 0 = down or straight up, < 0 = across the body),
  `ArmRaise(side)` (arm elevation vs torso in degrees: −90 down, 0 horizontal, 90 up), `BodyX` / `HeadX`
  (horizontal position in the frame, 0 = center, ±1 = frame edge; body = hip center, fallback shoulder center;
  head = nose, fallback ears), `Lean` (+ = toward the person's right). `ArmOut`/`ArmRaise` share `arm_direction()`:
  shoulder → **wrist**, falling back to shoulder → elbow when the wrist isn't tracked. Positions in **body units** =
  torso length (shoulder center → hip center); if hips aren't visible, shoulder width × 1.4. Directional signs
  follow the person's own right/up. `Pose.frame_width` is carried so frame-relative signals work.
- `Calibration` (signals.rs): per-person adjustments applied by the mapper after `Signal::value`. Currently
  `center_x` ("Set center" button: the player's current `BodyX` becomes neutral for `BodyX`/`HeadX`).
  The UI owns it and pushes it into `Shared` each frame, like `SmoothingConfig`. A yellow line on the video marks the center.
- `src/mapping.rs`: `Binding { signal, kind, target }`. `ControlKind::Button { on, off }` with hysteresis
  (`on > off` → triggers on high values, `on < off` → on low values). `ControlKind::Axis { from, to,
  bipolar, deadzone, recenter }` (`to < from` inverts, output rescaled after the dead zone; `recenter` > 0 s =
  high-pass: the neutral point follows the signal with that time constant, so a step gives a stick *pulse*
  and standing still is neutral; the neutral is re-learned after a dropout). `Target` = Xbox-style
  controls (A/B/X/Y, bumpers, Start/Select, D-pad, sticks −1..1, triggers 0..1). **Safety rule:** signal
  missing for longer than `DROPOUT_GRACE` (0.25 s) → button released, axis neutral; shorter dropouts hold
  the last output (prevents flicker from single low-confidence frames). `Mapper` runs on the capture thread (outputs must work
  without the UI). The App owns `bindings` and passes a clone to `CameraWorker::start`. `Frame.controls` has
  one `ControlState { signal, output }` per binding.
  **Locks** (after all bindings are evaluated): `JUMP_LOCK` — while the Jump binding is on and 0.4 s after,
  every other output is 0 (arm swing, landing squat); `STEP_LOCK` — while the BodyX axis is non-zero and
  0.8 s after, Lean outputs are 0 (a step tilts the torso). Held gestures resume after a lock.
- `src/motion.rs`: `FloorTracker` (owned by the `Mapper`) = stateful signals. Floor per foot from ankle y:
  follows lower feet fast (0.1 s), higher feet slowly (0.6 s); relearned when ankles reappear after > 0.3 s
  (a stale floor faked jumps); forgotten after 3 s (bridges a deep squat, where ankle confidence drops to
  0.2). Resting shoulder level: follows up fast (0.25 s), down very slowly (10 s), frozen while the feet are
  off the floor. `jump()` = shoulder rise above rest in body units, only while both feet rise > 0.07
  (`feet_rise()`). `shoulder_height()` = shoulders above the remembered floor in shoulder widths (glitch guard:
  width ≥ 0.3 body units). `Signal::Jump` and the mapper's `ShoulderHeight` come from here.
- Default mapping (`default_bindings()`): right arm raised (ArmRaise on 60° / off 45°, hold 0.2 s) → **Y**, left → B;
  right/left arm out sideways (ArmOut on 0.9 / off 0.75) → RB/LB; **jump (shoulder rise on 0.25 / off 0.12) → A**;
  **squat (ShoulderHeight on 3.1 / off 3.25 shoulder widths) → X**; step sideways (BodyX −0.2..0.2, dead zone 0.25,
  recenter 0.8 s) → left stick X; lean (−0.25..0.25, dead zone 0.2) → right stick X; **hand closed → RT (right) / LT
  (left), analog** (HandOpen 1.6 → 0 .. 1.0 → 1, dead zone 0.1; user chose analog over on/off, for a VR grip later);
  **both arms raised (`BothArmsRaised` = min of both ArmRaise, on 60° / off 45°, hold 1 s) → Start**;
  **arms crossed (`ArmsCrossed` = horizontal wrist gap in body units, on < 0.3 / off > 0.45, hold 1 s) → Back
  (`Target::Select`, BTN_SELECT, labeled "Back")**. Buttons have a
  `hold` time (`ControlKind::Button { on, off, hold }`, `Mapper::active_for` tracks how long the condition is true;
  output only after `hold`; a dropout past the grace restarts the hold). **Combined gestures mute their parts**
  (`Signal::parts()`: BothArmsRaised = ArmRaise L+R; `Mapper::muted`): while Start's condition is true, Y/B output 0,
  and each stays muted until its own condition ends, so lowering the arms one by one doesn't press Y/B. Y/B hold 0.2 s
  (`ARM_RAISE_HOLD`) catches the ~0.13 s between the two arms when raised together; a slow second arm can still flash
  Y/B briefly (live test: 0.3 s once). User: 0.2 s feels fine, keep it (2026-12-21).
  Raise and out are **geometrically exclusive**: above 45° elevation ArmOut ≤ cos 45° = 0.71, below its 0.75 off-threshold.
- `src/gamepad.rs`: `VirtualGamepad` = uinput device "Open XR Camera Controller" with **Xbox 360 USB ids
  (045e:028e)** so games/SDL/Steam know the layout. Keys BTN_SOUTH/EAST/NORTH/WEST (A/B/X/Y), TL/TR, START/SELECT
  (+ MODE, THUMBL/R advertised only); axes ABS_X/Y/RX/RY ±32767 (**evdev Y: + = down**, mapping + = up, so it's negated),
  ABS_Z/RZ triggers 0..255, ABS_HAT0X/Y D-pad −1..1. `GamepadState::from_controls` merges bindings (buttons OR,
  sticks strongest, triggers max); only changed values are emitted. Created by the capture loop while
  `Shared.gamepad_enabled` (UI toolbar "🎮 Gamepad output", **off at start**); dropping it emits neutral first.
  `Shared.gamepad_status` shows the node or error in the status bar.
- `examples/pad_monitor.rs`: reads the virtual pad like a game and prints every change (survives the device
  coming and going). Run in the background with `stdbuf -oL … > log` and analyze the log (presses, overlaps,
  stick distribution). `cargo test -- --ignored` runs a real-uinput round-trip test.
- UI draws the skeleton with egui's painter over the image rect, clipped to it (joints with score < 0.3 hidden),
  "Show skeleton" toggle, status bar shows inference ms. Side panel has a fixed width (380). The Controls grid
  uses fixed-width cells (`fixed_width()` helper) and non-wrapping labels.
- **Readout rate:** displayed numbers (control values, angles, positions) refresh every `READOUT_INTERVAL`
  (150 ms, user-tuned: 33 ms is tiring, 250 ms felt slightly slow) from `readout_pose`/`readout_controls`. Lights, bars and
  skeleton stay live at camera rate.
- **Signal log for tuning:** run with `OXR_SIGNAL_LOG=<file.csv>` and the capture loop writes one CSV row per
  frame: every bound signal value and output, extra signals (Squat, ShoulderHeight, KneesAngle), feet rise,
  shoulder-rise jump, hand presence + openness per side (also below the presence threshold), and joint
  confidences (incl. elbows/wrists). Workflow that worked: ask the user for a scripted sequence
  (stand 5 s, 3 squats, 3 jumps, steps, lean), then list output transitions and bucket the values in
  0.5 s windows with Python. Thresholds were set from these numbers, not guessed.
- **Self-screenshots for debugging:** run with `OXR_SCREENSHOT_DIR=<dir>` and the app saves its own window
  every 250 ms as `shot-NNNN.ppm` (max 400) via `ctx.request_screenshot`. Convert with Python PIL
  (`python3 -I`, available) to PNG and view them; compare crops across shots to detect layout jitter.
- **Frame and hand-crop dumps** (`src/debug_dump.rs`, v0.12.0): `OXR_FRAME_DIR=<dir>` saves camera frames,
  `OXR_HAND_CROP_DIR=<dir>` the 224×224 hand-model inputs as `<ms>-<side>-<tracked|pose|refined>-p<presence>.ppm`, both
  every 250 ms (max 1000), names start with ms since start so they line up. **Offline crop tuning:**
  `OXR_EVAL_FRAMES=<frames dir> cargo test --release eval_crops -- --ignored --nocapture` runs MoveNet + the hand model
  on every recorded frame (no tracking = recovery case) and prints CSV presence per crop variant, with and without
  refinement. Record once with the user, then tune offline instead of asking for repeated live tests.
- Later stages (gestures, gamepad) should also run off the UI thread and publish
  results through the same shared-state pattern.

## Tech choices (and why)

- **UI: `eframe`/`egui`** rather than `minifb`: we will need widgets (camera picker,
  skeleton overlay, mapping editor), and egui is immediate-mode and simple.
- **Camera: `nokhwa` with `input-native`** (V4L2 on Linux). Request
  `RequestedFormatType::Closest(640x480 MJPEG @30)`: pose models need small inputs, and
  decoding full-HD MJPEG per frame wastes CPU.
- **Pose: MoveNet Lightning ONNX** from Hugging Face `Xenova/movenet-singlepose-lightning`
  (`onnx/model.onnx`, fp32, 9.4 MB, Apache-2.0). Fetched by `scripts/download-models.sh` into
  `models/` (git-ignored, never commit model files). I/O: `input` int32 `[1,192,192,3]` RGB 0..255 →
  `output_0` f32 `[1,1,17,3]` = (y, x, score) normalized. CPU inference ≈ 8 ms/frame in a debug build.
- **Hands: MediaPipe hand landmark ONNX** from OpenCV Zoo (`opencv/handpose_estimation_mediapipe`,
  `handpose_estimation_mediapipe_2023feb.onnx`, fp32, 4 MB, Apache-2.0) → `models/hand-landmark.onnx` (download script).
  I/O: `input_1` f32 `[1,224,224,3]` RGB 0..1 → outputs by index: 0 = 21×(x,y,z) in input pixels, 1 = presence 0..1,
  2 = handedness, 3 = world landmarks. No palm detector: `hand::HandRoi::from_pose` crops a rotated square from the
  forearm (side 0.9 × forearm, min 0.32 × torso, center 0.2 × side past the wrist, fingers up; was 1.3/0.45/0.3 until
  v0.11, too big for a fist, see gotchas). Loaded into the pose
  model's ORT `Environment` (`PoseEstimator::env()`, `Environment` is a cheap `Clone`/Arc). Runs on the smoothed pose,
  outside the `Shared` lock, before the mapper. **`hand::HandTracker`** (MediaPipe-style): after a found hand, the next
  crop comes from its landmarks (`HandRoi::from_landmarks`: up = wrist → middle MCP, palm = max(length, 1.2 × MCP width),
  size 2.8 palms, center 0.9 palms past the wrist, so it doesn't shrink when the fingers close). Dropped for the pose crop
  when it disagrees (center > 1 pose-crop away, size off by > 2.5×). **Refinement** (v0.12.0): when the pose crop doesn't
  find the hand, a crop from that attempt's (rough) landmarks is tried once more if it agrees with the pose crop. At
  most three runs per hand (tracked, pose, refined); the extra run only happens while a hand is lost.
  Tracking keeps raised hands near the head, where MoveNet loses the wrist.
- **Hand signal `Signal::HandOpen(side)`** = `Hand::openness()`: mean distance of the 4 fingertips (not the thumb) from
  the wrist in palm lengths. Logged: fist 0.7–1.0, open 1.7–2.4 (dips to 1.5–1.7). Evaluated by the `Mapper` from the
  `hands` slice (`Mapper::update(pose, hands, dt, cal)`); `Signal::value` returns `None`. Only hands with
  `presence ≥ MIN_PRESENCE` count; otherwise the normal dropout grace releases the trigger.
  Release cost ≈ 3.3 ms per hand (≈ 6.5 ms both) vs. pose ≈ 5.5 ms. `MIN_PRESENCE` 0.5.
- **ONNX Runtime: `ort` 2.0.0-rc.15** with `default-features = false` and
  `["std", "download-binaries", "copy-dylibs", "tls-rustls", "api-31"]`. The default
  `tls-native` needs OpenSSL dev headers + pkg-config, which aren't installed. rustls avoids that.
  API in this version: `let env = ort::init().build()?; Session::builder(&env)?.commit_from_file(..)`
  (keep `env` alive), inputs via `TensorRef::from_array_view(([1,192,192,3], &buf[..]))` and
  `ort::inputs!["input" => t]`, outputs via `outputs["output_0"].try_extract_tensor::<f32>()`.
  No `ndarray` needed.
- **ORT threading: `PoseConfig { threads: 2, spinning: false }` (default).** Measured on the dev
  machine (release build, 640x480 @30 fps): ORT's default (all cores, spinning) burns **~560% CPU**
  (idle threads busy-wait) for 2.9 ms inference. Spinning off: 49% / 3.7 ms. 2 threads: **35% / 5.3 ms**.
  1 thread: 29% / 7.4 ms. 2 threads keeps headroom for slower mini-PC CPUs. Always disable spinning.
- **Measuring CPU:** `cargo run --release --example bench` (env `CAM`, `T`, `SPIN`) prints per-stage
  timings and process CPU%. **`taskset` does not constrain ORT** (it sets its own thread affinity), so
  simulate weak hardware by limiting ORT threads, not with taskset. Release numbers (dev machine): MJPEG decode
  640x480 ≈ 2.2 ms, letterbox+inference ≈ 5 ms. Whole app with UI ≈ 30% of one core, ~150 MB RSS.
- **`[profile.dev.package."*"] opt-level = 3`** in Cargo.toml: dependency code (JPEG
  decoding, later the model runtime) is unusably slow unoptimized; our own crate stays a fast debug build.
- Rust edition 2024 (let-chains are available).

## Windows (port started 2026-12-30)

- Same PC as the Linux setup, dual boot (Windows 11). Since 2026-12-31 the user also develops and tests
  directly on Windows: Rust 1.101 (MSVC target), Visual Studio 2026 Community with C++ tools, Git Bash +
  PowerShell 5.1 (messages in German), `gh` at `C:\Program Files\GitHub CLI\gh.exe`, commits signed with
  `~/.ssh/id_ed25519` (repo-local config, `.git/allowed_signers`). Webcam PC-LM1E = nokhwa index 1 here (MSMF;
  status bar shows "@ 1 fps" as the format rate, actual ~30 fps); debug build pose ≈ 11 ms.
- **Local setup after a clone or `cargo clean`:** `bash scripts/download-models.sh` (Git Bash),
  `powershell -ExecutionPolicy Bypass -File scripts\download-onnxruntime.ps1` (puts the ORT DLLs into
  `target\debug` and `target\release`, otherwise the pose model fails to load), driver:
  `scripts\build-vr-driver.ps1` → `vr-driver\oxr_camera\bin\win64\driver_oxr_camera.dll`, then
  `scripts\register-vr-driver.ps1` (SteamVR's `vrpathreg.exe adddriver`; SteamVR's registry is
  `%LOCALAPPDATA%\openvr\openvrpaths.vrpath`). Package: `scripts\package-windows.ps1` (calls both scripts) →
  `dist\…-windows-x64.zip`. In PowerShell a plain `bash` is WSL's launcher (no distro installed): the package
  script uses Git's `bin\bash.exe`.
- **The SteamVR driver must be built with MSVC, never MinGW:** GCC passes a returned struct's hidden
  pointer in RCX and `this` in RDX, MSVC the other way round, so `DriverPose_t GetPose()` called by
  SteamVR would write over the driver's object (checked in GCC 13's assembly). The app `.exe` is fine
  with either (it talks to the driver over UDP only). `/MT`: the DLL needs only WS2_32 + KERNEL32.
- ONNX Runtime on Windows: `ort` feature `load-dynamic`, Microsoft's `onnxruntime.dll` 1.31.0 (CPU,
  pinned SHA-256 in `download-onnxruntime.ps1`) loaded explicitly from the exe's folder (Windows 11 has an
  older one in System32). pyke's prebuilt ort for MSVC links statically but needs `DirectML.dll` (18 MB, no
  license file in the download) and the MSVC C++ runtime (checked 2026-12-31 with dumpbin), so it was not
  used; it has none for windows-gnu.
- Platform code: gamepad = `gamepad/uinput.rs` (Linux), `gamepad/vigem.rs` (Windows: Xbox 360 via ViGEmBus,
  crate `vigem-client` 0.1.4, pure Rust; needs the ViGEmBus driver installed once by the user, else the status bar
  says "ViGEmBus driver not installed"; `GamepadState` is converted per report: Y negated for XInput, hat → D-pad
  flags; status shows "XInput player N"; **a report sent while no program reads the pad fails with win error 259**
  (ERROR_NO_MORE_ITEMS): ignored like the official ViGEmClient does (only ACCESS_DENIED = pad gone is fatal) and
  repeated next frame; user-tested in `joy.cpl` 2026-12-31) or `gamepad/unsupported.rs` (other systems); `pad_monitor` prints a note off Linux; settings in
  `%APPDATA%\open-xr-camera-controller\` (unless `XDG_CONFIG_HOME` is set); models found in the working folder, else next to the exe or up to 3 folders
  above it (`pose::find_file`: a double-clicked `target\release\…exe` runs in `target\release`); driver sockets via Winsock; voice via System.Speech.
- No Pillow: convert `OXR_SCREENSHOT_DIR` PPMs with a small pure-Python PNG writer (zlib + struct).

## Environment facts (developer machine, Linux)

- Cameras (nokhwa indexes): **0 = "3D Camera: eTronVideo"** (stereo, only 1920x960
  MJPEG/YUYV at 15/30/45/54 fps; probably two 960x960 views side by side),
  **2 = "PC-LM1E Camera"** (normal webcam, 160x120 … 1280x720, 640x480 MJPEG @30).
  Indexes 1 and 3 are V4L metadata nodes: opening them fails with
  "Could not get device property CameraFormat", so `list_cameras()` filters them out.
- `/dev/video*` is accessible to the user (ACL). **`/dev/uinput`**: root-only by default, but on the dev machine
  the Steam snap's udev rule (`/etc/udev/rules.d/70-snap.steam.rules`, uaccess) gives the logged-in user an ACL,
  so no own rule was needed. A target mini-PC without Steam needs a rule, e.g.
  `KERNEL=="uinput", SUBSYSTEM=="misc", TAG+="uaccess", OPTIONS+="static_node=uinput"`
  (or `GROUP="input", MODE="0660"` + user in `input`). The created event node is readable by the user (joystick uaccess).
- **SteamVR needs the native Steam package, not the snap** (2026-12-21): in the Steam snap the compositor fails
  (`CHmdWindowSDL: Couldn't create wayland display`, popup "Failed to connect to window manager (497)"); Valve: the
  snap/flatpak break DRM leasing. The user switched to Valve's `steam.deb` (`steam-launcher`, udev rules
  `60-steam-vr.rules`); the snap was removed. With native Steam on **GNOME 50 Wayland + AMD RX 6900 XT** direct mode
  works (`Acquired drm display!`, 120 Hz). Paths: SteamVR `~/.local/share/Steam/steamapps/common/SteamVR`, logs
  `~/.local/share/Steam/logs/` (`vrserver.txt`: driver lines prefixed `oxr_camera:` / `[oxr_camera]`;
  `vrcompositor.txt` for display), registry `~/.config/openvr/openvrpaths.vrpath` (the register script handles
  native and snap registries; SteamVR must be closed). **First-run setup** wants sudo for
  `setcap CAP_SYS_NICE=eip …/bin/linux64/vrcompositor-launcher`, but its zenity prompt fails (missing GTK2) and it logs
  "user declined superuser request": run that setcap by hand. Read poses headless: `cd …/SteamVR/bin/linux64 &&
  LD_LIBRARY_PATH=$PWD ./vrcmd --pollposes` (CSV: index, x, y, z, rotation; works while vrserver runs).
- **Index USB trouble:** the headset's USB HID parts dropped out several times (`Lighthouse IMU HID device error`,
  then lighthouse "Unable to read device config … Rejecting it" and a watchdog abort = error 301); after a power cycle
  the port gave `device descriptor read … error -110`. **A PC reboot fixed it.** Not related to our driver.
- **Driver poses are in SteamVR's raw tracking space**, not the room-setup (standing) space: a fixed y = 1.1 floated
  far above the user's head (raw origin is set by the base stations). Place controllers relative to the HMD's raw
  pose (`GetRawTrackedDevicePoses`), which is in the same space.
- **Hands overshoot sideways in VR (2D → 3D):** the camera sees hands in front of the body enlarged *about the image
  center* (perspective), so x measured from the shoulder center is too big; a one-sided offset appears when the person
  isn't centered or the camera is turned (user test 2026-12-21: camera on a tripod turned a bit, little room). The
  Width setting (`vr-width-scale`, default 100 %) remains as a fine-tune; 5b part 2 corrects perspective about the image
  center with the estimated depth (assumed webcam HFOV 65°); a placement guide (roadmap 8) would help to stand centered.
- **VR depth from a 2D camera (5b part 2, logs 2026-12-21, `OXR_VR_LOG=<file.csv>` writes per hand and frame: body
  unit, seen/calibrated segment lengths, scores, x, y, forward):** depth = sqrt(L² − seen²) per arm segment is very
  sensitive to the scale. **Don't learn arm lengths while the person moves:** a running maximum, and even a slow
  high-percentile tracker, drifted up to +30 %, because the body unit (torso px) varies ±15 % with posture (shrug,
  lean, arms raised) and is a shoulder-width guess when the hips are out of view (close to the camera: 240 vs 155 px).
  Result: hands 0.4 m in front with hanging arms. Fix: explicit **T-pose calibration** (only frames with both arms
  level and out, hips visible; median; plausibility check), averaged body unit, dead zone `DEPTH_MARGIN` 0.25,
  smoothing. MoveNet arm segments are shorter relative to the torso than anatomy tables (0.50 + 0.47 torso lengths,
  not 0.64 + 0.50). Replay a recorded log offline in Python to tune constants before asking for a new live test.
  **Update 2026-12-30 (`feature/torso-turn`): learning works with strict frame checks.** The T-pose measured the
  arms ~20 % short in every recording (hanging upper arm 0.52–0.59 vs 0.47, forearm 0.46–0.50 vs 0.39–0.43), which
  was the real reason Reach 130 % felt right. Now each segment grows (never shrinks) toward the 80th percentile of
  its last 150 seen lengths, only in frames with hips **and knees** visible, the body unit within 5 % of its average,
  the torso upright and the shoulder width 0.55–0.85 torso lengths (facing is 0.64–0.72; sideways drops to ~0.15,
  bending/sitting rises to ~1.5), elbow + wrist score ≥ 0.5; both sides take the longer length (the right wrist is
  seen worse and learned a 15 % shorter forearm, "right arm felt shorter"). Without the knee and shoulder-width
  checks the replay still ran away to the cap. Learned lengths aren't saved (grow-only + saving would ratchet);
  the calibration is the floor. Dead zone 0.25 → 0.3 (longer arms let hanging arms reach 10–20 cm), Reach default
  100 %. User-tested: reach feels good at 100 %, both arms equal.
- **Uncertain pose wrists (2026-12-30):** with the hands in front of the torso MoveNet's wrist score hovers around
  0.3 and sits ~0.25 bu off the hand model's wrist; switching between them made the hands jump. Below score 0.5 the
  hand model's wrist places the hand (when found) and the offset isn't learned. `WristGuard` follows a fast jump at
  once when the hand model's wrist is within 0.25 bu of it (holding then snapping looked like a jump). User-tested:
  jumping gone.
- **Hand crops when the forearm points at the camera (v0.23.0, saved crops/frames 2026-12-30, tray pose = palms up,
  hands in front):** the forearm (elbow → wrist) crop was upside down and below the hand (the pose wrist sits at the
  palm's base, the fingers point outward and toward the camera): hands found in 2–23 % of the frames, palms flipped.
  Below 0.3 torso lengths of seen forearm, `HandRoi::search` cycles 3 crops, one per frame while lost (image-up
  0.45 torso on the wrist; outward-down 0.6; outward 0.6, both 0.2 past the wrist): no single crop worked for all
  (replayed per crop: left/right tray, left/right turned), any of the 3 found 93/66/96/98 %. Live: 58–100 %.
  Tracked crops are checked against `search(…, 0)` (wider). Debug: `OXR_HAND_CROP_DIR` + `OXR_FRAME_DIR` dumps,
  ignored tests `eval_crops_on_recorded_frames` (pose + hand model on frames, crop variants) and
  `eval_handedness_on_saved_crops`.
- **The hand model's handedness output** (logged, file names of crop dumps, signal log "handedness"): ~0 = left,
  ~1 = right for unambiguous views, but palm up / fingers toward the camera it jumps 0.05–0.98 on one hand. **Not
  usable** to reject wrong-hand crops (called the right hand "left"), and mirroring the 3D landmarks to the known side
  when it disagrees made the palm *less* steady (replayed on crops: right step p50 29° → 33°, p90 123° → 174°).
- **Palm jump guard:** the right hand's palm read > 40° away in one frame in 19–26 % of tray frames (left 3–9 %);
  `VrSender` leaves a reading > 40° from the last *accepted reading* out of the smoothing until it stays 0.3 s
  (against the smoothed rotation it stalled real fast turns, which lag behind). User: "calmer, good for now".
- **Hands over the torso:** a hand seen within 0.8 × half the shoulder width of the middle, between shoulders and
  hips, gets at least 0.15 m forward (it can't be inside the body). **Known limit, body turned ~30° right:** the left
  forearm lies across the torso in the image, the left hand looks next to the right one; really it is ~0.1 m further
  forward — depth a single camera can't see. Hands now 0.23 m apart (were 0.08; real ~0.3). The planned torso-turn
  compensation (shoulder depth ± (w/2)·sin θ ≈ ±9 cm, direction from the nose) was **not built**: after step A turned
  left and staggered stances were fine, and the offset would fix only a fraction of the turned-right case while the
  nose is wrong whenever the head turns alone.
- **Hand skeletons (5d, 2026-12-21):** SteamVR itself (dashboard, compositor) **never draws skeletal hands**, not
  even for real Index controllers; only apps with skeletal input do (SteamVR Home is Windows-only). Apps also bind
  input only for controller types they know: our own type logged "has no configured binding", so the driver presents
  as Index (`knuckles`). Test app: **Aperture Hand Lab** (free, Valve, via Proton) shows the hands. Real Index
  controllers must be off then. The hand model's 4th output (`Identity_3`, 63 floats) holds 3D world landmarks in
  meters (used for curl: distance- and facing-independent); see `print_model_io` (ignored test).
- **VR latency (2026-12-21):** camera 30 fps (33 ms/frame, p90 42 ms), processing ≈ 12 ms, plus the webcam's internal
  delay; hands felt laggy until SteamVR was told the data age (`poseTimeOffset`) so it predicts with the velocity.
  User found 50 ms assumed camera delay best. A VR hand that blinks (pose model drops a wrist for single frames) is
  very disturbing: always bridge short dropouts instead of reporting "not tracked".
- **Skeleton geometry (Valve sample, open hand, controller space, left):** wrist (−0.034, 0.037, 0.165), knuckles
  ~10 cm toward −z, index tip near the origin; right = mirrored x. Bones are parent-relative; finger bases
  (`*Finger0`, `Thumb0`) hang off the wrist.
- **Index controller render model axes:** in `valve_controller_knu_1_0_*` the origin is at the top of the ring and the
  grip runs toward **+z** (0.02…0.20 m). With an unrotated pose it lies flat, grip pointing back into the body
  ("faces backwards"); the driver pitches it 65° about x so the grip points down.
- **Finger curl from one camera (5c, logs 2026-12-21/30, `OXR_SIGNAL_LOG` logs per hand: index/grip joint and reach
  curls, palm facing):** the 3D world landmarks' depth is a guess: with the palm or back toward the camera a finger
  bending toward the lens read only 0.65–0.75 (an index pull worked only with the hand held sideways). Fix: a 2D
  "reach" curl (how far the tip still reaches past its knuckle along wrist → middle knuckle in the image; open 0.75,
  fist 0 palm lengths, guessed) blended with the joint-angle curl by `palm_facing` (|depth| of the palm normal). With
  the palm facing, reach spans 0–1; half-turned hands stay weak (right index reach barely moves). Hanging hands are
  small and tilted in the image and read 0.3–0.8 curl: ignore them (`relax_hanging`). A trigger needs a full value
  (driver click at 0.9) for many games, so map a normal pull to 1. A second camera (side view, real depth) would help
  but doubles hand inference on low-end hardware: later, if single-camera fingers stay unreliable.
- **"3D Camera: eTronVideo" is the Valve Index headset's front camera** (USB 28de:2400), not a separate camera.
- **Index HMD standby:** lying still, the headset enters standby; once its USB HID devices then errored and SteamVR
  showed it "off" until woken/restarted. Not related to our driver.
- **VR hardware available:** Valve Index (older cabled model) with Lighthouse base stations, headset
  and real Index controllers; SteamVR installed (Index needs to be connected first). SteamVR can also run
  without a headset (null driver). The real controllers are the reference for comparing our emulated ones.
- **Screenshot a UI state that needs a click:** temporarily build with the state's default flipped (e.g.
  `editing: true`), run with `OXR_SCREENSHOT_DIR` and `XDG_CONFIG_HOME=<scratch>` (keeps the user's settings
  untouched), then flip it back before committing.
- **The Bash tool's shell switched to zsh (2026-12-21) and `cargo` is not on its PATH:** prefix commands with
  `export PATH="$HOME/.cargo/bin:$PATH";`.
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

- **Stereo 3D camera + MoveNet:** the 1920x960 frame shows the scene twice side by side, but
  MoveNet SinglePose expects one person. Use the PC-LM1E camera for tracking. Open idea: crop
  one eye (left half) of the stereo camera, later use both halves for depth.
- **VR controllers need 6DoF** (3D position + rotation) at the headset rate (90+ Hz). A 30 fps webcam
  gives 2D only, so depth (stereo 3D camera, depth camera, or an estimate from body proportions) and
  interpolation/prediction in the driver will be needed. Plan for this early in data structures (optional z).
- **Angles are 2D (image plane).** Movement toward/away from the camera foreshortens them, e.g. an arm
  raised forward reads wrong from the front. Each exercise needs a defined camera view (frontal vs. side-on).
  True 3D angles need a depth camera (Orbbec). Never present these as clinical-grade measurements.
- **Left/right** = the person's own side (MoveNet convention). Facing an unmirrored camera, the person's
  left appears on the image's right.
- **Prefer direction-based signals over length-based ones.** Live test 2026-12-20: "hand out" measured as
  horizontal wrist distance read 0.91–0.96 for the right arm but only 0.62–0.84 for the left. The user stood
  off-center, so the camera saw the body at an angle and the left arm looked shorter. A direction (angle relative
  to the torso) doesn't change when the body turns about the vertical axis. Lengths do.
- **Wrist confidence is often only 0.25–0.6** at full-body distance (640x480, Lightning), so it hovers around
  `MIN_SCORE`. Use the wrist when visible and fall back to the elbow. The mapper's dropout grace handles the rest.
- **Corrupt MJPEG frames silently killed the capture thread (fixed in v0.7.1).** nokhwa decodes MJPEG with `mozjpeg`,
  which reports libjpeg *fatal* errors via `std::panic::resume_unwind`: an unwind that **skips the panic hook, so nothing
  is printed**. Neither crate catches it. Symptom (user, first real game test in a Godot demo): video frozen, virtual
  gamepad gone, no error in status bar or terminal, UI still responsive. Found with
  `sudo gdb -p <pid> -batch -ex "thread apply all bt"` (no capture thread left; `ptrace_scope=1` blocks attaching without
  sudo). Probed: all-zero frame, stray marker in scan data, garbled DHT/SOF → unwind; truncated or zeroed scan data only
  warns. Fix: `camera::decode_guarded` (catch_unwind around `decode_image`, bad frames skipped and counted in the status
  bar, 30 in a row = camera error) + a `catch_unwind` safety net around the whole capture loop (thread named `capture`)
  that shows any exit in red (`Shared::capture_error`) and clears mutex poison. **Rule: wrap every decode/FFI call that
  may unwind, and never let the capture thread end without a visible message.**
- **Games need Start/Back:** the user's Godot test game (`~/Documents/Godot_Projects/gamepad_3d_demo`) waits at game over
  for Start (Godot button 6) or Enter; quit is Back (button 4) or Escape. Start = both arms raised, held 1 s (v0.8.0,
  user-tested in the game: restart works). Back = arms crossed, held 1 s (v0.9.0).
- **MoveNet labels wrists by image side, not by body side:** when the arms cross, "left wrist" stays the wrist on the
  left of the image, so a "wrists swapped" test never fires. `ArmsCrossed` therefore uses the **wrist gap** (|lw.x − rw.x|
  / body unit) while both wrists are in the chest band (−0.15..0.5 body units below the shoulder line; hands at the belly
  measured 0.62–0.65, crossings 0.2–0.4). Wrists need score ≥ 0.2 (crossed wrists are partly hidden).
- **Sitting at the desk gives false Back presses:** with the hands out of frame MoveNet guesses both wrists together at the
  bottom edge (log back3.csv: 4 presses). Fix: `ArmsCrossed` also needs **both elbows and both hips visible (≥ 0.3)**;
  real crossings had ≥ 0.34, the desk ≈ 0.1. Confirmed in a live run (no desk presses, every crossing fired).
- **First camera in the list fails to open:** index 0 is the 3D camera (eTronVideo), which errors with "Could not get device
  property CameraFormat"; before v0.10.0 the user switched to the webcam by hand. Since v0.10.0 the app falls back to the next camera
  (stderr: "Trying … next after: …") and remembers the working one. It stays in the list (depth camera, later). It passes
  the `list_cameras` probe (`RequestedFormatType::None`) and only fails with the real format request.
- **Hand landmarks at 640x480 work better than expected** (live test 2026-12-20): hand crops are only 50–100 camera px,
  yet fingers and fists are recognizable. Best with arms stretched to the side and when standing closer than full-body
  distance. Weak spots: arm hanging at the side (hand edge-on against dark clothes, presence 0.1–0.5), arm stretched
  sideways with the hand edge-on (presence 0.04 at times), and raised hands near the head where MoveNet loses the wrist
  (no forearm → no crop at all). The pose-based crop also lands beside the hand when the wrist is bent.
  Second test with landmark tracking (same day): raised hands are now found, both triggers follow fists reliably with
  arms out. **Arms hanging down** were the remaining weak spot. The first guess (view/background) was wrong:
  recorded crops (2026-12-21) showed tracked crops find a hanging fist (0.84–0.95), but once lost, the pose crop
  (1.3 forearms) showed the fist small in a corner of mostly background (presence 0.02–0.28), so it never came back.
  Fixed in v0.12.0 with a tighter pose crop + refinement (see hand architecture). Very tight crops (≤ 0.6×) got worse
  because the MoveNet wrist is often beside the hand. Lesson: **look at the model's actual inputs before guessing.**
- **Gestures must not overlap.** Live test: a "raise hand" with the elbow out has a horizontal upper arm, so an
  elbow-based "arm out" and a wrist-height "hand up" fired together. Define gestures on the same geometric quantity
  (arm direction) with thresholds that can't both be met, and use the whole arm (shoulder → wrist).
- **egui wraps text in narrow grid cells**, and wrapping changes with every digit, so rows jump ("flicker").
  Padding numbers doesn't help. Give cells fixed widths and use non-wrapping/truncating labels.
- **No external screenshots on GNOME Wayland:** no grim/scrot/import installed, and
  `org.gnome.Shell.Screenshot` returns AccessDenied. Use the app's `OXR_SCREENSHOT_DIR` option instead.
- Debugging technique that worked: a temporary env-var-gated `eprintln!` in the capture loop logging joint
  coordinates/scores + signal values, a scripted movement sequence by the user, then parsing the log.
- **Triggers from elbow bend overlap every arm gesture** (raising an arm bends the elbow): live log showed LT/RT
  at 255 during A/B. Replaced by hand closed (2b).
- **Positional axes need a generous dead zone:** with 0.25 the stick rested at 0.01–0.12 instead of 0 (body sway),
  so a character would creep. Now 0.35.
- In the pad log, events of one frame come in a batch (keys in BUTTONS order, then axes); a press and a release in
  the same batch is a transition, not an overlap. The monitor doesn't print SYN boundaries.
- **Frontal squats can't use the knee angle or hips:** from the front the knees bend toward the camera (2D knee
  angle stays ~170°), and in a deep squat hips, knees *and ankles* drop below `MIN_SCORE`. Shoulders stay visible,
  so squat = shoulder height above the remembered floor (user data: standing 3.3–4.0 sw, half squat ≤ 3.0,
  deep 1.7–2.6). A learned "standing hip height" with fast-up/slow-down failed: turning sideways shrank the
  shoulder-width unit, the learned value jumped up and X stayed on.
- **Jumps: ankles alone are too noisy** (standing noise up to 0.09 bu, the user's jumps 0.10–0.16 bu). Shoulders
  rise 0.35–0.54 bu in a jump and are tracked reliably; the ankles only confirm "feet off the floor".
- **Moves fire other gestures:** a step tilts the torso (lean), arm swing and the landing squat around a jump
  (handled by the locks). Arm swing and the crouch *before* takeoff still fire briefly (≤ 0.25 s), because
  the jump isn't detected yet; preventing that would need delaying all buttons = input lag. Lean also fires
  a little during squats (not muted yet).
- **Position → stick must be a pulse, not a level** (user): a level-mapped stick keeps the character walking
  while the player stands off-center. Recentering axis (high-pass) solved it; Set center is no longer needed for it.
- Gesture thresholds (step 3.3+) must use hysteresis (separate on/off thresholds) and operate on the
  smoothed pose.

## Decision log

- 2026-12-31: v0.26.0 (`feature/vigem-gamepad`): Windows gamepad through ViGEmBus (`vigem-client`), same
  `GamepadState` as uinput. ViGEmBus is retired upstream but still the standard virtual-pad driver.
- 2026-12-31: Testing moves to Windows (user). v0.24.0 (`feature/windows-build`, PR #26) made it compile with
  the gamepad stubbed, unaware of the unmerged `feature/windows` from 2026-12-30 (unsigned). User chose to rebase
  all of `feature/windows` onto main (re-signed): driver DLL (MSVC), release workflow + packages; ORT kept
  `load-dynamic`, new `download-onnxruntime.ps1` + `build-vr-driver.ps1` for local Windows builds. Next: ViGEm gamepad.
- 2026-12-20: Work in small, user-guided steps; first deliverable is a webcam viewer UI.
- 2026-12-20: Chose egui/eframe for UI, nokhwa for capture, background capture thread
  keeping only the newest frame, ~640x480 target resolution.
- 2026-12-20: Git: feature branches + semver (minor per feature while 0.x), tag on merge to main.
- 2026-12-20: Pose model: **MoveNet Lightning** chosen by user (17 COCO keypoints, single person,
  fastest). BlazePose/YOLO-pose rejected for now. Stereo depth from the 3D camera = optional later step.
- 2026-12-20: Requirement: track hands too, **only open/closed state** (no finger-level control).
- 2026-12-20: Context from user: purpose = health/sport tracking + rehab gamification; target =
  low-end mini-PC + webcam; possible Orbbec depth camera later.
- 2026-12-20: Git: finished features are pushed to their feature branch + PR to `main`; never push to `main`.
- 2026-12-20: Perf pass: ORT limited to 2 threads, spinning off (from ~560% to ~35% CPU). Bench tool added.
- 2026-12-20: GitHub `main` requires signed commits → SSH commit signing configured repo-locally.
- 2026-12-20: Step 3 split into small parts. Smoothing = One Euro filter (adaptive: steady at rest, low lag
  when moving), with sliders in the UI for tuning. Angles computed in 2D for now.
- 2026-12-20: **Scope change (user):** the app is an input interface/API that replaces VR controllers and
  emulates gamepads/Index controllers. No exercise logic in the app. Roadmap re-planned accordingly.
- 2026-12-20: Output order (user): **gamepad first** (3.3 mapping layer → 4 uinput gamepad), VR controllers after.
- 2026-12-20: Mapping layer = signals (generic measurements) + bindings (data). Lost tracking releases everything.
- 2026-12-20: User request: move the character sideways by body position → `BodyX`/`HeadX` signals + Set center
  calibration; BodyX drives left stick X, Lean moved to right stick X.
- 2026-12-20: A/B use `ArmRaise` (degrees) instead of `HandHeight`, to be exclusive with RB/LB.
- 2026-12-20: UI numbers refresh at ~7 Hz (150 ms); inputs and indicators stay at camera rate.
- 2026-12-20: Future feature (user): placement guide / setup calibration so the person stands where body tracking recognizes them well (roadmap #8).
- 2026-12-20: Step 4: uinput gamepad as Xbox 360 clone, output off by default, toggled in the toolbar.
- 2026-12-20: Live pad test: gestures separate per arm; step dead zone 0.25 → 0.35; elbow → trigger bindings removed.
- 2026-12-20: Jump → A (standard jump button), right arm raise moved to Y. User wanted jump + step pulses.
- 2026-12-20: Squat via shoulder height above the remembered floor; jump via shoulder rise gated by feet; jump
  lock (user idea) and step lock. All thresholds from logged user data (`OXR_SIGNAL_LOG`).
- 2026-12-21: VR (5): own thin C++ OpenVR driver + Rust app over local UDP (no maintained Rust driver crate; hobo_vr
  has Linux issues). Support both headset-relative and no-headset placement (user).
- 2026-12-30: v0.23.0 (`feature/torso-turn`): arm lengths learned while playing (strict reliable-frame checks, grow-only, symmetric), dead zone 0.3, Reach default 100 %, hand model places uncertain wrists, guard follows confirmed fast moves; search crops for forearms pointing at the camera, palm jump guard, hands over the torso stay ≥ 0.15 m in front. Torso-turn compensation dropped (user chose to look for other fixes; the recordings showed it wouldn't help). Later: right palm still noisier than the left.
- 2026-12-30: v0.22.1: head-top estimate from the face keypoints (eyes/ears/nose), fallback 0.65 body units; the signal log also records nose and eyes.
- 2026-12-30: v0.22.0: spoken placement + calibration hints on the headset (espeak-ng + pw-play to the "Index HMD" sink; Windows: System.Speech). **The app must also work on Windows (user, 2026-12-30):** new platform code gets a `cfg(windows)` path; full port (ViGEm gamepad, driver .dll, settings path) is a later step.
- 2026-12-30: v0.21.0: VR hand position from the hand model's wrist (smoothed offset, depth still from the pose wrist), saved arm calibration, Reach scale (130 %). Debug signal log gained joint x/y columns.
- 2026-12-30: v0.20.0: rotation prediction (angular velocity, wire v6) + adaptive smoothing of VR hand position/rotation (Smoothing setting, default 75 % chosen by the user) + wrist swap/jump guard. Lesson: prediction needs a calm signal first — predicting from raw palm rotation flipped the hands.
- 2026-12-30: v0.19.0: 5c part 2: walk by stepping in place (counted on landing at the same spot, so side steps
  strafe instead), strafe by side steps; both in the built-in VR preset.
- 2026-12-30: v0.18.0: placement guide (roadmap 8 part 1): distance, centered, facing checks on the video, the T-pose
  calibration waits for them (countdown 3 s instead of 7 s).
- 2026-12-30: v0.17.0: 5c part 1 (VR controller inputs from the fingers) committed on `feature/vr-controls`; user chose to do
  the placement guide (roadmap 8) next, before 5c part 2 (walking).
- 2026-12-21: v0.14.0: Mapping editor with live apply (state kept while tuning) + presets: locked original,
  named custom presets with rename/delete, per-binding reset to original (all user-chosen).
- 2026-12-21: v0.13.0: Mapping profiles (7a) as hand-edited TOML with readable keys (not serde's default enum
  format); editor (7b) later. Toolbar wraps so the gamepad switch is never cut off.
- 2026-12-21: v0.12.0: 2c hanging-arm hands: tighter pose crop (0.9 forearm) + refinement, chosen from an offline
  comparison of 12 crop variants on recorded frames (debug dumps + ignored eval test).
- 2026-12-21: v0.11.0: Start mutes Y/B (parts of a combined gesture) + Y/B hold 0.2 s (user choice over no delay).
- 2026-12-21: v0.10.0: Camera default: remember the last working camera by name + fall back at start (user choice).
- 2026-12-21: v0.9.0: Back = arms crossed at the chest, held 1 s (user-chosen gesture); wrist gap, not wrist swap.
- 2026-12-20: v0.8.0: Start = both arms raised and held 1 s (user-chosen gesture); generic button hold time.
- 2026-12-20: v0.7.1 fix: corrupt MJPEG frames are skipped instead of silently ending capture (see gotchas).
- 2026-12-20: Hands (2b): MediaPipe hand landmark model on pose-based crops at 640x480 (no higher resolution needed),
  MediaPipe-style landmark tracking, openness = fingertip distance / palm length → **analog** LT/RT (user choice).
  Hanging arms stay a known weak spot.
- 2026-12-20: Tentative plan for later: MoveNet (17 COCO keypoints) via `ort`, gamepad via `evdev` uinput.
