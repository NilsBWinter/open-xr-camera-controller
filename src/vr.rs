//! VR controller output: sends both hand positions to the SteamVR driver in
//! `vr-driver/` over UDP on localhost. The driver turns them into the poses
//! of two virtual controllers (roadmap 5).
//!
//! Hands are sent relative to the head, in meters, in a body frame:
//! x = the person's right, y = up, z = forward. The driver places that frame
//! at the headset (or a fixed head without one). From the 2D camera image:
//! - x/y come from the wrist's offset to the shoulder center, scaled from
//!   body units (torso length, see [`body_unit`]) to meters with the
//!   person's body height,
//! - z (forward, toward the camera) comes from arm foreshortening: an arm
//!   segment pointing at the camera looks shorter than its real length, so
//!   depth = sqrt(length² - seen²) per segment. Real lengths come from a
//!   T-pose calibration (average values until then) and grow with the
//!   longest the segments look while the person plays, from frames where
//!   the body unit is reliable only (it changes ±15 % with posture, which
//!   made unrestricted learning drift; see [`LEARN_WINDOW`]). A dead zone keeps tracking noise near full length from making
//!   depth, the body unit is averaged over ~1 s, and the result is smoothed.
//!   The camera can't tell forward from backward: hands are assumed in front.
//! - hands closer to the camera look farther from the image center
//!   (perspective); with the depth known, x/y are corrected for that.

use std::net::UdpSocket;

use anyhow::{Context, Result};

use crate::angles::Side;
use crate::mapping::{Binding, ControlState, Target};
use crate::pose::{Joint, Keypoint, MIN_SCORE, Pose};
use crate::quat::{self, Quat};
use crate::signals::body_unit;
use crate::smoothing::{self, OneEuro, SmoothingConfig};
use crate::voice::CalibrationPhase;

/// Must match `vr-driver/src/driver.cpp`.
pub const PORT: u16 = 41700;
const MAGIC: &[u8; 4] = b"OXRC";
const VERSION: u8 = 6;
const FLAG_CALIBRATE_FACING: u8 = 1;

/// Torso length (shoulder center to hip center) per body height. Average
/// adult proportions: shoulders at ~0.82, hip joints at ~0.53 of the height.
const TORSO_PER_HEIGHT: f32 = 0.29;
/// Eye height (where the headset sits) above the shoulder line, per body
/// height: eyes at ~0.93, shoulders at ~0.82.
const HEAD_ABOVE_SHOULDERS_PER_HEIGHT: f32 = 0.11;
/// Arm segments (shoulder–elbow, elbow–wrist) in body units until
/// calibrated, between MoveNet's keypoints (shorter than anatomy tables
/// say): measured with arms hanging and in a T-pose, 2026-12-21.
const DEFAULT_ARM: [f32; 2] = [0.50, 0.47];
/// Calibration: time to get into the T-pose once the placement guide is
/// ready (the person already stands in place; it was 7 s from the click
/// before the guide), then how long to measure, at most how long to wait
/// for enough T-pose frames, and how many are enough per side.
const CALIBRATION_COUNTDOWN: f32 = 3.0;
const CALIBRATION_MEASURE: f32 = 1.0;
const CALIBRATION_TIMEOUT: f32 = 4.0;
const CALIBRATION_MIN_SAMPLES: usize = 10;
/// A T-pose frame: the wrist at most this far (body units) above or below
/// the shoulder, and the arm reaching at least this share of the default
/// arm length sideways.
const T_POSE_MAX_HEIGHT: f32 = 0.25;
const T_POSE_MIN_REACH: f32 = 0.7;
/// Calibrated lengths must be within this factor of the defaults.
const CALIBRATION_PLAUSIBLE: f32 = 1.5;
/// Averaging of the body unit (share of the newest frame); a change of more
/// than `UNIT_RESET` (the person walked) restarts the average.
const UNIT_SMOOTHING: f32 = 0.05;
const UNIT_RESET: f32 = 0.3;
/// Dead zone: depth = sqrt(length² - seen² - (margin·length)²), so a segment
/// seen at ≥ ~95 % of its length gives no depth. With the learned (longer)
/// arms, 0.25 let hanging arms reach ~0.1–0.2 m forward; a segment pointing
/// at the camera still gets 95 % of its depth (replay, log 2026-12-30).
const DEPTH_MARGIN: f32 = 0.3;
/// Learning the arms while the person plays: the T-pose measured them
/// ~20 % shorter than they look hanging in every recording (upper arm 0.47
/// vs 0.52–0.59 torso lengths, forearm 0.39–0.43 vs 0.46–0.50; 2026-12-30),
/// which made all reach short. A segment never looks longer than it is, so
/// each one grows (never shrinks) toward the `LEARN_PERCENTILE` of its
/// last `LEARN_WINDOW` seen lengths, by `LEARN_SHARE` per frame, once
/// `LEARN_MIN_SAMPLES` are in. Only frames where the body unit is reliable
/// count: hips and knees visible (hips at the image edge look higher), the
/// unit within `LEARN_STABLE` of its average, the torso upright (shoulders
/// at most `LEARN_UPRIGHT` torso heights sideways of the hips) and facing
/// the camera: shoulder width within `LEARN_FACING` torso lengths (0.64–0.72
/// facing in every recording; turned sideways it drops, bending forward or
/// sitting it rises to ~1.5 since the torso looks short). Elbow and wrist
/// need `LEARN_MIN_SCORE`. Replayed on all logs: no runaway; arms settle
/// at ~0.55–0.65 + 0.50–0.58.
const LEARN_WINDOW: usize = 150;
const LEARN_MIN_SAMPLES: usize = 60;
const LEARN_PERCENTILE: f32 = 0.8;
const LEARN_SHARE: f32 = 0.02;
const LEARN_STABLE: f32 = 0.05;
const LEARN_UPRIGHT: f32 = 0.25;
const LEARN_FACING: std::ops::RangeInclusive<f32> = 0.55..=0.85;
const LEARN_MIN_SCORE: f32 = 0.5;
/// Smoothing of the forward distance (0..1, share of the newest value).
const FORWARD_SMOOTHING: f32 = 0.35;
/// Assumed horizontal field of view of the webcam, for the perspective
/// correction. Typical webcams: 60–78°.
const CAMERA_HFOV_DEG: f32 = 65.0;
/// Hands are never placed closer to the camera than this share of the
/// body's distance (keeps the perspective correction finite).
const MAX_DEPTH_SHARE: f32 = 0.7;
/// A hand missing for at most this long (seconds) keeps its last position:
/// the pose model drops a wrist for single frames, and a VR hand that
/// blinks out and back is very disturbing (user test 2026-12-21).
const POSITION_HOLD: f32 = 0.4;
/// The hand model's wrist (sharper: it sees the hand in a close crop) moves
/// the hand up/down and sideways, see [`HandPlacer::place`]. It is this
/// arm's at most this many forearm lengths from the elbow...
const HAND_WRIST_REACH: f32 = 1.4;
/// ...or, without an elbow, at most this far (body units) from the pose's wrist.
const HAND_WRIST_NEAR: f32 = 0.4;
/// The offset hand wrist − pose wrist is followed with this share per frame
/// while the hand model finds the hand, and fades back to 0 with this share
/// while it doesn't. The hand model finds a hand in ~half the frames and the
/// two wrists are ~0.08 body units apart (log 2026-12-30): switching between
/// them made the hands hop, and the depth (from the forearm's seen length)
/// spring back and forth when reaching ("like an elastic band").
const HAND_OFFSET_FOLLOW: f32 = 0.3;
const HAND_OFFSET_FADE: f32 = 0.05;
/// A pose wrist below this score is uncertain: while the hand model finds
/// the hand, the hand model's wrist places it (depth from it minus the
/// offset), and the offset isn't learned from it. With the hands in front
/// of the torso the pose wrist's score hovers around `MIN_SCORE` and sits
/// ~0.25 body units off: switching between the two wrists made the hand
/// jump (log 2026-12-30; gaps > 0.2 had scores ~0.25, < 0.1 had ~0.6).
const WRIST_CONFIDENT: f32 = 0.5;
/// Default scale of the forward distance. With the T-pose arms alone,
/// reaching out gave at most 0.45 m for a 1.81 m person and 130 % felt best
/// (user test 2026-12-30); the learned arms make up for that, so 100 %.
pub const DEFAULT_REACH_SCALE: f32 = 1.0;
/// A hand the camera sees in front of the torso (within this share of the
/// half shoulder width from the middle, between shoulders and hips) can't
/// be inside the body: it is at least `BODY_FRONT` meters in front of the
/// shoulders (chest depth). Turned to the right, the left forearm lies
/// across the body in the image, reads as no reach, and the hand "went into
/// my body" (user test 2026-12-30).
const TORSO_BOX: f32 = 0.8;
const BODY_FRONT: f32 = 0.15;
/// Smoothing of the sent velocity (0..1, share of the newest sample).
const VELOCITY_SMOOTHING: f32 = 0.5;

/// Both hands relative to the head, meters, body frame; index `Side as usize`.
pub type HandPositions = [Option<[f32; 3]>; 2];
/// What the hand model saw of one hand.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HandShape {
    /// Finger curl: thumb, index, middle, ring, little; 0 straight .. 1 fist.
    pub curls: [f32; 5],
    /// Palm rotation in the body frame with OpenVR axes (see
    /// [`crate::hand::Hand::palm_rotation`]); None if it couldn't be built.
    pub rotation: Option<Quat>,
}
/// Per hand, when the hand model found it; index `Side as usize`.
pub type HandShapes = [Option<HandShape>; 2];

/// The inputs of one virtual Index controller, from the mapping.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct VrInputs {
    /// 0..1.
    pub trigger: f32,
    pub grip: f32,
    /// -1..1 (+ = right / forward).
    pub stick: [f32; 2],
    /// [`BUTTON_A`], [`BUTTON_B`], [`BUTTON_SYSTEM`], [`BUTTON_STICK`].
    pub buttons: u8,
}
pub const BUTTON_A: u8 = 1;
pub const BUTTON_B: u8 = 2;
pub const BUTTON_SYSTEM: u8 = 4;
pub const BUTTON_STICK: u8 = 8;

/// Both controllers' inputs from the mapping's outputs (bindings to gamepad
/// targets are ignored). Several bindings on one input: the strongest wins,
/// buttons are pressed if any binding presses them.
pub fn vr_inputs(bindings: &[Binding], controls: &[ControlState]) -> [VrInputs; 2] {
    let mut out = [VrInputs::default(); 2];
    let stronger = |cur: &mut f32, v: f32| {
        if v.abs() > cur.abs() {
            *cur = v;
        }
    };
    for (b, c) in bindings.iter().zip(controls) {
        let v = c.output;
        let pressed = |bit: u8| if v > 0.5 { bit } else { 0 };
        match b.target {
            Target::VrTrigger(s) => stronger(&mut out[s as usize].trigger, v),
            Target::VrGrip(s) => stronger(&mut out[s as usize].grip, v),
            Target::VrStickX(s) => stronger(&mut out[s as usize].stick[0], v),
            Target::VrStickY(s) => stronger(&mut out[s as usize].stick[1], v),
            Target::VrA(s) => out[s as usize].buttons |= pressed(BUTTON_A),
            Target::VrB(s) => out[s as usize].buttons |= pressed(BUTTON_B),
            Target::VrSystem(s) => out[s as usize].buttons |= pressed(BUTTON_SYSTEM),
            Target::VrStickClick(s) => out[s as usize].buttons |= pressed(BUTTON_STICK),
            _ => {}
        }
    }
    out
}
/// VR smoothing (One Euro filters on the hand positions and palm
/// rotations, after the pose's own keypoint filter): the "VR smoothing"
/// setting 0..1 sets the cutoff when still, from `MAX_CUTOFF` (0, lively)
/// down to `MAX_CUTOFF / 10` (1, calm). Finger curls come smoothed from the
/// hand tracker. Before (fixed blend 0.5) the palms jittered ~10°/frame
/// (median raw turn 300°/s with hands at rest, log 2026-12-30), and the
/// prediction amplified the jitter of both: "very nervous".
const MAX_CUTOFF: f32 = 3.0;
/// 75 % felt best in the game: calm at rest, still quick enough (user test 2026-12-30).
pub const DEFAULT_SMOOTHING: f32 = 0.75;
/// How fast the cutoff opens with speed: per m/s for positions, per rad/s
/// for rotations.
const POSITION_BETA: f32 = 3.0;
const ROTATION_BETA: f32 = 0.5;
/// Soft dead zone of the angular velocity (rad/s, ~30°/s): slower turns
/// predict nothing, faster ones less this much. The palm rotation jitters
/// by a few degrees per frame, and SteamVR multiplies the angular velocity
/// by the prediction time (~0.1 s), which would make resting hands shake.
/// 0.5 made the hands flip around wildly in a game (2026-12-30).
const ANGULAR_DEADZONE: f32 = 1.0;
/// Faster turns are capped (rad/s, ~340°/s): a fast wrist flip, and the
/// prediction stays within ~35° at 0.1 s.
const MAX_ANGULAR: f32 = 6.0;
/// A rotation that jumps more than this (radians, ~40°) in one frame is a
/// misread of the hand model, not motion: no prediction from it.
const MAX_TURN_PER_FRAME: f32 = 0.7;
/// A reading that far from the last accepted one is also left out of the
/// smoothed rotation, until it stays there for this long (seconds): a real
/// sudden turn. (Against the last reading, not the smoothed rotation, which
/// lags far behind in a fast real turn.) The hand model's
/// palm jumped > 40° in 19–26 % of the right hand's frames in the tray pose
/// (palm up, fingers toward the camera), the left's in 3–9 % (user test
/// 2026-12-30, "right hand does still jitter").
const ROTATION_TRUST: f32 = 0.3;

/// Turns poses into hand positions; measures the arm lengths in a T-pose
/// calibration. Keep one per person.
pub struct HandPlacer {
    /// [upper arm, forearm] length per side, in body units: calibrated or
    /// saved, grown by learning.
    arms: [[f32; 2]; 2],
    /// Recent reliable seen lengths per side and segment, for learning.
    seen: [[std::collections::VecDeque<f32>; 2]; 2],
    /// Smoothed forward distance per side, meters; None while not tracked.
    forward: [Option<f32>; 2],
    /// Averaged body unit, pixels.
    unit: Option<f32>,
    /// Smoothed hand model wrist − pose wrist per side, body units.
    hand_offset: [(f32, f32); 2],
    /// A T-pose calibration in progress.
    calibration: Option<Calibration>,
    /// Debug CSV (env `OXR_VR_LOG=<file>`), see [`HandPlacer::with_log`].
    log: Option<DepthLog>,
}

/// A T-pose calibration in progress.
struct Calibration {
    /// Whether the placement guide was ready; the countdown starts then.
    placed: bool,
    /// Seconds since the placement was ready.
    elapsed: f32,
    /// Seen [upper arm, forearm] lengths per side, body units.
    samples: [[Vec<f32>; 2]; 2],
}

/// What a calibration step reports.
#[derive(Debug, PartialEq)]
pub enum CalibrationEvent {
    /// Still running: what to tell the person.
    Progress(String),
    /// Finished: the arm lengths are set; save the facing direction now.
    Done(String),
    Failed(String),
}

/// The seen arm segment lengths (body units) when `side`'s arm is in a
/// T-pose: stretched out sideways, level with the shoulder, hips visible
/// (the body unit is only reliable from the torso).
fn t_pose_segments(pose: &Pose, side: Side) -> Option<[f32; 2]> {
    let hips = [Joint::LeftHip, Joint::RightHip]
        .iter()
        .all(|&j| pose.joint(j).score >= MIN_SCORE);
    let unit = body_unit(pose).filter(|_| hips)?;
    let [shoulder, elbow, wrist] = match side {
        Side::Left => [Joint::LeftShoulder, Joint::LeftElbow, Joint::LeftWrist],
        Side::Right => [Joint::RightShoulder, Joint::RightElbow, Joint::RightWrist],
    }
    .map(|j| pose.joint(j));
    if [shoulder, elbow, wrist].iter().any(|k| k.score < MIN_SCORE) {
        return None;
    }
    let level = (wrist.y - shoulder.y).abs() / unit <= T_POSE_MAX_HEIGHT;
    let reach =
        (wrist.x - shoulder.x).abs() / unit >= T_POSE_MIN_REACH * (DEFAULT_ARM[0] + DEFAULT_ARM[1]);
    let seen = |a: Keypoint, b: Keypoint| (a.x - b.x).hypot(a.y - b.y) / unit;
    (level && reach).then(|| [seen(shoulder, elbow), seen(elbow, wrist)])
}

/// Debug: per-hand, per-frame CSV of what the depth estimate saw and made.
struct DepthLog {
    out: std::io::BufWriter<std::fs::File>,
    start: std::time::Instant,
}

impl Default for HandPlacer {
    fn default() -> Self {
        Self {
            arms: [DEFAULT_ARM; 2],
            seen: Default::default(),
            forward: [None; 2],
            unit: None,
            hand_offset: [(0.0, 0.0); 2],
            calibration: None,
            log: None,
        }
    }
}

impl HandPlacer {
    /// A placer that also writes the debug CSV when env `OXR_VR_LOG` names
    /// a file: time, side, body unit (px), seen and learned segment lengths
    /// (body units), joint confidences and the resulting forward distance.
    pub fn with_log() -> Self {
        use std::io::Write;
        let log = std::env::var_os("OXR_VR_LOG").and_then(|path| {
            let file = std::fs::File::create(&path)
                .inspect_err(|e| eprintln!("VR log {}: {e}", path.display()))
                .ok()?;
            let mut out = std::io::BufWriter::new(file);
            writeln!(
                out,
                "t,side,unit_px,upper_seen,fore_seen,upper_len,fore_len,elbow_score,wrist_score,x,y,forward"
            )
            .ok()?;
            Some(DepthLog {
                out,
                start: std::time::Instant::now(),
            })
        });
        Self {
            log,
            ..Self::default()
        }
    }

    /// The hand positions in `pose` for a person `height` meters tall, with
    /// the sideways distance scaled by `width_scale` and the forward one by
    /// `reach_scale` (1.0 = as measured; see [`DEFAULT_REACH_SCALE`]). A
    /// hand is missing when its wrist or shoulders aren't visible.
    /// `hand_wrists` are the hand model's wrists (frame pixels, per side, if
    /// found): they shift the hand by the smoothed offset to the pose's
    /// wrist, and place it while the pose lost the wrist. The depth stays
    /// from the pose's wrist, as calibrated.
    pub fn place(
        &mut self,
        pose: &Pose,
        hand_wrists: [Option<(f32, f32)>; 2],
        height: f32,
        width_scale: f32,
        reach_scale: f32,
    ) -> HandPositions {
        let mut out = [None; 2];
        let Some(frame_unit) = body_unit(pose) else {
            return out;
        };
        let unit = match self.unit {
            Some(u) if (frame_unit / u - 1.0).abs() <= UNIT_RESET => {
                u + (frame_unit - u) * UNIT_SMOOTHING
            }
            _ => frame_unit,
        };
        self.unit = Some(unit);
        let (l, r) = (
            pose.joint(Joint::LeftShoulder),
            pose.joint(Joint::RightShoulder),
        );
        if l.score < MIN_SCORE || r.score < MIN_SCORE {
            return out;
        }
        let shoulders = ((l.x + r.x) / 2.0, (l.y + r.y) / 2.0);
        if (frame_unit / unit - 1.0).abs() <= LEARN_STABLE {
            self.learn(pose, unit);
        }
        let meters_per_unit = TORSO_PER_HEIGHT * height;
        let meters_per_px = meters_per_unit / unit;
        let head_above = HEAD_ABOVE_SHOULDERS_PER_HEIGHT * height;
        // Distance camera → body from the torso's size in the image.
        let focal_px = pose.frame_width / 2.0 / (CAMERA_HFOV_DEG.to_radians() / 2.0).tan();
        let body_distance = focal_px * meters_per_px;
        let center = (pose.frame_width / 2.0, pose.frame_height / 2.0);
        for side in [Side::Left, Side::Right] {
            let [shoulder, elbow, wrist] = match side {
                Side::Left => [Joint::LeftShoulder, Joint::LeftElbow, Joint::LeftWrist],
                Side::Right => [Joint::RightShoulder, Joint::RightElbow, Joint::RightWrist],
            }
            .map(|j| pose.joint(j));
            let i = side as usize;
            let hand = hand_wrists[i].filter(|&h| self.hand_belongs(side, elbow, wrist, h, unit));
            let confident = wrist.score >= WRIST_CONFIDENT;
            let (point, wrist) = if wrist.score >= MIN_SCORE && (confident || hand.is_none()) {
                let (target, share) = match hand {
                    Some(h) => (
                        ((h.0 - wrist.x) / unit, (h.1 - wrist.y) / unit),
                        HAND_OFFSET_FOLLOW,
                    ),
                    // An uncertain wrist neither teaches nor fades it.
                    None if !confident => (self.hand_offset[i], 0.0),
                    None => ((0.0, 0.0), HAND_OFFSET_FADE),
                };
                let o = &mut self.hand_offset[i];
                o.0 += (target.0 - o.0) * share;
                o.1 += (target.1 - o.1) * share;
                ((wrist.x + o.0 * unit, wrist.y + o.1 * unit), wrist)
            } else if let Some(h) = hand {
                let found = Keypoint {
                    x: h.0,
                    y: h.1,
                    score: MIN_SCORE,
                };
                // Where the pose's wrist would be, for the depth.
                let o = self.hand_offset[i];
                let w = Keypoint {
                    x: h.0 - o.0 * unit,
                    y: h.1 - o.1 * unit,
                    ..found
                };
                (h, w)
            } else {
                self.forward[i] = None;
                continue;
            };
            let raw = self.depth_units(side, shoulder, elbow, wrist, unit) * meters_per_unit;
            let smoothed = &mut self.forward[side as usize];
            let forward = smoothed.map_or(raw, |f| f + (raw - f) * FORWARD_SMOOTHING);
            *smoothed = Some(forward);
            let mut forward = forward * reach_scale;
            let (dx, dy) = (point.0 - shoulders.0, point.1 - shoulders.1);
            if dx.abs() < TORSO_BOX * (l.x - r.x).abs() / 2.0 && dy > 0.0 && dy < unit {
                forward = forward.max(BODY_FRONT);
            }
            let forward = forward.min(body_distance * MAX_DEPTH_SHARE);
            // Undo the perspective: closer means magnified about the center.
            let shrink = (body_distance - forward) / body_distance;
            let seen = (
                center.0 + (point.0 - center.0) * shrink,
                center.1 + (point.1 - center.1) * shrink,
            );
            // The camera faces the person: their right is the image's left.
            let x = (shoulders.0 - seen.0) * meters_per_px * width_scale;
            let y = (shoulders.1 - seen.1) * meters_per_px - head_above;
            out[side as usize] = Some([x, y, forward]);
            if let Some(log) = &mut self.log {
                use std::io::Write;
                let seen = |a: Keypoint, b: Keypoint| (a.x - b.x).hypot(a.y - b.y) / unit;
                let arm = self.arms[side as usize];
                let _ = writeln!(
                    log.out,
                    "{:.3},{:?},{unit:.1},{:.3},{:.3},{:.3},{:.3},{:.2},{:.2},{x:.3},{y:.3},{forward:.3}",
                    log.start.elapsed().as_secs_f32(),
                    side,
                    seen(shoulder, elbow),
                    seen(elbow, wrist),
                    arm[0],
                    arm[1],
                    elbow.score,
                    wrist.score,
                );
            }
        }
        out
    }

    /// How far the wrist is in front of the shoulder, in body units.
    fn depth_units(
        &self,
        side: Side,
        shoulder: Keypoint,
        elbow: Keypoint,
        wrist: Keypoint,
        unit: f32,
    ) -> f32 {
        let seen = |a: Keypoint, b: Keypoint| (a.x - b.x).hypot(a.y - b.y) / unit;
        let arm = self.arms[side as usize];
        if elbow.score < MIN_SCORE {
            // No elbow: treat the arm as straight (overestimates a bent one).
            return depth(arm[0] + arm[1], seen(shoulder, wrist));
        }
        depth(arm[0], seen(shoulder, elbow)) + depth(arm[1], seen(elbow, wrist))
    }

    /// Whether the hand model's wrist `at` (frame pixels) belongs to this
    /// arm: at most `HAND_WRIST_REACH` forearms from the elbow, or, without
    /// an elbow, within `HAND_WRIST_NEAR` of the pose's wrist.
    fn hand_belongs(
        &self,
        side: Side,
        elbow: Keypoint,
        wrist: Keypoint,
        at: (f32, f32),
        unit: f32,
    ) -> bool {
        let away = |k: Keypoint| (k.x - at.0).hypot(k.y - at.1) / unit;
        if elbow.score >= MIN_SCORE {
            away(elbow) <= HAND_WRIST_REACH * self.arms[side as usize][1]
        } else {
            wrist.score >= MIN_SCORE && away(wrist) <= HAND_WRIST_NEAR
        }
    }

    /// Grows the arm segments toward what `pose` shows of them, if its body
    /// unit (`unit`, averaged and stable) is reliable; see [`LEARN_WINDOW`].
    fn learn(&mut self, pose: &Pose, unit: f32) {
        let j = |j| pose.joint(j);
        let body = [
            Joint::LeftShoulder,
            Joint::RightShoulder,
            Joint::LeftHip,
            Joint::RightHip,
            Joint::LeftKnee,
            Joint::RightKnee,
        ];
        if body.iter().any(|&b| j(b).score < MIN_SCORE) {
            return;
        }
        let mid = |a: Keypoint, b: Keypoint| ((a.x + b.x) / 2.0, (a.y + b.y) / 2.0);
        let (ls, rs) = (j(Joint::LeftShoulder), j(Joint::RightShoulder));
        let shoulders = mid(ls, rs);
        let hips = mid(j(Joint::LeftHip), j(Joint::RightHip));
        let upright = (shoulders.0 - hips.0).abs() <= LEARN_UPRIGHT * (hips.1 - shoulders.1);
        let facing = LEARN_FACING.contains(&((ls.x - rs.x).hypot(ls.y - rs.y) / unit));
        if !upright || !facing {
            return;
        }
        for side in [Side::Left, Side::Right] {
            let [shoulder, elbow, wrist] = match side {
                Side::Left => [Joint::LeftShoulder, Joint::LeftElbow, Joint::LeftWrist],
                Side::Right => [Joint::RightShoulder, Joint::RightElbow, Joint::RightWrist],
            }
            .map(j);
            if elbow.score < LEARN_MIN_SCORE || wrist.score < LEARN_MIN_SCORE {
                continue;
            }
            let i = side as usize;
            let segments = [(shoulder, elbow), (elbow, wrist)];
            for (k, (a, b)) in segments.into_iter().enumerate() {
                let seen = &mut self.seen[i][k];
                seen.push_back((a.x - b.x).hypot(a.y - b.y) / unit);
                if seen.len() > LEARN_WINDOW {
                    seen.pop_front();
                }
                if seen.len() < LEARN_MIN_SAMPLES {
                    continue;
                }
                let mut sorted: Vec<f32> = seen.iter().copied().collect();
                sorted.sort_by(f32::total_cmp);
                let target = sorted[(sorted.len() as f32 * LEARN_PERCENTILE) as usize]
                    .min(DEFAULT_ARM[k] * CALIBRATION_PLAUSIBLE);
                let length = &mut self.arms[i][k];
                if target > *length {
                    *length += (target - *length) * LEARN_SHARE;
                }
            }
        }
        // Both arms are about equally long, but the camera sees one worse
        // (the right wrist's score was ~0.3 vs ~0.4, so its forearm learned
        // 0.43 vs 0.51 and felt shorter; user test 2026-12-30): both take
        // the longer one.
        for k in 0..2 {
            let longer = self.arms[0][k].max(self.arms[1][k]);
            self.arms[0][k] = longer;
            self.arms[1][k] = longer;
        }
    }

    /// The arm segments per side, `[upper arm, forearm]` in body units.
    pub fn arms(&self) -> [[f32; 2]; 2] {
        self.arms
    }

    /// Uses saved arm segments (from [`HandPlacer::arms`] after a
    /// calibration), if they are plausible. Returns whether they were taken.
    pub fn set_arms(&mut self, arms: [[f32; 2]; 2]) -> bool {
        let plausible = arms
            .iter()
            .flatten()
            .zip(DEFAULT_ARM.iter().cycle())
            .all(|(&a, &d)| {
                a.is_finite() && a <= d * CALIBRATION_PLAUSIBLE && a >= d / CALIBRATION_PLAUSIBLE
            });
        if plausible {
            self.arms = arms;
            self.seen = Default::default();
            self.forward = [None; 2];
        }
        plausible
    }

    /// Starts (or restarts) a T-pose calibration: waiting for a good
    /// placement, countdown, then measuring.
    pub fn start_calibration(&mut self) {
        self.calibration = Some(Calibration {
            placed: false,
            elapsed: 0.0,
            samples: Default::default(),
        });
    }

    /// Where a running calibration is, for the voice hints.
    pub fn calibration_phase(&self) -> Option<CalibrationPhase> {
        let c = self.calibration.as_ref()?;
        let left = CALIBRATION_COUNTDOWN - c.elapsed;
        Some(if !c.placed {
            CalibrationPhase::Waiting
        } else if left > 0.0 {
            CalibrationPhase::Countdown(left.ceil() as u32)
        } else {
            CalibrationPhase::Measuring
        })
    }

    /// Advances a running calibration by `dt` seconds with the newest pose.
    /// `waiting` is the placement guide's hint while it isn't ready (None =
    /// ready); until it is ready once, the countdown doesn't start.
    /// Returns what to show (and, when done, to save the facing direction).
    pub fn calibrate(
        &mut self,
        pose: Option<&Pose>,
        dt: f32,
        waiting: Option<&str>,
    ) -> Option<CalibrationEvent> {
        let c = self.calibration.as_mut()?;
        if !c.placed {
            if let Some(hint) = waiting {
                return Some(CalibrationEvent::Progress(format!("Calibration: {hint}")));
            }
            c.placed = true;
        }
        c.elapsed += dt;
        let measuring = c.elapsed - CALIBRATION_COUNTDOWN;
        if measuring < 0.0 {
            return Some(CalibrationEvent::Progress(format!(
                "Calibration: stand in a T-pose facing the camera in {:.0} s",
                -measuring.floor()
            )));
        }
        if let Some(pose) = pose {
            for side in [Side::Left, Side::Right] {
                if let Some(segments) = t_pose_segments(pose, side) {
                    for k in 0..2 {
                        c.samples[side as usize][k].push(segments[k]);
                    }
                }
            }
        }
        let enough = c
            .samples
            .iter()
            .all(|s| s[0].len() >= CALIBRATION_MIN_SAMPLES);
        if measuring < CALIBRATION_MEASURE || (!enough && measuring < CALIBRATION_TIMEOUT) {
            return Some(CalibrationEvent::Progress(
                "Calibration: hold the T-pose…".to_owned(),
            ));
        }
        let c = self.calibration.take()?;
        if !enough {
            return Some(CalibrationEvent::Failed(
                "Calibration failed: both arms must be stretched out sideways, level with the \
                 shoulders, with hips visible"
                    .to_owned(),
            ));
        }
        let mut arms = [[0.0; 2]; 2];
        for (side, samples) in c.samples.into_iter().enumerate() {
            for (k, mut values) in samples.into_iter().enumerate() {
                values.sort_by(f32::total_cmp);
                let median = values[values.len() / 2];
                let plausible =
                    DEFAULT_ARM[k] / CALIBRATION_PLAUSIBLE..=DEFAULT_ARM[k] * CALIBRATION_PLAUSIBLE;
                if !plausible.contains(&median) {
                    return Some(CalibrationEvent::Failed(format!(
                        "Calibration failed: implausible arm length {median:.2} (try again, \
                         standing upright with the whole body visible)"
                    )));
                }
                arms[side][k] = median;
            }
        }
        self.arms = arms;
        self.seen = Default::default();
        self.forward = [None; 2];
        Some(CalibrationEvent::Done(format!(
            "Calibrated: arms L {:.2}+{:.2}, R {:.2}+{:.2} torso lengths",
            arms[0][0], arms[0][1], arms[1][0], arms[1][1]
        )))
    }
}

/// Depth of a segment `length` long that looks `seen` long, with the dead
/// zone (both in body units).
fn depth(length: f32, seen: f32) -> f32 {
    let margin = DEPTH_MARGIN * length;
    (length * length - seen * seen - margin * margin)
        .max(0.0)
        .sqrt()
}

/// A wrist moving faster than this in the image (body units per second) is
/// the pose model's mistake, not the person: a hand reaches ~5 m/s, ~10
/// u/s. The raw wrists in the log of 2026-12-30 moved > 100 u/s in 1 % of
/// the frames ("hands swap or jump when close to each other").
const MAX_WRIST_SPEED: f32 = 15.0;
/// A wrist that stays where it jumped to is believed after this long
/// (seconds); shorter than `POSITION_HOLD`, so the VR hand doesn't blink.
const JUMP_TRUST: f32 = 0.3;
/// ...or at once, if the hand model's wrist is within this far (body units)
/// of where it jumped to: then it is a fast real move, which holding and
/// then snapping made look like a jump (user test 2026-12-30).
const JUMP_CONFIRM: f32 = 0.25;
/// Swapped wrists: pairing each wrist with the other side's last position
/// fits at least this much better than the direct pairing...
const SWAP_FACTOR: f32 = 0.5;
/// ...and the direct pairing moved at least this far (body units).
const SWAP_MIN: f32 = 0.15;
/// Both wrists suddenly within this distance (body units) of each other,
/// from more than twice as far: the pose model put both on one hand.
const COLLAPSE: f32 = 0.15;

/// Keeps each wrist on its own track from frame to frame before the hands
/// are placed: the pose model swaps the wrists or moves one onto the other
/// hand when the hands are close. Swaps are undone; a wrist that jumps is
/// dropped for the frame (the sender then holds the VR hand) until it stays
/// there for `JUMP_TRUST` or the hand model confirms it.
#[derive(Default)]
pub struct WristGuard {
    /// Last accepted wrist per side, body units from the shoulder center.
    last: [Option<(f32, f32)>; 2],
    /// How long each side's wrist has been dropped, seconds.
    dropped_for: [f32; 2],
}

const WRISTS: [Joint; 2] = [Joint::LeftWrist, Joint::RightWrist];

impl WristGuard {
    /// `pose` with the wrists checked: swapped back, or a jumped one given
    /// score 0.
    /// `hands` are the hand model's wrists (frame pixels, per side, if found).
    pub fn check(&mut self, pose: &Pose, hands: [Option<(f32, f32)>; 2], dt: f32) -> Pose {
        let mut out = pose.clone();
        let (l, r) = (
            pose.joint(Joint::LeftShoulder),
            pose.joint(Joint::RightShoulder),
        );
        let unit = body_unit(pose).filter(|_| l.score >= MIN_SCORE && r.score >= MIN_SCORE);
        let Some(unit) = unit else {
            self.last = [None; 2];
            return out;
        };
        let center = ((l.x + r.x) / 2.0, (l.y + r.y) / 2.0);
        let at = |k: Keypoint| {
            (k.score >= MIN_SCORE).then(|| ((k.x - center.0) / unit, (k.y - center.1) / unit))
        };
        let gap = |a: (f32, f32), b: (f32, f32)| (a.0 - b.0).hypot(a.1 - b.1);
        let mut now = WRISTS.map(|j| at(pose.joint(j)));
        let mut jumped = [false; 2];
        if let ([Some(a), Some(b)], [Some(la), Some(lb)]) = (now, self.last) {
            let direct = gap(a, la) + gap(b, lb);
            let crossed = gap(a, lb) + gap(b, la);
            if direct >= SWAP_MIN && crossed < direct * SWAP_FACTOR {
                now.swap(0, 1);
                out.keypoints.swap(WRISTS[0] as usize, WRISTS[1] as usize);
            } else if gap(a, b) < COLLAPSE && gap(la, lb) > 2.0 * COLLAPSE {
                // The one that moved further is on the wrong hand.
                jumped[usize::from(gap(b, lb) > gap(a, la))] = true;
            }
        }
        for i in 0..2 {
            let confirmed = match (now[i], hands[i]) {
                (Some(p), Some(h)) => {
                    gap(p, ((h.0 - center.0) / unit, (h.1 - center.1) / unit)) <= JUMP_CONFIRM
                }
                _ => false,
            };
            let fast = match (now[i], self.last[i]) {
                (Some(p), Some(last)) => {
                    dt > 0.0 && gap(p, last) / dt > MAX_WRIST_SPEED && !confirmed
                }
                _ => false,
            };
            if (fast || jumped[i]) && self.dropped_for[i] < JUMP_TRUST {
                self.dropped_for[i] += dt;
                out.keypoints[WRISTS[i] as usize].score = 0.0;
            } else {
                self.last[i] = now[i];
                self.dropped_for[i] = 0.0;
            }
        }
        out
    }
}

/// Sends hand positions to the driver.
pub struct VrSender {
    socket: UdpSocket,
    seq: u32,
    last: HandPositions,
    /// Whether `last` was measured (not held over a dropout).
    last_measured: [bool; 2],
    /// The last measured position and how long the hand has been missing.
    seen: HandPositions,
    missing_for: [f32; 2],
    velocity: [[f32; 3]; 2],
    /// The smoothed palm rotation of the previous frame, if measured then,
    /// and the palm's angular velocity (rad/s, body frame, OpenVR axes).
    last_rotation: [Option<Quat>; 2],
    angular: [[f32; 3]; 2],
    /// Per palm: the last accepted rotation reading, and how long readings
    /// that jumped away from it have been left out (seconds).
    accepted: [Option<Quat>; 2],
    jumped_for: [f32; 2],
    /// Per hand: the One Euro filters of the position (x, y, z) and the
    /// rotation filter's averaged turn (rad/s, the residual toward the
    /// measurement; jitter averages out, a real turn doesn't).
    position_filters: [[OneEuro; 3]; 2],
    turn: [[f32; 3]; 2],
    /// The "VR smoothing" setting, 0 (lively) .. 1 (calm).
    pub smoothing: f32,
    /// Smoothed hand shapes; None until a hand was seen. The rotation
    /// stays None until one could be built.
    shapes: HandShapes,
}

impl VrSender {
    /// The angular speed sent per hand (left, right), in degrees/s, for the
    /// signal log.
    pub fn angular_speeds(&self) -> [f32; 2] {
        self.angular.map(|w| speed(w).to_degrees())
    }

    /// The filters' cutoff (Hz) when still, from the setting.
    fn min_cutoff(&self) -> f32 {
        MAX_CUTOFF * 0.1f32.powf(self.smoothing.clamp(0.0, 1.0))
    }

    pub fn new() -> Result<Self> {
        let socket = UdpSocket::bind("127.0.0.1:0").context("opening a UDP socket")?;
        socket
            .connect(("127.0.0.1", PORT))
            .context("addressing the SteamVR driver")?;
        Ok(Self {
            socket,
            seq: 0,
            last: [None; 2],
            last_measured: [false; 2],
            seen: [None; 2],
            missing_for: [0.0; 2],
            velocity: [[0.0; 3]; 2],
            last_rotation: [None; 2],
            angular: [[0.0; 3]; 2],
            accepted: [None; 2],
            jumped_for: [0.0; 2],
            position_filters: Default::default(),
            turn: [[0.0; 3]; 2],
            smoothing: DEFAULT_SMOOTHING,
            shapes: [None; 2],
        })
    }

    /// Sends the current hand positions and shapes (a hand the hand model
    /// didn't find keeps its last shape in the driver). `calibrate` asks the
    /// driver to save the headset's current direction as "facing the
    /// camera". `dt` is the time since the previous call, for the velocity.
    /// `latency` (seconds) is how old the data is: from the camera taking
    /// the image to now; SteamVR predicts the hands forward by that much.
    /// `inputs` are the controllers' buttons, trigger, grip and stick.
    pub fn send(
        &mut self,
        hands: HandPositions,
        shapes: HandShapes,
        inputs: [VrInputs; 2],
        calibrate: bool,
        dt: f32,
        latency: f32,
    ) -> Result<()> {
        let mut fresh = [false; 2];
        let min_cutoff = self.min_cutoff();
        for i in 0..2 {
            let mut rotation = None; // this frame's smoothed rotation, if measured
            let mut glitch = false;
            if let Some(new) = shapes[i] {
                fresh[i] = true;
                let smoothed = self.shapes[i].get_or_insert(new);
                smoothed.curls = new.curls;
                if let (Some(old), Some(new)) = (smoothed.rotation, new.rotation) {
                    glitch = speed(quat::angular_velocity(old, new, 1.0)) > MAX_TURN_PER_FRAME;
                }
                let mut measured = new.rotation;
                let jumped = match (self.accepted[i], new.rotation) {
                    (Some(a), Some(n)) => {
                        speed(quat::angular_velocity(a, n, 1.0)) > MAX_TURN_PER_FRAME
                    }
                    _ => false,
                };
                if jumped && self.jumped_for[i] < ROTATION_TRUST {
                    self.jumped_for[i] += dt;
                    measured = smoothed.rotation;
                } else {
                    self.jumped_for[i] = 0.0;
                    self.accepted[i] = new.rotation.or(self.accepted[i]);
                }
                smoothed.rotation = match (smoothed.rotation, measured) {
                    (Some(old), Some(new)) if dt > 0.0 => {
                        let turn = &mut self.turn[i];
                        let residual = quat::angular_velocity(old, new, dt);
                        let a = smoothing::alpha(smoothing::D_CUTOFF, dt);
                        for k in 0..3 {
                            turn[k] += a * (residual[k] - turn[k]);
                        }
                        let cutoff = min_cutoff + ROTATION_BETA * speed(*turn);
                        Some(quat::nlerp(old, new, smoothing::alpha(cutoff, dt)))
                    }
                    (old, new) => new.or(old),
                };
                rotation = smoothed.rotation.filter(|_| new.rotation.is_some());
            }
            // Only between two measured rotations, like the velocity.
            self.angular[i] = match (self.last_rotation[i], rotation) {
                (Some(before), Some(now)) if dt > 0.0 => {
                    if glitch {
                        [0.0; 3]
                    } else {
                        let sample = soft_deadzone(quat::angular_velocity(before, now, dt));
                        let mut w = self.angular[i];
                        for k in 0..3 {
                            w[k] += (sample[k] - w[k]) * VELOCITY_SMOOTHING;
                        }
                        w
                    }
                }
                _ => [0.0; 3],
            };
            self.last_rotation[i] = rotation;
        }
        // Bridge short dropouts with the last measured position.
        let mut hands = hands;
        let mut measured = [false; 2];
        let cfg = SmoothingConfig {
            min_cutoff: self.min_cutoff(),
            beta: POSITION_BETA,
        };
        for i in 0..2 {
            if let Some(p) = hands[i] {
                let filters = &mut self.position_filters[i];
                let p: [f32; 3] =
                    std::array::from_fn(|k| filters[k].filter(p[k], dt.max(1e-3), cfg));
                hands[i] = Some(p);
                measured[i] = true;
                self.seen[i] = Some(p);
                self.missing_for[i] = 0.0;
            } else {
                self.missing_for[i] += dt;
                if self.missing_for[i] <= POSITION_HOLD {
                    hands[i] = self.seen[i];
                } else {
                    // Lost: start the filter afresh where it reappears.
                    self.position_filters[i].iter_mut().for_each(OneEuro::reset);
                }
            }
        }
        for i in 0..2 {
            // Only between two measured positions: a held one isn't motion.
            let both_measured = measured[i] && self.last_measured[i];
            self.velocity[i] = match (hands[i], self.last[i]) {
                (Some(now), Some(before)) if dt > 0.0 && both_measured => {
                    let mut v = self.velocity[i];
                    for k in 0..3 {
                        let sample = (now[k] - before[k]) / dt;
                        v[k] += (sample - v[k]) * VELOCITY_SMOOTHING;
                    }
                    v
                }
                _ => [0.0; 3], // just appeared, held or lost: nothing to extrapolate
            };
        }
        self.last = hands;
        self.last_measured = measured;
        self.seq = self.seq.wrapping_add(1);
        let flags = if calibrate { FLAG_CALIBRATE_FACING } else { 0 };
        let shapes = std::array::from_fn(|i| self.shapes[i].filter(|_| fresh[i]));
        let packet = encode(
            self.seq,
            flags,
            latency,
            &hands,
            &self.velocity,
            &shapes,
            &inputs,
            &self.angular,
        );
        // Nobody listening (SteamVR closed) is fine for UDP on localhost,
        // except that Linux may report the refusal on the next send.
        match self.socket.send(&packet) {
            Ok(_) => Ok(()),
            Err(e) if e.kind() == std::io::ErrorKind::ConnectionRefused => Ok(()),
            Err(e) => Err(e).context("sending to the SteamVR driver"),
        }
    }
}

/// The wire format: little-endian, packed (see `Packet` in driver.cpp).
/// One argument per wire field.
#[allow(clippy::too_many_arguments)]
fn encode(
    seq: u32,
    flags: u8,
    latency: f32,
    hands: &HandPositions,
    velocity: &[[f32; 3]; 2],
    shapes: &HandShapes,
    inputs: &[VrInputs; 2],
    angular: &[[f32; 3]; 2],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(PACKET_SIZE);
    out.extend_from_slice(MAGIC);
    out.push(VERSION);
    out.push(flags);
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
    out.extend_from_slice(&latency.to_le_bytes());
    let per_hand = hands
        .iter()
        .zip(velocity)
        .zip(shapes)
        .zip(inputs)
        .zip(angular);
    for ((((hand, vel), shape), input), angular) in per_hand {
        let rotation = shape.and_then(|s| s.rotation);
        out.push(hand.is_some() as u8);
        out.push(shape.is_some() as u8);
        out.push(rotation.is_some() as u8);
        out.push(input.buttons);
        let values = hand.unwrap_or_default();
        let curls = shape.map_or([0.0; 5], |s| s.curls);
        let rotation = rotation.unwrap_or([1.0, 0.0, 0.0, 0.0]);
        let analog = [input.trigger, input.grip, input.stick[0], input.stick[1]];
        for v in values
            .iter()
            .chain(vel)
            .chain(&curls)
            .chain(&rotation)
            .chain(&analog)
            .chain(angular)
        {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    out
}

/// Header 16 bytes (magic, version, flags, reserved, seq, latency); per hand:
/// 3 flag bytes, buttons, position, velocity, 5 curls, rotation quaternion
/// (w, x, y, z), trigger, grip, stick x, stick y, angular velocity.
const PACKET_SIZE: usize = 16 + 2 * 92;

/// The length of an angular velocity (rad/s).
fn speed(w: [f32; 3]) -> f32 {
    (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt()
}

/// `w` shortened by [`ANGULAR_DEADZONE`] and capped at [`MAX_ANGULAR`], 0
/// when slower than the dead zone.
fn soft_deadzone(w: [f32; 3]) -> [f32; 3] {
    let s = speed(w);
    if s <= ANGULAR_DEADZONE {
        return [0.0; 3];
    }
    let target = (s - ANGULAR_DEADZONE).min(MAX_ANGULAR);
    w.map(|v| v * target / s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::signals::tests::{set, standing};

    const NO_INPUTS: [VrInputs; 2] = [VrInputs {
        trigger: 0.0,
        grip: 0.0,
        stick: [0.0; 2],
        buttons: 0,
    }; 2];

    #[test]
    fn packet_matches_the_driver_layout() {
        let p = encode(
            7,
            1,
            0.08,
            &[None, Some([1.0, 2.0, 3.0])],
            &[[0.0; 3], [4.0, 5.0, 6.0]],
            &[
                None,
                Some(HandShape {
                    curls: [0.1, 0.2, 0.3, 0.4, 0.5],
                    rotation: Some([0.5, 0.5, -0.5, 0.5]),
                }),
            ],
            &[
                VrInputs::default(),
                VrInputs {
                    trigger: 0.25,
                    grip: 0.75,
                    stick: [-1.0, 0.5],
                    buttons: BUTTON_A | BUTTON_STICK,
                },
            ],
            &[[0.0; 3], [-0.5, 1.5, 2.5]],
        );
        assert_eq!(p.len(), PACKET_SIZE);
        assert_eq!(&p[..4], b"OXRC");
        assert_eq!((p[4], p[5]), (VERSION, 1));
        assert_eq!(u32::from_le_bytes(p[8..12].try_into().unwrap()), 7);
        assert_eq!(f32::from_le_bytes(p[12..16].try_into().unwrap()), 0.08);
        assert_eq!(&p[16..20], [0, 0, 0, 0], "left missing, no buttons");
        let right = 16 + 92;
        assert_eq!(&p[right..right + 3], [1, 1, 1], "right valid");
        assert_eq!(p[right + 3], BUTTON_A | BUTTON_STICK);
        let f = |at: usize| f32::from_le_bytes(p[at..at + 4].try_into().unwrap());
        let floats = |from: usize, n: usize| (0..n).map(|k| f(from + 4 * k)).collect::<Vec<_>>();
        assert_eq!(floats(right + 4, 3), [1.0, 2.0, 3.0]);
        assert_eq!(floats(right + 16, 3), [4.0, 5.0, 6.0]);
        assert_eq!(floats(right + 28, 5), [0.1, 0.2, 0.3, 0.4, 0.5]);
        assert_eq!(floats(right + 48, 4), [0.5, 0.5, -0.5, 0.5]);
        assert_eq!(floats(right + 64, 4), [0.25, 0.75, -1.0, 0.5]);
        assert_eq!(floats(right + 80, 3), [-0.5, 1.5, 2.5]);
    }

    #[test]
    fn the_hand_models_wrist_shifts_the_hand_on_its_own_arm() {
        // `standing`: right elbow (255, 150), wrist (255, 200), unit 100 px;
        // forearm 0.5 body units, so the hand's wrist may be 0.7 from the elbow.
        let p = standing();
        let alone = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        let hand = [None, Some((245.0, 200.0))]; // 0.1 units further out
        let mut placer = learned();
        let first = placer.place(&p, hand, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        let mut later = first;
        for _ in 0..30 {
            later = placer.place(&p, hand, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        }
        let m = TORSO_PER_HEIGHT * 1.75 / 100.0; // meters per pixel at the body
        assert!(
            first[0] > alone[0] && first[0] < alone[0] + 10.0 * m,
            "eases in"
        );
        assert!(
            (later[0] - alone[0] - 10.0 * m).abs() < 0.2 * m * 10.0,
            "then follows"
        );
        assert_eq!(later[2], alone[2], "depth from the pose's wrist");
        // The hand gone: the offset fades back to the pose's wrist.
        for _ in 0..120 {
            later = placer.place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        }
        assert!((later[0] - alone[0]).abs() < 0.01 * m * 10.0);
        // The other hand (0.9 from this elbow) is not this arm's.
        let mut placer = learned();
        for _ in 0..30 {
            later = placer.place(&p, [None, Some((345.0, 200.0))], 1.75, 1.0, 1.0)[RIGHT].unwrap();
        }
        assert_eq!(later, alone);
        // A wrist the pose model lost is placed by the hand model.
        let mut lost = standing();
        lost.keypoints[Joint::RightWrist as usize].score = 0.0;
        assert!(learned().place(&lost, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].is_none());
        let found = learned().place(&lost, [None, Some((255.0, 200.0))], 1.75, 1.0, 1.0)[RIGHT];
        assert_eq!(found, Some(alone));
        // An uncertain pose wrist 25 px off (hands in front of the torso):
        // the hand model's wrist places the hand, the offset isn't learned.
        let mut unsure = standing();
        set(&mut unsure, Joint::RightWrist, 255.0, 175.0);
        unsure.keypoints[Joint::RightWrist as usize].score = 0.35;
        let mut placer = learned();
        let at = [None, Some((255.0, 200.0))];
        let placed = placer.place(&unsure, at, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        assert_eq!(placed[..2], alone[..2]);
        assert_eq!(placer.hand_offset[RIGHT], (0.0, 0.0));
    }

    #[test]
    fn saved_arm_lengths_are_taken_when_plausible() {
        let mut placer = HandPlacer::default();
        assert!(placer.set_arms([[0.52, 0.49], [0.48, 0.5]]));
        assert_eq!(placer.arms(), [[0.52, 0.49], [0.48, 0.5]]);
        assert!(!placer.set_arms([[0.52, 2.0], [0.48, 0.5]]), "too long");
        assert!(!placer.set_arms([[0.52, f32::NAN], [0.48, 0.5]]));
        assert_eq!(placer.arms(), [[0.52, 0.49], [0.48, 0.5]], "kept");
    }

    #[test]
    fn wrists_stay_on_their_own_track() {
        // `standing`: shoulder center (300, 100), body unit 100 px.
        let dt = 1.0 / 30.0;
        let wrists = |l: (f32, f32), r: (f32, f32)| {
            let mut p = standing();
            set(&mut p, Joint::LeftWrist, l.0, l.1);
            set(&mut p, Joint::RightWrist, r.0, r.1);
            p
        };
        let seen = |p: &Pose| {
            WRISTS
                .map(|j| p.joint(j))
                .map(|k| (k.score > 0.0).then_some(k.x))
        };
        let mut g = WristGuard::default();
        assert_eq!(
            seen(&g.check(&wrists((345.0, 200.0), (255.0, 200.0)), NO_HANDS, dt)),
            [Some(345.0), Some(255.0)]
        );
        // Normal movement (6 u/s) passes.
        let p = g.check(&wrists((345.0, 200.0), (275.0, 180.0)), NO_HANDS, dt);
        assert_eq!(seen(&p), [Some(345.0), Some(275.0)]);
        // The pose model swaps them: undone.
        let p = g.check(&wrists((275.0, 180.0), (345.0, 200.0)), NO_HANDS, dt);
        assert_eq!(seen(&p), [Some(345.0), Some(275.0)]);
        // One jumps a body unit in a frame: dropped, until it stays there.
        let jumped = wrists((345.0, 200.0), (275.0, 80.0));
        assert_eq!(seen(&g.check(&jumped, NO_HANDS, dt)), [Some(345.0), None]);
        for _ in 0..12 {
            g.check(&jumped, NO_HANDS, dt);
        }
        assert_eq!(
            seen(&g.check(&jumped, NO_HANDS, dt)),
            [Some(345.0), Some(275.0)],
            "believed after a while"
        );
        // A fast move the hand model confirms passes at once.
        let moved = wrists((345.0, 200.0), (275.0, 180.0));
        let hands = [None, Some((280.0, 185.0))];
        assert_eq!(
            seen(&g.check(&moved, hands, dt)),
            [Some(345.0), Some(275.0)]
        );

        // Hands 0.4 apart; the left wrist lands on the right hand.
        let mut g = WristGuard::default();
        g.check(&wrists((320.0, 150.0), (280.0, 150.0)), NO_HANDS, dt);
        let p = g.check(&wrists((286.0, 150.0), (280.0, 150.0)), NO_HANDS, dt);
        assert_eq!(seen(&p), [None, Some(280.0)]);
        // Hands brought together slowly stay both.
        let mut g = WristGuard::default();
        for k in 0..20 {
            let x = 320.0 - 1.5 * k as f32;
            assert_eq!(
                seen(&g.check(&wrists((x, 150.0), (280.0, 150.0)), NO_HANDS, dt)),
                [Some(x), Some(280.0)]
            );
        }
    }

    #[test]
    fn rotation_jitter_is_calmed_but_turns_get_through() {
        let about_y = |deg: f32| {
            let h = deg.to_radians() / 2.0;
            Some([h.cos(), 0.0, h.sin(), 0.0])
        };
        let shape = |rotation| {
            [
                None,
                Some(HandShape {
                    curls: [0.0; 5],
                    rotation,
                }),
            ]
        };
        let angle = |v: &VrSender| {
            let q = v.shapes[1].unwrap().rotation.unwrap();
            2.0 * q[2].atan2(q[0]).to_degrees()
        };
        let dt = 1.0 / 30.0;
        let mut v = VrSender::new().unwrap();
        // At rest, jittering ±5° every frame.
        let mut seen: Vec<f32> = Vec::new();
        for k in 0..90 {
            let jitter = if k % 2 == 0 { 5.0 } else { -5.0 };
            v.send([None; 2], shape(about_y(jitter)), NO_INPUTS, false, dt, 0.0)
                .unwrap();
            if k >= 60 {
                seen.push(angle(&v));
            }
        }
        let spread = seen.iter().cloned().fold(f32::MIN, f32::max)
            - seen.iter().cloned().fold(f32::MAX, f32::min);
        assert!(spread < 3.0, "jitter spread {spread}° of 10°");
        // A 90° turn within 0.5 s: after another 0.25 s most of it is there.
        for k in 1..=23 {
            let deg = (90.0 * k as f32 / 15.0).min(90.0);
            v.send([None; 2], shape(about_y(deg)), NO_INPUTS, false, dt, 0.0)
                .unwrap();
        }
        assert!(angle(&v) > 75.0, "{}°", angle(&v));
        // The palm reads 120° off in every other frame: left out.
        let mut v = VrSender::new().unwrap();
        for k in 0..60 {
            let deg = if k % 2 == 0 { 0.0 } else { 120.0 };
            v.send([None; 2], shape(about_y(deg)), NO_INPUTS, false, dt, 0.0)
                .unwrap();
            assert!(angle(&v).abs() < 1.0, "frame {k}: {}°", angle(&v));
        }
        // It stays there: believed after a while.
        for _ in 0..30 {
            v.send([None; 2], shape(about_y(120.0)), NO_INPUTS, false, dt, 0.0)
                .unwrap();
        }
        assert!(angle(&v) > 100.0, "{}°", angle(&v));
    }

    #[test]
    fn a_turning_palm_sends_its_angular_velocity() {
        let mut v = VrSender::new().unwrap();
        let about_y = |deg: f32| {
            let h = deg.to_radians() / 2.0;
            Some([h.cos(), 0.0, h.sin(), 0.0])
        };
        let shape = |rotation| {
            let s = Some(HandShape {
                curls: [0.0; 5],
                rotation,
            });
            [None, s]
        };
        let dt = 1.0 / 30.0;
        for k in 0..60 {
            // 180°/s about y.
            let shapes = shape(about_y(6.0 * k as f32));
            v.send([None; 2], shapes, NO_INPUTS, false, dt, 0.0)
                .unwrap();
        }
        let w = v.angular[1];
        let expected = std::f32::consts::PI - ANGULAR_DEADZONE;
        assert!(
            w[0].abs() < 1e-3 && (w[1] - expected).abs() < 0.02 && w[2].abs() < 1e-3,
            "{w:?}"
        );
        // A resting palm, jittering by 0.5° per frame, predicts nothing.
        for k in 0..60 {
            let shapes = shape(about_y(if k % 2 == 0 { 0.0 } else { 0.5 }));
            v.send([None; 2], shapes, NO_INPUTS, false, dt, 0.0)
                .unwrap();
        }
        assert!(
            v.angular[1].iter().all(|w| w.abs() < 1e-3),
            "{:?}",
            v.angular[1]
        );
        // A 60° jump in one frame is a misread: no prediction from it.
        v.send([None; 2], shape(about_y(60.0)), NO_INPUTS, false, dt, 0.0)
            .unwrap();
        assert_eq!(v.angular[1], [0.0; 3]);
        // Very fast turns are capped.
        for k in 0..60 {
            let shapes = shape(about_y(60.0 + 20.0 * k as f32)); // 600°/s
            v.send([None; 2], shapes, NO_INPUTS, false, dt, 0.0)
                .unwrap();
        }
        assert!(
            (speed(v.angular[1]) - MAX_ANGULAR).abs() < 0.02,
            "{:?}",
            v.angular[1]
        );
        // A frame without the rotation stops it.
        v.send([None; 2], shape(None), NO_INPUTS, false, dt, 0.0)
            .unwrap();
        assert_eq!(v.angular[1], [0.0; 3]);
    }

    #[test]
    fn vr_inputs_come_from_vr_bindings_only() {
        use crate::mapping::ControlKind;
        let bind = |target| Binding {
            signal: crate::signals::Signal::Jump,
            kind: ControlKind::Button {
                on: 1.0,
                off: 0.0,
                hold: 0.0,
            },
            target,
        };
        let bindings = [
            bind(Target::VrTrigger(Side::Right)),
            bind(Target::VrStickY(Side::Left)),
            bind(Target::VrStickY(Side::Left)),
            bind(Target::VrB(Side::Left)),
            bind(Target::A), // gamepad
        ];
        let out = |v: f32| ControlState {
            signal: None,
            output: v,
        };
        let inputs = vr_inputs(
            &bindings,
            &[out(0.7), out(0.3), out(-0.8), out(1.0), out(1.0)],
        );
        assert_eq!(inputs[Side::Right as usize].trigger, 0.7);
        assert_eq!(inputs[Side::Left as usize].stick[1], -0.8, "strongest wins");
        assert_eq!(inputs[Side::Left as usize].buttons, BUTTON_B);
        assert_eq!(
            inputs[Side::Right as usize].buttons,
            0,
            "gamepad A is not VR A"
        );
    }

    /// A placer that already knows the test pose's arm lengths
    /// (upper arm 50.25 px, forearm 50 px; body unit 100 px).
    fn learned() -> HandPlacer {
        HandPlacer {
            arms: [[5f32.hypot(50.0) / 100.0, 0.5]; 2],
            ..HandPlacer::default()
        }
    }

    const NO_HANDS: [Option<(f32, f32)>; 2] = [None; 2];
    const RIGHT: usize = Side::Right as usize;
    const LEFT: usize = Side::Left as usize;

    #[test]
    fn hands_are_placed_in_meters_around_the_body() {
        // Test pose: torso 100 px; a 1.75 m person has a ~0.51 m torso.
        let mut p = standing();
        let [l, r] = learned()
            .place(&p, NO_HANDS, 1.75, 1.0, 1.0)
            .map(Option::unwrap);
        // Hanging arms: wrists 45 px beside the shoulder center.
        assert!(
            r[0] > 0.0 && l[0] < 0.0,
            "right hand on the person's right: {r:?} {l:?}"
        );
        let m_per_px = TORSO_PER_HEIGHT * 1.75 / 100.0;
        assert!((r[0] - 45.0 * m_per_px).abs() < 1e-3, "{r:?}");
        // Wrists 100 px below the shoulders, head 0.19 m above them.
        assert!((r[1] - (-100.0 * m_per_px - 0.11 * 1.75)).abs() < 1e-3);
        // Arms seen at full length: hanging at the body, not in front.
        assert!(r[2].abs() < 0.05, "{r:?}");
        // Right arm raised straight up: the hand is above the head.
        set(&mut p, Joint::RightElbow, 260.0, 50.0);
        set(&mut p, Joint::RightWrist, 260.0, 0.0);
        let r = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        assert!(r[1] > 0.0, "{r:?}");
        // A hidden wrist is left out.
        p.keypoints[Joint::LeftWrist as usize].score = 0.0;
        assert!(learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[LEFT].is_none());
    }

    #[test]
    fn an_arm_pointing_at_the_camera_is_placed_in_front() {
        let mut p = standing();
        // The whole right arm hides behind the shoulder point.
        set(&mut p, Joint::RightElbow, 260.0, 100.0);
        set(&mut p, Joint::RightWrist, 260.0, 100.0);
        let r = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        let dead_zone = (1.0 - DEPTH_MARGIN * DEPTH_MARGIN).sqrt();
        let arm_m = (5f32.hypot(50.0) / 100.0 + 0.5) * dead_zone * TORSO_PER_HEIGHT * 1.75;
        assert!((r[2] - arm_m).abs() < 1e-3, "{r:?}");
        // Closer to the camera looks farther from the image center (x 300):
        // corrected, the hand sits nearer the body's middle than it looks.
        let m_per_px = TORSO_PER_HEIGHT * 1.75 / 100.0;
        assert!(r[0] > 0.0 && r[0] < 40.0 * m_per_px, "{r:?}");
    }

    #[test]
    fn a_hand_in_front_of_the_torso_is_not_inside_the_body() {
        // The right forearm lies across the body (seen at full length):
        // wrist in front of the belly, no reach from the arm.
        let mut p = standing();
        set(&mut p, Joint::RightElbow, 260.0, 150.25);
        set(&mut p, Joint::RightWrist, 310.0, 150.25);
        let r = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        assert!((r[2] - BODY_FRONT).abs() < 1e-4, "{r:?}");
        // Hanging beside the body: no change.
        let r = learned().place(&standing(), NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        assert!(r[2] < 0.05, "{r:?}");
    }

    #[test]
    fn half_foreshortened_arm_gives_partial_depth() {
        let mut p = standing();
        // Forearm seen at 30 of 50 px: 40 px (0.4 units) toward the camera,
        // minus the dead zone.
        set(&mut p, Joint::RightWrist, 255.0, 180.0);
        let r = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        let margin = DEPTH_MARGIN * 0.5;
        let expected = (0.4f32 * 0.4 - margin * margin).sqrt() * TORSO_PER_HEIGHT * 1.75;
        assert!((r[2] - expected).abs() < 1e-3, "{r:?}");
    }

    /// The test pose with hanging arms `upper` + `forearm` px long.
    fn hanging(upper: f32, forearm: f32) -> Pose {
        let mut p = standing();
        set(&mut p, Joint::RightElbow, 260.0, 100.0 + upper);
        set(&mut p, Joint::RightWrist, 260.0, 100.0 + upper + forearm);
        set(&mut p, Joint::LeftElbow, 340.0, 100.0 + upper);
        set(&mut p, Joint::LeftWrist, 340.0, 100.0 + upper + forearm);
        p
    }

    #[test]
    fn arms_grow_to_what_they_show_while_playing() {
        let mut placer = HandPlacer::default();
        for _ in 0..400 {
            placer.place(&hanging(60.0, 55.0), NO_HANDS, 1.75, 1.0, 1.0);
        }
        for side in placer.arms() {
            assert!((side[0] - 0.6).abs() < 0.01 && (side[1] - 0.55).abs() < 0.01);
            assert!(side[0] <= 0.6 && side[1] <= 0.55, "never past the seen");
        }
        // Shorter (foreshortened) arms don't shrink them.
        for _ in 0..400 {
            placer.place(&hanging(40.0, 30.0), NO_HANDS, 1.75, 1.0, 1.0);
        }
        assert!(placer.arms().iter().all(|s| s[0] > 0.59 && s[1] > 0.54));
    }

    #[test]
    fn the_worse_seen_arm_takes_the_other_arms_length() {
        let mut pose = hanging(60.0, 55.0);
        pose.keypoints[Joint::RightWrist as usize].score = 0.35;
        let mut placer = HandPlacer::default();
        for _ in 0..400 {
            placer.place(&pose, NO_HANDS, 1.75, 1.0, 1.0);
        }
        let [l, r] = placer.arms();
        assert!(l[1] > 0.54, "{l:?}");
        assert_eq!(l, r);
    }

    #[test]
    fn arms_dont_learn_from_an_unreliable_torso() {
        // Bending forward: the torso looks half as long, the arms twice.
        let mut bent = hanging(60.0, 55.0);
        set(&mut bent, Joint::LeftHip, 330.0, 150.0);
        set(&mut bent, Joint::RightHip, 270.0, 150.0);
        // Knees out of the picture.
        let mut close = hanging(60.0, 55.0);
        close.keypoints[Joint::LeftKnee as usize].score = 0.0;
        close.keypoints[Joint::RightKnee as usize].score = 0.0;
        // Turned sideways: the shoulders look narrow.
        let mut turned = hanging(60.0, 55.0);
        set(&mut turned, Joint::LeftShoulder, 310.0, 100.0);
        set(&mut turned, Joint::RightShoulder, 290.0, 100.0);
        for pose in [bent, close, turned] {
            let mut placer = HandPlacer::default();
            for _ in 0..400 {
                placer.place(&pose, NO_HANDS, 1.75, 1.0, 1.0);
            }
            assert_eq!(placer.arms(), [DEFAULT_ARM; 2]);
        }
    }

    /// The test pose with both arms stretched out sideways: upper arms
    /// 55 px, forearms 50 px (body unit 100 px).
    fn t_pose() -> Pose {
        let mut p = standing();
        set(&mut p, Joint::RightElbow, 205.0, 100.0);
        set(&mut p, Joint::RightWrist, 155.0, 100.0);
        set(&mut p, Joint::LeftElbow, 395.0, 100.0);
        set(&mut p, Joint::LeftWrist, 445.0, 100.0);
        p
    }

    #[test]
    fn calibration_measures_the_arms_in_a_t_pose() {
        let mut placer = HandPlacer::default();
        assert_eq!(
            placer.calibrate(Some(&t_pose()), 0.1, None),
            None,
            "not started"
        );
        placer.start_calibration();
        // Countdown: a T-pose now doesn't count yet.
        let first = placer.calibrate(Some(&standing()), 0.1, None);
        assert!(
            matches!(&first, Some(CalibrationEvent::Progress(m)) if m.contains("in 3 s")),
            "{first:?}"
        );
        for _ in 0..28 {
            placer.calibrate(Some(&standing()), 0.1, None);
        }
        let mut done = None;
        for _ in 0..30 {
            match placer.calibrate(Some(&t_pose()), 0.1, None) {
                Some(CalibrationEvent::Progress(_)) => {}
                other => {
                    done = other;
                    break;
                }
            }
        }
        assert!(matches!(done, Some(CalibrationEvent::Done(_))), "{done:?}");
        for side in [LEFT, RIGHT] {
            assert!((placer.arms[side][0] - 0.55).abs() < 1e-4);
            assert!((placer.arms[side][1] - 0.5).abs() < 1e-4);
        }
        assert_eq!(
            placer.calibrate(Some(&t_pose()), 0.1, None),
            None,
            "finished"
        );
    }

    #[test]
    fn calibration_waits_for_a_good_placement() {
        let mut placer = HandPlacer::default();
        placer.start_calibration();
        for _ in 0..100 {
            let e = placer.calibrate(Some(&t_pose()), 0.1, Some("step back"));
            assert_eq!(
                e,
                Some(CalibrationEvent::Progress("Calibration: step back".into()))
            );
        }
        // Ready: the countdown starts only now.
        let e = placer.calibrate(Some(&t_pose()), 0.1, None);
        assert!(
            matches!(&e, Some(CalibrationEvent::Progress(m)) if m.contains("in 3 s")),
            "{e:?}"
        );
        // Later hints (moving into the T-pose) don't stop it.
        let e = placer.calibrate(Some(&t_pose()), 0.1, Some("step back"));
        assert!(
            matches!(&e, Some(CalibrationEvent::Progress(m)) if m.contains("T-pose")),
            "{e:?}"
        );
    }

    #[test]
    fn calibration_fails_without_a_t_pose() {
        let mut placer = HandPlacer::default();
        placer.start_calibration();
        let mut last = None;
        for _ in 0..200 {
            match placer.calibrate(Some(&standing()), 0.1, None) {
                Some(CalibrationEvent::Progress(_)) => {}
                other => {
                    last = other;
                    break;
                }
            }
        }
        assert!(
            matches!(last, Some(CalibrationEvent::Failed(_))),
            "{last:?}"
        );
        assert_eq!(placer.arms, HandPlacer::default().arms);
    }

    #[test]
    fn a_t_pose_needs_visible_hips() {
        let mut p = t_pose();
        assert!(t_pose_segments(&p, Side::Right).is_some());
        p.keypoints[Joint::LeftHip as usize].score = 0.0;
        assert!(t_pose_segments(&p, Side::Right).is_none());
    }

    #[test]
    fn the_body_unit_is_averaged() {
        let mut placer = learned();
        placer.place(&standing(), NO_HANDS, 1.75, 1.0, 1.0);
        // Shoulders shrugged 10 px: the torso looks 10 % longer for a frame.
        let mut p = standing();
        for j in [Joint::LeftShoulder, Joint::RightShoulder] {
            p.keypoints[j as usize].y -= 10.0;
        }
        placer.place(&p, NO_HANDS, 1.75, 1.0, 1.0);
        let unit = placer.unit.unwrap();
        assert!(unit > 100.0 && unit < 101.0, "{unit}");
    }

    #[test]
    fn forward_distance_is_smoothed() {
        let mut placer = learned();
        let mut p = standing();
        placer.place(&p, NO_HANDS, 1.75, 1.0, 1.0);
        set(&mut p, Joint::RightElbow, 260.0, 100.0);
        set(&mut p, Joint::RightWrist, 260.0, 100.0);
        let jumped = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap()[2];
        let first = placer.place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap()[2];
        assert!(first > 0.0 && first < jumped * 0.5, "{first} vs {jumped}");
        for _ in 0..30 {
            placer.place(&p, NO_HANDS, 1.75, 1.0, 1.0);
        }
        let settled = placer.place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap()[2];
        assert!((settled - jumped).abs() < 1e-3);
    }

    #[test]
    fn width_scale_only_changes_the_sideways_distance() {
        let p = standing();
        let full = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        let half = learned().place(&p, NO_HANDS, 1.75, 0.5, 1.0)[RIGHT].unwrap();
        assert!((half[0] - full[0] / 2.0).abs() < 1e-6);
        assert_eq!((half[1], half[2]), (full[1], full[2]));
    }

    #[test]
    fn reach_scale_stretches_the_forward_distance() {
        // Forearm seen at 0.2 of its 0.5 body units: reaching forward.
        let mut p = standing();
        set(&mut p, Joint::RightWrist, 255.0, 170.0);
        let full = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.0)[RIGHT].unwrap();
        let more = learned().place(&p, NO_HANDS, 1.75, 1.0, 1.5)[RIGHT].unwrap();
        assert!(full[2] > 0.1);
        assert!((more[2] - full[2] * 1.5).abs() < 1e-6);
    }

    #[test]
    fn velocity_starts_at_zero_and_follows_movement() {
        let mut s = VrSender::new().unwrap();
        s.send(
            [Some([0.0; 3]), None],
            [None; 2],
            NO_INPUTS,
            false,
            0.033,
            0.0,
        )
        .unwrap();
        assert_eq!(s.velocity[0], [0.0; 3]);
        s.send(
            [Some([0.1, 0.0, 0.0]), None],
            [None; 2],
            NO_INPUTS,
            false,
            0.1,
            0.0,
        )
        .unwrap();
        // Filtered: toward +x, but less than the raw 1 m/s.
        let v = s.velocity[0];
        assert!(v[0] > 0.05 && v[0] < 1.0 && v[1] == 0.0, "{v:?}");
    }

    #[test]
    fn short_dropouts_keep_the_last_position_without_motion() {
        let mut s = VrSender::new().unwrap();
        let at = |x: f32| [Some([x, 0.0, 0.0]), None];
        s.send(at(0.0), [None; 2], NO_INPUTS, false, 0.1, 0.0)
            .unwrap();
        s.send(at(0.1), [None; 2], NO_INPUTS, false, 0.1, 0.0)
            .unwrap();
        assert!(s.velocity[0][0] > 0.0);
        let held = s.last[0];
        assert!(held.is_some());
        // Lost for 0.3 s: still sent at the last position, not moving.
        for _ in 0..3 {
            s.send([None; 2], [None; 2], NO_INPUTS, false, 0.1, 0.0)
                .unwrap();
            assert_eq!(s.last[0], held);
            assert_eq!(s.velocity[0], [0.0; 3]);
        }
        // Back: no velocity jump from the held position.
        s.send(at(0.5), [None; 2], NO_INPUTS, false, 0.1, 0.0)
            .unwrap();
        assert_eq!(s.velocity[0], [0.0; 3]);
        // Lost for longer than the hold: reported missing.
        for _ in 0..5 {
            s.send([None; 2], [None; 2], NO_INPUTS, false, 0.1, 0.0)
                .unwrap();
        }
        assert_eq!(s.last[0], None);
    }

    #[test]
    fn shapes_are_smoothed_and_kept_when_the_hand_is_lost() {
        let shape = |curl: f32, rotation| HandShape {
            curls: [curl; 5],
            rotation,
        };
        let turned = [0.0, 0.0, 1.0, 0.0]; // 180° about y
        let mut s = VrSender::new().unwrap();
        s.send(
            [None; 2],
            [Some(shape(0.0, None)), None],
            NO_INPUTS,
            false,
            0.033,
            0.0,
        )
        .unwrap();
        s.send(
            [None; 2],
            [Some(shape(1.0, Some(turned))), None],
            NO_INPUTS,
            false,
            0.033,
            0.0,
        )
        .unwrap();
        let kept = s.shapes[0].unwrap();
        assert_eq!(kept.curls, [1.0; 5], "curls come smoothed already");
        assert_eq!(kept.rotation, Some(turned), "first rotation taken as is");
        s.send(
            [None; 2],
            [Some(shape(1.0, None)), None],
            NO_INPUTS,
            false,
            0.033,
            0.0,
        )
        .unwrap();
        assert_eq!(
            s.shapes[0].unwrap().rotation,
            Some(turned),
            "kept without a new one"
        );
        s.send([None; 2], [None; 2], NO_INPUTS, false, 0.033, 0.0)
            .unwrap();
        assert!(s.shapes[0].is_some(), "kept while the hand is lost");
        assert_eq!(s.shapes[1], None);
    }
}
