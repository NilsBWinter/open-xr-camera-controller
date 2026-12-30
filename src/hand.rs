//! Hand landmarks with the MediaPipe hand landmark model (ONNX Runtime).
//!
//! There is no palm detector: the first hand crop comes from the pose. The
//! forearm (elbow → wrist) gives the hand's position, size and direction, the
//! same idea MediaPipe Holistic uses. Once a hand is found, [`HandTracker`]
//! takes the next crop from the hand's own landmarks (wrist → middle knuckle),
//! which follows bent wrists and keeps the hand when the pose loses the wrist.
//! Crops are rotated so the fingers point up, which is what the model expects.
//!
//! Model I/O (OpenCV Zoo `handpose_estimation_mediapipe_2023feb.onnx`, Apache-2.0):
//! - input:  f32 `[1, 224, 224, 3]`, RGB 0..1
//! - outputs: 21 landmarks `(x, y, z)` in input pixels, hand presence 0..1,
//!   handedness 0..1, and 21 world landmarks `(x, y, z)` in meters around the
//!   hand's center (true 3D shape, used for finger curl).

use std::path::Path;

use anyhow::{Context, Result, ensure};
use ort::{environment::Environment, session::Session, value::TensorRef};

use crate::angles::Side;
use crate::debug_dump::DumpDir;
use crate::pose::{Joint, MIN_SCORE, Pose, PoseConfig};
use crate::quat;

pub const MODEL_PATH: &str = "models/hand-landmark.onnx";
const INPUT_SIZE: usize = 224;
pub const NUM_LANDMARKS: usize = 21;

/// Hands with a lower presence score are treated as not found.
pub const MIN_PRESENCE: f32 = 0.5;

/// Hand landmark indices (MediaPipe order).
pub mod landmark {
    pub const WRIST: usize = 0;
    pub const INDEX_MCP: usize = 5;
    pub const MIDDLE_MCP: usize = 9;
    pub const PINKY_MCP: usize = 17;
    /// Tips of index, middle, ring and little finger (the thumb barely moves
    /// when making a fist from the front, so it's left out).
    pub const FINGER_TIPS: [usize; 4] = [8, 12, 16, 20];
}

/// A finger, in the order of [`Hand::finger_curls`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Finger {
    Thumb,
    Index,
    Middle,
    Ring,
    Little,
}

impl Finger {
    pub const ALL: [Finger; 5] = [
        Self::Thumb,
        Self::Index,
        Self::Middle,
        Self::Ring,
        Self::Little,
    ];

    pub fn key(self) -> &'static str {
        match self {
            Self::Thumb => "thumb",
            Self::Index => "index",
            Self::Middle => "middle",
            Self::Ring => "ring",
            Self::Little => "little",
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Thumb => "Thumb",
            Self::Index => "Index finger",
            Self::Middle => "Middle finger",
            Self::Ring => "Ring finger",
            Self::Little => "Little finger",
        }
    }
}

/// Landmarks of each finger from its base to its tip: thumb, index, middle,
/// ring, little finger. The wrist comes before each chain.
const FINGER_CHAINS: [[usize; 4]; 5] = [
    [1, 2, 3, 4],
    [5, 6, 7, 8],
    [9, 10, 11, 12],
    [13, 14, 15, 16],
    [17, 18, 19, 20],
];
/// Summed joint bend (degrees) of a relaxed open finger and of a fist, per
/// finger (thumb first): curl 0 and 1. Fingers bend at 3 joints (knuckle,
/// middle, end joint); the thumb at 2 (its base joint barely moves).
const CURL_OPEN_DEG: [f32; 5] = [15.0, 20.0, 20.0, 20.0, 20.0];
const CURL_FIST_DEG: [f32; 5] = [110.0, 220.0, 220.0, 220.0, 220.0];
/// How far a fingertip reaches past its knuckle along the palm in the image
/// (wrist → middle knuckle = 1), for a straight finger and a fist: 2D curl 0
/// and 1. A finger curling toward the camera folds back over the palm in the
/// image, which the model's depth guess misses (2026-12-30: an index pull
/// was only seen with the hand held sideways).
const REACH_OPEN: f32 = 0.75;
const REACH_FIST: f32 = 0.0;
/// Smoothing of the finger curls between frames (share of the newest
/// value). The model's per-frame curls jump, most with hanging hands (log
/// 2026-12-21: 0.04..1.0 within a second), which made the VR trigger twitch.
const CURL_SMOOTHING: f32 = 0.4;
/// Two found hands whose wrists are closer than this many palm lengths are
/// the same hand found twice (both crops drifted onto it, log 2026-12-21).
const SAME_HAND_PALMS: f32 = 0.5;

/// Pairs of landmarks connected by a line, for drawing.
pub const HAND_BONES: [(usize, usize); 21] = [
    (0, 1),
    (1, 2),
    (2, 3),
    (3, 4),
    (0, 5),
    (5, 6),
    (6, 7),
    (7, 8),
    (5, 9),
    (9, 10),
    (10, 11),
    (11, 12),
    (9, 13),
    (13, 14),
    (14, 15),
    (15, 16),
    (13, 17),
    (17, 18),
    (18, 19),
    (19, 20),
    (0, 17),
];

/// Crop size in forearm lengths. Tight on purpose: in a crop 1.3 forearms
/// wide a fist was too small for the model (hanging fists: 0% found from the
/// pose crop on recorded frames, 34–90% at 0.9). Spread fingers may stick
/// out; the refinement and the landmark tracking take over from there.
const CROP_PER_FOREARM: f32 = 0.9;
/// Lower bound for the crop in torso lengths: a forearm pointing at the camera
/// looks very short in 2D.
const MIN_CROP_PER_TORSO: f32 = 0.32;
/// How far past the wrist the crop center sits, in crop sizes.
const CENTER_PAST_WRIST: f32 = 0.2;
/// A forearm shorter than this (torso lengths) points at the camera: its
/// elbow → wrist direction is noise, and the pose's wrist sits at the base
/// of the palm. Then the hand is searched with [`SEARCH_CROPS`] in turn,
/// one per frame while it is lost. Tray pose (palms up, hands in front),
/// recorded frames 2026-12-30: forearms 0.12–0.21; the forearm crop found
/// the hands in 9 % (left) / 21 % (right) of the frames, it was upside
/// down and below the hand.
const SHORT_FOREARM: f32 = 0.3;
/// Search crops: (size in torso lengths, center past the wrist in crop
/// sizes, which way is "up" in the crop). No single crop worked for all:
/// found per crop (+ refinement) for left/right tray, left/right turned:
/// image up 91/11/96/0 %, outward and down 40/62/54/48 %, outward 71/18/58/98
/// %; any of the three 93/66/96/98 %.
const SEARCH_CROPS: [(f32, f32, SearchUp); 3] = [
    (0.45, 0.0, SearchUp::Image),
    (0.6, 0.2, SearchUp::OutwardDown),
    (0.6, 0.2, SearchUp::Outward),
];

/// Landmark-based crop size in palm sizes. An open hand reaches ~2 palm
/// lengths from the wrist; the margin absorbs movement between frames.
const CROP_PER_PALM: f32 = 2.8;
/// Landmark-based crop center, in palm sizes from the wrist toward the fingers.
const CENTER_PER_PALM: f32 = 0.9;
/// A tracked crop is dropped for the pose-based one when they disagree:
/// centers further apart than this many pose-crop sizes...
const MAX_TRACK_OFFSET: f32 = 1.0;
/// ...or sizes differing by more than this factor (in either direction).
const MAX_TRACK_SCALE: f32 = 2.5;

/// Which way is "up" (toward the fingers) in a search crop.
#[derive(Clone, Copy, Debug)]
enum SearchUp {
    /// The image's up.
    Image,
    /// Away from the body's middle, sideways.
    Outward,
    /// Away from the body's middle and 45° down.
    OutwardDown,
}

/// A square, rotated region of the frame that should contain one hand.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HandRoi {
    /// Center in frame pixels.
    pub center: (f32, f32),
    /// Side length in frame pixels.
    pub size: f32,
    /// Unit vector in the frame that becomes "up" in the crop (forearm direction).
    pub up: (f32, f32),
}

impl HandRoi {
    /// The crop for one hand, from the elbow → wrist direction.
    pub fn from_pose(pose: &Pose, side: Side) -> Option<Self> {
        let (elbow, wrist) = match side {
            Side::Left => (Joint::LeftElbow, Joint::LeftWrist),
            Side::Right => (Joint::RightElbow, Joint::RightWrist),
        };
        let (e, w) = (pose.joint(elbow), pose.joint(wrist));
        if e.score < MIN_SCORE || w.score < MIN_SCORE {
            return None;
        }
        let (dx, dy) = (w.x - e.x, w.y - e.y);
        let forearm = dx.hypot(dy);
        if forearm < 2.0 {
            return None;
        }
        let up = (dx / forearm, dy / forearm);
        let size = (forearm * CROP_PER_FOREARM)
            .max(torso_length(pose).unwrap_or(0.0) * MIN_CROP_PER_TORSO);
        let past = size * CENTER_PAST_WRIST;
        Some(Self {
            center: (w.x + up.0 * past, w.y + up.1 * past),
            size,
            up,
        })
    }

    /// The crop to look for a lost hand with, on the `attempt`th frame since
    /// it was lost: [`HandRoi::from_pose`], or, when the forearm points at
    /// the camera, the [`SEARCH_CROPS`] in turn.
    pub fn search(pose: &Pose, side: Side, attempt: usize) -> Option<Self> {
        let (elbow, wrist) = match side {
            Side::Left => (Joint::LeftElbow, Joint::LeftWrist),
            Side::Right => (Joint::RightElbow, Joint::RightWrist),
        };
        let (e, w) = (pose.joint(elbow), pose.joint(wrist));
        let torso = torso_length(pose)?;
        if e.score < MIN_SCORE || w.score < MIN_SCORE {
            return None;
        }
        if (w.x - e.x).hypot(w.y - e.y) >= SHORT_FOREARM * torso {
            return Self::from_pose(pose, side);
        }
        let (size, past, up) = SEARCH_CROPS[attempt % SEARCH_CROPS.len()];
        // The camera faces the person: their right is the image's left.
        let out = if side == Side::Right { -1.0 } else { 1.0 };
        let diag = std::f32::consts::FRAC_1_SQRT_2;
        let up = match up {
            SearchUp::Image => (0.0, -1.0),
            SearchUp::Outward => (out, 0.0),
            SearchUp::OutwardDown => (out * diag, diag),
        };
        let size = size * torso;
        Some(Self {
            center: (w.x + up.0 * size * past, w.y + up.1 * size * past),
            size,
            up,
        })
    }

    /// The crop for the next frame, from a found hand's landmarks: oriented
    /// wrist → middle knuckle and sized from the palm, so it doesn't change
    /// size when the fingers close.
    pub fn from_landmarks(landmarks: &[(f32, f32); NUM_LANDMARKS]) -> Option<Self> {
        use landmark::*;
        let wrist = landmarks[WRIST];
        let (dx, dy) = (
            landmarks[MIDDLE_MCP].0 - wrist.0,
            landmarks[MIDDLE_MCP].1 - wrist.1,
        );
        let length = dx.hypot(dy);
        let width = dist(landmarks[INDEX_MCP], landmarks[PINKY_MCP]);
        // Palm size: its length, or its width when the hand points at the camera.
        let palm = length.max(width * 1.2);
        if length < 1.0 || palm < 2.0 {
            return None;
        }
        let up = (dx / length, dy / length);
        Some(Self {
            center: (
                wrist.0 + up.0 * palm * CENTER_PER_PALM,
                wrist.1 + up.1 * palm * CENTER_PER_PALM,
            ),
            size: palm * CROP_PER_PALM,
            up,
        })
    }

    /// Whether this (tracked) crop still agrees with the pose-based one.
    fn agrees_with(&self, pose_roi: &HandRoi) -> bool {
        let ratio = self.size / pose_roi.size;
        dist(self.center, pose_roi.center) <= pose_roi.size * MAX_TRACK_OFFSET
            && (1.0 / MAX_TRACK_SCALE..=MAX_TRACK_SCALE).contains(&ratio)
    }

    /// Crop coordinates (0..1, y down, fingers up) → frame pixels.
    pub fn to_frame(self, u: f32, v: f32) -> (f32, f32) {
        // Crop "right" is "up" turned 90° clockwise on screen; crop "down" is -up.
        let right = (-self.up.1, self.up.0);
        let (cu, cv) = ((u - 0.5) * self.size, (v - 0.5) * self.size);
        (
            self.center.0 + cu * right.0 - cv * self.up.0,
            self.center.1 + cu * right.1 - cv * self.up.1,
        )
    }

    /// The four corners in frame pixels, for drawing.
    pub fn corners(&self) -> [(f32, f32); 4] {
        [
            self.to_frame(0.0, 0.0),
            self.to_frame(1.0, 0.0),
            self.to_frame(1.0, 1.0),
            self.to_frame(0.0, 1.0),
        ]
    }

    /// Bilinear-samples the crop into the model input (RGB, 0..1). Pixels
    /// outside the frame are black.
    fn fill_input(&self, width: u32, height: u32, rgb: &[u8], input: &mut [f32]) {
        let (w, h) = (width as usize, height as usize);
        let px = |x: usize, y: usize, c: usize| rgb[(y * w + x) * 3 + c] as f32;
        for oy in 0..INPUT_SIZE {
            let v = (oy as f32 + 0.5) / INPUT_SIZE as f32;
            for ox in 0..INPUT_SIZE {
                let u = (ox as f32 + 0.5) / INPUT_SIZE as f32;
                let (fx, fy) = self.to_frame(u, v);
                let (fx, fy) = (fx - 0.5, fy - 0.5); // pixel centers
                let out = &mut input[(oy * INPUT_SIZE + ox) * 3..][..3];
                if fx < -0.5 || fy < -0.5 || fx > w as f32 - 0.5 || fy > h as f32 - 0.5 {
                    out.fill(0.0);
                    continue;
                }
                let x0 = (fx.floor().max(0.0) as usize).min(w - 1);
                let y0 = (fy.floor().max(0.0) as usize).min(h - 1);
                let x1 = (x0 + 1).min(w - 1);
                let y1 = (y0 + 1).min(h - 1);
                let tx = (fx - x0 as f32).clamp(0.0, 1.0);
                let ty = (fy - y0 as f32).clamp(0.0, 1.0);
                for (c, value) in out.iter_mut().enumerate() {
                    let top = px(x0, y0, c) * (1.0 - tx) + px(x1, y0, c) * tx;
                    let bottom = px(x0, y1, c) * (1.0 - tx) + px(x1, y1, c) * tx;
                    *value = (top * (1.0 - ty) + bottom * ty) / 255.0;
                }
            }
        }
    }
}

fn dist(a: (f32, f32), b: (f32, f32)) -> f32 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// Shoulder mid → hip mid distance in pixels, if all four joints are visible.
fn torso_length(pose: &Pose) -> Option<f32> {
    let mid = |a: Joint, b: Joint| {
        let (a, b) = (pose.joint(a), pose.joint(b));
        (a.score >= MIN_SCORE && b.score >= MIN_SCORE)
            .then(|| ((a.x + b.x) / 2.0, (a.y + b.y) / 2.0))
    };
    let s = mid(Joint::LeftShoulder, Joint::RightShoulder)?;
    let h = mid(Joint::LeftHip, Joint::RightHip)?;
    Some((s.0 - h.0).hypot(s.1 - h.1))
}

/// One detected hand in frame pixels.
#[derive(Clone, Debug)]
pub struct Hand {
    pub side: Side,
    pub roi: HandRoi,
    /// `(x, y)` in frame pixels, MediaPipe landmark order.
    pub landmarks: [(f32, f32); NUM_LANDMARKS],
    /// 3D landmarks in meters around the hand's center (camera axes).
    pub world: [[f32; 3]; NUM_LANDMARKS],
    /// Finger curls, smoothed over frames by the [`HandTracker`]; see
    /// [`Hand::finger_curls`].
    curls: [f32; 5],
    /// Model confidence that the crop contains a hand, 0..1.
    pub presence: f32,
    /// The model's handedness output, 0..1: low = left hand (crops of
    /// hanging hands: left 0.00–0.05, right 0.89–1.00). Logged only: palm up
    /// with the fingers toward the camera it jumped 0.05–0.98 on one hand,
    /// and mirroring its 3D landmarks to the known side made the palm less
    /// steady, not more (saved crops, 2026-12-30).
    pub handedness: f32,
}

impl Hand {
    /// Whether the model is confident enough that this is a hand.
    pub fn found(&self) -> bool {
        self.presence >= MIN_PRESENCE
    }

    /// How open the hand is: mean distance of the four fingertips from the
    /// wrist, in palm lengths (wrist → middle knuckle). ~2 for an open hand,
    /// ~1 or less for a fist. Distance-independent, and it works with the palm
    /// or the back of the hand toward the camera. Fingers pointing at the
    /// camera look short, so such an open hand reads as closed (2D limit).
    pub fn openness(&self) -> Option<f32> {
        use landmark::*;
        let wrist = self.landmarks[WRIST];
        let palm = dist(wrist, self.landmarks[MIDDLE_MCP]);
        if palm < 1.0 {
            return None;
        }
        let tips: f32 = FINGER_TIPS
            .iter()
            .map(|&t| dist(wrist, self.landmarks[t]))
            .sum();
        Some(tips / FINGER_TIPS.len() as f32 / palm)
    }

    /// The palm's rotation ([`quat::palm_frame`]) in the body frame with
    /// OpenVR axes: x = the person's right, y = up, z = backward (away from
    /// the camera). The world landmarks are in the crop's axes (x right,
    /// y down, z away from the camera); the crop is the frame turned so the
    /// fingers point up, which is undone here. None for a degenerate hand.
    pub fn palm_rotation(&self) -> Option<quat::Quat> {
        use landmark::*;
        let up = self.roi.up;
        let right = (-up.1, up.0); // crop x in the frame, see `HandRoi::to_frame`
        let to_body = |w: [f32; 3]| {
            let frame_x = w[0] * right.0 - w[1] * up.0;
            let frame_y = w[0] * right.1 - w[1] * up.1;
            // The camera faces the person: their right is the image's left,
            // up is image-up, backward is away from the camera.
            [-frame_x, -frame_y, w[2]]
        };
        let p = |i: usize| to_body(self.world[i]);
        let frame = quat::palm_frame(p(WRIST), p(INDEX_MCP), p(MIDDLE_MCP), p(PINKY_MCP))?;
        Some(quat::from_columns(frame))
    }

    /// How closed the grip is: the mean curl of the middle, ring and little
    /// finger (the fingers around a controller's handle), 0..1.
    pub fn grip_curl(&self) -> f32 {
        let c = self.finger_curls();
        (c[Finger::Middle as usize] + c[Finger::Ring as usize] + c[Finger::Little as usize]) / 3.0
    }

    /// How bent each finger is, 0 (straight) .. 1 (fist), thumb first,
    /// smoothed over frames by the [`HandTracker`]. See [`Hand::measure_curls`].
    pub fn finger_curls(&self) -> [f32; 5] {
        self.curls
    }

    /// This frame's finger curls: the 2D reach where the palm faces the
    /// camera (the fingers then bend in depth, where the 3D landmarks are
    /// weak), the 3D joint angles where the hand is held sideways (the
    /// fingers bend across the image). The thumb always uses the angles.
    fn measure_curls(&self) -> [f32; 5] {
        let (joints, reach, facing) = self.curl_parts();
        let Some(reach) = reach else { return joints };
        std::array::from_fn(|f| {
            if f == 0 {
                joints[0]
            } else {
                facing * reach[f] + (1.0 - facing) * joints[f]
            }
        })
    }

    /// The parts of [`Hand::measure_curls`]: joint-angle curls, reach curls
    /// (None for a degenerate palm) and how much the palm faces the camera
    /// (0 = sideways, 1 = palm or back toward the camera). Public for the
    /// signal log.
    pub fn curl_parts(&self) -> ([f32; 5], Option<[f32; 5]>, f32) {
        (self.joint_curls(), self.reach_curls(), self.palm_facing())
    }

    /// How much the palm or the back of the hand faces the camera: the depth
    /// share of the palm's normal in the world landmarks, 0..1.
    fn palm_facing(&self) -> f32 {
        use landmark::*;
        let w = &self.world;
        quat::palm_frame(w[WRIST], w[INDEX_MCP], w[MIDDLE_MCP], w[PINKY_MCP])
            .map_or(0.0, |[_, _, normal]| normal[2].abs())
    }

    /// Finger curls from the image landmarks: how far each fingertip still
    /// reaches past its knuckle along the palm (see [`REACH_OPEN`]).
    fn reach_curls(&self) -> Option<[f32; 5]> {
        use landmark::*;
        let lm = &self.landmarks;
        let axis = (
            lm[MIDDLE_MCP].0 - lm[WRIST].0,
            lm[MIDDLE_MCP].1 - lm[WRIST].1,
        );
        let len2 = axis.0 * axis.0 + axis.1 * axis.1;
        if len2 < 1.0 {
            return None;
        }
        Some(std::array::from_fn(|finger| {
            let [knuckle, .., tip] = FINGER_CHAINS[finger];
            let d = (lm[tip].0 - lm[knuckle].0, lm[tip].1 - lm[knuckle].1);
            let reach = (d.0 * axis.0 + d.1 * axis.1) / len2;
            ((REACH_OPEN - reach) / (REACH_OPEN - REACH_FIST)).clamp(0.0, 1.0)
        }))
    }

    /// Finger curls from the joint angles of the 3D world landmarks, so they
    /// don't depend on the distance.
    fn joint_curls(&self) -> [f32; 5] {
        let w = &self.world;
        let sub = |a: [f32; 3], b: [f32; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let angle = |u: [f32; 3], v: [f32; 3]| {
            let dot = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
            let len = (u.iter().map(|x| x * x).sum::<f32>() * v.iter().map(|x| x * x).sum::<f32>())
                .sqrt();
            if len < 1e-9 {
                0.0
            } else {
                (dot / len).clamp(-1.0, 1.0).acos().to_degrees()
            }
        };
        std::array::from_fn(|finger| {
            let chain = FINGER_CHAINS[finger];
            let points = [landmark::WRIST, chain[0], chain[1], chain[2], chain[3]].map(|i| w[i]);
            // Bend at each joint: angle between the bone before and after.
            let bends =
                (1..4).map(|j| angle(sub(points[j], points[j - 1]), sub(points[j + 1], points[j])));
            let total: f32 = if finger == 0 {
                bends.skip(1).sum() // thumb: base joint left out
            } else {
                bends.sum()
            };
            ((total - CURL_OPEN_DEG[finger]) / (CURL_FIST_DEG[finger] - CURL_OPEN_DEG[finger]))
                .clamp(0.0, 1.0)
        })
    }
}

/// Finds both hands every frame: tracks each hand from its last landmarks and
/// falls back to the pose-based crop when the hand is lost.
pub struct HandTracker {
    estimator: HandEstimator,
    /// Next crop per side (index: `Side as usize`), from the last found hand.
    tracked: [Option<HandRoi>; 2],
    /// Frames since each hand was lost, picks the search crop.
    attempt: [usize; 2],
    /// Smoothed finger curls per side, from the found hands.
    curls: [Option<[f32; 5]>; 2],
    /// Debug: saves the model inputs (env `OXR_HAND_CROP_DIR`).
    dump: Option<DumpDir>,
}

impl HandTracker {
    pub fn new(estimator: HandEstimator) -> Self {
        Self {
            estimator,
            tracked: [None, None],
            attempt: [0; 2],
            curls: [None, None],
            dump: DumpDir::from_env("OXR_HAND_CROP_DIR"),
        }
    }

    /// Runs the hand model for both sides. Returns the last attempt per side
    /// (check [`Hand::found`]); sides without any crop are left out. At most
    /// three model runs per side: tracked crop, then pose crop if that failed,
    /// then a refined crop from the pose crop's landmarks.
    pub fn update(
        &mut self,
        width: u32,
        height: u32,
        rgb: &[u8],
        pose: &Pose,
    ) -> Result<Vec<Hand>> {
        let mut hands = Vec::with_capacity(2);
        let mut dump = self.dump.as_mut().and_then(|d| d.due().then_some(d));
        for side in [Side::Left, Side::Right] {
            let i = side as usize;
            // What a tracked crop must agree with (wider than the forearm
            // crop when the forearm points at the camera).
            let pose_roi = HandRoi::search(pose, side, 0);
            let tracked = self.tracked[i]
                .take()
                .filter(|t| pose_roi.is_none_or(|p| t.agrees_with(&p)));
            let mut hand = None;
            if let Some(roi) = tracked {
                let h = self.estimator.estimate(width, height, rgb, side, roi)?;
                self.estimator
                    .dump_input(dump.as_deref_mut(), &h, "tracked");
                hand = Some(h);
            }
            let search = HandRoi::search(pose, side, self.attempt[i]);
            if !hand.as_ref().is_some_and(Hand::found)
                && let Some(roi) = search
            {
                self.attempt[i] += 1;
                let h = self.estimator.estimate(width, height, rgb, side, roi)?;
                self.estimator.dump_input(dump.as_deref_mut(), &h, "pose");
                // Not found: the landmarks are usually still roughly on the
                // hand, so a crop built from them is tighter and centered.
                // One more try with it (recorded hanging fists: 34% → 88%).
                let refine = (!h.found())
                    .then(|| HandRoi::from_landmarks(&h.landmarks))
                    .flatten()
                    .filter(|r| r.agrees_with(&roi));
                hand = Some(h);
                if let Some(r) = refine {
                    let h = self.estimator.estimate(width, height, rgb, side, r)?;
                    self.estimator
                        .dump_input(dump.as_deref_mut(), &h, "refined");
                    hand = Some(h);
                }
            }
            if let Some(h) = hand {
                if h.found() {
                    self.tracked[i] = HandRoi::from_landmarks(&h.landmarks);
                    self.attempt[i] = 0;
                }
                hands.push(h);
            }
        }
        if let Some(side) = drop_duplicate(&mut hands) {
            self.tracked[side as usize] = None;
        }
        for h in hands.iter_mut().filter(|h| h.found()) {
            let smoothed = self.curls[h.side as usize].get_or_insert(h.curls);
            for (s, new) in smoothed.iter_mut().zip(h.curls) {
                *s += (new - *s) * CURL_SMOOTHING;
            }
            h.curls = *smoothed;
        }
        Ok(hands)
    }
}

/// Both crops can drift onto the same hand (e.g. while the pose lost the
/// wrists). Then the less certain one isn't a hand of its own: it is marked
/// not found, and its side returned.
fn drop_duplicate(hands: &mut [Hand]) -> Option<Side> {
    let [a, b] = hands else { return None };
    if !(a.found() && b.found()) {
        return None;
    }
    let palm = dist(
        a.landmarks[landmark::WRIST],
        a.landmarks[landmark::MIDDLE_MCP],
    );
    if dist(a.landmarks[landmark::WRIST], b.landmarks[landmark::WRIST]) >= palm * SAME_HAND_PALMS {
        return None;
    }
    let weaker = if a.presence < b.presence { a } else { b };
    weaker.presence = 0.0;
    Some(weaker.side)
}

pub struct HandEstimator {
    session: Session,
    input_name: String,
    input: Vec<f32>,
}

impl HandEstimator {
    /// Loads the model into the pose model's ONNX Runtime environment.
    pub fn load(env: &Environment, path: impl AsRef<Path>, config: PoseConfig) -> Result<Self> {
        let path = path.as_ref();
        ensure!(
            path.exists(),
            "hand model not found at {} (run scripts/download-models.sh)",
            path.display()
        );
        let opt = |e: ort::Error<_>| anyhow::anyhow!("{e}");
        let session = Session::builder(env)?
            .with_intra_threads(config.threads)
            .map_err(opt)?
            .with_inter_threads(1)
            .map_err(opt)?
            .with_intra_op_spinning(config.spinning)
            .map_err(opt)?
            .with_inter_op_spinning(false)
            .map_err(opt)?
            .commit_from_file(path)
            .with_context(|| format!("loading {}", path.display()))?;
        let input_name = session.inputs()[0].name().to_owned();
        Ok(Self {
            session,
            input_name,
            input: vec![0.0; INPUT_SIZE * INPUT_SIZE * 3],
        })
    }

    /// Debug: saves the last model input as an image, named by side, crop
    /// source and presence.
    fn dump_input(&self, dump: Option<&mut DumpDir>, hand: &Hand, source: &str) {
        let Some(dump) = dump else { return };
        let rgb: Vec<u8> = self
            .input
            .iter()
            .map(|v| (v * 255.0).round().clamp(0.0, 255.0) as u8)
            .collect();
        let side = match hand.side {
            Side::Left => "left",
            Side::Right => "right",
        };
        let name = format!(
            "{side}-{source}-p{:.2}-h{:.2}",
            hand.presence, hand.handedness
        );
        dump.save(&name, INPUT_SIZE, INPUT_SIZE, &rgb);
    }

    /// Runs the model on one hand crop. Check [`Hand::found`] before using the landmarks.
    pub fn estimate(
        &mut self,
        width: u32,
        height: u32,
        rgb: &[u8],
        side: Side,
        roi: HandRoi,
    ) -> Result<Hand> {
        roi.fill_input(width, height, rgb, &mut self.input);
        let tensor = TensorRef::from_array_view(([1, INPUT_SIZE, INPUT_SIZE, 3], &self.input[..]))?;
        let outputs = self
            .session
            .run(ort::inputs![self.input_name.as_str() => tensor])?;

        let (_, points) = outputs[0].try_extract_tensor::<f32>()?;
        ensure!(
            points.len() == NUM_LANDMARKS * 3,
            "unexpected landmark size {}",
            points.len()
        );
        let (_, presence) = outputs[1].try_extract_tensor::<f32>()?;
        let presence = presence[0];
        let (_, handedness) = outputs[2].try_extract_tensor::<f32>()?;
        let handedness = handedness[0];

        let mut landmarks = [(0.0, 0.0); NUM_LANDMARKS];
        for (lm, &[x, y, _z]) in landmarks.iter_mut().zip(points.as_chunks::<3>().0) {
            *lm = roi.to_frame(x / INPUT_SIZE as f32, y / INPUT_SIZE as f32);
        }
        let (_, world_points) = outputs[3].try_extract_tensor::<f32>()?;
        ensure!(
            world_points.len() == NUM_LANDMARKS * 3,
            "unexpected world landmark size {}",
            world_points.len()
        );
        let mut world = [[0.0; 3]; NUM_LANDMARKS];
        for (w, p) in world.iter_mut().zip(world_points.as_chunks::<3>().0) {
            *w = *p;
        }
        let mut hand = Hand {
            side,
            roi,
            landmarks,
            world,
            curls: [0.0; 5],
            presence,
            handedness,
        };
        hand.curls = hand.measure_curls();
        Ok(hand)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: (f32, f32), b: (f32, f32)) -> bool {
        (a.0 - b.0).abs() < 1e-3 && (a.1 - b.1).abs() < 1e-3
    }

    #[test]
    fn upright_roi_maps_like_a_plain_crop() {
        // Forearm pointing up on screen: crop is axis-aligned.
        let roi = HandRoi {
            center: (100.0, 50.0),
            size: 20.0,
            up: (0.0, -1.0),
        };
        assert!(close(roi.to_frame(0.0, 0.0), (90.0, 40.0)), "top-left");
        assert!(close(roi.to_frame(1.0, 1.0), (110.0, 60.0)), "bottom-right");
        assert!(close(roi.to_frame(0.5, 0.5), (100.0, 50.0)), "center");
    }

    /// A flat hand with the fingers pointing up on screen, wrist at (100, 100),
    /// palm length 10 px. `curl` 0 = open (tips 20 px above the wrist), 1 = fist.
    fn hand(curl: f32) -> Hand {
        let mut lm = [(100.0, 100.0); NUM_LANDMARKS];
        for (f, x) in [(5, 97.0), (9, 100.0), (13, 103.0), (17, 105.5)] {
            lm[f] = (x, 90.0); // knuckles
            let tip_y = 80.0 + curl * 12.0; // fist: tips back at y=92
            lm[f + 3] = (x, tip_y);
            lm[f + 1] = (x, (90.0 + tip_y) / 2.0 - curl * 3.0);
            lm[f + 2] = (x, (90.0 + tip_y) / 2.0);
        }
        Hand {
            side: Side::Right,
            roi: HandRoi::from_landmarks(&lm).unwrap(),
            landmarks: lm,
            world: [[0.0; 3]; NUM_LANDMARKS],
            curls: [0.0; 5],
            presence: 1.0,
            handedness: 0.0,
        }
    }

    /// World landmarks with every finger pointing straight away from the
    /// wrist (along -y), its first bone in line with wrist → base, and the
    /// next two bones each turned `bend` degrees further (toward +z). So
    /// every chain bends by `bend` at 2 joints. (Fingers share one line; only
    /// angles matter.)
    fn world_hand(bend: f32) -> Hand {
        let mut h = hand(0.0);
        h.world[landmark::WRIST] = [0.0, 0.0, 0.0];
        for chain in FINGER_CHAINS {
            let mut p = [0.0, -0.05, 0.0];
            h.world[chain[0]] = p;
            for (k, &i) in chain[1..].iter().enumerate() {
                let dir = (k as f32 * bend).to_radians();
                p = [0.0, p[1] - 0.03 * dir.cos(), p[2] + 0.03 * dir.sin()];
                h.world[i] = p;
            }
        }
        h
    }

    /// A flat right hand as the model sees it in an upright crop: palm toward
    /// the camera, fingers up (crop -y), index knuckle on the image's right.
    fn flat_right_hand(up: (f32, f32)) -> Hand {
        let mut h = hand(0.0);
        h.roi.up = up;
        h.world[landmark::WRIST] = [0.0, 0.0, 0.0];
        h.world[landmark::INDEX_MCP] = [0.02, -0.08, 0.0];
        h.world[landmark::MIDDLE_MCP] = [0.0, -0.09, 0.0];
        h.world[landmark::PINKY_MCP] = [-0.03, -0.07, 0.0];
        h
    }

    #[test]
    fn palm_rotation_is_in_the_body_frame() {
        let close = |a: [f32; 3], b: [f32; 3]| a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-4);
        // Upright crop: fingers up, and for a right hand z points out of the
        // palm, toward the camera = forward = -z.
        let q = flat_right_hand((0.0, -1.0)).palm_rotation().unwrap();
        assert!(close(quat::rotate(q, [0.0, 1.0, 0.0]), [0.0, 1.0, 0.0]));
        assert!(close(quat::rotate(q, [0.0, 0.0, 1.0]), [0.0, 0.0, -1.0]));
        // The forearm points to the image's right (crop turned): the fingers
        // point to the image's right = the person's left (-x).
        let q = flat_right_hand((1.0, 0.0)).palm_rotation().unwrap();
        assert!(close(quat::rotate(q, [0.0, 1.0, 0.0]), [-1.0, 0.0, 0.0]));
        assert!(close(quat::rotate(q, [0.0, 0.0, 1.0]), [0.0, 0.0, -1.0]));
    }

    #[test]
    fn a_hand_found_twice_counts_once() {
        let mut tracker_hands = vec![hand(0.0), hand(0.0)];
        tracker_hands[0].side = Side::Left;
        tracker_hands[1].presence = 0.8;
        let mut far = vec![hand(0.0), hand(0.0)];
        far[0].side = Side::Left;
        for lm in far[0].landmarks.iter_mut() {
            lm.0 += 100.0; // another hand, 10 palm lengths away
        }
        assert_eq!(drop_duplicate(&mut tracker_hands), Some(Side::Right));
        assert!(tracker_hands[0].found(), "the more certain one stays");
        assert!(!tracker_hands[1].found());
        assert_eq!(drop_duplicate(&mut far), None);
        assert!(far.iter().all(Hand::found));
    }

    #[test]
    fn reach_curls_see_fingers_folding_over_the_palm() {
        // Palm 10 px; open tips reach 1.0 palm past the knuckles, fist tips
        // fold back 0.2 palm.
        let open = hand(0.0).reach_curls().unwrap();
        assert!(open[1..].iter().all(|&c| c == 0.0), "{open:?}");
        let fist = hand(1.0).reach_curls().unwrap();
        assert!(fist[1..].iter().all(|&c| c == 1.0), "{fist:?}");
    }

    #[test]
    fn the_blend_follows_the_palm_facing() {
        // The image shows open fingers, the 3D angles a fist; the knuckles
        // spread across the image (x), so the palm faces the camera.
        let mut h = world_hand(120.0);
        h.landmarks = hand(0.0).landmarks;
        for (chain, x) in [(FINGER_CHAINS[1], 0.02), (FINGER_CHAINS[4], -0.02)] {
            for i in chain {
                h.world[i][0] = x;
            }
        }
        assert_eq!(h.joint_curls()[1], 1.0);
        // Palm toward the camera: the image counts.
        assert!((h.palm_facing() - 1.0).abs() < 1e-4);
        assert!(h.measure_curls()[1..].iter().all(|&c| c < 1e-4));
        // Hand sideways, straight 3D fingers, the image shows a fist: the
        // palm normal lies across the image, so only the angles count.
        let mut h = world_hand(0.0);
        h.landmarks = hand(1.0).landmarks;
        for (chain, z) in [(FINGER_CHAINS[1], 0.02), (FINGER_CHAINS[4], -0.02)] {
            for i in chain {
                h.world[i][2] = z;
            }
        }
        assert!(h.palm_facing() < 1e-4);
        // (The shifted knuckles bend the 3D fingers by ~2°: curl ~0.01.)
        assert!(
            h.measure_curls()[1..].iter().all(|&c| c < 0.02),
            "{:?}",
            h.measure_curls()
        );
    }

    #[test]
    fn finger_curls_follow_the_joint_angles() {
        let open = world_hand(0.0).joint_curls();
        assert!(open.iter().all(|&c| c == 0.0), "{open:?}");
        // 40° at 2 joints = 80° in total, for fingers and thumb alike.
        let bent = world_hand(40.0).joint_curls();
        let finger = (80.0 - CURL_OPEN_DEG[1]) / (CURL_FIST_DEG[1] - CURL_OPEN_DEG[1]);
        assert!((bent[1] - finger).abs() < 1e-3, "{bent:?}");
        let thumb = (80.0 - CURL_OPEN_DEG[0]) / (CURL_FIST_DEG[0] - CURL_OPEN_DEG[0]);
        assert!((bent[0] - thumb).abs() < 1e-3, "{bent:?}");
        let fist = world_hand(120.0).joint_curls();
        assert!(fist.iter().all(|&c| c == 1.0), "{fist:?}");
    }

    #[test]
    fn openness_separates_open_hand_and_fist() {
        let open = hand(0.0).openness().unwrap();
        let fist = hand(1.0).openness().unwrap();
        assert!(open > 1.9, "open {open}");
        assert!(fist < 1.0, "fist {fist}");
    }

    #[test]
    fn landmark_crop_points_along_the_palm_and_ignores_curl() {
        let open = hand(0.0).roi;
        assert!(close(open.up, (0.0, -1.0)));
        // Center above the wrist, toward the fingers.
        assert!(open.center.1 < 100.0);
        // Crop keeps its size when the hand closes.
        assert!((hand(1.0).roi.size - open.size).abs() < 1e-3);
        // Wrist and fingertips (2 palm lengths out) fit inside.
        for y in [100.0, 80.0] {
            assert!((open.center.1 - y).abs() < open.size / 2.0, "y={y} outside");
        }
    }

    #[test]
    fn tracked_crop_is_dropped_when_far_from_the_pose_crop() {
        let pose = HandRoi {
            center: (100.0, 100.0),
            size: 40.0,
            up: (0.0, -1.0),
        };
        let near = HandRoi {
            center: (110.0, 95.0),
            size: 35.0,
            ..pose
        };
        assert!(near.agrees_with(&pose));
        let far = HandRoi {
            center: (200.0, 100.0),
            ..near
        };
        assert!(!far.agrees_with(&pose));
        let tiny = HandRoi { size: 10.0, ..near };
        assert!(!tiny.agrees_with(&pose));
    }

    #[test]
    fn a_forearm_pointing_at_the_camera_is_searched_in_turn() {
        // `standing`: right elbow (255, 150), torso 100 px.
        let mut p = crate::signals::tests::standing();
        let long = HandRoi::search(&p, Side::Right, 1);
        assert_eq!(long, HandRoi::from_pose(&p, Side::Right), "normal forearm");
        // Forearm 10 px: pointing at the camera.
        crate::signals::tests::set(&mut p, Joint::RightWrist, 255.0, 160.0);
        let crops: Vec<_> = (0..4)
            .map(|a| HandRoi::search(&p, Side::Right, a).unwrap())
            .collect();
        assert_eq!(crops[0].up, (0.0, -1.0));
        assert!((crops[0].size - 45.0).abs() < 1e-3);
        assert_eq!(crops[0].center, (255.0, 160.0), "on the wrist");
        // Outward is the image's left for the right hand.
        assert!(crops[1].up.0 < 0.0 && crops[1].up.1 > 0.0, "outward, down");
        assert_eq!(crops[2].up, (-1.0, 0.0));
        assert!(crops[2].center.0 < 255.0);
        assert_eq!(crops[3], crops[0], "round and round");
    }

    #[test]
    fn hanging_arm_turns_the_crop_upside_down() {
        // Forearm pointing down: fingers (crop top) are lower on screen.
        let roi = HandRoi {
            center: (0.0, 0.0),
            size: 10.0,
            up: (0.0, 1.0),
        };
        let (_, top_y) = roi.to_frame(0.5, 0.0);
        assert!(top_y > 0.0);
        // No mirroring: crop right stays the image's left (a 180° turn).
        let (right_x, _) = roi.to_frame(1.0, 0.5);
        assert!(right_x < 0.0);
    }
}

#[cfg(test)]
mod model_tests {
    use super::*;

    /// Prints the model's I/O; needs `models/hand-landmark.onnx`.
    #[test]
    #[ignore]
    fn print_model_io() {
        let env = ort::init().build().unwrap();
        let s = Session::builder(&env)
            .unwrap()
            .commit_from_file(MODEL_PATH)
            .unwrap();
        for i in s.inputs() {
            println!("in  {} {:?}", i.name(), i.dtype());
        }
        for o in s.outputs() {
            println!("out {} {:?}", o.name(), o.dtype());
        }
    }

    /// Debug: runs the hand model on saved model inputs (`OXR_HAND_CROP_DIR`
    /// dumps, side from the file name) and prints handedness and the palm
    /// rotation (crop-relative body frame) as the model gave it and mirrored.
    /// `OXR_EVAL_CROPS=<dir> cargo test --release eval_handedness -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn eval_handedness_on_saved_crops() {
        use crate::pose::{MODEL_PATH as POSE_MODEL, PoseEstimator};
        let Some(dir) = std::env::var_os("OXR_EVAL_CROPS") else {
            return;
        };
        let pose_est = PoseEstimator::load(POSE_MODEL, PoseConfig::default()).unwrap();
        let mut est =
            HandEstimator::load(pose_est.env(), MODEL_PATH, PoseConfig::default()).unwrap();
        let mut files: Vec<_> = std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().path())
            .collect();
        files.sort();
        println!("ms,side,presence,handedness,qw,qx,qy,qz,mw,mx,my,mz");
        let roi = HandRoi {
            center: (112.0, 112.0),
            size: 224.0,
            up: (0.0, -1.0),
        };
        for path in files {
            let name = path.file_name().unwrap().to_string_lossy().to_string();
            let side = if name.contains("-left-") {
                Side::Left
            } else {
                Side::Right
            };
            let data = std::fs::read(&path).unwrap();
            let mut parts = data.splitn(4, |&b| b == b'\n');
            parts.nth(2);
            let rgb = parts.next().unwrap();
            let mut h = est.estimate(224, 224, rgb, side, roi).unwrap();
            let raw = h.palm_rotation();
            for w in h.world.iter_mut() {
                w[2] = -w[2];
            }
            let mirrored = h.palm_rotation();
            let q = |q: Option<quat::Quat>| {
                q.map_or(",,,".to_string(), |q| {
                    format!("{:.4},{:.4},{:.4},{:.4}", q[0], q[1], q[2], q[3])
                })
            };
            println!(
                "{},{side:?},{:.2},{:.2},{},{}",
                &name[..7],
                h.presence,
                h.handedness,
                q(raw),
                q(mirrored)
            );
        }
    }

    /// Development tool: compares pose-crop variants on recorded frames
    /// (`OXR_FRAME_DIR` dumps). Every frame is evaluated on its own, as if
    /// tracking had just lost the hand. Prints one CSV line per frame and side.
    /// `OXR_EVAL_FRAMES=<dir> cargo test --release eval_crops -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn eval_crops_on_recorded_frames() {
        use crate::pose::{MODEL_PATH as POSE_MODEL, PoseEstimator};
        let Some(dir) = std::env::var_os("OXR_EVAL_FRAMES") else {
            return;
        };
        let mut pose_est = PoseEstimator::load(POSE_MODEL, PoseConfig::default()).unwrap();
        let mut hand_est =
            HandEstimator::load(pose_est.env(), MODEL_PATH, PoseConfig::default()).unwrap();
        let mut files: Vec<_> = std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().path())
            .collect();
        files.sort();
        // (min crop per torso, center past wrist in crop sizes, up: 0 forearm,
        // 1 image up, 2 outward, 3 outward and 45° down)
        let variants = [
            (0.32, 0.2, 0u8),
            (0.45, 0.0, 1),
            (0.45, 0.2, 2),
            (0.6, 0.2, 2),
            (0.45, 0.3, 2),
            (0.6, 0.0, 2),
            (0.45, 0.2, 3),
            (0.6, 0.2, 3),
        ];
        print!("ms,side,wrist_score,forearm_per_torso,ex,ey,wx,wy");
        for (m, c, up) in variants {
            print!(",m{m}c{c}u{up},+refine");
        }
        println!();
        for path in files {
            let data = std::fs::read(&path).unwrap();
            // P6 header: "P6\n<w> <h>\n255\n"
            let mut parts = data.splitn(4, |&b| b == b'\n');
            parts.next();
            let dims = std::str::from_utf8(parts.next().unwrap()).unwrap();
            let (w, h) = dims.split_once(' ').unwrap();
            let (w, h): (u32, u32) = (w.parse().unwrap(), h.parse().unwrap());
            parts.next();
            let rgb = parts.next().unwrap();
            let ms = path.file_name().unwrap().to_string_lossy()[..7].to_string();
            let pose = pose_est.estimate(w, h, rgb).unwrap();
            let torso = torso_length(&pose).unwrap_or(0.0);
            for side in [Side::Left, Side::Right] {
                let (elbow, wrist) = match side {
                    Side::Left => (Joint::LeftElbow, Joint::LeftWrist),
                    Side::Right => (Joint::RightElbow, Joint::RightWrist),
                };
                let (e, wr) = (pose.joint(elbow), pose.joint(wrist));
                let forearm = (wr.x - e.x).hypot(wr.y - e.y);
                print!(
                    "{ms},{side:?},{:.2},{:.2},{:.0},{:.0},{:.0},{:.0}",
                    wr.score,
                    forearm / torso.max(1.0),
                    e.x,
                    e.y,
                    wr.x,
                    wr.y
                );
                if e.score < MIN_SCORE || wr.score < MIN_SCORE || forearm < 2.0 {
                    println!();
                    continue;
                }
                // The person's right is the image's left.
                let out = if side == Side::Right { -1.0 } else { 1.0 };
                let diag = std::f32::consts::FRAC_1_SQRT_2;
                for (m, c, mode) in variants {
                    let up = match mode {
                        0 => ((wr.x - e.x) / forearm, (wr.y - e.y) / forearm),
                        1 => (0.0, -1.0),
                        2 => (out, 0.0),
                        _ => (out * diag, diag),
                    };
                    let size = (forearm * CROP_PER_FOREARM).max(torso * m);
                    let roi = HandRoi {
                        center: (wr.x + up.0 * size * c, wr.y + up.1 * size * c),
                        size,
                        up,
                    };
                    let first = hand_est.estimate(w, h, rgb, side, roi).unwrap();
                    let refined = HandRoi::from_landmarks(&first.landmarks)
                        .map(|r| hand_est.estimate(w, h, rgb, side, r).unwrap().presence)
                        .unwrap_or(0.0);
                    print!(",{:.2},{:.2}", first.presence, first.presence.max(refined));
                }
                println!();
            }
        }
    }
}
