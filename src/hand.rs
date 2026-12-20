//! Hand landmarks with the MediaPipe hand landmark model (ONNX Runtime).
//!
//! There is no palm detector: the hand crop comes from the pose. The forearm
//! (elbow → wrist) gives the hand's position, size and direction, the same idea
//! MediaPipe Holistic uses. The crop is rotated so the fingers point up, which is
//! what the model expects.
//!
//! Model I/O (OpenCV Zoo `handpose_estimation_mediapipe_2023feb.onnx`, Apache-2.0):
//! - input:  f32 `[1, 224, 224, 3]`, RGB 0..1
//! - outputs: 21 landmarks `(x, y, z)` in input pixels, hand presence 0..1,
//!   handedness 0..1, and 21 world landmarks (unused).

use std::path::Path;

use anyhow::{Context, Result, ensure};
use ort::{environment::Environment, session::Session, value::TensorRef};

use crate::angles::Side;
use crate::pose::{Joint, MIN_SCORE, Pose, PoseConfig};

pub const MODEL_PATH: &str = "models/hand-landmark.onnx";
const INPUT_SIZE: usize = 224;
pub const NUM_LANDMARKS: usize = 21;

/// Hands with a lower presence score are treated as not found.
pub const MIN_PRESENCE: f32 = 0.5;

/// Hand landmark indices (MediaPipe order).
pub mod landmark {
    pub const WRIST: usize = 0;
    pub const THUMB_TIP: usize = 4;
    pub const INDEX_MCP: usize = 5;
    pub const INDEX_TIP: usize = 8;
    pub const MIDDLE_MCP: usize = 9;
    pub const MIDDLE_TIP: usize = 12;
    pub const RING_TIP: usize = 16;
    pub const PINKY_MCP: usize = 17;
    pub const PINKY_TIP: usize = 20;
}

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

/// Crop size in forearm lengths. A hand is ~0.75 forearm long; the margin keeps
/// spread fingers inside and absorbs wrist jitter.
const CROP_PER_FOREARM: f32 = 1.3;
/// Lower bound for the crop in torso lengths: a forearm pointing at the camera
/// looks very short in 2D.
const MIN_CROP_PER_TORSO: f32 = 0.45;
/// How far past the wrist the crop center sits, in crop sizes.
const CENTER_PAST_WRIST: f32 = 0.3;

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

    /// Crop coordinates (0..1, y down, fingers up) → frame pixels.
    pub fn to_frame(&self, u: f32, v: f32) -> (f32, f32) {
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
    /// Model confidence that the crop contains a hand, 0..1.
    pub presence: f32,
}

impl Hand {
    /// Whether the model is confident enough that this is a hand.
    pub fn found(&self) -> bool {
        self.presence >= MIN_PRESENCE
    }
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

        let mut landmarks = [(0.0, 0.0); NUM_LANDMARKS];
        for (lm, &[x, y, _z]) in landmarks.iter_mut().zip(points.as_chunks::<3>().0) {
            *lm = roi.to_frame(x / INPUT_SIZE as f32, y / INPUT_SIZE as f32);
        }
        Ok(Hand {
            side,
            roi,
            landmarks,
            presence,
        })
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
}
