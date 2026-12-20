//! Body signals: generic, continuous measurements derived from a pose.
//!
//! Signals are the inputs of the mapping layer. Positions are measured in
//! *body units* (multiples of the torso length), so a signal reads the same
//! whether the person stands close to or far from the camera.
//!
//! Conventions: "left/right" is the person's own side. Directional signals
//! are positive toward the person's right / upward.

use crate::angles::{AngleKind, Side};
use crate::pose::{Joint, Keypoint, MIN_SCORE, Pose};

/// Typical torso length (shoulder center to hip center) relative to shoulder
/// width, used when the hips are out of view (e.g. sitting at a desk).
const TORSO_PER_SHOULDER_WIDTH: f32 = 1.4;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Signal {
    /// Joint angle in degrees (180 = straight).
    Angle(AngleKind, Side),
    /// Average of both knee angles in degrees (low = squatting).
    KneesAngle,
    /// Wrist height above the same-side shoulder, in body units (+ = above).
    HandHeight(Side),
    /// Wrist distance sideways out from the same-side shoulder, in body units
    /// (+ = away from the body).
    HandOut(Side),
    /// Upper-body sideways lean: shoulder center relative to hip center, in
    /// body units (+ = leaning to the person's right). Needs visible hips.
    Lean,
}

impl Signal {
    pub fn name(self) -> String {
        let side = |s: Side| match s {
            Side::Left => "left",
            Side::Right => "right",
        };
        match self {
            Self::Angle(kind, s) => format!("{} angle ({})", kind.name(), side(s)),
            Self::KneesAngle => "Knee angle (avg both)".into(),
            Self::HandHeight(s) => format!("Hand height ({})", side(s)),
            Self::HandOut(s) => format!("Hand out ({})", side(s)),
            Self::Lean => "Lean sideways".into(),
        }
    }

    /// Unit suffix for display.
    pub fn unit(self) -> &'static str {
        match self {
            Self::Angle(..) | Self::KneesAngle => "°",
            _ => " bu",
        }
    }

    /// Current value, or `None` if the needed joints aren't visible.
    pub fn value(self, pose: &Pose) -> Option<f32> {
        match self {
            Self::Angle(kind, side) => kind.measure(side, pose),
            Self::KneesAngle => {
                let l = AngleKind::Knee.measure(Side::Left, pose)?;
                let r = AngleKind::Knee.measure(Side::Right, pose)?;
                Some((l + r) / 2.0)
            }
            Self::HandHeight(side) => {
                let (shoulder, wrist) = arm(pose, side)?;
                // Image y grows downward.
                Some((shoulder.y - wrist.y) / body_unit(pose)?)
            }
            Self::HandOut(side) => {
                let (shoulder, wrist) = arm(pose, side)?;
                // Facing the camera, the person's left side is on the image's right.
                let outward = match side {
                    Side::Left => wrist.x - shoulder.x,
                    Side::Right => shoulder.x - wrist.x,
                };
                Some(outward / body_unit(pose)?)
            }
            Self::Lean => {
                let shoulders = midpoint(pose, Joint::LeftShoulder, Joint::RightShoulder)?;
                let hips = midpoint(pose, Joint::LeftHip, Joint::RightHip)?;
                let torso = distance(shoulders, hips);
                // Person's right = image left, so leaning right moves shoulders to smaller x.
                (torso > 0.0).then(|| (hips.0 - shoulders.0) / torso)
            }
        }
    }
}

fn visible(pose: &Pose, j: Joint) -> Option<Keypoint> {
    let k = pose.joint(j);
    (k.score >= MIN_SCORE).then_some(k)
}

fn arm(pose: &Pose, side: Side) -> Option<(Keypoint, Keypoint)> {
    let (shoulder, wrist) = match side {
        Side::Left => (Joint::LeftShoulder, Joint::LeftWrist),
        Side::Right => (Joint::RightShoulder, Joint::RightWrist),
    };
    Some((visible(pose, shoulder)?, visible(pose, wrist)?))
}

fn midpoint(pose: &Pose, a: Joint, b: Joint) -> Option<(f32, f32)> {
    let (a, b) = (visible(pose, a)?, visible(pose, b)?);
    Some(((a.x + b.x) / 2.0, (a.y + b.y) / 2.0))
}

fn distance(a: (f32, f32), b: (f32, f32)) -> f32 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// The body unit in pixels: torso length, or an estimate from the shoulder
/// width when the hips aren't visible.
pub fn body_unit(pose: &Pose) -> Option<f32> {
    let shoulders = midpoint(pose, Joint::LeftShoulder, Joint::RightShoulder)?;
    let unit = match midpoint(pose, Joint::LeftHip, Joint::RightHip) {
        Some(hips) => distance(shoulders, hips),
        None => {
            let (l, r) = (pose.joint(Joint::LeftShoulder), pose.joint(Joint::RightShoulder));
            distance((l.x, l.y), (r.x, r.y)) * TORSO_PER_SHOULDER_WIDTH
        }
    };
    (unit > 1.0).then_some(unit)
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::pose::{Keypoint, NUM_JOINTS};

    /// A person facing the camera: shoulders at y=100, hips at y=200
    /// (body unit = 100 px). The person's left side is at larger x.
    pub fn standing() -> Pose {
        let mut keypoints = [Keypoint::default(); NUM_JOINTS];
        let mut set = |j: Joint, x: f32, y: f32| {
            keypoints[j as usize] = Keypoint { x, y, score: 0.9 }
        };
        set(Joint::LeftShoulder, 340.0, 100.0);
        set(Joint::RightShoulder, 260.0, 100.0);
        set(Joint::LeftElbow, 345.0, 150.0);
        set(Joint::RightElbow, 255.0, 150.0);
        set(Joint::LeftWrist, 345.0, 200.0);
        set(Joint::RightWrist, 255.0, 200.0);
        set(Joint::LeftHip, 330.0, 200.0);
        set(Joint::RightHip, 270.0, 200.0);
        set(Joint::LeftKnee, 330.0, 300.0);
        set(Joint::RightKnee, 270.0, 300.0);
        set(Joint::LeftAnkle, 330.0, 400.0);
        set(Joint::RightAnkle, 270.0, 400.0);
        Pose { keypoints }
    }

    fn approx(a: Option<f32>, b: f32) -> bool {
        a.is_some_and(|a| (a - b).abs() < 1e-3)
    }

    #[test]
    fn hand_height_is_positive_above_shoulder() {
        let mut p = standing();
        assert!(approx(Signal::HandHeight(Side::Right).value(&p), -1.0));
        p.keypoints[Joint::RightWrist as usize].y = 50.0; // raised half a body unit
        assert!(approx(Signal::HandHeight(Side::Right).value(&p), 0.5));
    }

    #[test]
    fn hand_out_is_positive_away_from_body_on_both_sides() {
        let mut p = standing();
        p.keypoints[Joint::LeftWrist as usize].x = 440.0; // person's left = image right
        p.keypoints[Joint::RightWrist as usize].x = 160.0;
        assert!(approx(Signal::HandOut(Side::Left).value(&p), 1.0));
        assert!(approx(Signal::HandOut(Side::Right).value(&p), 1.0));
    }

    #[test]
    fn lean_sign_follows_the_persons_right() {
        let mut p = standing();
        assert!(approx(Signal::Lean.value(&p), 0.0));
        // Shift shoulders toward image left = the person's right.
        for j in [Joint::LeftShoulder, Joint::RightShoulder] {
            p.keypoints[j as usize].x -= 30.0;
        }
        assert!(Signal::Lean.value(&p).unwrap() > 0.2);
    }

    #[test]
    fn missing_joints_give_none_and_hips_fall_back_to_shoulders() {
        let mut p = standing();
        p.keypoints[Joint::RightWrist as usize].score = 0.0;
        assert_eq!(Signal::HandHeight(Side::Right).value(&p), None);

        let mut p = standing();
        p.keypoints[Joint::LeftHip as usize].score = 0.0;
        assert_eq!(Signal::Lean.value(&p), None);
        // Shoulder width 80 px × 1.4 = 112 px body unit.
        assert!((body_unit(&p).unwrap() - 112.0).abs() < 1e-3);
    }
}
