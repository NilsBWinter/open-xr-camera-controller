//! Joint angles computed from 2D keypoints.
//!
//! Each angle is measured at the middle joint of three keypoints, in degrees
//! (180° = straight, smaller = more bent). These are angles *in the image plane*:
//! motion towards/away from the camera foreshortens them. A depth camera
//! would be needed for true 3D angles.

use crate::pose::{Joint, Keypoint, MIN_SCORE, Pose};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AngleKind {
    /// Shoulder–elbow–wrist: arm bend.
    Elbow,
    /// Hip–shoulder–elbow: arm raised relative to the torso.
    Shoulder,
    /// Shoulder–hip–knee: bending at the hip.
    Hip,
    /// Hip–knee–ankle: leg bend.
    Knee,
}

impl AngleKind {
    pub const ALL: [AngleKind; 4] = [Self::Shoulder, Self::Elbow, Self::Hip, Self::Knee];

    pub fn name(self) -> &'static str {
        match self {
            Self::Elbow => "Elbow",
            Self::Shoulder => "Shoulder",
            Self::Hip => "Hip",
            Self::Knee => "Knee",
        }
    }

    /// The three joints (a, vertex, c) the angle is measured with.
    pub fn joints(self, side: Side) -> (Joint, Joint, Joint) {
        use Joint::*;
        let l = side == Side::Left;
        match self {
            Self::Elbow if l => (LeftShoulder, LeftElbow, LeftWrist),
            Self::Elbow => (RightShoulder, RightElbow, RightWrist),
            Self::Shoulder if l => (LeftHip, LeftShoulder, LeftElbow),
            Self::Shoulder => (RightHip, RightShoulder, RightElbow),
            Self::Hip if l => (LeftShoulder, LeftHip, LeftKnee),
            Self::Hip => (RightShoulder, RightHip, RightKnee),
            Self::Knee if l => (LeftHip, LeftKnee, LeftAnkle),
            Self::Knee => (RightHip, RightKnee, RightAnkle),
        }
    }

    /// The angle in degrees, or `None` if one of its joints isn't visible.
    pub fn measure(self, side: Side, pose: &Pose) -> Option<f32> {
        let (a, b, c) = self.joints(side);
        angle_at(pose.joint(a), pose.joint(b), pose.joint(c))
    }
}

/// Angle ABC at vertex `b`, in degrees (0..=180).
fn angle_at(a: Keypoint, b: Keypoint, c: Keypoint) -> Option<f32> {
    if [a, b, c].iter().any(|k| k.score < MIN_SCORE) {
        return None;
    }
    let (v1x, v1y) = (a.x - b.x, a.y - b.y);
    let (v2x, v2y) = (c.x - b.x, c.y - b.y);
    let dot = v1x * v2x + v1y * v2y;
    let cross = v1x * v2y - v1y * v2x;
    if (v1x == 0.0 && v1y == 0.0) || (v2x == 0.0 && v2y == 0.0) {
        return None; // degenerate: two joints on top of each other
    }
    Some(cross.abs().atan2(dot).to_degrees())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kp(x: f32, y: f32) -> Keypoint {
        Keypoint { x, y, score: 1.0 }
    }

    #[test]
    fn straight_and_right_angles() {
        let straight = angle_at(kp(0.0, 0.0), kp(1.0, 0.0), kp(2.0, 0.0)).unwrap();
        assert!((straight - 180.0).abs() < 1e-3);
        let right = angle_at(kp(0.0, 0.0), kp(1.0, 0.0), kp(1.0, 5.0)).unwrap();
        assert!((right - 90.0).abs() < 1e-3);
        let folded = angle_at(kp(0.0, 0.0), kp(1.0, 0.0), kp(0.0, 0.0001)).unwrap();
        assert!(folded < 1.0);
    }

    #[test]
    fn invisible_or_degenerate_joints_give_none() {
        let hidden = Keypoint {
            score: 0.1,
            ..kp(0.0, 0.0)
        };
        assert!(angle_at(hidden, kp(1.0, 0.0), kp(2.0, 0.0)).is_none());
        assert!(angle_at(kp(1.0, 0.0), kp(1.0, 0.0), kp(2.0, 0.0)).is_none());
    }
}
