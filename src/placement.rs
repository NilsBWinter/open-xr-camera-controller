//! Placement guide (roadmap 8): tells the person how to stand so the body
//! tracking and the VR hand placement work well, and gates the T-pose
//! calibration until they do.
//!
//! Three checks, each with a hint in the person's own directions (the camera
//! faces them, so the image's left is their right):
//! - **Distance:** the T-pose (arm span ≈ [`T_POSE_SPAN`] body units) and
//!   the head and hips fit in the frame with a margin, and the body is not so
//!   small that the keypoints get noisy.
//! - **Centered:** the shoulders' midpoint near the image center, where the
//!   perspective error of the hand placement is smallest.
//! - **Square:** facing the camera straight. A turned body or camera skewed
//!   the hands (2026-12-21: right hand off with a turned tripod). From a
//!   single camera the turn direction comes from the nose's offset from the
//!   shoulders' midpoint (people face where their body points).

use crate::pose::{Joint, MIN_SCORE, Pose};
use crate::signals::body_unit;

/// Shoulder width plus both arms in a T-pose, in body units (torso
/// lengths): 1/1.4 + 2 × (0.50 + 0.47), see `vr::DEFAULT_ARM`.
const T_POSE_SPAN: f32 = 2.65;
/// The T-pose may fill at most this share of the frame width.
const MAX_SPAN_SHARE: f32 = 0.9;
/// Top of the head above the eyes (or ears, or nose), as a share of their
/// height above the shoulder line: eyes ~0.12 m below the top, ~0.2 m
/// above the shoulders.
const HEAD_ABOVE_FACE: f32 = 0.6;
/// Without a face point: top of the head above the shoulder line, in body
/// units (~0.33 m of a 0.52 m torso). It was 0.9 (~0.47 m), and "step
/// back" came even with the head well in view (mark test 2026-12-30).
const HEAD_ABOVE_SHOULDERS: f32 = 0.65;
/// Margin to the top and bottom edge, share of the frame height.
const EDGE_MARGIN: f32 = 0.03;
/// Smaller torsos (share of the frame height) give noisy keypoints.
const MIN_UNIT_SHARE: f32 = 0.15;
/// The shoulders' midpoint may be this far from the center, share of the
/// frame width.
pub const MAX_OFF_CENTER: f32 = 0.08;
/// The nose may be this far beside the shoulders' midpoint, in shoulder
/// widths. Tilt of 20° turns the head ~0.1 shoulder widths (head radius
/// ~0.1 m, half shoulder width ~0.2 m). To tune from a log.
const MAX_TURN: f32 = 0.12;
/// Smoothing of the center and turn measurements (share of the newest).
const SMOOTHING: f32 = 0.2;
/// All checks must pass this long before the guide is ready (seconds).
const READY_HOLD: f32 = 1.0;

/// The result of the three checks: `None` = good, else the hint.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Placement {
    pub distance: Option<&'static str>,
    pub centered: Option<&'static str>,
    pub square: Option<&'static str>,
}

impl Placement {
    pub fn good(&self) -> bool {
        self.first_hint().is_none()
    }

    /// The most important hint: distance first (the others need the whole
    /// body in view), then centered, then square.
    pub fn first_hint(&self) -> Option<&'static str> {
        self.distance.or(self.centered).or(self.square)
    }

    /// The hint to speak: like [`Placement::first_hint`], but a step back
    /// or closer also says which side to go to, if that is off too. With
    /// one hint at a time, someone close and off to the side only heard
    /// "step back" (user test 2026-12-30: "did not hear step to right").
    pub fn spoken_hint(&self) -> Option<&'static str> {
        Some(match (self.distance, self.centered) {
            (Some("step back"), Some("step to your left")) => "step back and to your left",
            (Some("step back"), Some("step to your right")) => "step back and to your right",
            (Some("step closer"), Some("step to your left")) => "step closer and to your left",
            (Some("step closer"), Some("step to your right")) => "step closer and to your right",
            _ => return self.first_hint(),
        })
    }
}

/// Runs the checks frame by frame with smoothing and the ready hold.
#[derive(Default)]
pub struct PlacementGuide {
    center: Option<f32>,
    turn: Option<f32>,
    good_for: f32,
    placement: Placement,
}

impl PlacementGuide {
    /// Checks the newest pose (`None` = nobody seen); `dt` in seconds.
    pub fn update(&mut self, pose: Option<&Pose>, dt: f32) -> &Placement {
        self.placement = match pose.and_then(Measures::of) {
            Some(m) => {
                let smooth = |old: &mut Option<f32>, new: f32| {
                    let v = old.map_or(new, |o| o + SMOOTHING * (new - o));
                    *old = Some(v);
                    v
                };
                let center = smooth(&mut self.center, m.center);
                let turn = m.turn.map(|t| smooth(&mut self.turn, t));
                m.placement(center, turn)
            }
            None => {
                self.center = None;
                self.turn = None;
                Placement {
                    distance: Some("stand in front of the camera"),
                    ..Placement::default()
                }
            }
        };
        self.good_for = if self.placement.good() {
            self.good_for + dt
        } else {
            0.0
        };
        &self.placement
    }

    /// The smoothed measurements, for the signal log: shoulders' midpoint
    /// off center (share of the width) and the nose's turn (shoulder widths).
    pub fn measures(&self) -> (Option<f32>, Option<f32>) {
        (self.center, self.turn)
    }

    /// All checks passed for [`READY_HOLD`].
    pub fn ready(&self) -> bool {
        self.good_for >= READY_HOLD
    }
}

/// One frame's measurements.
struct Measures {
    /// Distance hint, if any (not smoothed: it changes only by walking).
    distance: Option<&'static str>,
    /// Shoulders' midpoint minus the image center, share of the width.
    center: f32,
    /// Nose beside the shoulders' midpoint in shoulder widths (image x);
    /// None without a visible nose.
    turn: Option<f32>,
}

impl Measures {
    fn of(pose: &Pose) -> Option<Self> {
        let seen = |j: Joint| {
            let k = pose.joint(j);
            (k.score >= MIN_SCORE).then_some(k)
        };
        let (ls, rs) = (seen(Joint::LeftShoulder)?, seen(Joint::RightShoulder)?);
        let hips = [Joint::LeftHip, Joint::RightHip].map(seen);
        let mid_x = (ls.x + rs.x) / 2.0;
        let shoulder_y = (ls.y + rs.y) / 2.0;
        let (w, h) = (pose.frame_width, pose.frame_height);
        let distance = match (hips, body_unit(pose)) {
            ([Some(lh), Some(rh)], Some(unit)) => {
                // The highest face point seen; the eyes and ears are about
                // level, the nose a bit lower (an estimate that's less strict).
                let face = [
                    Joint::LeftEye,
                    Joint::RightEye,
                    Joint::LeftEar,
                    Joint::RightEar,
                ]
                .into_iter()
                .filter_map(seen)
                .map(|k| k.y)
                .reduce(f32::min)
                .or_else(|| seen(Joint::Nose).map(|k| k.y))
                .filter(|&y| y < shoulder_y);
                let head_top = match face {
                    Some(y) => y - HEAD_ABOVE_FACE * (shoulder_y - y),
                    None => shoulder_y - HEAD_ABOVE_SHOULDERS * unit,
                };
                let hips_y = (lh.y + rh.y) / 2.0;
                if T_POSE_SPAN * unit > MAX_SPAN_SHARE * w
                    || head_top < EDGE_MARGIN * h
                    || hips_y > (1.0 - EDGE_MARGIN) * h
                {
                    Some("step back")
                } else if unit < MIN_UNIT_SHARE * h {
                    Some("step closer")
                } else {
                    None
                }
            }
            _ => Some("step back until your hips are visible"),
        };
        let width = (ls.x - rs.x).abs();
        let turn = seen(Joint::Nose)
            .filter(|_| width > 1.0)
            .map(|n| (n.x - mid_x) / width);
        Some(Self {
            distance,
            center: mid_x / w - 0.5,
            turn,
        })
    }

    /// The checks from the (smoothed) center and turn.
    fn placement(&self, center: f32, turn: Option<f32>) -> Placement {
        // The image's left is the person's right.
        let centered = if center < -MAX_OFF_CENTER {
            Some("step to your left")
        } else if center > MAX_OFF_CENTER {
            Some("step to your right")
        } else {
            None
        };
        // Nose on the image's left: they face their right.
        let square = match turn {
            None => Some("face the camera"),
            Some(t) if t < -MAX_TURN => Some("turn a bit to your left"),
            Some(t) if t > MAX_TURN => Some("turn a bit to your right"),
            Some(_) => None,
        };
        Placement {
            distance: self.distance,
            centered,
            square,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::signals::tests::{set, standing};

    /// The standing test pose, moved so it's centered in a 640×480 frame
    /// with a 100 px torso, nose above the shoulders' midpoint.
    fn placed() -> Pose {
        let mut p = standing();
        p.frame_width = 640.0;
        p.frame_height = 480.0;
        let mid = (p.joint(Joint::LeftShoulder).x + p.joint(Joint::RightShoulder).x) / 2.0;
        let top = p.joint(Joint::LeftShoulder).y;
        for k in p.keypoints.iter_mut() {
            k.x += 320.0 - mid;
            k.y += 150.0 - top;
        }
        set(&mut p, Joint::Nose, 320.0, 110.0);
        p
    }

    fn check(p: &Pose) -> Placement {
        PlacementGuide::default().update(Some(p), 0.03).clone()
    }

    #[test]
    fn a_well_placed_person_passes_and_gets_ready() {
        let p = placed();
        assert_eq!(check(&p), Placement::default());
        let mut g = PlacementGuide::default();
        g.update(Some(&p), 0.5);
        assert!(!g.ready());
        g.update(Some(&p), 0.6);
        assert!(g.ready());
        g.update(None, 0.03);
        assert!(!g.ready(), "losing the person resets the hold");
    }

    #[test]
    fn the_head_top_comes_from_the_face() {
        // Shoulders at y 77, the top margin is 14.4 px: 0.65 torso lengths
        // (65 px) don't fit, so without a face point it asks to step back.
        let high = |face: bool| {
            let mut p = placed();
            p.keypoints.iter_mut().for_each(|k| k.y -= 73.0);
            p.keypoints[Joint::Nose as usize].score = 0.0;
            if face {
                set(&mut p, Joint::LeftEye, 330.0, 39.0);
                set(&mut p, Joint::RightEye, 310.0, 40.0);
            }
            p
        };
        assert_eq!(check(&high(false)).distance, Some("step back"));
        // Eyes 38 px above the shoulders (~0.2 m of a 0.52 m torso): the top
        // is ~23 px above them, at y 16, in view.
        assert_eq!(check(&high(true)).distance, None);
        let mut cut = high(true);
        for j in [Joint::LeftEye, Joint::RightEye] {
            cut.keypoints[j as usize].y -= 10.0;
        }
        assert_eq!(check(&cut).distance, Some("step back"), "head cut off");
    }

    #[test]
    fn hints_use_the_persons_directions() {
        let shifted = |dx: f32| {
            let mut p = placed();
            p.keypoints.iter_mut().for_each(|k| k.x += dx);
            p
        };
        // On the image's left = the person stands too far to their right.
        assert_eq!(check(&shifted(-100.0)).centered, Some("step to your left"));
        assert_eq!(check(&shifted(100.0)).centered, Some("step to your right"));
        let both = Placement {
            distance: Some("step back"),
            centered: Some("step to your right"),
            square: None,
        };
        assert_eq!(both.first_hint(), Some("step back"));
        assert_eq!(both.spoken_hint(), Some("step back and to your right"));
        let mut p = placed();
        p.keypoints[Joint::Nose as usize].x -= 30.0;
        assert_eq!(check(&p).square, Some("turn a bit to your left"));
    }

    #[test]
    fn distance_needs_room_for_the_t_pose_and_the_hips() {
        let mut p = placed();
        let scale = |p: &mut Pose, f: f32| {
            p.keypoints.iter_mut().for_each(|k| {
                k.x = 320.0 + (k.x - 320.0) * f;
                k.y = 150.0 + (k.y - 150.0) * f;
            });
        };
        scale(&mut p, 2.5); // torso 250 px: the T-pose doesn't fit
        assert_eq!(check(&p).distance, Some("step back"));
        let mut p = placed();
        scale(&mut p, 0.5); // torso 50 px: too small
        assert_eq!(check(&p).distance, Some("step closer"));
        let mut p = placed();
        p.keypoints[Joint::LeftHip as usize].score = 0.0;
        assert!(check(&p).distance.unwrap().contains("hips"));
    }
}
