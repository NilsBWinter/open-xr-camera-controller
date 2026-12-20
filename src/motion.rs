//! Signals that need history across frames.
//!
//! [`FloorTracker`] learns where the floor is from the ankle positions and
//! measures how far both feet are above it, the basis of [`Signal::Jump`].
//! Feet rest on the floor most of the time, so the floor estimate follows a
//! foot that is *lower* than it quickly and one that is *higher* only slowly.
//! That keeps the estimate at ground level while a foot is lifted, and still
//! adapts when the person moves closer to or away from the camera.
//!
//! [`Signal::Jump`]: crate::signals::Signal::Jump

use crate::pose::{Joint, Pose};
use crate::signals::{body_unit, visible};

/// Time constant (s) when a foot is below the floor estimate: follow fast.
const FOLLOW_DOWN: f32 = 0.1;
/// Time constant (s) when a foot is above it (lifted, or the person stepped
/// back): follow slowly, so a jump stands out against the floor.
const FOLLOW_UP: f32 = 0.6;
/// Feet that reappear after being hidden this long (s) set a new floor: the
/// person may have moved meanwhile, and a stale floor fakes a jump (live log
/// 2026-12-20). Shorter gaps (single low-confidence frames) keep the floor.
const RELEARN_AFTER: f32 = 0.3;
/// Shoulder width must be at least this fraction of the body unit; narrower
/// readings are glitches (live log: shoulders briefly detected on top of
/// each other gave heights of 100+).
const MIN_SHOULDER_WIDTH: f32 = 0.3;
/// Forget the floor after the feet have been out of sight this long (s).
/// Long enough to bridge a deep squat, where ankle confidence drops below
/// the visibility threshold (live log 2026-12-20: 0.21–0.26).
const FORGET_AFTER: f32 = 3.0;
/// Resting shoulder level, while the feet are on the floor: follows rising
/// shoulders quickly (shrug, standing up straight)…
const REST_UP: f32 = 0.25;
/// …and sinking ones slowly, so after a squat it is still near standing
/// level and standing up isn't a jump (live log 2026-12-20). Frozen while
/// the feet are off the floor.
const REST_DOWN: f32 = 10.0;
/// Both feet must be at least this far above the floor (body units) for a
/// shoulder rise to count as a jump. Low on purpose: the ankles are noisy,
/// so they only confirm "feet off the floor"; the shoulders measure height.
/// (Ankle noise while standing reached 0.07, real jumps 0.10–0.12.)
const FEET_GATE: f32 = 0.07;

#[derive(Debug, Default)]
pub struct FloorTracker {
    /// Floor level per foot (left, right) in image y. Per foot because feet
    /// at different distances to the camera rest at different image heights.
    floor: [Option<f32>; 2],
    missing_for: f32,
    /// Resting shoulder level (image y of the shoulder center).
    shoulder_rest: Option<f32>,
}

impl FloorTracker {
    /// Feeds one frame. `dt` is the time since the previous one in seconds.
    pub fn update(&mut self, pose: Option<&Pose>, dt: f32) {
        let Some(ankles) = pose.and_then(ankles) else {
            self.missing_for += dt;
            if self.missing_for > FORGET_AFTER {
                self.floor = [None, None];
            }
            return;
        };
        if self.missing_for > RELEARN_AFTER {
            self.floor = [None, None];
        }
        self.missing_for = 0.0;
        for (floor, y) in self.floor.iter_mut().zip(ankles) {
            *floor = Some(match *floor {
                None => y,
                Some(f) => {
                    // Image y grows downward: y > f means below the floor.
                    let tau = if y > f { FOLLOW_DOWN } else { FOLLOW_UP };
                    follow(f, y, tau, dt)
                }
            });
        }
        let Some(pose) = pose else { return };
        let shoulders = shoulder_y(pose);
        let feet_down = self.feet_rise(pose).is_none_or(|r| r < FEET_GATE);
        self.shoulder_rest = match (self.shoulder_rest, shoulders) {
            (_, None) => None,
            (None, Some(y)) => Some(y),
            (Some(rest), Some(y)) if feet_down => {
                // Image y grows downward: y < rest means the shoulders rose.
                let tau = if y < rest { REST_UP } else { REST_DOWN };
                Some(follow(rest, y, tau, dt))
            }
            (rest, Some(_)) => rest, // airborne: keep the pre-jump level
        };
    }

    /// Jump height in body units: how far the shoulders rose above their
    /// resting level, counted only while both feet are off the floor.
    /// Shoulders are tracked far more reliably than ankles and rise more in
    /// a jump (live log 2026-12-20: feet 0.13–0.16, shoulders much more);
    /// the feet condition rules out standing up from a squat or shrugging.
    pub fn jump(&self, pose: &Pose) -> Option<f32> {
        let feet = self.feet_rise(pose)?;
        if feet < FEET_GATE {
            return Some(0.0);
        }
        Some((self.shoulder_rest? - shoulder_y(pose)?) / body_unit(pose)?)
    }

    /// How far *both* feet are above the floor, in body units: the lower
    /// foot counts, so lifting one foot (a step) stays near 0.
    pub fn feet_rise(&self, pose: &Pose) -> Option<f32> {
        let [l, r] = ankles(pose)?;
        let rise_l = self.floor[0]? - l;
        let rise_r = self.floor[1]? - r;
        Some(rise_l.min(rise_r) / body_unit(pose)?)
    }
}

impl FloorTracker {
    /// Shoulder height above the remembered floor, in shoulder widths: like
    /// [`Signal::ShoulderHeight`], but keeps working while the ankles are
    /// hidden (deep squat).
    ///
    /// [`Signal::ShoulderHeight`]: crate::signals::Signal::ShoulderHeight
    pub fn shoulder_height(&self, pose: &Pose) -> Option<f32> {
        let floor = (self.floor[0]? + self.floor[1]?) / 2.0;
        let l = visible(pose, Joint::LeftShoulder)?;
        let r = visible(pose, Joint::RightShoulder)?;
        let width = (l.x - r.x).hypot(l.y - r.y);
        (width > MIN_SHOULDER_WIDTH * body_unit(pose)?).then(|| (floor - (l.y + r.y) / 2.0) / width)
    }
}

/// Exponential approach of `from` toward `to` with time constant `tau`.
fn follow(from: f32, to: f32, tau: f32, dt: f32) -> f32 {
    from + (to - from) * (1.0 - (-dt / tau).exp())
}

/// Image y of the shoulder center, if both shoulders are visible.
fn shoulder_y(pose: &Pose) -> Option<f32> {
    let l = visible(pose, Joint::LeftShoulder)?;
    let r = visible(pose, Joint::RightShoulder)?;
    Some((l.y + r.y) / 2.0)
}

/// Image y of the left and right ankle, if both are visible.
fn ankles(pose: &Pose) -> Option<[f32; 2]> {
    let l = visible(pose, Joint::LeftAnkle)?;
    let r = visible(pose, Joint::RightAnkle)?;
    Some([l.y, r.y])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::signals::tests::standing;

    const DT: f32 = 1.0 / 30.0;

    /// Settles the tracker on `pose` for `secs` seconds.
    fn settle(t: &mut FloorTracker, pose: &Pose, secs: f32) {
        for _ in 0..(secs / DT) as usize {
            t.update(Some(pose), DT);
        }
    }

    fn shift(pose: &mut Pose, joints: &[Joint], dy: f32) {
        for &j in joints {
            pose.keypoints[j as usize].y += dy;
        }
    }

    #[test]
    fn jump_lifts_both_feet_above_the_floor() {
        let mut t = FloorTracker::default();
        let mut p = standing(); // body unit 100 px
        settle(&mut t, &p, 1.0);
        assert!(t.feet_rise(&p).unwrap().abs() < 1e-3);
        // Whole body 30 px up for 0.2 s.
        for j in &mut p.keypoints {
            j.y -= 30.0;
        }
        settle(&mut t, &p, 0.2);
        let h = t.feet_rise(&p).unwrap();
        assert!(h > 0.2, "feet rise {h}");
        // Shoulders kept their pre-jump rest level: full 0.3 body units.
        assert!((t.jump(&p).unwrap() - 0.3).abs() < 1e-3);
    }

    #[test]
    fn a_step_or_standing_up_is_not_a_jump() {
        let mut t = FloorTracker::default();
        let mut p = standing();
        settle(&mut t, &p, 1.0);
        // One foot lifted (a step).
        shift(&mut p, &[Joint::LeftAnkle], -40.0);
        t.update(Some(&p), DT);
        assert!(t.feet_rise(&p).unwrap().abs() < 0.01);
        // Hips rise (standing up from a squat), feet stay down.
        let mut t = FloorTracker::default();
        let mut p = standing();
        settle(&mut t, &p, 1.0);
        shift(&mut p, &[Joint::LeftHip, Joint::RightHip], -40.0);
        t.update(Some(&p), DT);
        assert!(t.feet_rise(&p).unwrap().abs() < 0.01);
    }

    #[test]
    fn floor_follows_when_moving_closer_or_away() {
        let mut t = FloorTracker::default();
        let mut p = standing();
        settle(&mut t, &p, 1.0);
        // Closer to the camera: feet lower in the image. Adapts fast.
        shift(&mut p, &[Joint::LeftAnkle, Joint::RightAnkle], 40.0);
        settle(&mut t, &p, 0.5);
        assert!(t.feet_rise(&p).unwrap().abs() < 0.01);
        // Back again: feet higher. Adapts within a few seconds.
        shift(&mut p, &[Joint::LeftAnkle, Joint::RightAnkle], -40.0);
        settle(&mut t, &p, 4.0);
        assert!(t.feet_rise(&p).unwrap().abs() < 0.01);
    }

    #[test]
    fn hidden_feet_give_none_and_reset_the_floor() {
        let mut t = FloorTracker::default();
        let p = standing();
        settle(&mut t, &p, 0.5);
        let mut hidden = p.clone();
        hidden.keypoints[Joint::LeftAnkle as usize].score = 0.0;
        assert_eq!(t.feet_rise(&hidden), None);
        settle(&mut t, &hidden, FORGET_AFTER + 0.5);
        assert_eq!(t.floor, [None, None]);
    }

    #[test]
    fn shoulder_height_survives_hidden_ankles() {
        let mut t = FloorTracker::default();
        let mut p = standing(); // shoulders 80 px wide, 300 px above the ankles
        settle(&mut t, &p, 1.0);
        assert!((t.shoulder_height(&p).unwrap() - 3.75).abs() < 1e-3);
        // Deep squat: shoulders drop, ankles get lost.
        shift(&mut p, &[Joint::LeftShoulder, Joint::RightShoulder], 120.0);
        p.keypoints[Joint::LeftAnkle as usize].score = 0.2;
        settle(&mut t, &p, 2.0);
        assert!((t.shoulder_height(&p).unwrap() - 2.25).abs() < 1e-3);
    }

    #[test]
    fn feet_reappearing_after_a_gap_set_a_new_floor() {
        let mut t = FloorTracker::default();
        let mut p = standing();
        settle(&mut t, &p, 1.0);
        // Feet hidden while the person steps back (feet higher in the image).
        let mut hidden = p.clone();
        hidden.keypoints[Joint::RightAnkle as usize].score = 0.2;
        settle(&mut t, &hidden, 0.5);
        shift(&mut p, &[Joint::LeftAnkle, Joint::RightAnkle], -30.0);
        t.update(Some(&p), DT);
        assert!(
            t.feet_rise(&p).unwrap().abs() < 1e-3,
            "stale floor faked a jump"
        );
    }

    #[test]
    fn collapsed_shoulders_are_ignored() {
        let mut t = FloorTracker::default();
        let mut p = standing();
        settle(&mut t, &p, 1.0);
        p.keypoints[Joint::LeftShoulder as usize].x = 262.0; // 2 px wide
        assert_eq!(t.shoulder_height(&p), None);
    }

    #[test]
    fn shoulders_rising_with_feet_down_is_not_a_jump() {
        let mut t = FloorTracker::default();
        let mut p = standing();
        settle(&mut t, &p, 1.0);
        // Squat held for 2 s (shoulders down)...
        shift(&mut p, &[Joint::LeftShoulder, Joint::RightShoulder], 60.0);
        settle(&mut t, &p, 2.0);
        // ...then standing up fast: shoulders rise, feet stay on the floor.
        shift(&mut p, &[Joint::LeftShoulder, Joint::RightShoulder], -60.0);
        t.update(Some(&p), DT);
        assert_eq!(t.jump(&p), Some(0.0));
        // Even if ankle noise opens the feet gate, the rest level stayed
        // near standing height, so the rise is small.
        shift(&mut p, &[Joint::LeftAnkle, Joint::RightAnkle], -8.0);
        let rise = t.jump(&p).unwrap();
        assert!(rise < 0.25, "rise {rise}");
    }
}
