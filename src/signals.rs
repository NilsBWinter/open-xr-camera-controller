//! Body signals: generic, continuous measurements derived from a pose.
//!
//! Signals are the inputs of the mapping layer. Positions are measured in
//! *body units* (multiples of the torso length), so a signal reads the same
//! whether the person stands close to or far from the camera.
//!
//! Conventions: "left/right" is the person's own side. Directional signals
//! are positive toward the person's right / upward.

use serde::Deserialize;

use crate::angles::{AngleKind, Side};
use crate::hand::Finger;
use crate::pose::{Joint, Keypoint, MIN_SCORE, Pose};

/// Typical torso length (shoulder center to hip center) relative to shoulder
/// width, used when the hips are out of view (e.g. sitting at a desk).
const TORSO_PER_SHOULDER_WIDTH: f32 = 1.4;

/// Wrist height range for [`Signal::ArmsCrossed`], in body units below the
/// shoulder line (hips are at ~1.0): chest, not belly. Logged: crossed arms
/// 0.2–0.4, hands together at the belly 0.62–0.65.
pub const CHEST_BAND: std::ops::RangeInclusive<f32> = -0.15..=0.5;
/// Crossed forearms hide each other: MoveNet's wrist scores drop to
/// ~0.25–0.35 (live log), so this signal accepts lower ones than [`MIN_SCORE`].
///
/// [`MIN_SCORE`]: crate::pose::MIN_SCORE
pub const CROSSED_WRIST_SCORE: f32 = 0.2;

#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(dead_code)] // signals not used by the default mapping stay available
pub enum Signal {
    /// Joint angle in degrees (180 = straight).
    Angle(AngleKind, Side),
    /// Average of both knee angles in degrees (low = squatting).
    KneesAngle,
    /// Wrist height above the same-side shoulder, in body units (+ = above).
    HandHeight(Side),
    /// How sideways the arm points, relative to the torso: 1 = horizontal
    /// outward, 0 = hanging down or straight up, negative = across the body.
    /// Direction-based, so turning the body (which shortens the arm in the
    /// image) doesn't change it. See [`arm_direction`].
    ArmOut(Side),
    /// Arm elevation in degrees relative to the torso: -90 = hanging down,
    /// 0 = horizontal, 90 = straight up. Above 45° `ArmOut` is below 0.71,
    /// so "arm raised" and "arm out" bindings can't both be active.
    ArmRaise(Side),
    /// Both arms raised: the lower of the two [`Signal::ArmRaise`] angles in
    /// degrees, so it is only high while *both* arms are up. For deliberate
    /// two-arm gestures (Start).
    BothArmsRaised,
    /// Arms crossed in front of the chest: the horizontal gap between the
    /// wrists in body units, available only while both wrists are at chest
    /// height (see [`CHEST_BAND`]) with elbows and hips visible.
    /// ~0.15–0.26 crossed, 0.7–0.9 arms hanging,
    /// 1.2+ arms out. MoveNet labels wrists by image side, so crossed wrists
    /// never appear swapped; they show up close together at the center with
    /// low confidence (live log 2026-12-20). Hence the gap, and wrists count
    /// from [`CROSSED_WRIST_SCORE`]. Hands folded at the chest read the same.
    ArmsCrossed,
    /// Horizontal position of the body center (hips, or shoulders if the hips
    /// aren't visible) in the frame: 0 = centered, ±1 = at the frame edge,
    /// + = toward the person's right. For stepping sideways.
    BodyX,
    /// Horizontal position of the head (nose, or the ears) in the frame, same
    /// scale as [`Signal::BodyX`]. Also moves when leaning.
    HeadX,
    /// Jump: how far both feet are above the learned floor, in body units
    /// (~0 standing, > 0.2 in a jump). Needs history, so only the [`Mapper`]
    /// can evaluate it; [`Signal::value`] returns `None`. Needs visible ankles.
    ///
    /// [`Mapper`]: crate::mapping::Mapper
    Jump,
    /// Walking by stepping in place: 1 after a step (one foot lifted and put
    /// down at the same spot), ramping to 0 about 1 s after the last one.
    /// Stateful like [`Signal::Jump`] (see `motion::FloorTracker`).
    Walk,
    /// Squat: hip height over knee height, both measured up from the ankle
    /// (~2 standing, ~1 deep squat). The straighter leg counts, so bending
    /// one leg (a step) isn't a squat. Works from the front, where the knees
    /// bend toward the camera and the 2D knee angle barely changes. Needs
    /// visible hips, knees and ankles.
    Squat,
    /// Shoulder height above the ankles, in shoulder widths (~3.5–4
    /// standing, lower when squatting). Uses the joints that stay visible in
    /// a deep squat seen from the front (hips and knees get lost there).
    /// Turning sideways narrows the shoulders and raises the value, so it can
    /// miss a squat but not invent one. [`Signal::value`] measures from the
    /// current ankles; the [`Mapper`] uses the remembered floor instead,
    /// because the ankles get lost in a deep squat too.
    ///
    /// [`Mapper`]: crate::mapping::Mapper
    ShoulderHeight,
    /// Upper-body sideways lean: shoulder center relative to hip center, in
    /// body units (+ = leaning to the person's right). Needs visible hips.
    Lean,
    /// How open a hand is, from the hand model: fingertip distance from the
    /// wrist in palm lengths (~2 open, ~1 fist), see [`Hand::openness`]. Not
    /// a pose signal: [`Signal::value`] returns `None`, the [`Mapper`]
    /// evaluates it from the detected hands.
    ///
    /// [`Hand::openness`]: crate::hand::Hand::openness
    /// [`Mapper`]: crate::mapping::Mapper
    HandOpen(Side),
    /// How bent one finger is, from the hand model's 3D landmarks: 0
    /// straight .. 1 fully bent, see [`Hand::finger_curls`]. For VR triggers.
    /// Like [`Signal::HandOpen`], evaluated by the [`Mapper`].
    ///
    /// [`Hand::finger_curls`]: crate::hand::Hand::finger_curls
    /// [`Mapper`]: crate::mapping::Mapper
    FingerCurl(Finger, Side),
    /// How closed the grip is: mean curl of middle, ring and little finger,
    /// 0..1. For VR grip. Evaluated by the [`Mapper`].
    ///
    /// [`Mapper`]: crate::mapping::Mapper
    GripCurl(Side),
}

impl Signal {
    /// Every signal, in the order pickers list them.
    pub fn all() -> Vec<Signal> {
        use AngleKind::*;
        let mut all = Vec::new();
        for side in [Side::Left, Side::Right] {
            for kind in [Shoulder, Elbow, Hip, Knee] {
                all.push(Self::Angle(kind, side));
            }
        }
        all.push(Self::KneesAngle);
        for side in [Side::Left, Side::Right] {
            all.extend([
                Self::HandHeight(side),
                Self::ArmOut(side),
                Self::ArmRaise(side),
                Self::HandOpen(side),
                Self::GripCurl(side),
            ]);
            all.extend(Finger::ALL.map(|f| Self::FingerCurl(f, side)));
        }
        all.extend([
            Self::BothArmsRaised,
            Self::ArmsCrossed,
            Self::BodyX,
            Self::HeadX,
            Self::Jump,
            Self::Walk,
            Self::Squat,
            Self::ShoulderHeight,
            Self::Lean,
        ]);
        all
    }

    /// Stable name in profile files, e.g. `arm_raise.right`.
    pub fn key(self) -> String {
        let side = |s: Side| match s {
            Side::Left => "left",
            Side::Right => "right",
        };
        match self {
            Self::Angle(kind, s) => {
                let kind = match kind {
                    AngleKind::Shoulder => "shoulder",
                    AngleKind::Elbow => "elbow",
                    AngleKind::Hip => "hip",
                    AngleKind::Knee => "knee",
                };
                format!("angle.{kind}.{}", side(s))
            }
            Self::KneesAngle => "knees_angle".into(),
            Self::HandHeight(s) => format!("hand_height.{}", side(s)),
            Self::ArmOut(s) => format!("arm_out.{}", side(s)),
            Self::ArmRaise(s) => format!("arm_raise.{}", side(s)),
            Self::HandOpen(s) => format!("hand_open.{}", side(s)),
            Self::FingerCurl(f, s) => format!("finger_curl.{}.{}", f.key(), side(s)),
            Self::GripCurl(s) => format!("grip_curl.{}", side(s)),
            Self::BothArmsRaised => "both_arms_raised".into(),
            Self::ArmsCrossed => "arms_crossed".into(),
            Self::BodyX => "body_x".into(),
            Self::HeadX => "head_x".into(),
            Self::Jump => "jump".into(),
            Self::Walk => "walk".into(),
            Self::Squat => "squat".into(),
            Self::ShoulderHeight => "shoulder_height".into(),
            Self::Lean => "lean".into(),
        }
    }

    pub fn from_key(key: &str) -> Option<Signal> {
        Self::all().into_iter().find(|s| s.key() == key)
    }

    pub fn name(self) -> String {
        let side = |s: Side| match s {
            Side::Left => "left",
            Side::Right => "right",
        };
        match self {
            Self::Angle(kind, s) => format!("{} angle ({})", kind.name(), side(s)),
            Self::KneesAngle => "Knee angle (avg both)".into(),
            Self::HandHeight(s) => format!("Hand height ({})", side(s)),
            Self::ArmOut(s) => format!("Arm out ({})", side(s)),
            Self::ArmRaise(s) => format!("Arm raise ({})", side(s)),
            Self::BothArmsRaised => "Both arms raised".into(),
            Self::ArmsCrossed => "Arms crossed".into(),
            Self::BodyX => "Body position X".into(),
            Self::HeadX => "Head position X".into(),
            Self::Jump => "Jump (feet off floor)".into(),
            Self::Walk => "Walk (step in place)".into(),
            Self::Squat => "Squat (hip/knee height)".into(),
            Self::ShoulderHeight => "Shoulder height".into(),
            Self::Lean => "Lean sideways".into(),
            Self::HandOpen(s) => format!("Hand open ({})", side(s)),
            Self::FingerCurl(f, s) => format!("{} curl ({})", f.name(), side(s)),
            Self::GripCurl(s) => format!("Grip curl ({})", side(s)),
        }
    }

    /// The signals this one is built from. While a button on a combined
    /// gesture is active, buttons on its parts are muted (see `Mapper`), so
    /// raising both arms for Start doesn't also press Y and B.
    pub fn parts(self) -> &'static [Signal] {
        match self {
            Self::BothArmsRaised => &[Self::ArmRaise(Side::Left), Self::ArmRaise(Side::Right)],
            _ => &[],
        }
    }

    /// Unit suffix for display.
    pub fn unit(self) -> &'static str {
        match self {
            Self::Angle(..) | Self::KneesAngle | Self::ArmRaise(_) | Self::BothArmsRaised => "°",
            Self::ArmOut(_)
            | Self::BodyX
            | Self::HeadX
            | Self::Squat
            | Self::Walk
            | Self::FingerCurl(..)
            | Self::GripCurl(_) => "",
            Self::ShoulderHeight => " sw",
            Self::HandOpen(_) => " pl",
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
            Self::ArmOut(side) => arm_direction(pose, side).map(|(out, _)| out),
            Self::ArmRaise(side) => {
                arm_direction(pose, side).map(|(_, up)| up.clamp(-1.0, 1.0).asin().to_degrees())
            }
            Self::ArmsCrossed => {
                let wrist = |j: Joint| {
                    let k = pose.joint(j);
                    (k.score >= CROSSED_WRIST_SCORE).then_some(k)
                };
                let (lw, rw) = (wrist(Joint::LeftWrist)?, wrist(Joint::RightWrist)?);
                // A standing person in view: at the desk the hands are out of
                // frame and MoveNet guesses them together at the bottom edge,
                // which looked exactly like crossed arms (4 false presses in
                // the live log). Elbows and hips were ≥ 0.34 in every real
                // crossing, ~0.1 at the desk.
                for j in [
                    Joint::LeftElbow,
                    Joint::RightElbow,
                    Joint::LeftHip,
                    Joint::RightHip,
                ] {
                    visible(pose, j)?;
                }
                let shoulders = midpoint(pose, Joint::LeftShoulder, Joint::RightShoulder)?;
                let unit = body_unit(pose)?;
                // Image y grows downward: + = below the shoulder line.
                let at_chest = |w: Keypoint| CHEST_BAND.contains(&((w.y - shoulders.1) / unit));
                (at_chest(lw) && at_chest(rw)).then(|| (lw.x - rw.x).abs() / unit)
            }
            Self::BothArmsRaised => {
                let l = Self::ArmRaise(Side::Left).value(pose)?;
                let r = Self::ArmRaise(Side::Right).value(pose)?;
                Some(l.min(r))
            }
            Self::BodyX => {
                let (x, _) = midpoint(pose, Joint::LeftHip, Joint::RightHip)
                    .or_else(|| midpoint(pose, Joint::LeftShoulder, Joint::RightShoulder))?;
                frame_x(pose, x)
            }
            Self::HeadX => {
                let x = match visible(pose, Joint::Nose) {
                    Some(nose) => nose.x,
                    None => midpoint(pose, Joint::LeftEar, Joint::RightEar)?.0,
                };
                frame_x(pose, x)
            }
            Self::Jump | Self::Walk => None, // stateful: see `motion::FloorTracker`
            // From the hand model, see `Mapper::update`.
            Self::HandOpen(_) | Self::FingerCurl(..) | Self::GripCurl(_) => None,
            Self::ShoulderHeight => {
                let (l, r) = (
                    visible(pose, Joint::LeftShoulder)?,
                    visible(pose, Joint::RightShoulder)?,
                );
                let width = (l.x - r.x).hypot(l.y - r.y);
                let ankles = midpoint(pose, Joint::LeftAnkle, Joint::RightAnkle)?;
                (width > 1.0).then(|| (ankles.1 - (l.y + r.y) / 2.0) / width)
            }
            Self::Squat => {
                let fold = |hip, knee, ankle| {
                    let (h, k, a) = (
                        visible(pose, hip)?,
                        visible(pose, knee)?,
                        visible(pose, ankle)?,
                    );
                    let knee_height = a.y - k.y;
                    (knee_height > 1.0).then(|| (a.y - h.y) / knee_height)
                };
                let l = fold(Joint::LeftHip, Joint::LeftKnee, Joint::LeftAnkle)?;
                let r = fold(Joint::RightHip, Joint::RightKnee, Joint::RightAnkle)?;
                Some(l.max(r))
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

/// Unit direction of the arm in the torso's frame, as (outward, up).
/// Uses shoulder → wrist (the whole arm, so a bent "hand up" pose with the
/// elbow out doesn't count as "arm out"); falls back to shoulder → elbow when
/// the wrist isn't tracked confidently.
fn arm_direction(pose: &Pose, side: Side) -> Option<(f32, f32)> {
    let (shoulder, elbow, wrist) = match side {
        Side::Left => (Joint::LeftShoulder, Joint::LeftElbow, Joint::LeftWrist),
        Side::Right => (Joint::RightShoulder, Joint::RightElbow, Joint::RightWrist),
    };
    let shoulder = visible(pose, shoulder)?;
    let end = visible(pose, wrist).or_else(|| visible(pose, elbow))?;
    let (ax, ay) = (end.x - shoulder.x, end.y - shoulder.y);
    let len = ax.hypot(ay);
    if len < 1.0 {
        return None;
    }
    // Torso "down" direction; image-down if the hips aren't visible.
    let (dx, dy) = torso_down(pose).unwrap_or((0.0, 1.0));
    // Perpendicular pointing to image-right = the person's left side.
    let (px, py) = (dy, -dx);
    let sideways = (ax * px + ay * py) / len;
    let outward = match side {
        Side::Left => sideways,
        Side::Right => -sideways,
    };
    let up = -(ax * dx + ay * dy) / len;
    Some((outward, up))
}

/// Per-person calibration applied on top of the raw signals.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Calibration {
    /// Raw [`Signal::BodyX`] of the player's home position ("Set center").
    pub center_x: f32,
}

impl Calibration {
    /// Calibrated value of `signal` from its raw `value`.
    pub fn apply(self, signal: Signal, value: f32) -> f32 {
        match signal {
            Signal::BodyX | Signal::HeadX => value - self.center_x,
            _ => value,
        }
    }
}

/// Image x → -1..1 across the frame, + = image left = the person's right.
fn frame_x(pose: &Pose, x: f32) -> Option<f32> {
    let half = pose.frame_width / 2.0;
    (half > 0.0).then(|| (half - x) / half)
}

pub(crate) fn visible(pose: &Pose, j: Joint) -> Option<Keypoint> {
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

/// Unit vector from the shoulder center to the hip center.
fn torso_down(pose: &Pose) -> Option<(f32, f32)> {
    let shoulders = midpoint(pose, Joint::LeftShoulder, Joint::RightShoulder)?;
    let hips = midpoint(pose, Joint::LeftHip, Joint::RightHip)?;
    let (x, y) = (hips.0 - shoulders.0, hips.1 - shoulders.1);
    let len = x.hypot(y);
    (len > 1.0).then(|| (x / len, y / len))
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
            let (l, r) = (
                pose.joint(Joint::LeftShoulder),
                pose.joint(Joint::RightShoulder),
            );
            distance((l.x, l.y), (r.x, r.y)) * TORSO_PER_SHOULDER_WIDTH
        }
    };
    (unit > 1.0).then_some(unit)
}

impl<'de> Deserialize<'de> for Signal {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let key = String::deserialize(d)?;
        Signal::from_key(&key).ok_or_else(|| {
            let valid: Vec<String> = Signal::all().iter().map(|s| s.key()).collect();
            serde::de::Error::custom(format!(
                "unknown signal \"{key}\", valid: {}",
                valid.join(", ")
            ))
        })
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::pose::{Keypoint, NUM_JOINTS};

    /// A person facing the camera: shoulders at y=100, hips at y=200
    /// (body unit = 100 px). The person's left side is at larger x.
    pub fn standing() -> Pose {
        let mut keypoints = [Keypoint::default(); NUM_JOINTS];
        let mut set =
            |j: Joint, x: f32, y: f32| keypoints[j as usize] = Keypoint { x, y, score: 0.9 };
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
        Pose {
            keypoints,
            frame_width: 600.0,
            frame_height: 450.0,
        }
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

    pub fn set(p: &mut Pose, j: Joint, x: f32, y: f32) {
        p.keypoints[j as usize] = Keypoint { x, y, score: 0.9 };
    }

    #[test]
    fn arm_out_is_one_when_horizontal_on_both_sides() {
        let mut p = standing();
        // Hanging arms: ~0 (wrists slightly outside the shoulders in `standing`).
        assert!(Signal::ArmOut(Side::Left).value(&p).unwrap().abs() < 0.15);
        assert!(approx(
            Signal::ArmRaise(Side::Left).value(&p).map(|a| a.round()),
            -87.0
        ));
        // Arms straight out, pointing away from the body.
        set(&mut p, Joint::LeftWrist, 460.0, 100.0);
        set(&mut p, Joint::RightWrist, 140.0, 100.0);
        assert!(approx(Signal::ArmOut(Side::Left).value(&p), 1.0));
        assert!(approx(Signal::ArmOut(Side::Right).value(&p), 1.0));
        assert!(approx(Signal::ArmRaise(Side::Right).value(&p), 0.0));
        // Pointing across the body: negative.
        set(&mut p, Joint::RightWrist, 380.0, 100.0);
        assert!(approx(Signal::ArmOut(Side::Right).value(&p), -1.0));
    }

    #[test]
    fn arm_out_ignores_foreshortening_from_body_rotation() {
        let mut p = standing();
        // A horizontal arm that looks only half as long (body turned).
        set(&mut p, Joint::LeftWrist, 400.0, 100.0);
        assert!(approx(Signal::ArmOut(Side::Left).value(&p), 1.0));
        // Raised straight up: ~0, so it can't be confused with "arm out".
        set(&mut p, Joint::LeftWrist, 340.0, -20.0);
        assert!(approx(Signal::ArmOut(Side::Left).value(&p), 0.0));
        assert!(approx(Signal::ArmRaise(Side::Left).value(&p), 90.0));
    }

    #[test]
    fn bent_hand_up_with_elbow_out_is_raise_not_out() {
        let mut p = standing();
        // Upper arm horizontal, forearm vertical: the classic "raise hand".
        set(&mut p, Joint::LeftElbow, 400.0, 100.0);
        set(&mut p, Joint::LeftWrist, 400.0, 20.0);
        let out = Signal::ArmOut(Side::Left).value(&p).unwrap();
        let raise = Signal::ArmRaise(Side::Left).value(&p).unwrap();
        assert!(out < 0.75 && raise > 45.0, "out {out}, raise {raise}");
        // Wrist lost: falls back to the elbow direction.
        p.keypoints[Joint::LeftWrist as usize].score = 0.0;
        assert!(approx(Signal::ArmOut(Side::Left).value(&p), 1.0));
    }

    #[test]
    fn arms_crossed_is_a_small_wrist_gap_at_chest_height() {
        let mut p = standing();
        // Arms hanging: wrists at hip height, outside the chest band.
        assert_eq!(Signal::ArmsCrossed.value(&p), None);
        // Forearms crossed at the chest: wrists close together, low scores.
        set(&mut p, Joint::LeftElbow, 360.0, 160.0);
        set(&mut p, Joint::RightElbow, 240.0, 160.0);
        set(&mut p, Joint::LeftWrist, 308.0, 130.0);
        set(&mut p, Joint::RightWrist, 292.0, 130.0);
        p.keypoints[Joint::LeftWrist as usize].score = 0.25;
        let gap = Signal::ArmsCrossed.value(&p).unwrap();
        assert!((gap - 0.16).abs() < 1e-4, "gap {gap}");
        // Sitting close to the camera: hips (and an elbow) not visible.
        let mut desk = p.clone();
        desk.keypoints[Joint::RightHip as usize].score = 0.07;
        assert_eq!(Signal::ArmsCrossed.value(&desk), None);
        // Hands together low in front of the belly: not at the chest.
        set(&mut p, Joint::LeftWrist, 308.0, 185.0);
        set(&mut p, Joint::RightWrist, 292.0, 185.0);
        assert_eq!(Signal::ArmsCrossed.value(&p), None);
    }

    #[test]
    fn both_arms_raised_needs_both_arms_up() {
        let mut p = standing();
        // Right arm straight up.
        set(&mut p, Joint::RightElbow, 260.0, 50.0);
        set(&mut p, Joint::RightWrist, 260.0, 0.0);
        let one = Signal::BothArmsRaised.value(&p).unwrap();
        assert!(one < -45.0, "one arm up: {one}");
        set(&mut p, Joint::LeftElbow, 340.0, 50.0);
        set(&mut p, Joint::LeftWrist, 340.0, 0.0);
        let both = Signal::BothArmsRaised.value(&p).unwrap();
        assert!(both > 80.0, "both arms up: {both}");
    }

    #[test]
    fn calibration_shifts_only_positions() {
        let cal = Calibration { center_x: 0.3 };
        assert!((cal.apply(Signal::BodyX, 0.5) - 0.2).abs() < 1e-6);
        assert_eq!(cal.apply(Signal::Lean, 0.5), 0.5);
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
    fn position_is_centered_and_positive_toward_the_persons_right() {
        let mut p = standing();
        // `standing` is centered in a 600 px frame; no head joints set.
        assert!(approx(Signal::BodyX.value(&p), 0.0));
        assert_eq!(Signal::HeadX.value(&p), None);
        // Step 150 px toward image left = the person's right.
        for kp in &mut p.keypoints {
            kp.x -= 150.0;
        }
        assert!(approx(Signal::BodyX.value(&p), 0.5));
        // Hips hidden: falls back to the shoulders.
        p.keypoints[Joint::LeftHip as usize].score = 0.0;
        assert!(approx(Signal::BodyX.value(&p), 0.5));
        p.keypoints[Joint::Nose as usize] = Keypoint {
            x: 0.0,
            y: 50.0,
            score: 0.9,
        };
        assert!(approx(Signal::HeadX.value(&p), 1.0));
    }

    #[test]
    fn shoulder_height_is_in_shoulder_widths() {
        let mut p = standing(); // shoulders 80 px wide, 300 px above the ankles
        assert!(approx(Signal::ShoulderHeight.value(&p), 3.75));
        for j in [Joint::LeftShoulder, Joint::RightShoulder] {
            p.keypoints[j as usize].y += 120.0; // squat
        }
        assert!(approx(Signal::ShoulderHeight.value(&p), 2.25));
    }

    #[test]
    fn squat_compares_hip_to_knee_height() {
        let mut p = standing(); // hips 200, knees 100 above the ankles
        assert!(approx(Signal::Squat.value(&p), 2.0));
        // Deep squat seen from the front: hips drop to near knee height.
        for j in [Joint::LeftHip, Joint::RightHip] {
            p.keypoints[j as usize].y = 290.0;
        }
        assert!(approx(Signal::Squat.value(&p), 1.1));
        // One leg bent (a step): the straight leg still reads standing.
        let mut p = standing();
        p.keypoints[Joint::LeftKnee as usize].y = 260.0;
        p.keypoints[Joint::LeftAnkle as usize].y = 330.0;
        assert!(Signal::Squat.value(&p).unwrap() >= 2.0);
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
