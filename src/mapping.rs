//! Input mapping: body signals → abstract controller controls.
//!
//! A [`Binding`] reads one [`Signal`] and turns it into a button (on/off with
//! hysteresis) or an axis (analog, with range and dead zone) for a [`Target`]
//! control. Bindings are plain data, loaded from profile files (see
//! `profile.rs`) or [`default_bindings`].
//!
//! Safety rule: when a signal is unavailable (joints not visible) for longer
//! than [`DROPOUT_GRACE`], its buttons are released and its axes return to
//! neutral, so a game never sees a stuck input. Shorter dropouts (a single
//! low-confidence frame) hold the last output to avoid flicker.

use serde::Deserialize;

use crate::angles::Side;
use crate::hand::{Finger, Hand};
use crate::motion::FloorTracker;
use crate::pose::Pose;
use crate::signals::{Calibration, Signal};

/// How long a control keeps its last output while its signal is missing.
pub const DROPOUT_GRACE: f32 = 0.25;
/// While a jump is detected and this long after it (s), all other controls
/// are released: a jump swings the arms and landing is a short squat, which
/// would otherwise fire other buttons (user request, live log 2026-12-20).
pub const JUMP_LOCK: f32 = 0.4;
/// While a step is detected (body position axis active) and this long after
/// it (s), lean is muted: stepping sideways tilts the upper body, which fired
/// the lean stick on every step (live log 2026-12-20; 0.3 s was too short).
pub const STEP_LOCK: f32 = 0.8;

/// Controls of the virtual Xbox-style gamepad and of the two virtual VR
/// (Valve Index) controllers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    A,
    B,
    X,
    Y,
    LeftBumper,
    RightBumper,
    Start,
    Select,
    DPadUp,
    DPadDown,
    DPadLeft,
    DPadRight,
    /// Stick axes, -1..1 (+ = right / up).
    LeftStickX,
    LeftStickY,
    RightStickX,
    RightStickY,
    /// Triggers, 0..1.
    LeftTrigger,
    RightTrigger,
    /// VR controller trigger and grip, 0..1.
    VrTrigger(Side),
    VrGrip(Side),
    /// VR controller buttons.
    VrA(Side),
    VrB(Side),
    VrSystem(Side),
    VrStickClick(Side),
    /// VR controller thumbstick, -1..1 (+ = right / forward).
    VrStickX(Side),
    VrStickY(Side),
}

impl Target {
    pub const ALL: [Target; 34] = [
        Self::A,
        Self::B,
        Self::X,
        Self::Y,
        Self::LeftBumper,
        Self::RightBumper,
        Self::Start,
        Self::Select,
        Self::DPadUp,
        Self::DPadDown,
        Self::DPadLeft,
        Self::DPadRight,
        Self::LeftStickX,
        Self::LeftStickY,
        Self::RightStickX,
        Self::RightStickY,
        Self::LeftTrigger,
        Self::RightTrigger,
        Self::VrTrigger(Side::Left),
        Self::VrGrip(Side::Left),
        Self::VrA(Side::Left),
        Self::VrB(Side::Left),
        Self::VrSystem(Side::Left),
        Self::VrStickX(Side::Left),
        Self::VrStickY(Side::Left),
        Self::VrStickClick(Side::Left),
        Self::VrTrigger(Side::Right),
        Self::VrGrip(Side::Right),
        Self::VrA(Side::Right),
        Self::VrB(Side::Right),
        Self::VrSystem(Side::Right),
        Self::VrStickX(Side::Right),
        Self::VrStickY(Side::Right),
        Self::VrStickClick(Side::Right),
    ];

    /// Whether this is a VR controller input (else a gamepad control).
    pub fn is_vr(self) -> bool {
        matches!(
            self,
            Self::VrTrigger(_)
                | Self::VrGrip(_)
                | Self::VrA(_)
                | Self::VrB(_)
                | Self::VrSystem(_)
                | Self::VrStickClick(_)
                | Self::VrStickX(_)
                | Self::VrStickY(_)
        )
    }

    /// Stable name in profile files.
    pub fn key(self) -> &'static str {
        match self {
            Self::A => "a",
            Self::B => "b",
            Self::X => "x",
            Self::Y => "y",
            Self::LeftBumper => "lb",
            Self::RightBumper => "rb",
            Self::Start => "start",
            Self::Select => "back",
            Self::DPadUp => "dpad_up",
            Self::DPadDown => "dpad_down",
            Self::DPadLeft => "dpad_left",
            Self::DPadRight => "dpad_right",
            Self::LeftStickX => "left_stick_x",
            Self::LeftStickY => "left_stick_y",
            Self::RightStickX => "right_stick_x",
            Self::RightStickY => "right_stick_y",
            Self::LeftTrigger => "lt",
            Self::RightTrigger => "rt",
            Self::VrTrigger(Side::Left) => "vr.left.trigger",
            Self::VrGrip(Side::Left) => "vr.left.grip",
            Self::VrA(Side::Left) => "vr.left.a",
            Self::VrB(Side::Left) => "vr.left.b",
            Self::VrSystem(Side::Left) => "vr.left.system",
            Self::VrStickX(Side::Left) => "vr.left.stick_x",
            Self::VrStickY(Side::Left) => "vr.left.stick_y",
            Self::VrStickClick(Side::Left) => "vr.left.stick_click",
            Self::VrTrigger(Side::Right) => "vr.right.trigger",
            Self::VrGrip(Side::Right) => "vr.right.grip",
            Self::VrA(Side::Right) => "vr.right.a",
            Self::VrB(Side::Right) => "vr.right.b",
            Self::VrSystem(Side::Right) => "vr.right.system",
            Self::VrStickX(Side::Right) => "vr.right.stick_x",
            Self::VrStickY(Side::Right) => "vr.right.stick_y",
            Self::VrStickClick(Side::Right) => "vr.right.stick_click",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::A => "A",
            Self::B => "B",
            Self::X => "X",
            Self::Y => "Y",
            Self::LeftBumper => "LB",
            Self::RightBumper => "RB",
            Self::Start => "Start",
            Self::Select => "Back", // Xbox name; BTN_SELECT, Godot button 4
            Self::DPadUp => "D-pad ↑",
            Self::DPadDown => "D-pad ↓",
            Self::DPadLeft => "D-pad ←",
            Self::DPadRight => "D-pad →",
            Self::LeftStickX => "Left stick X",
            Self::LeftStickY => "Left stick Y",
            Self::RightStickX => "Right stick X",
            Self::RightStickY => "Right stick Y",
            Self::LeftTrigger => "LT",
            Self::RightTrigger => "RT",
            Self::VrTrigger(Side::Left) => "VR L trigger",
            Self::VrGrip(Side::Left) => "VR L grip",
            Self::VrA(Side::Left) => "VR L A",
            Self::VrB(Side::Left) => "VR L B",
            Self::VrSystem(Side::Left) => "VR L system",
            Self::VrStickX(Side::Left) => "VR L stick X",
            Self::VrStickY(Side::Left) => "VR L stick Y",
            Self::VrStickClick(Side::Left) => "VR L stick click",
            Self::VrTrigger(Side::Right) => "VR R trigger",
            Self::VrGrip(Side::Right) => "VR R grip",
            Self::VrA(Side::Right) => "VR R A",
            Self::VrB(Side::Right) => "VR R B",
            Self::VrSystem(Side::Right) => "VR R system",
            Self::VrStickX(Side::Right) => "VR R stick X",
            Self::VrStickY(Side::Right) => "VR R stick Y",
            Self::VrStickClick(Side::Right) => "VR R stick click",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum ControlKind {
    /// Pressed when the signal crosses `on`, released when it crosses back
    /// past `off`. If `on > off` the button triggers on high values, if
    /// `on < off` on low values (e.g. a bending angle). The gap between
    /// the two prevents flicker. With `hold > 0` (seconds) the condition must
    /// stay true that long before the button presses: for deliberate
    /// gestures like Start that must never fire by accident.
    Button {
        on: f32,
        off: f32,
        #[serde(default)]
        hold: f32,
    },
    /// Maps signal `from..=to` linearly to the output range (`to < from` is
    /// allowed and inverts the direction). Bipolar axes output -1..1 (center
    /// at the middle of the range), others 0..1. Output magnitudes below
    /// `deadzone` become 0.
    ///
    /// `recenter` (seconds, 0 = off) makes the axis react to *changes*: the
    /// neutral point follows the signal with this time constant, so a step
    /// deflects the axis briefly and it then returns to center while the
    /// person stays put. The range is then relative to that moving neutral.
    Axis {
        from: f32,
        to: f32,
        #[serde(default)]
        bipolar: bool,
        #[serde(default)]
        deadzone: f32,
        #[serde(default)]
        recenter: f32,
    },
}

impl<'de> Deserialize<'de> for Target {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let key = String::deserialize(d)?;
        Target::ALL
            .into_iter()
            .find(|t| t.key() == key)
            .ok_or_else(|| {
                let valid: Vec<&str> = Target::ALL.iter().map(|t| t.key()).collect();
                serde::de::Error::custom(format!(
                    "unknown target \"{key}\", valid: {}",
                    valid.join(", ")
                ))
            })
    }
}

/// One mapping. In a profile file:
/// `signal = "arm_raise.right"`, `target = "y"` and either
/// `button = { on = 60, off = 45, hold = 0.2 }` or
/// `axis = { from = -0.2, to = 0.2, bipolar = true, deadzone = 0.25, recenter = 0.8 }`.
#[derive(Clone, Debug, PartialEq, Deserialize)]
pub struct Binding {
    pub signal: Signal,
    #[serde(flatten)]
    pub kind: ControlKind,
    pub target: Target,
}

/// Live state of one binding, for outputs and the UI.
#[derive(Clone, Copy, Debug, Default)]
pub struct ControlState {
    /// The raw signal value, if available.
    pub signal: Option<f32>,
    /// Button: 0 or 1. Axis: -1..1 or 0..1.
    pub output: f32,
}

/// Hold time of Y/B (one arm raised). Raising both arms for Start, the
/// first arm is up ~0.13 s before the second (log 2026-12-20); the hold keeps
/// Y/B from flashing then. It also filters brief arm-raise glitches.
const ARM_RAISE_HOLD: f32 = 0.2;

/// The default mapping. Values are first guesses, to be tuned/calibrated.
pub fn default_bindings() -> Vec<Binding> {
    use ControlKind::*;
    vec![
        // Arm raise vs. arm out: with these thresholds both can't be active
        // at once (above 45° elevation ArmOut is below 0.71 < 0.75).
        Binding {
            signal: Signal::ArmRaise(Side::Right),
            kind: Button {
                on: 60.0,
                off: 45.0,
                hold: ARM_RAISE_HOLD,
            },
            target: Target::Y,
        },
        Binding {
            signal: Signal::ArmRaise(Side::Left),
            kind: Button {
                on: 60.0,
                off: 45.0,
                hold: ARM_RAISE_HOLD,
            },
            target: Target::B,
        },
        Binding {
            signal: Signal::ArmOut(Side::Right),
            kind: Button {
                on: 0.9,
                off: 0.75,
                hold: 0.0,
            },
            target: Target::RightBumper,
        },
        Binding {
            signal: Signal::ArmOut(Side::Left),
            kind: Button {
                on: 0.9,
                off: 0.75,
                hold: 0.0,
            },
            target: Target::LeftBumper,
        },
        // Jump on A, the usual jump button. Both feet must leave the floor.
        Binding {
            signal: Signal::Jump,
            // Shoulder rise in body units while both feet are off the floor.
            // Provisional, to be checked against logged jumps.
            kind: Button {
                on: 0.25,
                off: 0.12,
                hold: 0.0,
            },
            target: Target::A,
        },
        // Squat = shoulders drop toward the feet. From the front, the 2D knee
        // angle barely changes and hips/knees get lost in a deep squat
        // (live tests 2026-12-20). Measured: standing 3.3–3.6, half squat
        // ≤ 3.0, deep squat 2.1–2.4.
        Binding {
            signal: Signal::ShoulderHeight,
            kind: Button {
                on: 3.1,
                off: 3.25,
                hold: 0.0,
            },
            target: Target::X,
        },
        Binding {
            signal: Signal::BodyX,
            kind: Axis {
                from: -0.2,
                to: 0.2,
                bipolar: true,
                deadzone: 0.25,
                // A step pushes the stick for ~1 s; standing still = neutral.
                recenter: 0.8,
            },
            target: Target::LeftStickX,
        },
        Binding {
            signal: Signal::Lean,
            kind: Axis {
                from: -0.25,
                to: 0.25,
                bipolar: true,
                deadzone: 0.2,
                recenter: 0.0,
            },
            target: Target::RightStickX,
        },
        // Start: both arms up, held for 1 s. Needed to restart games (the
        // Godot test demo waits at game over for Start). The hold keeps it
        // from firing during play. It mutes Y and B (see `Signal::parts`).
        Binding {
            signal: Signal::BothArmsRaised,
            kind: Button {
                on: 60.0,
                off: 45.0,
                hold: 1.0,
            },
            target: Target::Start,
        },
        // Back: forearms crossed in front of the chest, held for 1 s (user
        // choice). Measured as a small wrist gap at chest height.
        Binding {
            signal: Signal::ArmsCrossed,
            kind: Button {
                on: 0.3,
                off: 0.45,
                hold: 1.0,
            },
            target: Target::Select,
        },
        // Closing a hand pulls its trigger, analog: half-closed = half
        // pressed (a grip for VR later). Logged 2026-12-20: fist 0.7–1.0,
        // open 1.7–2.4, but open hands dip to 1.5–1.7 at times; 1.6 plus the
        // dead zone keeps those at 0. (Elbow bend was tried first and fired
        // during every arm gesture.)
        Binding {
            signal: Signal::HandOpen(Side::Right),
            kind: Axis {
                from: 1.6,
                to: 1.0,
                bipolar: false,
                deadzone: 0.1,
                recenter: 0.0,
            },
            target: Target::RightTrigger,
        },
        Binding {
            signal: Signal::HandOpen(Side::Left),
            kind: Axis {
                from: 1.6,
                to: 1.0,
                bipolar: false,
                deadzone: 0.1,
                recenter: 0.0,
            },
            target: Target::LeftTrigger,
        },
    ]
}

/// The built-in VR mapping: the virtual Index controllers' trigger and grip
/// follow the fingers, like on real Index controllers (bending the index
/// finger pulls the trigger, closing the other fingers grips). Thresholds
/// from the log of 2026-12-21: open hand ~0.1, relaxed hanging hand
/// 0.15–0.5 (must not pull, now relaxed by [`relax_hanging`]), fist
/// 0.95–1.0. Log of 2026-12-30, other fingers closed: index stretched
/// 0.2–0.35, a normal trigger pull only 0.65–0.75, so the trigger is full
/// (and clicks, at 0.9 in the driver) from 0.65.
pub fn vr_bindings() -> Vec<Binding> {
    let axis = |from: f32, to: f32| ControlKind::Axis {
        from,
        to,
        bipolar: false,
        deadzone: 0.05,
        recenter: 0.0,
    };
    let mut out = Vec::new();
    for side in [Side::Left, Side::Right] {
        out.push(Binding {
            signal: Signal::FingerCurl(Finger::Index, side),
            kind: axis(0.4, 0.65),
            target: Target::VrTrigger(side),
        });
        out.push(Binding {
            signal: Signal::GripCurl(side),
            kind: axis(0.4, 0.85),
            target: Target::VrGrip(side),
        });
    }
    // Moving (user choices 2026-12-21): step in place to walk forward, step
    // sideways to strafe (like the gamepad preset's BodyX: a step pushes
    // the stick for ~1 s).
    out.push(Binding {
        signal: Signal::Walk,
        kind: axis(0.0, 1.0),
        target: Target::VrStickY(Side::Left),
    });
    out.push(Binding {
        signal: Signal::BodyX,
        kind: ControlKind::Axis {
            from: -0.2,
            to: 0.2,
            bipolar: true,
            deadzone: 0.25,
            recenter: 0.8,
        },
        target: Target::VrStickX(Side::Left),
    });
    out
}

/// The hand on `side`, if the hand model found it this frame.
fn found_hand(hands: &[Hand], side: Side) -> Option<&Hand> {
    hands.iter().find(|h| h.side == side && h.found())
}

/// Wrist height (body units below the shoulder, see [`Signal::HandHeight`])
/// under which a hand counts as hanging. Hanging hands read -0.8 to -1.1 in
/// the log of 2026-12-21, raised hands about 0.
const HANGING_HAND_HEIGHT: f32 = -0.7;

/// A curl of 0 (open hand) while the hand hangs at the side. The camera sees
/// a hanging hand small and tilted, and the hand model then reports curls of
/// 0.3-0.8 that pulled the VR trigger and grip.
fn relax_hanging(pose: Option<&Pose>, side: Side, curl: f32) -> f32 {
    let hanging = pose
        .and_then(|p| Signal::HandHeight(side).value(p))
        .is_some_and(|h| h < HANGING_HAND_HEIGHT);
    if hanging { 0.0 } else { curl }
}

/// Evaluates bindings frame by frame, keeping button state for hysteresis.
pub struct Mapper {
    pub bindings: Vec<Binding>,
    states: Vec<ControlState>,
    /// Seconds each binding's signal has been missing.
    missing_for: Vec<f32>,
    /// Moving neutral point of each recentering axis.
    neutral: Vec<Option<f32>>,
    /// Per button: how long its condition has been true (`None` = false).
    /// Separate from the output because of the hold time.
    active_for: Vec<Option<f32>>,
    /// Per button: muted by an active combined gesture (see `Signal::parts`)
    /// until its own condition ends.
    muted: Vec<bool>,
    floor: FloorTracker,
    /// Remaining jump-lock time (s), see [`JUMP_LOCK`].
    jump_lock: f32,
    /// Remaining step-lock time (s), see [`STEP_LOCK`].
    step_lock: f32,
}

impl Mapper {
    pub fn new(bindings: Vec<Binding>) -> Self {
        let states = vec![ControlState::default(); bindings.len()];
        let missing_for = vec![0.0; bindings.len()];
        let neutral = vec![None; bindings.len()];
        let active_for = vec![None; bindings.len()];
        Self {
            muted: vec![false; bindings.len()],
            active_for,
            bindings,
            states,
            missing_for,
            neutral,
            floor: FloorTracker::default(),
            jump_lock: 0.0,
            step_lock: 0.0,
        }
    }

    /// Replaces the mapping while running (profile switch, editor). The
    /// learned floor and the locks stay. Per-binding state (held buttons,
    /// hold timers, recentering) stays when every binding keeps its signal,
    /// so dragging a threshold doesn't restart a hold. Returns whether the
    /// list of signals or targets changed (the signal log's columns).
    pub fn set_bindings(&mut self, bindings: Vec<Binding>) -> bool {
        let same_signals = bindings.len() == self.bindings.len()
            && bindings
                .iter()
                .zip(&self.bindings)
                .all(|(a, b)| a.signal == b.signal);
        let same_columns = same_signals
            && bindings
                .iter()
                .zip(&self.bindings)
                .all(|(a, b)| a.target == b.target);
        if !same_signals {
            let n = bindings.len();
            self.states = vec![ControlState::default(); n];
            self.missing_for = vec![0.0; n];
            self.neutral = vec![None; n];
            self.active_for = vec![None; n];
            self.muted = vec![false; n];
        }
        self.bindings = bindings;
        !same_columns
    }

    /// The floor/jump tracker, for debug logging.
    pub fn floor(&self) -> &FloorTracker {
        &self.floor
    }

    /// Updates all controls from `pose` (`None` = nobody detected) and the
    /// hand model results. `dt` is the time since the previous update in seconds.
    pub fn update(
        &mut self,
        pose: Option<&Pose>,
        hands: &[Hand],
        dt: f32,
        cal: Calibration,
    ) -> &[ControlState] {
        self.floor.update(pose, dt);
        let floor = &self.floor;
        let iter = self
            .bindings
            .iter()
            .zip(&mut self.states)
            .zip(&mut self.missing_for)
            .zip(&mut self.neutral)
            .zip(&mut self.active_for);
        for ((((binding, state), missing_for), neutral), active_for) in iter {
            let signal = match binding.signal {
                Signal::HandOpen(side) => found_hand(hands, side).and_then(Hand::openness),
                Signal::FingerCurl(finger, side) => found_hand(hands, side)
                    .map(|h| relax_hanging(pose, side, h.finger_curls()[finger as usize])),
                Signal::GripCurl(side) => {
                    found_hand(hands, side).map(|h| relax_hanging(pose, side, h.grip_curl()))
                }
                s => pose.and_then(|p| match s {
                    Signal::Jump => floor.jump(p),
                    Signal::Walk => floor.walk(p),
                    Signal::ShoulderHeight => floor.shoulder_height(p),
                    s => s.value(p),
                }),
            }
            .map(|v| cal.apply(binding.signal, v));
            if signal.is_some() {
                *missing_for = 0.0;
            } else {
                *missing_for += dt;
                if *missing_for > DROPOUT_GRACE {
                    *neutral = None; // re-learn where the person is
                    *active_for = None; // a hold starts over
                }
            }
            let output = match signal {
                // Brief dropout: hold the last output.
                None if *missing_for <= DROPOUT_GRACE => state.output,
                None => 0.0, // release / neutral
                Some(v) => match binding.kind {
                    ControlKind::Button { on, off, hold } => {
                        let was = active_for.is_some();
                        let active = if on >= off {
                            if was { v > off } else { v >= on }
                        } else if was {
                            v < off
                        } else {
                            v <= on
                        };
                        *active_for = active.then(|| active_for.map_or(0.0, |t| t + dt));
                        if active_for.is_some_and(|t| t >= hold) {
                            1.0
                        } else {
                            0.0
                        }
                    }
                    ControlKind::Axis {
                        from,
                        to,
                        bipolar,
                        deadzone,
                        recenter,
                    } => {
                        let v = if recenter > 0.0 {
                            let n = neutral.get_or_insert(v);
                            *n += (v - *n) * (1.0 - (-dt / recenter).exp());
                            v - *n
                        } else {
                            v
                        };
                        axis(v, from, to, bipolar, deadzone)
                    }
                },
            };
            *state = ControlState { signal, output };
        }

        // A combined gesture mutes the buttons on its parts while its
        // condition is true (before its hold ends, so Y/B go off as soon as
        // both arms are up). The mute lasts until the part's own condition
        // ends: lowering the arms one by one must not press Y/B again.
        for (muted, active) in self.muted.iter_mut().zip(&self.active_for) {
            *muted &= active.is_some();
        }
        for (b, active) in self.bindings.iter().zip(&self.active_for) {
            let parts = b.signal.parts();
            if active.is_none() || parts.is_empty() {
                continue;
            }
            for (part, muted) in self.bindings.iter().zip(&mut self.muted) {
                *muted |= parts.contains(&part.signal);
            }
        }
        for (s, muted) in self.states.iter_mut().zip(&self.muted) {
            if *muted {
                s.output = 0.0;
            }
        }

        let jumping = self
            .bindings
            .iter()
            .zip(&self.states)
            .any(|(b, s)| b.signal == Signal::Jump && s.output > 0.5);
        self.jump_lock = if jumping {
            JUMP_LOCK
        } else {
            (self.jump_lock - dt).max(0.0)
        };
        if self.jump_lock > 0.0 {
            for (b, s) in self.bindings.iter().zip(&mut self.states) {
                if b.signal != Signal::Jump {
                    s.output = 0.0;
                }
            }
        }

        let stepping = self
            .bindings
            .iter()
            .zip(&self.states)
            .any(|(b, s)| b.signal == Signal::BodyX && s.output != 0.0);
        self.step_lock = if stepping {
            STEP_LOCK
        } else {
            (self.step_lock - dt).max(0.0)
        };
        if self.step_lock > 0.0 {
            for (b, s) in self.bindings.iter().zip(&mut self.states) {
                if b.signal == Signal::Lean {
                    s.output = 0.0;
                }
            }
        }
        &self.states
    }
}

fn axis(v: f32, from: f32, to: f32, bipolar: bool, deadzone: f32) -> f32 {
    if from == to {
        return 0.0;
    }
    let t = ((v - from) / (to - from)).clamp(0.0, 1.0);
    let out = if bipolar { t * 2.0 - 1.0 } else { t };
    if out.abs() < deadzone {
        0.0
    } else {
        // Rescale so the output starts at 0 right after the dead zone.
        out.signum() * (out.abs() - deadzone) / (1.0 - deadzone)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pose::Joint;
    use crate::signals::tests::{set, standing};

    fn button(on: f32, off: f32) -> Mapper {
        Mapper::new(vec![Binding {
            signal: Signal::HandHeight(Side::Right),
            kind: ControlKind::Button { on, off, hold: 0.0 },
            target: Target::A,
        }])
    }

    #[test]
    fn a_hanging_hand_does_not_curl() {
        let hanging = with_hand_height(-1.0);
        let raised = with_hand_height(0.0);
        assert_eq!(relax_hanging(Some(&hanging), Side::Right, 0.7), 0.0);
        assert_eq!(relax_hanging(Some(&raised), Side::Right, 0.7), 0.7);
        // Without a body pose the curl is passed through.
        assert_eq!(relax_hanging(None, Side::Right, 0.7), 0.7);
    }

    fn with_hand_height(h: f32) -> Pose {
        let mut p = standing();
        // Body unit is 100 px, right shoulder at y = 100.
        p.keypoints[Joint::RightWrist as usize].y = 100.0 - h * 100.0;
        p
    }

    const DT: f32 = 1.0 / 30.0;

    fn run(m: &mut Mapper, heights: &[f32]) -> Vec<f32> {
        heights
            .iter()
            .map(|&h| {
                m.update(Some(&with_hand_height(h)), &[], DT, Calibration::default())[0].output
            })
            .collect()
    }

    #[test]
    fn button_hysteresis_high_direction() {
        let mut m = button(0.4, 0.25);
        // Hovering between off and on must not toggle.
        assert_eq!(
            run(&mut m, &[0.0, 0.3, 0.45, 0.3, 0.26, 0.2, 0.3]),
            [0.0, 0.0, 1.0, 1.0, 1.0, 0.0, 0.0]
        );
    }

    #[test]
    fn button_hysteresis_low_direction() {
        // on < off: press on low values.
        let mut m = button(-0.5, -0.3);
        assert_eq!(
            run(&mut m, &[0.0, -0.4, -0.6, -0.4, -0.2]),
            [0.0, 0.0, 1.0, 1.0, 0.0]
        );
    }

    #[test]
    fn held_button_presses_only_after_the_hold_time() {
        let mut m = Mapper::new(vec![Binding {
            signal: Signal::HandHeight(Side::Right),
            kind: ControlKind::Button {
                on: 0.5,
                off: 0.3,
                hold: 1.0,
            },
            target: Target::Start,
        }]);
        let mut run = |h: f32, secs: f32| {
            let mut out = 0.0;
            for _ in 0..(secs / DT).round() as usize {
                out =
                    m.update(Some(&with_hand_height(h)), &[], DT, Calibration::default())[0].output;
            }
            out
        };
        assert_eq!(run(0.6, 0.5), 0.0, "not yet held long enough");
        // Dipping between off and on keeps the hold running (hysteresis).
        assert_eq!(run(0.4, 0.3), 0.0);
        assert_eq!(run(0.6, 0.3), 1.0, "held 1.1 s in total");
        assert_eq!(run(0.2, 0.1), 0.0, "released below off");
        assert_eq!(run(0.6, 0.5), 0.0, "a new hold starts over");
    }

    /// Default bindings over a sequence of (right arm up, left arm up, secs);
    /// returns which of Y, B, Start were ever pressed in each phase.
    fn arms_sequence(phases: &[(bool, bool, f32)]) -> Vec<[bool; 3]> {
        let mut m = Mapper::new(default_bindings());
        let out = |m: &Mapper, t: Target| {
            let i = m.bindings.iter().position(|b| b.target == t).unwrap();
            m.states[i].output > 0.5
        };
        phases
            .iter()
            .map(|&(right, left, secs)| {
                let mut p = standing();
                if right {
                    set(&mut p, Joint::RightElbow, 260.0, 50.0);
                    set(&mut p, Joint::RightWrist, 260.0, 0.0);
                }
                if left {
                    set(&mut p, Joint::LeftElbow, 340.0, 50.0);
                    set(&mut p, Joint::LeftWrist, 340.0, 0.0);
                }
                let mut seen = [false; 3];
                for _ in 0..(secs / DT).round() as usize {
                    m.update(Some(&p), &[], DT, Calibration::default());
                    for (k, t) in [Target::Y, Target::B, Target::Start]
                        .into_iter()
                        .enumerate()
                    {
                        seen[k] |= out(&m, t);
                    }
                }
                seen
            })
            .collect()
    }

    #[test]
    fn one_arm_raised_presses_after_the_short_hold() {
        let seen = arms_sequence(&[(true, false, 0.1), (true, false, 0.2)]);
        assert_eq!(seen, [[false; 3], [true, false, false]]);
    }

    #[test]
    fn start_gesture_mutes_y_and_b_up_and_down() {
        let seen = arms_sequence(&[
            (false, false, 0.5),
            (true, false, 0.13), // right arm first, shorter than the hold
            (true, true, 1.5),   // both up: Start after 1 s, no Y/B
            (true, false, 0.5),  // lowering the left arm first: Y stays muted
            (false, false, 0.5),
            (true, false, 0.5), // a new one-arm raise presses Y again
        ]);
        assert_eq!(
            seen,
            [
                [false, false, false],
                [false, false, false],
                [false, false, true],
                [false, false, false],
                [false, false, false],
                [true, false, false],
            ]
        );
    }

    #[test]
    fn changing_a_threshold_keeps_the_hold_running() {
        let binding = |hold: f32| Binding {
            signal: Signal::HandHeight(Side::Right),
            kind: ControlKind::Button {
                on: 0.5,
                off: 0.3,
                hold,
            },
            target: Target::Start,
        };
        let mut m = Mapper::new(vec![binding(1.0)]);
        let step = |m: &mut Mapper| {
            m.update(
                Some(&with_hand_height(0.6)),
                &[],
                DT,
                Calibration::default(),
            )[0]
            .output
        };
        for _ in 0..15 {
            step(&mut m); // held 0.5 s
        }
        assert!(!m.set_bindings(vec![binding(0.6)]), "same columns");
        let mut out = 0.0;
        for _ in 0..4 {
            out = step(&mut m);
        }
        assert_eq!(out, 1.0, "0.63 s held in total, past the new 0.6 s hold");
        // A different signal starts fresh.
        let mut other = binding(0.0);
        other.signal = Signal::HandHeight(Side::Left);
        assert!(m.set_bindings(vec![other]));
        assert!(m.active_for[0].is_none());
    }

    #[test]
    fn brief_dropout_holds_then_lost_tracking_releases() {
        let mut m = button(0.4, 0.25);
        run(&mut m, &[0.5]);
        // A few frames without the wrist (< grace): still pressed.
        let mut p = with_hand_height(0.5);
        p.keypoints[Joint::RightWrist as usize].score = 0.0;
        for _ in 0..5 {
            assert_eq!(
                m.update(Some(&p), &[], DT, Calibration::default())[0].output,
                1.0
            );
        }
        // Signal back: grace timer resets.
        run(&mut m, &[0.5]);
        // Nobody detected for longer than the grace period: released.
        let frames = (DROPOUT_GRACE / DT) as usize + 2;
        let last = (0..frames)
            .map(|_| m.update(None, &[], DT, Calibration::default())[0].output)
            .last();
        assert_eq!(last, Some(0.0));
    }

    #[test]
    fn recentering_axis_pulses_on_a_step_then_returns() {
        let mut m = Mapper::new(vec![Binding {
            signal: Signal::BodyX,
            kind: ControlKind::Axis {
                from: -0.3,
                to: 0.3,
                bipolar: true,
                deadzone: 0.0,
                recenter: 0.8,
            },
            target: Target::LeftStickX,
        }]);
        let cal = Calibration::default();
        let mut p = standing(); // centered, 600 px frame
        let mut run = |p: &Pose, secs: f32| {
            let mut out = 0.0;
            for _ in 0..(secs / DT) as usize {
                out = m.update(Some(p), &[], DT, cal)[0].output;
            }
            out
        };
        // Off-center from the start: learned as neutral, no push.
        for kp in &mut p.keypoints {
            kp.x -= 60.0; // BodyX +0.2
        }
        assert_eq!(run(&p, 0.5), 0.0);
        // Step further to the person's right (+0.2): pushes right at once...
        for kp in &mut p.keypoints {
            kp.x -= 60.0;
        }
        let first = run(&p, DT);
        assert!(first > 0.5, "first {first}");
        // ...and returns to center while standing there.
        let later = run(&p, 3.0);
        assert!(later.abs() < 0.05, "later {later}");
    }

    #[test]
    fn jump_releases_other_controls_until_after_landing() {
        let mut m = Mapper::new(vec![
            Binding {
                signal: Signal::Jump,
                kind: ControlKind::Button {
                    on: 0.13,
                    off: 0.07,
                    hold: 0.0,
                },
                target: Target::A,
            },
            Binding {
                signal: Signal::HandHeight(Side::Right),
                kind: ControlKind::Button {
                    on: 0.4,
                    off: 0.25,
                    hold: 0.0,
                },
                target: Target::Y,
            },
        ]);
        let cal = Calibration::default();
        // Hand raised and held the whole time.
        let mut p = with_hand_height(1.0);
        for _ in 0..30 {
            m.update(Some(&p), &[], DT, cal);
        }
        assert_eq!(m.update(Some(&p), &[], DT, cal)[1].output, 1.0);
        // Jump: whole body 30 px up.
        for kp in &mut p.keypoints {
            kp.y -= 30.0;
        }
        let out = m.update(Some(&p), &[], DT, cal).to_vec();
        assert_eq!((out[0].output, out[1].output), (1.0, 0.0));
        // Landed: still locked right after landing...
        for kp in &mut p.keypoints {
            kp.y += 30.0;
        }
        assert_eq!(m.update(Some(&p), &[], DT, cal)[1].output, 0.0);
        // ...and a held gesture comes back after the lock.
        for _ in 0..(JUMP_LOCK / DT) as usize + 2 {
            m.update(Some(&p), &[], DT, cal);
        }
        assert_eq!(m.update(Some(&p), &[], DT, cal)[1].output, 1.0);
    }

    #[test]
    fn axis_mapping() {
        // Bipolar with dead zone.
        assert_eq!(axis(0.0, -1.0, 1.0, true, 0.2), 0.0);
        assert_eq!(axis(0.1, -1.0, 1.0, true, 0.2), 0.0);
        assert_eq!(axis(1.0, -1.0, 1.0, true, 0.2), 1.0);
        assert_eq!(axis(-5.0, -1.0, 1.0, true, 0.2), -1.0);
        assert!((axis(0.6, -1.0, 1.0, true, 0.2) - 0.5).abs() < 1e-6);
        // Inverted unipolar (elbow: 160° → 0, 60° → 1).
        assert_eq!(axis(160.0, 160.0, 60.0, false, 0.0), 0.0);
        assert_eq!(axis(60.0, 160.0, 60.0, false, 0.0), 1.0);
        assert!((axis(110.0, 160.0, 60.0, false, 0.0) - 0.5).abs() < 1e-6);
    }
}
