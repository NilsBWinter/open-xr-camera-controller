//! Input mapping: body signals → abstract controller controls.
//!
//! A [`Binding`] reads one [`Signal`] and turns it into a button (on/off with
//! hysteresis) or an axis (analog, with range and dead zone) for a [`Target`]
//! control. Bindings are plain data so they can later be loaded from a
//! config file and calibrated per person.
//!
//! Safety rule: when a signal is unavailable (joints not visible) for longer
//! than [`DROPOUT_GRACE`], its buttons are released and its axes return to
//! neutral, so a game never sees a stuck input. Shorter dropouts (a single
//! low-confidence frame) hold the last output to avoid flicker.

use crate::angles::{AngleKind, Side};
use crate::pose::Pose;
use crate::signals::{Calibration, Signal};

/// How long a control keeps its last output while its signal is missing.
pub const DROPOUT_GRACE: f32 = 0.25;

/// Controls of a virtual Xbox-style gamepad.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(dead_code)] // the full layout is defined; the default mapping uses a subset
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
}

impl Target {
    pub fn label(self) -> &'static str {
        match self {
            Self::A => "A",
            Self::B => "B",
            Self::X => "X",
            Self::Y => "Y",
            Self::LeftBumper => "LB",
            Self::RightBumper => "RB",
            Self::Start => "Start",
            Self::Select => "Select",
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
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ControlKind {
    /// Pressed when the signal crosses `on`, released when it crosses back
    /// past `off`. If `on > off` the button triggers on high values, if
    /// `on < off` on low values (e.g. a bending angle). The gap between
    /// the two prevents flicker.
    Button { on: f32, off: f32 },
    /// Maps signal `from..=to` linearly to the output range (`to < from` is
    /// allowed and inverts the direction). Bipolar axes output -1..1 (center
    /// at the middle of the range), others 0..1. Output magnitudes below
    /// `deadzone` become 0.
    Axis {
        from: f32,
        to: f32,
        bipolar: bool,
        deadzone: f32,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Binding {
    pub signal: Signal,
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
            },
            target: Target::A,
        },
        Binding {
            signal: Signal::ArmRaise(Side::Left),
            kind: Button {
                on: 60.0,
                off: 45.0,
            },
            target: Target::B,
        },
        Binding {
            signal: Signal::ArmOut(Side::Right),
            kind: Button { on: 0.9, off: 0.75 },
            target: Target::RightBumper,
        },
        Binding {
            signal: Signal::ArmOut(Side::Left),
            kind: Button { on: 0.9, off: 0.75 },
            target: Target::LeftBumper,
        },
        Binding {
            signal: Signal::KneesAngle,
            kind: Button {
                on: 130.0,
                off: 150.0,
            },
            target: Target::X,
        },
        Binding {
            signal: Signal::BodyX,
            kind: Axis {
                from: -0.4,
                to: 0.4,
                bipolar: true,
                deadzone: 0.25,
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
            },
            target: Target::RightStickX,
        },
        Binding {
            signal: Signal::Angle(AngleKind::Elbow, Side::Left),
            kind: Axis {
                from: 160.0,
                to: 60.0,
                bipolar: false,
                deadzone: 0.1,
            },
            target: Target::LeftTrigger,
        },
        Binding {
            signal: Signal::Angle(AngleKind::Elbow, Side::Right),
            kind: Axis {
                from: 160.0,
                to: 60.0,
                bipolar: false,
                deadzone: 0.1,
            },
            target: Target::RightTrigger,
        },
    ]
}

/// Evaluates bindings frame by frame, keeping button state for hysteresis.
pub struct Mapper {
    pub bindings: Vec<Binding>,
    states: Vec<ControlState>,
    /// Seconds each binding's signal has been missing.
    missing_for: Vec<f32>,
}

impl Mapper {
    pub fn new(bindings: Vec<Binding>) -> Self {
        let states = vec![ControlState::default(); bindings.len()];
        let missing_for = vec![0.0; bindings.len()];
        Self {
            bindings,
            states,
            missing_for,
        }
    }

    /// Updates all controls from `pose` (`None` = nobody detected). `dt` is
    /// the time since the previous update in seconds.
    pub fn update(&mut self, pose: Option<&Pose>, dt: f32, cal: Calibration) -> &[ControlState] {
        let iter = self
            .bindings
            .iter()
            .zip(&mut self.states)
            .zip(&mut self.missing_for);
        for ((binding, state), missing_for) in iter {
            let signal = pose
                .and_then(|p| binding.signal.value(p))
                .map(|v| cal.apply(binding.signal, v));
            if signal.is_some() {
                *missing_for = 0.0;
            } else {
                *missing_for += dt;
            }
            let output = match signal {
                // Brief dropout: hold the last output.
                None if *missing_for <= DROPOUT_GRACE => state.output,
                None => 0.0, // release / neutral
                Some(v) => match binding.kind {
                    ControlKind::Button { on, off } => {
                        let pressed = state.output > 0.5;
                        let pressed = if on >= off {
                            if pressed { v > off } else { v >= on }
                        } else if pressed {
                            v < off
                        } else {
                            v <= on
                        };
                        if pressed { 1.0 } else { 0.0 }
                    }
                    ControlKind::Axis {
                        from,
                        to,
                        bipolar,
                        deadzone,
                    } => axis(v, from, to, bipolar, deadzone),
                },
            };
            *state = ControlState { signal, output };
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
    use crate::signals::tests::standing;

    fn button(on: f32, off: f32) -> Mapper {
        Mapper::new(vec![Binding {
            signal: Signal::HandHeight(Side::Right),
            kind: ControlKind::Button { on, off },
            target: Target::A,
        }])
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
            .map(|&h| m.update(Some(&with_hand_height(h)), DT, Calibration::default())[0].output)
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
    fn brief_dropout_holds_then_lost_tracking_releases() {
        let mut m = button(0.4, 0.25);
        run(&mut m, &[0.5]);
        // A few frames without the wrist (< grace): still pressed.
        let mut p = with_hand_height(0.5);
        p.keypoints[Joint::RightWrist as usize].score = 0.0;
        for _ in 0..5 {
            assert_eq!(
                m.update(Some(&p), DT, Calibration::default())[0].output,
                1.0
            );
        }
        // Signal back: grace timer resets.
        run(&mut m, &[0.5]);
        // Nobody detected for longer than the grace period: released.
        let frames = (DROPOUT_GRACE / DT) as usize + 2;
        let last = (0..frames)
            .map(|_| m.update(None, DT, Calibration::default())[0].output)
            .last();
        assert_eq!(last, Some(0.0));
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
