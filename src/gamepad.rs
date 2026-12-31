//! Virtual gamepad output: an Xbox 360 controller that games, SDL and Steam
//! recognize with the usual button layout. The mapping layer's control
//! states are merged into one [`GamepadState`]; the platform device sends
//! only what changed.
//!
//! - Linux: a uinput device ([`uinput`]); needs write access to
//!   `/dev/uinput` (a udev rule, or the `uaccess` rule that Steam installs).
//! - Windows: an Xbox 360 controller through the ViGEmBus driver ([`vigem`]),
//!   which has to be installed once.
//! - Other systems: not supported.

use crate::mapping::{Binding, ControlState, Target};

#[cfg(target_os = "linux")]
mod uinput;
#[cfg(target_os = "linux")]
pub use uinput::VirtualGamepad;
#[cfg(windows)]
mod vigem;
#[cfg(windows)]
pub use vigem::VirtualGamepad;
#[cfg(not(any(target_os = "linux", windows)))]
mod unsupported;
#[cfg(not(any(target_os = "linux", windows)))]
pub use unsupported::VirtualGamepad;

/// The buttons, in [`GamepadState::buttons`] order.
const BUTTONS: [Target; 8] = [
    Target::A,
    Target::B,
    Target::X,
    Target::Y,
    Target::LeftBumper,
    Target::RightBumper,
    Target::Start,
    Target::Select,
];

const STICK_MAX: i32 = 32767;
const TRIGGER_MAX: i32 = 255;

/// The complete state of the virtual pad, in Linux input units.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GamepadState {
    /// Pressed flags, in [`BUTTONS`] order.
    pub buttons: [bool; BUTTONS.len()],
    /// Left stick x/y, right stick x/y (±32767, + = right / down), left and
    /// right trigger (0..255), D-pad hat x/y (-1..1).
    pub axes: [i32; 8],
}

impl GamepadState {
    /// Merges all control states. Several bindings may share a target:
    /// buttons are pressed if any binding presses them, sticks take the
    /// strongest deflection, triggers the highest value.
    pub fn from_controls(bindings: &[Binding], controls: &[ControlState]) -> Self {
        let mut buttons = [false; BUTTONS.len()];
        // Sticks/triggers in mapping units (-1..1 / 0..1), D-pad as flags.
        let mut sticks = [0.0f32; 4];
        let mut triggers = [0.0f32; 2];
        let mut dpad = [false; 4]; // up, down, left, right
        for (b, c) in bindings.iter().zip(controls) {
            let v = c.output;
            let pressed = v > 0.5;
            if let Some(i) = BUTTONS.iter().position(|t| *t == b.target) {
                buttons[i] |= pressed;
                continue;
            }
            let strongest = |cur: &mut f32| {
                if v.abs() > cur.abs() {
                    *cur = v;
                }
            };
            match b.target {
                Target::LeftStickX => strongest(&mut sticks[0]),
                Target::LeftStickY => strongest(&mut sticks[1]),
                Target::RightStickX => strongest(&mut sticks[2]),
                Target::RightStickY => strongest(&mut sticks[3]),
                Target::LeftTrigger => triggers[0] = triggers[0].max(v),
                Target::RightTrigger => triggers[1] = triggers[1].max(v),
                Target::DPadUp => dpad[0] |= pressed,
                Target::DPadDown => dpad[1] |= pressed,
                Target::DPadLeft => dpad[2] |= pressed,
                Target::DPadRight => dpad[3] |= pressed,
                _ => {}
            }
        }
        let stick = |v: f32| (v.clamp(-1.0, 1.0) * STICK_MAX as f32).round() as i32;
        let trigger = |v: f32| (v.clamp(0.0, 1.0) * TRIGGER_MAX as f32).round() as i32;
        let hat = |neg: bool, pos: bool| pos as i32 - neg as i32;
        Self {
            buttons,
            axes: [
                stick(sticks[0]),
                // Mapping: + = up. evdev: + = down.
                -stick(sticks[1]),
                stick(sticks[2]),
                -stick(sticks[3]),
                trigger(triggers[0]),
                trigger(triggers[1]),
                hat(dpad[2], dpad[3]),
                hat(dpad[0], dpad[1]),
            ],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{mapping::ControlKind, signals::Signal};

    fn binding(target: Target) -> Binding {
        Binding {
            signal: Signal::Lean,
            kind: ControlKind::Button {
                on: 1.0,
                off: 0.0,
                hold: 0.0,
            },
            target,
        }
    }

    fn state(outputs: &[(Target, f32)]) -> GamepadState {
        let bindings: Vec<_> = outputs.iter().map(|(t, _)| binding(*t)).collect();
        let controls: Vec<_> = outputs
            .iter()
            .map(|(_, v)| ControlState {
                signal: Some(0.0),
                output: *v,
            })
            .collect();
        GamepadState::from_controls(&bindings, &controls)
    }

    #[test]
    fn merges_controls_into_linux_input_units() {
        let s = state(&[
            (Target::A, 1.0),
            (Target::B, 0.0),
            (Target::LeftStickX, 0.5),
            (Target::LeftStickY, 1.0), // up
            (Target::RightTrigger, 1.0),
            (Target::DPadLeft, 1.0),
        ]);
        assert_eq!(&s.buttons[..2], &[true, false]);
        assert_eq!(s.axes[0], 16384); // 0.5 × 32767, rounded
        assert_eq!(s.axes[1], -STICK_MAX); // evdev: up is negative
        assert_eq!(s.axes[5], TRIGGER_MAX);
        assert_eq!((s.axes[6], s.axes[7]), (-1, 0));
    }

    #[test]
    fn shared_targets_combine() {
        let s = state(&[
            (Target::A, 0.0),
            (Target::A, 1.0),
            (Target::LeftStickX, 0.3),
            (Target::LeftStickX, -0.8),
        ]);
        assert!(s.buttons[0]);
        assert_eq!(s.axes[0], (-0.8f32 * STICK_MAX as f32).round() as i32);
    }
}
