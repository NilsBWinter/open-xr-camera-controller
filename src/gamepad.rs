//! Virtual gamepad output via Linux uinput (other systems: not yet, the
//! create call reports that; Windows will get a ViGEm backend).
//!
//! Creates a kernel input device that looks like an Xbox 360 controller, so
//! games, SDL and Steam recognize it with the usual button layout. The mapping
//! layer's control states are merged into one [`GamepadState`]; only changes
//! are sent to the kernel.
//!
//! Needs write access to `/dev/uinput` (a udev rule, or the `uaccess` rule
//! that Steam installs).

use std::io;

#[cfg(target_os = "linux")]
use evdev::{
    AbsInfo, AbsoluteAxisCode, AttributeSet, BusType, EventType, InputEvent, InputId, KeyCode,
    UinputAbsSetup, uinput::VirtualDevice,
};

use crate::mapping::{Binding, ControlState, Target};

#[cfg(target_os = "linux")]
pub const DEVICE_NAME: &str = "Open XR Camera Controller";

/// Xbox 360 controller USB ids: the layout every game and SDL know.
#[cfg(target_os = "linux")]
const VENDOR_MICROSOFT: u16 = 0x045e;
#[cfg(target_os = "linux")]
const PRODUCT_XBOX360: u16 = 0x028e;

/// Button order in [`GamepadState::buttons`].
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

/// Kernel key codes, in [`BUTTONS`] order.
#[cfg(target_os = "linux")]
const KEYS: [KeyCode; BUTTONS.len()] = [
    KeyCode::BTN_SOUTH,
    KeyCode::BTN_EAST,
    KeyCode::BTN_NORTH,
    KeyCode::BTN_WEST,
    KeyCode::BTN_TL,
    KeyCode::BTN_TR,
    KeyCode::BTN_START,
    KeyCode::BTN_SELECT,
];

/// Advertised but never pressed: an Xbox pad has them, and SDL/Steam use the
/// full set to recognize the controller type.
#[cfg(target_os = "linux")]
const EXTRA_KEYS: [KeyCode; 3] = [KeyCode::BTN_MODE, KeyCode::BTN_THUMBL, KeyCode::BTN_THUMBR];

const STICK_MAX: i32 = 32767;
const TRIGGER_MAX: i32 = 255;

/// Number of axes in [`GamepadState::axes`]: left stick X/Y, right stick
/// X/Y, left/right trigger, D-pad X/Y.
const AXIS_COUNT: usize = 8;

/// Kernel axis codes, in [`GamepadState::axes`] order.
#[cfg(target_os = "linux")]
const AXES: [AbsoluteAxisCode; AXIS_COUNT] = [
    AbsoluteAxisCode::ABS_X,
    AbsoluteAxisCode::ABS_Y,
    AbsoluteAxisCode::ABS_RX,
    AbsoluteAxisCode::ABS_RY,
    AbsoluteAxisCode::ABS_Z,  // left trigger
    AbsoluteAxisCode::ABS_RZ, // right trigger
    AbsoluteAxisCode::ABS_HAT0X,
    AbsoluteAxisCode::ABS_HAT0Y,
];

/// The complete state of the virtual pad, in kernel units.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GamepadState {
    /// Pressed flags, in [`BUTTONS`] order.
    pub buttons: [bool; BUTTONS.len()],
    /// Values in [`AXES`] order: sticks ±32767 (evdev: + = right / down),
    /// triggers 0..255, D-pad hat -1..1.
    pub axes: [i32; AXIS_COUNT],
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

    /// Events that turn `self` into `next` (empty if nothing changed).
    #[cfg(target_os = "linux")]
    fn diff(&self, next: &Self) -> Vec<InputEvent> {
        let keys = KEYS
            .iter()
            .zip(self.buttons.iter().zip(&next.buttons))
            .filter(|(_, (a, b))| a != b)
            .map(|(key, (_, &b))| InputEvent::new(EventType::KEY.0, key.0, b as i32));
        let axes = AXES
            .iter()
            .zip(self.axes.iter().zip(&next.axes))
            .filter(|(_, (a, b))| a != b)
            .map(|(axis, (_, &b))| InputEvent::new(EventType::ABSOLUTE.0, axis.0, b));
        keys.chain(axes).collect()
    }
}

/// The uinput device. Dropping it releases all inputs and removes the device.
#[cfg(target_os = "linux")]
pub struct VirtualGamepad {
    device: VirtualDevice,
    state: GamepadState,
    /// Device node, e.g. `/dev/input/event23`, for display.
    pub node: String,
}

#[cfg(target_os = "linux")]
impl VirtualGamepad {
    pub fn create() -> io::Result<Self> {
        let keys: AttributeSet<KeyCode> = KEYS.iter().copied().chain(EXTRA_KEYS).collect();
        let mut builder = VirtualDevice::builder()?
            .name(DEVICE_NAME)
            .input_id(InputId::new(
                BusType::BUS_USB,
                VENDOR_MICROSOFT,
                PRODUCT_XBOX360,
                0x0110,
            ))
            .with_keys(&keys)?;
        for axis in AXES {
            let (min, max, fuzz, flat) = match axis {
                AbsoluteAxisCode::ABS_Z | AbsoluteAxisCode::ABS_RZ => (0, TRIGGER_MAX, 0, 0),
                AbsoluteAxisCode::ABS_HAT0X | AbsoluteAxisCode::ABS_HAT0Y => (-1, 1, 0, 0),
                _ => (-STICK_MAX - 1, STICK_MAX, 16, 128),
            };
            let info = AbsInfo::new(0, min, max, fuzz, flat, 0);
            builder = builder.with_absolute_axis(&UinputAbsSetup::new(axis, info))?;
        }
        let mut device = builder.build()?;
        let node = device
            .enumerate_dev_nodes_blocking()?
            .flatten()
            .next()
            .map_or_else(|| "?".into(), |p| p.display().to_string());
        Ok(Self {
            device,
            state: GamepadState::default(),
            node,
        })
    }

    /// Sends whatever changed since the last call.
    pub fn set(&mut self, next: GamepadState) -> io::Result<()> {
        let events = self.state.diff(&next);
        if !events.is_empty() {
            self.device.emit(&events)?;
            self.state = next;
        }
        Ok(())
    }
}

#[cfg(target_os = "linux")]
impl Drop for VirtualGamepad {
    fn drop(&mut self) {
        // Never leave a game with a held button, even for the moment before
        // the device disappears.
        let _ = self.set(GamepadState::default());
    }
}

/// No virtual gamepad on this system yet: creating one reports that in the
/// status bar, everything else (tracking, VR output) keeps working.
#[cfg(not(target_os = "linux"))]
pub struct VirtualGamepad {
    pub node: String,
}

#[cfg(not(target_os = "linux"))]
impl VirtualGamepad {
    pub fn create() -> io::Result<Self> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "virtual gamepad not supported on this system yet",
        ))
    }

    pub fn set(&mut self, _next: GamepadState) -> io::Result<()> {
        Ok(())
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
    fn merges_controls_into_kernel_units() {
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

    #[test]
    #[cfg(target_os = "linux")]
    fn diff_sends_only_changes() {
        let a = GamepadState::default();
        let mut b = a;
        assert!(a.diff(&b).is_empty());
        b.buttons[0] = true;
        b.axes[0] = 100;
        let events = a.diff(&b);
        assert_eq!(events.len(), 2);
        assert_eq!(events[0].code(), KeyCode::BTN_SOUTH.0);
        assert_eq!(events[0].value(), 1);
        assert_eq!(events[1].value(), 100);
    }

    /// Creates the real uinput device and reads it back like a game would.
    /// Needs `/dev/uinput` access: `cargo test -- --ignored`.
    #[test]
    #[ignore]
    #[cfg(target_os = "linux")]
    fn real_device_is_visible_and_emits() {
        let mut pad = VirtualGamepad::create().expect("create uinput device");
        std::thread::sleep(std::time::Duration::from_millis(300)); // udev settles
        let mut reader = evdev::Device::open(&pad.node).expect("open device node");
        assert_eq!(reader.name(), Some(DEVICE_NAME));
        let id = reader.input_id();
        assert_eq!(
            (id.vendor(), id.product()),
            (VENDOR_MICROSOFT, PRODUCT_XBOX360)
        );
        assert!(
            reader
                .supported_keys()
                .unwrap()
                .contains(KeyCode::BTN_SOUTH)
        );

        let mut pressed = GamepadState::default();
        pressed.buttons[0] = true;
        pressed.axes[0] = 1234;
        pad.set(pressed).unwrap();
        let events: Vec<_> = reader.fetch_events().unwrap().collect();
        assert!(
            events
                .iter()
                .any(|e| e.code() == KeyCode::BTN_SOUTH.0 && e.value() == 1)
        );
        assert!(
            events
                .iter()
                .any(|e| e.code() == AbsoluteAxisCode::ABS_X.0 && e.value() == 1234)
        );
    }
}
