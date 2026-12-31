//! The gamepad as a Linux uinput device.

use std::io;

use evdev::{
    AbsInfo, AbsoluteAxisCode, AttributeSet, BusType, EventType, InputEvent, InputId, KeyCode,
    UinputAbsSetup, uinput::VirtualDevice,
};

use super::{GamepadState, STICK_MAX, TRIGGER_MAX};

pub const DEVICE_NAME: &str = "Open XR Camera Controller";

/// Xbox 360 controller USB ids: the layout every game and SDL know.
const VENDOR_MICROSOFT: u16 = 0x045e;
const PRODUCT_XBOX360: u16 = 0x028e;

/// The key codes of [`super::BUTTONS`], in the same order.
const KEYS: [KeyCode; 8] = [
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
const EXTRA_KEYS: [KeyCode; 3] = [KeyCode::BTN_MODE, KeyCode::BTN_THUMBL, KeyCode::BTN_THUMBR];

/// Axis order in [`GamepadState::axes`].
const AXES: [AbsoluteAxisCode; 8] = [
    AbsoluteAxisCode::ABS_X,
    AbsoluteAxisCode::ABS_Y,
    AbsoluteAxisCode::ABS_RX,
    AbsoluteAxisCode::ABS_RY,
    AbsoluteAxisCode::ABS_Z,  // left trigger
    AbsoluteAxisCode::ABS_RZ, // right trigger
    AbsoluteAxisCode::ABS_HAT0X,
    AbsoluteAxisCode::ABS_HAT0Y,
];

/// Events that turn `old` into `next` (empty if nothing changed).
fn diff(old: &GamepadState, next: &GamepadState) -> Vec<InputEvent> {
    let keys = KEYS
        .iter()
        .zip(old.buttons.iter().zip(&next.buttons))
        .filter(|(_, (a, b))| a != b)
        .map(|(key, (_, &b))| InputEvent::new(EventType::KEY.0, key.0, b as i32));
    let axes = AXES
        .iter()
        .zip(old.axes.iter().zip(&next.axes))
        .filter(|(_, (a, b))| a != b)
        .map(|(axis, (_, &b))| InputEvent::new(EventType::ABSOLUTE.0, axis.0, b));
    keys.chain(axes).collect()
}

/// The uinput device. Dropping it releases all inputs and removes the device.
pub struct VirtualGamepad {
    device: VirtualDevice,
    state: GamepadState,
    /// Device node, e.g. `/dev/input/event23`, for display.
    pub node: String,
}

impl VirtualGamepad {
    pub fn create() -> io::Result<Self> {
        let keys: AttributeSet<KeyCode> = KEYS.into_iter().chain(EXTRA_KEYS).collect();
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
        let events = diff(&self.state, &next);
        if !events.is_empty() {
            self.device.emit(&events)?;
            self.state = next;
        }
        Ok(())
    }
}

impl Drop for VirtualGamepad {
    fn drop(&mut self) {
        // Never leave a game with a held button, even for the moment before
        // the device disappears.
        let _ = self.set(GamepadState::default());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diff_sends_only_changes() {
        let a = GamepadState::default();
        let mut b = a;
        assert!(diff(&a, &b).is_empty());
        b.buttons[0] = true;
        b.axes[0] = 100;
        let events = diff(&a, &b);
        assert_eq!(events.len(), 2);
        assert_eq!(events[0].code(), KeyCode::BTN_SOUTH.0);
        assert_eq!(events[0].value(), 1);
        assert_eq!(events[1].value(), 100);
    }

    /// Creates the real uinput device and reads it back like a game would.
    /// Needs `/dev/uinput` access: `cargo test -- --ignored`.
    #[test]
    #[ignore]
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
