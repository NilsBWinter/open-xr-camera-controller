//! Windows: a virtual Xbox 360 controller through the ViGEmBus driver
//! (`vigem-client`, pure Rust). Games see it through XInput like a real pad.
//!
//! Needs ViGEmBus installed once (https://github.com/nefarius/ViGEmBus/releases);
//! without it, creating the pad fails with a message saying so.

use std::io;

use vigem_client::{Client, Error, TargetId, XButtons, XGamepad, Xbox360Wired};

use super::{BUTTONS, GamepadState};
use crate::mapping::Target;

/// XInput button flag per [`BUTTONS`] entry.
fn button_flag(target: Target) -> u16 {
    match target {
        Target::A => XButtons::A,
        Target::B => XButtons::B,
        Target::X => XButtons::X,
        Target::Y => XButtons::Y,
        Target::LeftBumper => XButtons::LB,
        Target::RightBumper => XButtons::RB,
        Target::Start => XButtons::START,
        Target::Select => XButtons::BACK,
        _ => 0,
    }
}

/// [`GamepadState`] (Linux input units) as an XInput report.
fn report(s: &GamepadState) -> XGamepad {
    let mut raw = BUTTONS
        .iter()
        .zip(s.buttons)
        .filter(|(_, pressed)| *pressed)
        .fold(0, |raw, (t, _)| raw | button_flag(*t));
    // D-pad hat: x -1 = left, +1 = right; y -1 = up, +1 = down.
    raw |= match s.axes[6] {
        -1 => XButtons::LEFT,
        1 => XButtons::RIGHT,
        _ => 0,
    };
    raw |= match s.axes[7] {
        -1 => XButtons::UP,
        1 => XButtons::DOWN,
        _ => 0,
    };
    let stick = |v: i32| v.clamp(-32767, 32767) as i16;
    let trigger = |v: i32| v.clamp(0, 255) as u8;
    XGamepad {
        buttons: XButtons(raw),
        left_trigger: trigger(s.axes[4]),
        right_trigger: trigger(s.axes[5]),
        thumb_lx: stick(s.axes[0]),
        // Linux input: + = down. XInput: + = up.
        thumb_ly: stick(-s.axes[1]),
        thumb_rx: stick(s.axes[2]),
        thumb_ry: stick(-s.axes[3]),
    }
}

const ERROR_ACCESS_DENIED: u32 = 5;

fn to_io(e: Error) -> io::Error {
    match e {
        Error::BusNotFound => io::Error::new(
            io::ErrorKind::NotFound,
            "ViGEmBus driver not installed (github.com/nefarius/ViGEmBus/releases)",
        ),
        e => io::Error::other(format!("ViGEm: {e}")),
    }
}

/// The plugged-in controller. Dropping it releases all inputs and unplugs it.
pub struct VirtualGamepad {
    pad: Xbox360Wired<Client>,
    state: GamepadState,
    /// "XInput player N", for display.
    pub node: String,
}

impl VirtualGamepad {
    pub fn create() -> io::Result<Self> {
        let client = Client::connect().map_err(to_io)?;
        let mut pad = Xbox360Wired::new(client, TargetId::XBOX360_WIRED);
        pad.plugin().map_err(to_io)?;
        pad.wait_ready().map_err(to_io)?;
        let node = match pad.get_user_index() {
            Ok(i) => format!("XInput player {}", i + 1),
            Err(_) => "Xbox 360 via ViGEm".into(),
        };
        let mut gamepad = Self {
            pad,
            state: GamepadState::default(),
            node,
        };
        // Start from a defined neutral report.
        gamepad.send(GamepadState::default())?;
        Ok(gamepad)
    }

    /// Sends the state if it changed since the last call.
    pub fn set(&mut self, next: GamepadState) -> io::Result<()> {
        if next != self.state {
            self.send(next)?;
        }
        Ok(())
    }

    fn send(&mut self, next: GamepadState) -> io::Result<()> {
        match self.pad.update(&report(&next)) {
            Ok(()) => self.state = next,
            // The controller is gone (the official ViGEmClient treats only
            // this as an error).
            Err(e @ (Error::WinError(ERROR_ACCESS_DENIED) | Error::NotPluggedIn)) => {
                return Err(to_io(e));
            }
            // Other failures are ignored, as by ViGEmClient: e.g. 259
            // (ERROR_NO_MORE_ITEMS) while no program reads the controller
            // yet. The report counts as not sent, so the next call repeats
            // it and a game that starts reading later gets the current state.
            Err(_) => {}
        }
        Ok(())
    }
}

impl Drop for VirtualGamepad {
    fn drop(&mut self) {
        // Never leave a game with a held button, even for the moment before
        // the controller disappears. Unplugging happens in the pad's own drop.
        let _ = self.send(GamepadState::default());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converts_to_xinput() {
        let mut s = GamepadState::default();
        s.buttons[0] = true; // A
        s.buttons[7] = true; // Back
        s.axes = [16384, -32767, 0, 32767, 255, 0, -1, 1];
        let r = report(&s);
        assert_eq!(
            r.buttons.raw,
            XButtons::A | XButtons::BACK | XButtons::LEFT | XButtons::DOWN
        );
        assert_eq!(r.thumb_lx, 16384);
        assert_eq!(r.thumb_ly, 32767); // up
        assert_eq!(r.thumb_ry, -32767); // down
        assert_eq!((r.left_trigger, r.right_trigger), (255, 0));
    }

    /// Plugs a real virtual controller in and out. Needs ViGEmBus:
    /// `cargo test -- --ignored`.
    #[test]
    #[ignore]
    fn real_controller_plugs_in() {
        let mut pad = VirtualGamepad::create().expect("create ViGEm controller");
        let mut pressed = GamepadState::default();
        pressed.buttons[0] = true;
        pad.set(pressed).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(200));
        drop(pad);
    }
}
