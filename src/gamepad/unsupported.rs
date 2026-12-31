//! Placeholder gamepad for systems without one (not Linux or Windows).
//! Creating it fails with a message the UI shows.

use std::io;

use super::GamepadState;

pub struct VirtualGamepad {
    /// Device name, for display.
    pub node: String,
}

impl VirtualGamepad {
    pub fn create() -> io::Result<Self> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "no virtual gamepad on this system",
        ))
    }

    pub fn set(&mut self, _next: GamepadState) -> io::Result<()> {
        Ok(())
    }
}
