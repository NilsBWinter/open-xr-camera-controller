//! Shows what a game sees from the virtual gamepad: waits for the device,
//! then prints every button and axis change.
//! `cargo run --release --example pad_monitor` (start the app and enable
//! "Gamepad output" before or after; Ctrl+C to quit). Linux only (evdev).
#[cfg(target_os = "linux")]
use std::{thread::sleep, time::Duration};

#[cfg(target_os = "linux")]
const NAME: &str = "Open XR Camera Controller";

#[cfg(not(target_os = "linux"))]
fn main() {
    eprintln!("pad_monitor reads evdev devices and only works on Linux.");
}

#[cfg(target_os = "linux")]
fn main() {
    // Runs until killed; the device comes and goes with the "Gamepad output" toggle.
    loop {
        println!("Waiting for \"{NAME}\"…");
        let (path, mut device) = loop {
            if let Some(found) = evdev::enumerate().find(|(_, d)| d.name() == Some(NAME)) {
                break found;
            }
            sleep(Duration::from_millis(500));
        };
        println!("Found at {}", path.display());
        'read: loop {
            let Ok(events) = device.fetch_events() else {
                println!("Device removed");
                break 'read;
            };
            for e in events {
                match e.destructure() {
                    evdev::EventSummary::Key(_, key, value) => println!("{key:?} = {value}"),
                    evdev::EventSummary::AbsoluteAxis(_, axis, value) => {
                        println!("{axis:?} = {value}")
                    }
                    _ => {}
                }
            }
        }
    }
}
