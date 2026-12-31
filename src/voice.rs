//! Spoken hints while VR is on: a person in a headset can't see the
//! placement hints on the screen. [`Voice`] decides what to say and when;
//! [`Speaker`] says it in a worker thread:
//! - Linux: `espeak-ng` piped into `pw-play`, on the VR headset's audio
//!   output if PipeWire has one (else the default); without espeak-ng,
//!   speech-dispatcher (`spd-say`) on the default output. The default output
//!   is often the PC speakers: SteamVR doesn't switch it on Linux (user test
//!   2026-12-30).
//! - Windows: the built-in voice (System.Speech via PowerShell) on the
//!   default output, which SteamVR switches to the headset while it runs.

use std::process::{Command, Stdio};
use std::sync::mpsc::{Receiver, Sender, channel};

/// A placement problem is spoken once it lasted this long (seconds), so
/// moving through a bad spot stays quiet...
const HINT_HOLD: f32 = 2.0;
/// ...and repeated after this long while it lasts.
const HINT_REPEAT: f32 = 5.0;
/// After a spoken hint, "good" is said once the placement was fine this long.
const GOOD_HOLD: f32 = 1.0;

/// Where a T-pose calibration is (see `vr::HandPlacer::calibration_phase`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CalibrationPhase {
    /// Waiting for a good placement (the hints say what to change).
    Waiting,
    /// Seconds left until measuring starts.
    Countdown(u32),
    Measuring,
}

#[derive(Default)]
pub struct Voice {
    /// The current placement problem and how long it has lasted.
    problem: Option<&'static str>,
    lasted: f32,
    /// The hint spoken last (None after "good"), and how long ago.
    spoken: Option<&'static str>,
    since_spoken: f32,
    phase: Option<CalibrationPhase>,
}

impl Voice {
    /// What to say now, if anything, given this frame's placement hint
    /// (None = placement good) and calibration phase.
    pub fn update(
        &mut self,
        hint: Option<&'static str>,
        phase: Option<CalibrationPhase>,
        dt: f32,
    ) -> Option<String> {
        let changed = phase != self.phase;
        self.phase = phase;
        match phase {
            Some(CalibrationPhase::Countdown(n)) => {
                // Placement is done; don't talk over the countdown.
                self.problem = None;
                self.spoken = None;
                return changed.then(|| match n {
                    n if n >= 3 => format!("T-pose in {n}"),
                    n => n.to_string(),
                });
            }
            Some(CalibrationPhase::Measuring) => {
                return changed.then(|| "hold".to_owned());
            }
            _ => {}
        }
        if hint != self.problem {
            self.problem = hint;
            self.lasted = 0.0;
        } else {
            self.lasted += dt;
        }
        self.since_spoken += dt;
        match self.problem {
            Some(h) if self.lasted >= HINT_HOLD => {
                let due = self.spoken != Some(h) || self.since_spoken >= HINT_REPEAT;
                due.then(|| {
                    self.spoken = Some(h);
                    self.since_spoken = 0.0;
                    h.to_owned()
                })
            }
            None if self.spoken.is_some() && self.lasted >= GOOD_HOLD => {
                self.spoken = None;
                Some("good".to_owned())
            }
            _ => None,
        }
    }
}

/// Says phrases one after another in a worker thread; the caller never
/// waits. When phrases pile up, only the newest is said (old hints are stale).
#[derive(Default)]
pub struct Speaker {
    queue: Option<Sender<String>>,
}

impl Speaker {
    pub fn say(&mut self, text: &str) {
        let queue = self.queue.get_or_insert_with(|| {
            let (tx, rx) = channel();
            std::thread::spawn(move || speak_all(rx));
            tx
        });
        let _ = queue.send(text.to_owned());
    }
}

fn speak_all(rx: Receiver<String>) {
    let mut engine = Engine::default();
    while let Ok(mut text) = rx.recv() {
        while let Ok(newer) = rx.try_recv() {
            text = newer;
        }
        eprintln!("Voice: {text}");
        engine.speak(&text);
    }
}

/// The speech backend; falls back (with one message) when one is missing.
#[derive(Default)]
struct Engine {
    #[cfg(not(windows))]
    no_espeak: bool,
    broken: bool,
}

impl Engine {
    #[cfg(windows)]
    fn speak(&mut self, text: &str) {
        if self.broken {
            return;
        }
        let script = format!(
            "Add-Type -AssemblyName System.Speech; \
             (New-Object System.Speech.Synthesis.SpeechSynthesizer).Speak('{}')",
            text.replace('\'', "''")
        );
        let result = Command::new("powershell")
            .args(["-NoProfile", "-NonInteractive", "-Command", &script])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
        if let Err(e) = result {
            eprintln!("Voice hints: could not run PowerShell ({e})");
            self.broken = true;
        }
    }

    #[cfg(not(windows))]
    fn speak(&mut self, text: &str) {
        if self.broken {
            return;
        }
        if !self.no_espeak {
            match speak_espeak(text) {
                Ok(()) => return,
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                    eprintln!(
                        "Voice hints: espeak-ng or pw-play not found, using spd-say on the \
                         default audio output (install espeak-ng to hear them in the headset)"
                    );
                    self.no_espeak = true;
                }
                Err(e) => eprintln!("Voice hints: {e}"),
            }
        }
        if let Err(e) = Command::new("spd-say").args(["--wait", text]).status() {
            eprintln!("Voice hints: could not run spd-say ({e}); install espeak-ng");
            self.broken = true;
        }
    }
}

/// `espeak-ng --stdout | pw-play`, on the headset if there is one.
#[cfg(not(windows))]
fn speak_espeak(text: &str) -> std::io::Result<()> {
    let mut speech = Command::new("espeak-ng")
        .args(["--stdout", text])
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()?;
    let mut play = Command::new("pw-play");
    play.args(["--media-role", "Notification"]);
    if let Some(sink) = headset_sink() {
        play.args(["--target", &sink]);
    }
    let played = play
        .arg("-")
        .stdin(speech.stdout.take().expect("piped"))
        .stderr(Stdio::null())
        .status();
    let _ = speech.wait();
    played.map(|_| ())
}

/// Product names of VR headsets as their audio port reports them (the
/// HDMI/DisplayPort EDID name). Linux only: on Windows SteamVR switches
/// the default audio output to the headset itself.
#[cfg_attr(windows, allow(dead_code))]
const HEADSET_NAMES: [&str; 1] = ["Index HMD"];

/// PipeWire's sink for a connected headset's speakers, by node name.
#[cfg(not(windows))]
fn headset_sink() -> Option<String> {
    let out = Command::new("pw-dump")
        .stderr(Stdio::null())
        .output()
        .ok()?;
    headset_sink_in(&serde_json::from_slice(&out.stdout).ok()?)
}

/// The sink of a device whose active output route names a headset, in a
/// `pw-dump` object list.
#[cfg_attr(windows, allow(dead_code))]
fn headset_sink_in(objects: &serde_json::Value) -> Option<String> {
    let objects = objects.as_array()?;
    let names_headset = |route: &serde_json::Value| {
        route["direction"] == "Output"
            && route["info"].as_array().is_some_and(|info| {
                info.iter()
                    .filter_map(|v| v.as_str())
                    .any(|s| HEADSET_NAMES.iter().any(|n| s.contains(n)))
            })
    };
    let devices: Vec<u64> = objects
        .iter()
        .filter(|o| o["type"] == "PipeWire:Interface:Device")
        .filter(|o| {
            o["info"]["params"]["Route"]
                .as_array()
                .is_some_and(|routes| routes.iter().any(names_headset))
        })
        .filter_map(|o| o["id"].as_u64())
        .collect();
    objects
        .iter()
        .map(|o| &o["info"]["props"])
        .find(|p| {
            p["media.class"] == "Audio/Sink"
                && p["device.id"]
                    .as_u64()
                    .is_some_and(|d| devices.contains(&d))
        })
        .and_then(|p| p["node.name"].as_str())
        .map(str::to_owned)
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 0.1;

    /// Runs `seconds` of frames with the same input; returns what was said.
    fn run(
        v: &mut Voice,
        hint: Option<&'static str>,
        phase: Option<CalibrationPhase>,
        seconds: f32,
    ) -> Vec<String> {
        (0..(seconds / DT).round() as usize)
            .filter_map(|_| v.update(hint, phase, DT))
            .collect()
    }

    #[test]
    fn a_lasting_problem_is_spoken_repeated_and_cleared() {
        let mut v = Voice::default();
        assert!(
            run(&mut v, None, None, 5.0).is_empty(),
            "good from the start: quiet"
        );
        assert!(
            run(&mut v, Some("step back"), None, 1.5).is_empty(),
            "passing through"
        );
        assert!(run(&mut v, None, None, 1.0).is_empty());
        assert_eq!(run(&mut v, Some("step back"), None, 3.0), ["step back"]);
        assert_eq!(
            run(&mut v, Some("step back"), None, 5.0),
            ["step back"],
            "repeated"
        );
        // A different problem is said as soon as it lasted.
        assert_eq!(
            run(&mut v, Some("step to your left"), None, 2.5),
            ["step to your left"]
        );
        assert_eq!(run(&mut v, None, None, 3.0), ["good"]);
        assert!(run(&mut v, None, None, 10.0).is_empty());
    }

    #[test]
    fn the_headset_sink_is_found_by_its_port_name() {
        let dump = |product: &str| {
            serde_json::json!([
                {"id": 48, "type": "PipeWire:Interface:Device", "info": {"params": {"Route": [
                    {"direction": "Output", "info": [2, "port.type", "analog", "x", "y"]}]}}},
                {"id": 52, "type": "PipeWire:Interface:Device", "info": {"params": {"Route": [
                    {"direction": "Output", "info": [1, "device.product.name", product]}]}}},
                {"id": 56, "type": "PipeWire:Interface:Node", "info": {"props": {
                    "media.class": "Audio/Sink", "device.id": 48, "node.name": "speakers"}}},
                {"id": 47, "type": "PipeWire:Interface:Node", "info": {"props": {
                    "media.class": "Audio/Sink", "device.id": 52, "node.name": "hdmi"}}}
            ])
        };
        assert_eq!(headset_sink_in(&dump("Index HMD")).as_deref(), Some("hdmi"));
        assert_eq!(
            headset_sink_in(&dump("BenQ EX3203R")),
            None,
            "a monitor isn't a headset"
        );
    }

    #[test]
    fn calibration_counts_down_without_hints() {
        let mut v = Voice::default();
        use CalibrationPhase::*;
        assert_eq!(
            run(&mut v, Some("step back"), Some(Waiting), 3.0),
            ["step back"]
        );
        let mut said = run(&mut v, None, Some(Countdown(3)), 1.0);
        said.extend(run(&mut v, None, Some(Countdown(2)), 1.0));
        said.extend(run(&mut v, None, Some(Countdown(1)), 1.0));
        said.extend(run(&mut v, Some("step closer"), Some(Measuring), 2.5));
        assert_eq!(said, ["T-pose in 3", "2", "1", "hold"]);
    }
}
