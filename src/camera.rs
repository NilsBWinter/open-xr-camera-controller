//! Webcam access: listing devices and capturing frames on a background thread.
//! The same thread runs pose estimation, keypoint smoothing and input mapping
//! on every frame, so outputs keep working without the UI.

use std::{
    panic::{AssertUnwindSafe, catch_unwind},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread::JoinHandle,
    time::Instant,
};

use anyhow::{Result, bail};

use crate::placement::{Placement, PlacementGuide};
use crate::vr::{CalibrationEvent, HandPlacer, HandShape, VrSender};
use crate::{
    angles::Side,
    gamepad::{GamepadState, VirtualGamepad},
    hand::{Hand, HandEstimator, HandTracker, MODEL_PATH as HAND_MODEL_PATH},
    mapping::{Binding, ControlState, Mapper},
    motion::FloorTracker,
    pose::{Joint, MODEL_PATH, Pose, PoseConfig, PoseEstimator},
    signals::{Calibration, Signal, body_unit},
    smoothing::{PoseSmoother, SmoothingConfig},
};
use nokhwa::{
    Camera, NokhwaError,
    pixel_format::RgbFormat,
    query,
    utils::{
        ApiBackend, CameraFormat, CameraIndex, FrameFormat, RequestedFormat, RequestedFormatType,
        Resolution,
    },
};

/// A camera the user can pick in the UI.
#[derive(Clone, Debug, PartialEq)]
pub struct CameraDevice {
    pub name: String,
    pub index: CameraIndex,
}

/// Lists cameras. On Linux each webcam also exposes a "metadata" node that
/// cannot stream video, so devices that don't offer any format are skipped.
pub fn list_cameras() -> Result<Vec<CameraDevice>> {
    let mut devices: Vec<CameraDevice> = query(ApiBackend::Auto)?
        .into_iter()
        .filter(|info| {
            let probe = RequestedFormat::new::<RgbFormat>(RequestedFormatType::None);
            Camera::new(info.index().clone(), probe).is_ok()
        })
        .map(|info| CameraDevice {
            name: info.human_name(),
            index: info.index().clone(),
        })
        .collect();
    devices.sort_by_key(|d| d.index.as_index().unwrap_or(u32::MAX));
    Ok(devices)
}

/// One decoded RGB frame, plus the pose detected in it (if the model is loaded).
pub struct Frame {
    pub width: u32,
    pub height: u32,
    pub rgb: Vec<u8>,
    /// Smoothed pose: use this one for display and measurements.
    pub pose: Option<Pose>,
    /// Unfiltered model output, for comparison.
    pub raw_pose: Option<Pose>,
    /// One state per binding, in binding order.
    pub controls: Vec<ControlState>,
    /// Hand model results this frame, one per side whose forearm is visible
    /// (check [`Hand::found`]).
    pub hands: Vec<Hand>,
    /// Placement guide checks, while VR output is on.
    pub placement: Option<Placement>,
}

/// State shared between the capture thread and the UI.
#[derive(Default)]
pub struct Shared {
    /// The newest frame not yet picked up by the UI.
    pub latest: Option<Frame>,
    /// Human-readable status, e.g. the negotiated format or an error.
    pub status: String,
    pub fps: f32,
    /// Time the pose model took on the last frame.
    pub inference_ms: f32,
    /// Time the hand model took on the last frame (both hands).
    pub hand_ms: f32,
    /// Why capturing stopped, if it did (shown in red; outputs are released).
    pub capture_error: Option<String>,
    /// Corrupt camera frames skipped so far (see [`decode_guarded`]).
    pub skipped_frames: u32,
    /// Why pose estimation is unavailable, if it is.
    pub pose_error: Option<String>,
    /// Smoothing parameters; the UI may change them at any time.
    pub smoothing: SmoothingConfig,
    /// Per-person calibration; the UI may change it at any time.
    pub calibration: Calibration,
    /// Whether the virtual gamepad should exist and receive inputs (set by the UI).
    pub gamepad_enabled: bool,
    /// Gamepad device node or error, while enabled.
    pub gamepad_status: Option<String>,
    /// A new mapping from the UI (profile switch), picked up on the next
    /// frame without reopening the camera or the virtual gamepad.
    pub new_bindings: Option<Vec<Binding>>,
    /// Send hand positions to the SteamVR driver (set by the UI, off at start).
    pub vr_enabled: bool,
    /// VR output state or error, while enabled.
    pub vr_status: Option<String>,
    /// One-shot from the UI: start a T-pose calibration (arm lengths, and
    /// the headset's direction as "facing the camera").
    pub vr_calibrate: bool,
    /// Calibration progress or result, for the UI.
    pub vr_calibration: Option<String>,
    /// The person's height in meters (scales hand positions); 0 = unset.
    pub body_height: f32,
    /// Scale of the hands' sideways distance (1.0 = as measured).
    pub vr_width_scale: f32,
    /// Scale of the hands' forward distance (1.0 = as measured).
    pub vr_reach_scale: f32,
    /// Assumed delay inside the camera (before the app gets the image), in
    /// milliseconds; added to the measured processing time for prediction.
    pub vr_prediction_ms: f32,
    /// VR smoothing, 0 (lively) .. 1 (calm); see `vr::DEFAULT_SMOOTHING`.
    pub vr_smoothing: f32,
    /// Whether placement hints and the calibration are spoken.
    pub vr_voice: bool,
    /// The hand positions last sent to the driver (meters, body frame).
    pub vr_hands: crate::vr::HandPositions,
}

/// Runs a capture loop on its own thread until dropped.
pub struct CameraWorker {
    pub shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl CameraWorker {
    /// Starts capturing from `index`, evaluating `bindings` on every frame.
    /// `on_frame` is called after each new frame (the UI uses it to request a repaint).
    pub fn start(
        index: CameraIndex,
        bindings: Vec<Binding>,
        on_frame: impl Fn() + Send + 'static,
    ) -> Self {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let stop = Arc::new(AtomicBool::new(false));

        let thread = {
            let shared = shared.clone();
            let stop = stop.clone();
            std::thread::Builder::new()
                .name("capture".into())
                .spawn(move || {
                    // Safety net: whatever ends this thread must be visible.
                    // A silent exit froze the video and removed the gamepad
                    // without any message (v0.7.0, see `decode_guarded`).
                    let result = catch_unwind(AssertUnwindSafe(|| {
                        capture_loop(index, bindings, &shared, &stop, &on_frame)
                    }));
                    let error = match result {
                        Ok(Ok(())) => return, // stopped by the UI
                        Ok(Err(e)) => format!("Camera error: {e:#}"),
                        Err(payload) => format!(
                            "Capture stopped by an internal error: {}",
                            panic_message(payload.as_ref())
                        ),
                    };
                    eprintln!("{error}");
                    // A panic while holding the lock poisons it; the UI must
                    // still be able to show the error.
                    shared.clear_poison();
                    shared.lock().unwrap().capture_error = Some(error);
                    on_frame();
                })
                .expect("spawning the capture thread")
        };

        Self {
            shared,
            stop,
            thread: Some(thread),
        }
    }
}

impl Drop for CameraWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// After this many undecodable frames in a row (~1 s) the camera counts as broken.
const MAX_BAD_FRAMES_IN_A_ROW: u32 = 30;

/// Runs a frame decode, turning a decoder unwind into an error.
///
/// nokhwa decodes MJPEG with `mozjpeg`, which reports libjpeg errors (a
/// corrupt frame, which USB webcams send now and then) by unwinding the
/// stack with `resume_unwind`: like a panic, but *without* printing a
/// message. Neither crate catches it, so one bad frame silently ended the
/// capture thread: frozen video, virtual gamepad gone, no error anywhere
/// (user report 2026-12-20, found with a gdb backtrace of the frozen app).
fn decode_guarded<T>(decode: impl FnOnce() -> Result<T, NokhwaError>) -> Result<T> {
    match catch_unwind(AssertUnwindSafe(decode)) {
        Ok(result) => Ok(result?),
        Err(payload) => bail!("corrupt frame ({})", panic_message(payload.as_ref())),
    }
}

/// The text of a panic or unwind payload.
fn panic_message(payload: &(dyn std::any::Any + Send)) -> String {
    if let Some(s) = payload.downcast_ref::<&str>() {
        s.to_string()
    } else if let Some(s) = payload.downcast_ref::<String>() {
        s.clone()
    } else {
        "unknown error".into()
    }
}

fn capture_loop(
    index: CameraIndex,
    bindings: Vec<Binding>,
    shared: &Mutex<Shared>,
    stop: &AtomicBool,
    on_frame: &dyn Fn(),
) -> Result<()> {
    // Ask for ~640x480: plenty for body tracking, cheap to decode. The camera
    // picks its closest supported format.
    let wanted = CameraFormat::new(Resolution::new(640, 480), FrameFormat::MJPEG, 30);
    let format = RequestedFormat::new::<RgbFormat>(RequestedFormatType::Closest(wanted));
    let mut camera = Camera::new(index, format)?;

    let mut estimator =
        match PoseEstimator::load(crate::pose::find_file(MODEL_PATH), PoseConfig::default()) {
            Ok(e) => Some(e),
            Err(e) => {
                shared.lock().unwrap().pose_error = Some(format!("Pose model: {e:#}"));
                None
            }
        };
    let mut hand_tracker = match &estimator {
        Some(e) => match HandEstimator::load(
            e.env(),
            crate::pose::find_file(HAND_MODEL_PATH),
            PoseConfig::default(),
        ) {
            Ok(h) => Some(HandTracker::new(h)),
            Err(e) => {
                shared.lock().unwrap().pose_error = Some(format!("Hand model: {e:#}"));
                None
            }
        },
        None => None,
    };
    camera.open_stream()?;

    let fmt = camera.camera_format();
    shared.lock().unwrap().status = format!(
        "{}  {}x{} {} @ {} fps",
        camera.info().human_name(),
        fmt.width(),
        fmt.height(),
        fmt.format(),
        fmt.frame_rate()
    );

    let mut smoother = PoseSmoother::default();
    let mut mapper = Mapper::new(bindings);
    let mut last_frame: Option<Instant> = None;
    // Created when the UI enables output, dropped (inputs released, device
    // removed) when it is disabled or this loop ends.
    let mut gamepad: Option<VirtualGamepad> = None;
    let mut gamepad_enabled = false;
    let mut vr_enabled = false;
    let mut vr: Option<VrSender> = None;
    // Kept while VR output is switched off and on: holds the calibration.
    let mut placer = HandPlacer::with_log();
    // The last calibration: without it, the default arm lengths give a
    // reach that barely moves forward (log 2026-12-30).
    let saved_arms = crate::settings::load_vr_arms().is_some_and(|a| placer.set_arms(a));
    if saved_arms {
        shared.lock().unwrap().vr_calibration =
            Some("Calibrated (arm lengths from the last time)".to_string());
    }
    let mut guide = PlacementGuide::default();
    let mut wrists = crate::vr::WristGuard::default();
    let mut voice = crate::voice::Voice::default();
    let mut speaker = crate::voice::Speaker::default();
    let mut signal_log = SignalLog::from_env();
    let mut frame_dump = crate::debug_dump::DumpDir::from_env("OXR_FRAME_DIR");

    let mut count = 0u32;
    let mut window = Instant::now();
    let mut bad_in_a_row = 0u32;
    while !stop.load(Ordering::Relaxed) {
        let buffer = camera.frame()?;
        let image = match decode_guarded(|| buffer.decode_image::<RgbFormat>()) {
            Ok(image) => {
                bad_in_a_row = 0;
                image
            }
            Err(e) => {
                bad_in_a_row += 1;
                if bad_in_a_row >= MAX_BAD_FRAMES_IN_A_ROW {
                    bail!("{bad_in_a_row} unreadable frames in a row, last: {e:#}");
                }
                shared.lock().unwrap().skipped_frames += 1;
                continue; // controls keep their state for one more frame
            }
        };
        let now = Instant::now();
        let dt = last_frame.map_or(0.0, |t| (now - t).as_secs_f32());
        last_frame = Some(now);
        let (width, height) = image.dimensions();
        count += 1;
        if let Some(d) = frame_dump.as_mut().and_then(|d| d.due().then_some(d)) {
            d.save("frame", width as usize, height as usize, image.as_raw());
        }

        let started = Instant::now();
        let pose = estimator
            .as_mut()
            .map(|e| e.estimate(width, height, image.as_raw()));
        let inference_ms = started.elapsed().as_secs_f32() * 1000.0;

        let mut s = shared.lock().unwrap();
        let raw_pose = match pose {
            Some(Ok(p)) => {
                s.inference_ms = inference_ms;
                Some(p)
            }
            Some(Err(e)) => {
                s.pose_error = Some(format!("Pose estimation: {e:#}"));
                None
            }
            None => None,
        };
        let pose = raw_pose
            .as_ref()
            .map(|p| smoother.smooth(p, dt, height as f32, s.smoothing));
        let calibration = s.calibration;
        if let Some(bindings) = s.new_bindings.take() {
            // Buttons the new mapping no longer drives are released on the
            // next gamepad update, as the new controls don't include them.
            if mapper.set_bindings(bindings)
                && let Some(log) = &mut signal_log
            {
                log.restart_header();
            }
        }
        drop(s); // the hand model runs without holding the UI lock

        let started = Instant::now();
        let mut hands = Vec::new();
        if let (Some(t), Some(p)) = (&mut hand_tracker, &pose) {
            match t.update(width, height, image.as_raw(), p) {
                Ok(h) => hands = h,
                Err(e) => {
                    shared.lock().unwrap().pose_error = Some(format!("Hand estimation: {e:#}"));
                    hand_tracker = None;
                }
            }
        }
        let hand_ms = started.elapsed().as_secs_f32() * 1000.0;

        let controls = mapper
            .update(pose.as_ref(), &hands, dt, calibration)
            .to_vec();
        if let Some(log) = &mut signal_log {
            // The guide's values are from the previous frame (it runs below).
            let sent_turn = vr.as_ref().map(VrSender::angular_speeds);
            log.write(
                pose.as_ref(),
                &hands,
                &mapper,
                &controls,
                guide.measures(),
                sent_turn,
            );
        }

        let mut s = shared.lock().unwrap();
        s.hand_ms = hand_ms;

        if s.gamepad_enabled != gamepad_enabled {
            gamepad_enabled = s.gamepad_enabled;
            gamepad = None;
            s.gamepad_status = None;
            if gamepad_enabled {
                match VirtualGamepad::create() {
                    Ok(g) => {
                        s.gamepad_status = Some(format!("Gamepad on ({})", g.node));
                        gamepad = Some(g);
                    }
                    Err(e) => s.gamepad_status = Some(format!("Gamepad error: {e}")),
                }
            }
        }
        if let Some(g) = &mut gamepad
            && let Err(e) = g.set(GamepadState::from_controls(&mapper.bindings, &controls))
        {
            s.gamepad_status = Some(format!("Gamepad error: {e}"));
            gamepad = None;
        }

        if s.vr_enabled != vr_enabled {
            vr_enabled = s.vr_enabled;
            vr = None;
            s.vr_status = None;
            s.vr_hands = [None; 2];
            if vr_enabled {
                match VrSender::new() {
                    Ok(v) => {
                        s.vr_status = Some(format!("VR on (127.0.0.1:{})", crate::vr::PORT));
                        vr = Some(v);
                    }
                    Err(e) => s.vr_status = Some(format!("VR error: {e:#}")),
                }
            }
        }
        let mut placement = None;
        if let Some(v) = &mut vr {
            if std::mem::take(&mut s.vr_calibrate) {
                placer.start_calibration();
            }
            let checks = guide.update(pose.as_ref(), dt).clone();
            let waiting = (!guide.ready()).then(|| checks.first_hint().unwrap_or("hold still"));
            placement = Some(checks);
            let mut save_facing = false;
            let hint = placement.as_ref().and_then(|p| p.spoken_hint());
            let mut say = None;
            match placer.calibrate(pose.as_ref(), dt, waiting) {
                Some(CalibrationEvent::Progress(m)) => s.vr_calibration = Some(m),
                Some(CalibrationEvent::Failed(m)) => {
                    s.vr_calibration = Some(m);
                    say = Some("calibration failed, try again".to_owned());
                }
                Some(CalibrationEvent::Done(m)) => {
                    s.vr_calibration = Some(m);
                    crate::settings::save_vr_arms(placer.arms());
                    save_facing = true;
                    say = Some("calibrated".to_owned());
                }
                None => {}
            }
            let said = voice.update(hint, placer.calibration_phase(), dt);
            if let Some(text) = say.or(said).filter(|_| s.vr_voice) {
                speaker.say(&text);
            }
            let body_height = if s.body_height > 0.0 {
                s.body_height
            } else {
                1.75
            };
            let hand_wrists = std::array::from_fn(|i| {
                hands
                    .iter()
                    .find(|h| h.side as usize == i && h.found())
                    .map(|h| h.landmarks[crate::hand::landmark::WRIST])
            });
            let positions = pose.as_ref().map_or([None; 2], |p| {
                let p = wrists.check(p, hand_wrists, dt);
                placer.place(
                    &p,
                    hand_wrists,
                    body_height,
                    s.vr_width_scale,
                    s.vr_reach_scale,
                )
            });
            s.vr_hands = positions;
            let shapes = std::array::from_fn(|i| {
                hands
                    .iter()
                    .find(|h| h.side as usize == i && h.found())
                    .map(|h| HandShape {
                        curls: h.finger_curls(),
                        rotation: h.palm_rotation(),
                    })
            });
            let latency = now.elapsed().as_secs_f32() + s.vr_prediction_ms / 1000.0;
            v.smoothing = s.vr_smoothing;
            let inputs = crate::vr::vr_inputs(&mapper.bindings, &controls);
            if let Err(e) = v.send(positions, shapes, inputs, save_facing, dt, latency) {
                s.vr_status = Some(format!("VR error: {e:#}"));
                vr = None;
            }
        }

        s.latest = Some(Frame {
            width,
            height,
            rgb: image.into_raw(),
            controls,
            pose,
            raw_pose,
            hands,
            placement,
        });
        let elapsed = window.elapsed().as_secs_f32();
        if elapsed >= 1.0 {
            s.fps = count as f32 / elapsed;
            count = 0;
            window = Instant::now();
        }
        drop(s);
        on_frame();
    }
    camera.stop_stream()?;
    Ok(())
}

/// Debug: per-frame CSV of signal values and joint confidences, enabled with
/// env `OXR_SIGNAL_LOG=<file>`. Used to set thresholds from real movement data.
struct SignalLog {
    out: std::io::BufWriter<std::fs::File>,
    start: Instant,
    header_written: bool,
    /// Per side: the last measured palm rotation and when, for the raw
    /// turn rate.
    palms: [Option<(crate::quat::Quat, Instant)>; 2],
}

impl SignalLog {
    /// After a mapping change the columns change: a new header row follows.
    fn restart_header(&mut self) {
        self.header_written = false;
    }

    /// Signals logged besides the bound ones.
    const EXTRA: [Signal; 5] = [
        Signal::Squat,
        Signal::ShoulderHeight,
        Signal::KneesAngle,
        Signal::HandHeight(Side::Left),
        Signal::HandHeight(Side::Right),
    ];
    /// Joints whose confidence is logged.
    const JOINTS: [Joint; 15] = [
        Joint::LeftElbow,
        Joint::RightElbow,
        Joint::LeftWrist,
        Joint::RightWrist,
        Joint::LeftShoulder,
        Joint::RightShoulder,
        Joint::LeftHip,
        Joint::RightHip,
        Joint::LeftKnee,
        Joint::RightKnee,
        Joint::LeftAnkle,
        Joint::RightAnkle,
        Joint::Nose,
        Joint::LeftEye,
        Joint::RightEye,
    ];

    fn from_env() -> Option<Self> {
        let path = std::env::var_os("OXR_SIGNAL_LOG")?;
        let file = std::fs::File::create(&path)
            .inspect_err(|e| eprintln!("signal log {}: {e}", path.display()))
            .ok()?;
        Some(Self {
            out: std::io::BufWriter::new(file),
            start: Instant::now(),
            header_written: false,
            palms: [None; 2],
        })
    }

    fn write(
        &mut self,
        pose: Option<&Pose>,
        hands: &[Hand],
        mapper: &Mapper,
        controls: &[ControlState],
        placement: (Option<f32>, Option<f32>),
        sent_turn: Option<[f32; 2]>,
    ) {
        let bindings = &mapper.bindings;
        let floor: &FloorTracker = mapper.floor();
        use std::io::Write;
        let fmt = |v: Option<f32>| v.map_or(String::new(), |v| format!("{v:.3}"));
        if !self.header_written {
            self.header_written = true;
            let mut header = vec!["t".to_string()];
            header.extend(
                bindings
                    .iter()
                    .map(|b| format!("{} [{}]", b.signal.name(), b.target.label())),
            );
            header.extend(bindings.iter().map(|b| format!("out {}", b.target.label())));
            header.extend(Self::EXTRA.iter().map(|s| s.name()));
            header.extend(["feet rise".to_string(), "jump (shoulder rise)".to_string()]);
            header.extend(["foot rise L".to_string(), "foot rise R".to_string()]);
            header.extend([
                "raw wrist gap (bu)".to_string(),
                "raw wrist L below shoulders (bu)".to_string(),
                "raw wrist R below shoulders (bu)".to_string(),
            ]);
            for side in ["left", "right"] {
                header.push(format!("hand presence {side}"));
                header.push(format!("hand openness {side}"));
                header.push(format!("index joints {side}"));
                header.push(format!("index reach {side}"));
                header.push(format!("grip joints {side}"));
                header.push(format!("grip reach {side}"));
                header.push(format!("palm facing {side}"));
                header.push(format!("handedness {side}"));
            }
            header.extend([
                "placement off center".to_string(),
                "placement turn".to_string(),
            ]);
            for side in ["L", "R"] {
                header.push(format!("palm turn raw {side} (deg/s)"));
                header.push(format!("palm turn sent {side} (deg/s)"));
            }
            for side in ["L", "R"] {
                header.push(format!("hand-pose wrist gap {side} (bu)"));
            }
            header.extend(Self::JOINTS.iter().map(|j| format!("score {j:?}")));
            for j in Self::JOINTS {
                header.push(format!("x {j:?}"));
                header.push(format!("y {j:?}"));
            }
            let _ = writeln!(self.out, "{}", header.join(","));
        }
        let mut row = vec![format!("{:.3}", self.start.elapsed().as_secs_f32())];
        row.extend(controls.iter().map(|c| fmt(c.signal)));
        row.extend(controls.iter().map(|c| format!("{:.2}", c.output)));
        row.extend(
            Self::EXTRA
                .iter()
                .map(|s| fmt(pose.and_then(|p| s.value(p)))),
        );
        row.push(fmt(pose.and_then(|p| floor.feet_rise(p))));
        row.push(fmt(pose.and_then(|p| floor.jump(p))));
        let rises = pose.map_or([None; 2], |p| floor.foot_rises(p));
        row.push(fmt(rises[0]));
        row.push(fmt(rises[1]));
        // Wrist geometry for the arms-crossed gesture, ignoring confidence
        // (logged separately), so thresholds can be tuned from low scores.
        let raw = pose.and_then(|p| {
            let unit = body_unit(p)?;
            let (ls, rs) = (p.joint(Joint::LeftShoulder), p.joint(Joint::RightShoulder));
            let shoulder_y = (ls.y + rs.y) / 2.0;
            let (lw, rw) = (p.joint(Joint::LeftWrist), p.joint(Joint::RightWrist));
            Some([
                (lw.x - rw.x).abs() / unit,
                (lw.y - shoulder_y) / unit,
                (rw.y - shoulder_y) / unit,
            ])
        });
        for i in 0..3 {
            row.push(fmt(raw.map(|r| r[i])));
        }
        for side in [Side::Left, Side::Right] {
            // Logged even below the presence threshold, to tune it.
            let hand = hands.iter().find(|h| h.side == side);
            row.push(fmt(hand.map(|h| h.presence)));
            row.push(fmt(hand.and_then(Hand::openness)));
            // Raw per-frame curl parts (unsmoothed), to tune the blend.
            let parts = hand.map(Hand::curl_parts);
            let grip = |c: [f32; 5]| (c[2] + c[3] + c[4]) / 3.0;
            row.push(fmt(parts.map(|p| p.0[1])));
            row.push(fmt(parts.and_then(|p| p.1).map(|r| r[1])));
            row.push(fmt(parts.map(|p| grip(p.0))));
            row.push(fmt(parts.and_then(|p| p.1).map(grip)));
            row.push(fmt(parts.map(|p| p.2)));
            row.push(fmt(hand.map(|h| h.handedness)));
        }
        row.push(fmt(placement.0));
        row.push(fmt(placement.1));
        for side in [Side::Left, Side::Right] {
            let i = side as usize;
            let now = Instant::now();
            let rotation = hands
                .iter()
                .find(|h| h.side == side && h.found())
                .and_then(Hand::palm_rotation);
            let raw = match (self.palms[i], rotation) {
                (Some((before, at)), Some(r)) => {
                    let w = crate::quat::angular_velocity(
                        before,
                        r,
                        now.duration_since(at).as_secs_f32(),
                    );
                    Some(
                        (w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
                            .sqrt()
                            .to_degrees(),
                    )
                }
                _ => None,
            };
            self.palms[i] = rotation.map(|r| (r, now));
            row.push(fmt(raw));
            row.push(fmt(sent_turn.map(|t| t[i])));
        }
        for side in [Side::Left, Side::Right] {
            // How far the hand model's wrist is from the pose's, to tune
            // `vr::HAND_WRIST_*` (logged whatever the pose wrist's score).
            let gap = pose
                .zip(hands.iter().find(|h| h.side == side && h.found()))
                .and_then(|(p, h)| {
                    let w = p.joint(match side {
                        Side::Left => Joint::LeftWrist,
                        Side::Right => Joint::RightWrist,
                    });
                    let (x, y) = h.landmarks[crate::hand::landmark::WRIST];
                    Some((w.x - x).hypot(w.y - y) / body_unit(p)?)
                });
            row.push(fmt(gap));
        }
        row.extend(
            Self::JOINTS
                .iter()
                .map(|&j| fmt(pose.map(|p| p.joint(j).score))),
        );
        for j in Self::JOINTS {
            row.push(fmt(pose.map(|p| p.joint(j).x)));
            row.push(fmt(pose.map(|p| p.joint(j).y)));
        }
        let _ = writeln!(self.out, "{}", row.join(","));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nokhwa::Buffer;

    /// An all-zero frame, a typical USB glitch. Probed 2026-12-20: libjpeg
    /// fatal errors ("Not a JPEG file", "Bogus marker length", "Bogus Huffman
    /// table definition") unwind; truncated or zeroed scan data only warns.
    fn corrupt_mjpeg() -> Buffer {
        Buffer::new(Resolution::new(640, 480), &[0; 5000], FrameFormat::MJPEG)
    }

    #[test]
    fn nokhwa_unwinds_on_a_corrupt_mjpeg_frame() {
        // Documents the root cause of the v0.7.0 freeze: no `Err`, an unwind.
        let buffer = corrupt_mjpeg();
        let result = catch_unwind(AssertUnwindSafe(|| buffer.decode_image::<RgbFormat>()));
        assert!(result.is_err(), "nokhwa returned instead of unwinding");
    }

    #[test]
    fn guarded_decode_turns_the_unwind_into_an_error() {
        let buffer = corrupt_mjpeg();
        let err = decode_guarded(|| buffer.decode_image::<RgbFormat>()).unwrap_err();
        assert!(err.to_string().contains("corrupt frame"), "{err}");
    }
}
