//! Webcam access: listing devices and capturing frames on a background thread.

use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread::JoinHandle,
    time::Instant,
};

use anyhow::Result;
use nokhwa::{
    Camera, query,
    pixel_format::RgbFormat,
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

/// One decoded RGB frame.
pub struct Frame {
    pub width: u32,
    pub height: u32,
    pub rgb: Vec<u8>,
}

/// State shared between the capture thread and the UI.
#[derive(Default)]
pub struct Shared {
    /// The newest frame not yet picked up by the UI.
    pub latest: Option<Frame>,
    /// Human-readable status, e.g. the negotiated format or an error.
    pub status: String,
    pub fps: f32,
}

/// Runs a capture loop on its own thread until dropped.
pub struct CameraWorker {
    pub shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl CameraWorker {
    /// Starts capturing from `index`. `on_frame` is called after each new
    /// frame (the UI uses it to request a repaint).
    pub fn start(index: CameraIndex, on_frame: impl Fn() + Send + 'static) -> Self {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let stop = Arc::new(AtomicBool::new(false));

        let thread = {
            let shared = shared.clone();
            let stop = stop.clone();
            std::thread::spawn(move || {
                if let Err(e) = capture_loop(index, &shared, &stop, &on_frame) {
                    shared.lock().unwrap().status = format!("Camera error: {e}");
                    on_frame();
                }
            })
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

fn capture_loop(
    index: CameraIndex,
    shared: &Mutex<Shared>,
    stop: &AtomicBool,
    on_frame: &dyn Fn(),
) -> Result<()> {
    // Ask for ~640x480: plenty for body tracking, cheap to decode. The camera
    // picks its closest supported format.
    let wanted = CameraFormat::new(Resolution::new(640, 480), FrameFormat::MJPEG, 30);
    let format = RequestedFormat::new::<RgbFormat>(RequestedFormatType::Closest(wanted));
    let mut camera = Camera::new(index, format)?;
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

    let mut count = 0u32;
    let mut window = Instant::now();
    while !stop.load(Ordering::Relaxed) {
        let image = camera.frame()?.decode_image::<RgbFormat>()?;
        count += 1;

        let mut s = shared.lock().unwrap();
        s.latest = Some(Frame {
            width: image.width(),
            height: image.height(),
            rgb: image.into_raw(),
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
