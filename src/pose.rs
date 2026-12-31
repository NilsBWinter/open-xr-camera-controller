//! Body pose estimation with MoveNet SinglePose Lightning (ONNX Runtime).
//!
//! Model I/O (checked with ort on `models/movenet-lightning.onnx`):
//! - input  `input`:    int32 `[1, 192, 192, 3]`, RGB values 0..=255
//! - output `output_0`: f32   `[1, 1, 17, 3]`, per keypoint `(y, x, score)`,
//!   with y/x normalized to 0..1 over the (square) input image.

use std::path::Path;

use anyhow::{Context, Result, ensure};
use ort::{environment::Environment, session::Session, value::TensorRef};

pub const MODEL_PATH: &str = "models/movenet-lightning.onnx";
const INPUT_SIZE: usize = 192;

/// Joints below this confidence are treated as not visible.
pub const MIN_SCORE: f32 = 0.3;

/// The 17 COCO keypoints, in MoveNet's output order.
#[allow(dead_code)] // variants are used by index; named ones come in handy for gestures
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Joint {
    Nose,
    LeftEye,
    RightEye,
    LeftEar,
    RightEar,
    LeftShoulder,
    RightShoulder,
    LeftElbow,
    RightElbow,
    LeftWrist,
    RightWrist,
    LeftHip,
    RightHip,
    LeftKnee,
    RightKnee,
    LeftAnkle,
    RightAnkle,
}
pub const NUM_JOINTS: usize = 17;

/// Pairs of joints connected by a bone, for drawing the skeleton.
pub const BONES: [(Joint, Joint); 16] = {
    use Joint::*;
    [
        (LeftEar, LeftEye),
        (LeftEye, Nose),
        (Nose, RightEye),
        (RightEye, RightEar),
        (LeftShoulder, RightShoulder),
        (LeftShoulder, LeftElbow),
        (LeftElbow, LeftWrist),
        (RightShoulder, RightElbow),
        (RightElbow, RightWrist),
        (LeftShoulder, LeftHip),
        (RightShoulder, RightHip),
        (LeftHip, RightHip),
        (LeftHip, LeftKnee),
        (LeftKnee, LeftAnkle),
        (RightHip, RightKnee),
        (RightKnee, RightAnkle),
    ]
};

/// A detected joint position in frame pixel coordinates.
#[derive(Clone, Copy, Debug, Default)]
pub struct Keypoint {
    pub x: f32,
    pub y: f32,
    /// Model confidence, 0..1. Below ~0.3 the joint is usually not visible.
    pub score: f32,
}

#[derive(Clone, Debug)]
pub struct Pose {
    pub keypoints: [Keypoint; NUM_JOINTS],
    /// Width of the frame the keypoints refer to, in pixels.
    pub frame_width: f32,
    /// Height of that frame, in pixels.
    pub frame_height: f32,
}

impl Pose {
    pub fn joint(&self, j: Joint) -> Keypoint {
        self.keypoints[j as usize]
    }
}

/// Runtime tuning for the model. Defaults target low-end CPUs.
#[derive(Clone, Copy, Debug)]
pub struct PoseConfig {
    /// Threads ONNX Runtime may use inside one inference.
    pub threads: usize,
    /// Whether idle worker threads busy-wait for work. Lowers latency a tiny bit
    /// but burns CPU between frames, which is bad on small machines.
    pub spinning: bool,
}

impl Default for PoseConfig {
    fn default() -> Self {
        Self {
            threads: 2,
            spinning: false,
        }
    }
}

pub struct PoseEstimator {
    session: Session,
    _env: Environment,
    input: Vec<i32>,
}

impl PoseEstimator {
    pub fn load(path: impl AsRef<Path>, config: PoseConfig) -> Result<Self> {
        let path = path.as_ref();
        ensure!(
            path.exists(),
            "pose model not found at {} (run scripts/download-models.sh)",
            path.display()
        );
        let env = ort_init()?.with_name("open-xr-camera-controller").build()?;
        // Builder errors carry the (non-Send) builder; keep just the message.
        let opt = |e: ort::Error<_>| anyhow::anyhow!("{e}");
        let session = Session::builder(&env)?
            .with_intra_threads(config.threads)
            .map_err(opt)?
            .with_inter_threads(1)
            .map_err(opt)?
            .with_intra_op_spinning(config.spinning)
            .map_err(opt)?
            .with_inter_op_spinning(false)
            .map_err(opt)?
            .commit_from_file(path)
            .with_context(|| format!("loading {}", path.display()))?;
        Ok(Self {
            session,
            _env: env,
            input: vec![0; INPUT_SIZE * INPUT_SIZE * 3],
        })
    }

    /// The ONNX Runtime environment, for loading further models into it.
    pub fn env(&self) -> &Environment {
        &self._env
    }

    /// Runs the model on an RGB frame and returns keypoints in frame pixels.
    pub fn estimate(&mut self, width: u32, height: u32, rgb: &[u8]) -> Result<Pose> {
        let letterbox = Letterbox::new(width, height);
        letterbox.fill_input(rgb, &mut self.input);

        let tensor = TensorRef::from_array_view(([1, INPUT_SIZE, INPUT_SIZE, 3], &self.input[..]))?;
        let outputs = self.session.run(ort::inputs!["input" => tensor])?;
        let (_, out) = outputs["output_0"].try_extract_tensor::<f32>()?;
        ensure!(
            out.len() == NUM_JOINTS * 3,
            "unexpected output size {}",
            out.len()
        );

        let mut keypoints = [Keypoint::default(); NUM_JOINTS];
        for (kp, &[ny, nx, score]) in keypoints.iter_mut().zip(out.as_chunks::<3>().0) {
            let (x, y) = letterbox.to_frame(nx, ny);
            *kp = Keypoint { x, y, score };
        }
        Ok(Pose {
            keypoints,
            frame_width: width as f32,
            frame_height: height as f32,
        })
    }
}

/// Maps a non-square frame onto the square model input by centering it on a
/// black square (padding instead of stretching keeps body proportions).
struct Letterbox {
    width: u32,
    height: u32,
    side: f32,
    pad_x: f32,
    pad_y: f32,
}

impl Letterbox {
    fn new(width: u32, height: u32) -> Self {
        let side = width.max(height) as f32;
        Self {
            width,
            height,
            side,
            pad_x: (side - width as f32) / 2.0,
            pad_y: (side - height as f32) / 2.0,
        }
    }

    /// Normalized model coordinates (0..1) → frame pixels.
    fn to_frame(&self, nx: f32, ny: f32) -> (f32, f32) {
        (nx * self.side - self.pad_x, ny * self.side - self.pad_y)
    }

    /// Bilinear-resamples the letterboxed frame into the 192x192 input tensor.
    fn fill_input(&self, rgb: &[u8], input: &mut [i32]) {
        let (w, h) = (self.width as usize, self.height as usize);
        let scale = self.side / INPUT_SIZE as f32;
        for oy in 0..INPUT_SIZE {
            // Sample at pixel centers.
            let fy = (oy as f32 + 0.5) * scale - 0.5 - self.pad_y;
            for ox in 0..INPUT_SIZE {
                let fx = (ox as f32 + 0.5) * scale - 0.5 - self.pad_x;
                let out = &mut input[(oy * INPUT_SIZE + ox) * 3..][..3];
                if fx < -0.5 || fy < -0.5 || fx > w as f32 - 0.5 || fy > h as f32 - 0.5 {
                    out.fill(0); // padding
                    continue;
                }
                let x0 = (fx.floor().max(0.0) as usize).min(w - 1);
                let y0 = (fy.floor().max(0.0) as usize).min(h - 1);
                let x1 = (x0 + 1).min(w - 1);
                let y1 = (y0 + 1).min(h - 1);
                let tx = (fx - x0 as f32).clamp(0.0, 1.0);
                let ty = (fy - y0 as f32).clamp(0.0, 1.0);
                let px = |x: usize, y: usize, c: usize| rgb[(y * w + x) * 3 + c] as f32;
                for (c, value) in out.iter_mut().enumerate() {
                    let top = px(x0, y0, c) * (1.0 - tx) + px(x1, y0, c) * tx;
                    let bottom = px(x0, y1, c) * (1.0 - tx) + px(x1, y1, c) * tx;
                    *value = (top * (1.0 - ty) + bottom * ty).round() as i32;
                }
            }
        }
    }
}

/// A file of the app (`models/…`): in the working folder, else next to the
/// program or up to three folders above it. The program may be started from
/// elsewhere: a release package keeps `models/` next to the exe, a build in
/// the repository has it in the repository root above `target/<profile>/`.
pub fn find_file(relative: &str) -> std::path::PathBuf {
    let here = std::path::PathBuf::from(relative);
    if here.exists() {
        return here;
    }
    std::env::current_exe()
        .ok()
        .and_then(|exe| find_near(&exe, relative))
        .unwrap_or(here)
}

/// `relative` in the folder of `exe` or up to three folders above it.
fn find_near(exe: &std::path::Path, relative: &str) -> Option<std::path::PathBuf> {
    exe.ancestors()
        .skip(1) // the exe itself
        .take(4)
        .map(|dir| dir.join(relative))
        .find(|p| p.exists())
}

/// Starts ONNX Runtime. On Windows it is loaded from `onnxruntime.dll`
/// next to the program: Windows 11 has an older one in System32.
#[cfg(windows)]
fn ort_init() -> Result<ort::environment::EnvironmentBuilder> {
    let dll = std::env::current_exe()?.with_file_name("onnxruntime.dll");
    ensure!(
        dll.exists(),
        "{} not found: put onnxruntime.dll (ONNX Runtime 1.31, Windows x64) next to the program",
        dll.display()
    );
    ort::init_from(&dll).with_context(|| format!("loading {}", dll.display()))
}

#[cfg(not(windows))]
fn ort_init() -> Result<ort::environment::EnvironmentBuilder> {
    Ok(ort::init())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_models_above_a_build_folder() {
        let root = std::env::temp_dir().join(format!("oxr-find-{}", std::process::id()));
        let release = root.join("target").join("release");
        std::fs::create_dir_all(&release).unwrap();
        std::fs::create_dir_all(root.join("models")).unwrap();
        std::fs::write(root.join("models").join("m.onnx"), b"").unwrap();
        let exe = release.join("app.exe");
        // Repository build: target/release/app.exe, models/ two folders up.
        assert_eq!(find_near(&exe, "models/m.onnx"), Some(root.join("models/m.onnx")));
        // Not found further up than three folders.
        let deep = release.join("a").join("b").join("c").join("app.exe");
        assert_eq!(find_near(&deep, "models/m.onnx"), None);
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn letterbox_round_trips_frame_corners() {
        // 640x480 → padded vertically by 80px on each side.
        let lb = Letterbox::new(640, 480);
        let (x, y) = lb.to_frame(0.0, 80.0 / 640.0);
        assert!((x - 0.0).abs() < 1e-3 && (y - 0.0).abs() < 1e-3);
        let (x, y) = lb.to_frame(1.0, 560.0 / 640.0);
        assert!((x - 640.0).abs() < 1e-3 && (y - 480.0).abs() < 1e-3);
    }

    #[test]
    fn letterbox_pads_with_black_and_copies_content() {
        // Solid white 4x2 frame: top/bottom quarter of the square input is padding.
        let rgb = vec![255u8; 4 * 2 * 3];
        let mut input = vec![-1; INPUT_SIZE * INPUT_SIZE * 3];
        Letterbox::new(4, 2).fill_input(&rgb, &mut input);
        let at = |x: usize, y: usize| input[(y * INPUT_SIZE + x) * 3];
        assert_eq!(at(96, 10), 0, "top padding");
        assert_eq!(at(96, 96), 255, "content");
        assert_eq!(at(96, 181), 0, "bottom padding");
    }
}
