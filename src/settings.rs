//! Small settings that survive a restart, stored as plain files in
//! `$XDG_CONFIG_HOME/open-xr-camera-controller/` (default `~/.config/...`).

use std::path::PathBuf;

use crate::camera::CameraDevice;

const APP_DIR: &str = "open-xr-camera-controller";
const LAST_CAMERA_FILE: &str = "last-camera";
const LAST_PROFILE_FILE: &str = "last-profile";
const BODY_HEIGHT_FILE: &str = "body-height";
const VR_WIDTH_SCALE_FILE: &str = "vr-width-scale";
const VR_REACH_SCALE_FILE: &str = "vr-reach-scale";
const VR_PREDICTION_FILE: &str = "vr-prediction-ms";
const VR_SMOOTHING_FILE: &str = "vr-smoothing";
const VR_ARMS_FILE: &str = "vr-arms";
const VR_VOICE_FILE: &str = "vr-voice";

/// `$XDG_CONFIG_HOME/<app>` (default `~/.config/<app>`); on Windows
/// `%APPDATA%\<app>`, unless `XDG_CONFIG_HOME` is set (tests, scratch runs).
pub fn config_dir() -> Option<PathBuf> {
    let var = |name| std::env::var_os(name).filter(|v| !v.is_empty());
    let base = match var("XDG_CONFIG_HOME") {
        Some(dir) => PathBuf::from(dir),
        None if cfg!(windows) => PathBuf::from(var("APPDATA")?),
        None => PathBuf::from(var("HOME")?).join(".config"),
    };
    Some(base.join(APP_DIR))
}

/// A one-line setting, if saved.
fn load(file: &str) -> Option<String> {
    let text = std::fs::read_to_string(config_dir()?.join(file)).ok()?;
    let value = text.trim();
    (!value.is_empty()).then(|| value.to_string())
}

fn save(file: &str, value: &str) {
    let Some(dir) = config_dir() else { return };
    let result = std::fs::create_dir_all(&dir)
        .and_then(|()| std::fs::write(dir.join(file), format!("{value}\n")));
    if let Err(e) = result {
        eprintln!("Could not save {file} in {}: {e}", dir.display());
    }
}

/// Name of the camera that last delivered video, if one was saved.
pub fn load_last_camera() -> Option<String> {
    load(LAST_CAMERA_FILE)
}

/// Remembers the camera by name: device numbers change when cameras are
/// plugged in again, names don't.
pub fn save_last_camera(name: &str) {
    save(LAST_CAMERA_FILE, name);
}

/// The person's body height in meters, if saved.
pub fn load_body_height() -> Option<f32> {
    load(BODY_HEIGHT_FILE)?.parse().ok()
}

pub fn save_body_height(meters: f32) {
    save(BODY_HEIGHT_FILE, &format!("{meters:.2}"));
}

/// Scale of the hands' sideways distance in VR (1.0 = as measured), if saved.
pub fn load_vr_width_scale() -> Option<f32> {
    load(VR_WIDTH_SCALE_FILE)?.parse().ok()
}

pub fn save_vr_width_scale(scale: f32) {
    save(VR_WIDTH_SCALE_FILE, &format!("{scale:.2}"));
}

/// Scale of the hands' forward distance in VR (1.0 = as measured), if saved.
pub fn load_vr_reach_scale() -> Option<f32> {
    load(VR_REACH_SCALE_FILE)?.parse().ok()
}

pub fn save_vr_reach_scale(scale: f32) {
    save(VR_REACH_SCALE_FILE, &format!("{scale:.2}"));
}

/// Assumed camera delay in milliseconds for VR prediction, if saved.
pub fn load_vr_prediction_ms() -> Option<f32> {
    load(VR_PREDICTION_FILE)?.parse().ok()
}

pub fn save_vr_prediction_ms(ms: f32) {
    save(VR_PREDICTION_FILE, &format!("{ms:.0}"));
}

/// The "VR smoothing" setting (0..1), if saved.
pub fn load_vr_smoothing() -> Option<f32> {
    load(VR_SMOOTHING_FILE)?.parse().ok()
}

pub fn save_vr_smoothing(value: f32) {
    save(VR_SMOOTHING_FILE, &format!("{value:.2}"));
}

/// Whether the VR hints are spoken, if saved.
pub fn load_vr_voice() -> Option<bool> {
    load(VR_VOICE_FILE)?.parse().ok()
}

pub fn save_vr_voice(on: bool) {
    save(VR_VOICE_FILE, &on.to_string());
}

/// The calibrated arm segments per side, `[upper arm, forearm]` in body
/// units (left, right), if saved.
pub fn load_vr_arms() -> Option<[[f32; 2]; 2]> {
    let v: Vec<f32> = load(VR_ARMS_FILE)?
        .split_whitespace()
        .map(str::parse)
        .collect::<Result<_, _>>()
        .ok()?;
    let [a, b, c, d] = v[..] else { return None };
    Some([[a, b], [c, d]])
}

pub fn save_vr_arms(arms: [[f32; 2]; 2]) {
    let [[a, b], [c, d]] = arms;
    save(VR_ARMS_FILE, &format!("{a:.3} {b:.3} {c:.3} {d:.3}"));
}

/// Name of the mapping profile used last, if one was saved.
pub fn load_last_profile() -> Option<String> {
    load(LAST_PROFILE_FILE)
}

pub fn save_last_profile(name: &str) {
    save(LAST_PROFILE_FILE, name);
}

/// The order in which cameras are tried at start: the remembered camera
/// first, then the others in list order.
pub fn startup_order(devices: &[CameraDevice], last: Option<&str>) -> Vec<CameraDevice> {
    let mut order = devices.to_vec();
    if let Some(pos) = last.and_then(|name| order.iter().position(|d| d.name == name)) {
        let remembered = order.remove(pos);
        order.insert(0, remembered);
    }
    order
}

#[cfg(test)]
mod tests {
    use super::*;
    use nokhwa::utils::CameraIndex;

    fn cams(names: &[&str]) -> Vec<CameraDevice> {
        names
            .iter()
            .enumerate()
            .map(|(i, n)| CameraDevice {
                name: n.to_string(),
                index: CameraIndex::Index(i as u32),
            })
            .collect()
    }

    fn names(order: &[CameraDevice]) -> Vec<&str> {
        order.iter().map(|d| d.name.as_str()).collect()
    }

    #[test]
    fn remembered_camera_is_tried_first() {
        let devices = cams(&["3D", "Webcam", "Other"]);
        let order = startup_order(&devices, Some("Webcam"));
        assert_eq!(names(&order), ["Webcam", "3D", "Other"]);
    }

    #[test]
    fn unknown_or_missing_camera_keeps_the_list_order() {
        let devices = cams(&["3D", "Webcam"]);
        assert_eq!(names(&startup_order(&devices, None)), ["3D", "Webcam"]);
        assert_eq!(
            names(&startup_order(&devices, Some("Unplugged"))),
            ["3D", "Webcam"]
        );
    }
}
