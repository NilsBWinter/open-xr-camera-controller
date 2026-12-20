//! Small settings that survive a restart, stored as plain files in
//! `$XDG_CONFIG_HOME/open-xr-camera-controller/` (default `~/.config/...`).

use std::path::PathBuf;

use crate::camera::CameraDevice;

const APP_DIR: &str = "open-xr-camera-controller";
const LAST_CAMERA_FILE: &str = "last-camera";

fn config_dir() -> Option<PathBuf> {
    let base = match std::env::var_os("XDG_CONFIG_HOME").filter(|v| !v.is_empty()) {
        Some(dir) => PathBuf::from(dir),
        None => PathBuf::from(std::env::var_os("HOME")?).join(".config"),
    };
    Some(base.join(APP_DIR))
}

/// Name of the camera that last delivered video, if one was saved.
pub fn load_last_camera() -> Option<String> {
    let text = std::fs::read_to_string(config_dir()?.join(LAST_CAMERA_FILE)).ok()?;
    let name = text.trim();
    (!name.is_empty()).then(|| name.to_string())
}

/// Remembers the camera by name: device numbers change when cameras are
/// plugged in again, names don't.
pub fn save_last_camera(name: &str) {
    let Some(dir) = config_dir() else { return };
    let result = std::fs::create_dir_all(&dir)
        .and_then(|()| std::fs::write(dir.join(LAST_CAMERA_FILE), format!("{name}\n")));
    if let Err(e) = result {
        eprintln!("Could not save the last camera in {}: {e}", dir.display());
    }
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
