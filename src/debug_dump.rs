//! Debug aid: saves images (camera frames, hand-model crops) as PPM files
//! into a folder given by an environment variable, at most every
//! [`DumpDir::INTERVAL`] and up to [`DumpDir::MAX`] files. Off unless the
//! variable is set. File names start with the milliseconds since the dump
//! started, so frames and crops from the same moment line up.

use std::path::PathBuf;
use std::time::{Duration, Instant};

pub struct DumpDir {
    dir: PathBuf,
    started: Instant,
    last: Option<Instant>,
    count: u32,
}

impl DumpDir {
    pub const INTERVAL: Duration = Duration::from_millis(250);
    pub const MAX: u32 = 1000;

    /// `None` unless the environment variable `var` names a usable folder.
    pub fn from_env(var: &str) -> Option<Self> {
        let dir = PathBuf::from(std::env::var_os(var)?);
        if let Err(e) = std::fs::create_dir_all(&dir) {
            eprintln!("{var}: cannot create {}: {e}", dir.display());
            return None;
        }
        Some(Self {
            dir,
            started: Instant::now(),
            last: None,
            count: 0,
        })
    }

    /// Whether the next image is due. Call once per opportunity; a `true`
    /// starts the next interval.
    pub fn due(&mut self) -> bool {
        let now = Instant::now();
        if self.count >= Self::MAX || self.last.is_some_and(|t| now - t < Self::INTERVAL) {
            return false;
        }
        self.last = Some(now);
        true
    }

    /// Writes an RGB image as `<ms>-<name>.ppm`.
    pub fn save(&mut self, name: &str, width: usize, height: usize, rgb: &[u8]) {
        self.count += 1;
        let ms = self.started.elapsed().as_millis();
        let path = self.dir.join(format!("{ms:07}-{name}.ppm"));
        let mut data = format!("P6\n{width} {height}\n255\n").into_bytes();
        data.extend_from_slice(rgb);
        if let Err(e) = std::fs::write(&path, data) {
            eprintln!("{}: {e}", path.display());
        }
    }
}
