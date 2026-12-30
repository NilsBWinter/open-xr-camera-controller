mod angles;
mod camera;
mod debug_dump;
mod gamepad;
mod hand;
mod mapping;
mod motion;
mod placement;
mod pose;
mod profile;
mod quat;
mod settings;
mod signals;
mod smoothing;
mod voice;
mod vr;

use angles::{AngleKind, Side};
use camera::{CameraDevice, CameraWorker, list_cameras};
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Stroke};
use hand::{HAND_BONES, Hand};
use mapping::{Binding, ControlKind, ControlState, Target, default_bindings};
use pose::{BONES, MIN_SCORE, Pose};
use profile::ProfileEntry;
use signals::{Calibration, Signal};
use smoothing::SmoothingConfig;

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Open XR Camera Controller")
            .with_inner_size([960.0, 640.0]),
        ..Default::default()
    };
    eframe::run_native(
        "Open XR Camera Controller",
        options,
        Box::new(|cc| Ok(Box::new(App::new(cc.egui_ctx.clone())))),
    )
}

struct App {
    ctx: egui::Context,
    devices: Vec<CameraDevice>,
    /// The camera currently streaming (kept by value, not list position,
    /// because the device list can change on refresh).
    selected: Option<CameraDevice>,
    worker: Option<CameraWorker>,
    /// The current worker has delivered at least one frame.
    got_frame: bool,
    /// Cameras still to try if the current one fails before its first frame.
    /// Only filled at start; a camera picked by hand shows its error instead.
    fallbacks: Vec<CameraDevice>,
    texture: Option<egui::TextureHandle>,
    /// Size of the frame in `texture`, in pixels.
    frame_size: egui::Vec2,
    /// Smoothed and raw pose of the frame currently shown.
    pose: Option<Pose>,
    raw_pose: Option<Pose>,
    hands: Vec<Hand>,
    /// Placement guide checks while VR output is on.
    placement: Option<placement::Placement>,
    show_skeleton: bool,
    show_angles: bool,
    /// Draw the unfiltered model output instead of the smoothed pose.
    show_raw: bool,
    /// Owned by the UI and pushed to the worker, so it survives camera switches.
    smoothing: SmoothingConfig,
    calibration: Calibration,
    /// Send controls to the virtual gamepad. Off at start: body movement
    /// must never reach a game unless the user switched it on.
    gamepad_enabled: bool,
    /// Send hand positions to the SteamVR driver. Off at start, like the gamepad.
    vr_enabled: bool,
    /// The person's height in meters, scales hand positions for VR.
    body_height: f32,
    /// Scale of the hands' sideways distance in VR (1.0 = as measured).
    vr_width_scale: f32,
    vr_reach_scale: f32,
    /// Assumed camera delay for VR prediction, milliseconds.
    vr_prediction_ms: f32,
    vr_smoothing: f32,
    vr_voice: bool,
    /// "Face camera" was clicked; handed to the worker once.
    vr_calibrate: bool,
    /// Active body → controller mapping (sent to the worker on camera start
    /// and on a profile switch).
    bindings: Vec<Binding>,
    /// Mapping profiles to pick from, and the active one.
    profiles: Vec<ProfileEntry>,
    profile: ProfileEntry,
    profile_error: Option<String>,
    /// The Controls panel shows the mapping editor.
    editing: bool,
    /// The mapping was edited and not saved yet.
    unsaved: bool,
    /// Open dialog for creating, renaming or deleting a preset.
    preset_dialog: Option<PresetDialog>,
    /// Live control states of the frame currently shown, in binding order.
    controls: Vec<ControlState>,
    /// Slowly refreshed copies of `pose` and `controls` for displayed numbers
    /// (see [`READOUT_INTERVAL`]); lights, bars and the skeleton stay live.
    readout_pose: Option<Pose>,
    readout_controls: Vec<ControlState>,
    readout_at: std::time::Instant,
    error: Option<String>,
    /// Debug: periodic self-screenshots (env `OXR_SCREENSHOT_DIR`).
    screenshots: Option<Screenshots>,
}

/// Saves a screenshot of the app window every [`Screenshots::INTERVAL`] as
/// numbered PPM files. A development aid: Wayland desktops usually block
/// external screenshot tools, but the app can always capture itself.
/// How often displayed numbers are refreshed. Numbers changing at camera rate
/// (30 Hz) are unreadable and tiring to look at.
const READOUT_INTERVAL: std::time::Duration = std::time::Duration::from_millis(150);

struct Screenshots {
    dir: std::path::PathBuf,
    last: std::time::Instant,
    count: u32,
}

impl Screenshots {
    const INTERVAL: std::time::Duration = std::time::Duration::from_millis(250);
    const MAX: u32 = 400;

    fn from_env() -> Option<Self> {
        let dir = std::path::PathBuf::from(std::env::var_os("OXR_SCREENSHOT_DIR")?);
        std::fs::create_dir_all(&dir).ok()?;
        Some(Self {
            dir,
            last: std::time::Instant::now(),
            count: 0,
        })
    }

    fn tick(&mut self, ctx: &egui::Context) {
        if self.count >= Self::MAX || self.last.elapsed() < Self::INTERVAL {
            return;
        }
        self.last = std::time::Instant::now();
        self.count += 1;
        let path = self.dir.join(format!("shot-{:04}.ppm", self.count));
        ctx.request_screenshot(move |image| {
            let [w, h] = image.resolution();
            let mut data = format!("P6\n{w} {h}\n255\n").into_bytes();
            for c in image.pixels() {
                data.extend_from_slice(&[c.r(), c.g(), c.b()]);
            }
            if let Err(e) = std::fs::write(&path, data) {
                eprintln!("screenshot {}: {e}", path.display());
            }
        });
    }
}

impl App {
    fn new(ctx: egui::Context) -> Self {
        let mut app = Self {
            ctx,
            devices: Vec::new(),
            selected: None,
            worker: None,
            got_frame: false,
            fallbacks: Vec::new(),
            texture: None,
            frame_size: egui::Vec2::ZERO,
            pose: None,
            raw_pose: None,
            hands: Vec::new(),
            placement: None,
            show_skeleton: true,
            show_angles: true,
            show_raw: false,
            smoothing: SmoothingConfig::default(),
            calibration: Calibration::default(),
            gamepad_enabled: false,
            vr_enabled: false,
            body_height: settings::load_body_height().unwrap_or(1.75),
            vr_width_scale: settings::load_vr_width_scale().unwrap_or(1.0),
            vr_reach_scale: settings::load_vr_reach_scale().unwrap_or(vr::DEFAULT_REACH_SCALE),
            vr_prediction_ms: settings::load_vr_prediction_ms().unwrap_or(50.0),
            vr_smoothing: settings::load_vr_smoothing().unwrap_or(vr::DEFAULT_SMOOTHING),
            vr_voice: settings::load_vr_voice().unwrap_or(true),
            vr_calibrate: false,
            bindings: default_bindings(),
            profiles: profile::list(),
            profile: ProfileEntry::built_in(),
            profile_error: None,
            editing: false,
            unsaved: false,
            preset_dialog: None,
            controls: Vec::new(),
            readout_pose: None,
            readout_controls: Vec::new(),
            readout_at: std::time::Instant::now(),
            error: None,
            screenshots: Screenshots::from_env(),
        };
        // The profile comes first: the camera worker starts with its bindings.
        let last_profile = settings::load_last_profile();
        if let Some(entry) = app
            .profiles
            .iter()
            .find(|p| Some(&p.name) == last_profile.as_ref())
        {
            app.apply_profile(entry.clone());
        }
        app.refresh_devices();
        let last = settings::load_last_camera();
        let mut order = settings::startup_order(&app.devices, last.as_deref());
        if !order.is_empty() {
            let first = order.remove(0);
            app.select(first);
            app.fallbacks = order;
        }
        app
    }

    fn refresh_devices(&mut self) {
        match list_cameras() {
            Ok(mut d) => {
                // A camera that is streaming is busy and fails the probe in
                // `list_cameras`, so keep the active one in the list.
                if let Some(sel) = &self.selected
                    && !d.contains(sel)
                {
                    d.push(sel.clone());
                    d.sort_by_key(|c| c.index.as_index().unwrap_or(u32::MAX));
                }
                self.devices = d;
                self.error = None;
            }
            Err(e) => self.error = Some(format!("Could not list cameras: {e}")),
        }
    }

    /// Loads a profile and hands its bindings to the running worker. On an
    /// error the current mapping stays and the error is shown.
    fn apply_profile(&mut self, entry: ProfileEntry) {
        match profile::load(&entry) {
            Ok(bindings) => {
                if let Some(w) = &self.worker {
                    w.shared.lock().unwrap().new_bindings = Some(bindings.clone());
                }
                self.bindings = bindings;
                self.controls.clear();
                self.readout_controls.clear();
                settings::save_last_profile(&entry.name);
                self.profile = entry;
                self.profile_error = None;
                self.unsaved = false;
            }
            Err(e) => self.profile_error = Some(format!("{e:#}")),
        }
    }

    fn profile_toolbar(&mut self, ui: &mut egui::Ui) {
        ui.label("Preset:");
        if self.unsaved {
            // Switching would silently drop the edits.
            ui.add_enabled_ui(false, |ui| {
                ui.label(egui::RichText::new(preset_label(&self.profile)).strong())
                    .on_disabled_hover_text("Save or revert the edited mapping first");
            });
            return;
        }
        let mut choice = None;
        egui::ComboBox::from_id_salt("profile")
            .selected_text(preset_label(&self.profile))
            .show_ui(ui, |ui| {
                for p in &self.profiles {
                    if ui
                        .selectable_label(*p == self.profile, preset_label(p))
                        .clicked()
                    {
                        choice = Some(p.clone());
                    }
                }
            });
        if let Some(p) = choice
            && p != self.profile
        {
            self.apply_profile(p);
        }
        let folder = profile::profiles_dir()
            .map(|d| d.display().to_string())
            .unwrap_or_default();
        if ui
            .button("⟳")
            .on_hover_text(format!(
                "Reload the presets from {folder} (after editing a file)"
            ))
            .clicked()
        {
            self.profiles = profile::list();
            let current = self
                .profiles
                .iter()
                .find(|p| p.name == self.profile.name)
                .cloned()
                .unwrap_or_else(ProfileEntry::built_in);
            self.apply_profile(current);
        }
        let custom = self.profile.path.is_some();
        ui.menu_button("⋯", |ui| {
            if ui.button("New preset…").clicked() {
                self.preset_dialog = Some(PresetDialog::new());
            }
            let rename = ui.add_enabled(custom, egui::Button::new("Rename…"));
            if rename
                .on_disabled_hover_text("The original preset can't be renamed")
                .clicked()
            {
                self.preset_dialog = Some(PresetDialog::rename(&self.profile.name));
            }
            let delete = ui.add_enabled(custom, egui::Button::new("Delete…"));
            if delete
                .on_disabled_hover_text("The original preset can't be deleted")
                .clicked()
            {
                self.preset_dialog = Some(PresetDialog::Delete);
            }
        })
        .response
        .on_hover_text(format!("New, rename, delete presets (files in {folder})"));
    }

    /// The open preset dialog, if any, as a modal window.
    fn preset_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some(dialog) = &mut self.preset_dialog else {
            return;
        };
        let mut close = false;
        let mut done = None;
        let response = egui::Modal::new(egui::Id::unique("preset_dialog")).show(ctx, |ui| {
            ui.set_width(320.0);
            match dialog {
                PresetDialog::Name {
                    rename,
                    name,
                    error,
                } => {
                    ui.heading(if *rename {
                        "Rename preset"
                    } else {
                        "New preset"
                    });
                    if !*rename {
                        ui.label("Starts from the current mapping.");
                    }
                    let edit = ui.text_edit_singleline(name);
                    if !edit.has_focus() && !edit.lost_focus() {
                        edit.request_focus();
                    }
                    if let Some(e) = error {
                        ui.colored_label(Color32::RED, e.as_str());
                    }
                    let enter = edit.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    ui.horizontal(|ui| {
                        if ui
                            .button(if *rename { "Rename" } else { "Create" })
                            .clicked()
                            || enter
                        {
                            done = Some(name.clone());
                        }
                        if ui.button("Cancel").clicked() {
                            close = true;
                        }
                    });
                }
                PresetDialog::Delete => {
                    ui.heading("Delete preset");
                    ui.label(format!(
                        "Delete \"{}\"? Its file is removed; this can't be undone.",
                        self.profile.name
                    ));
                    ui.horizontal(|ui| {
                        if ui.button("Delete").clicked() {
                            done = Some(String::new());
                        }
                        if ui.button("Cancel").clicked() {
                            close = true;
                        }
                    });
                }
            }
        });
        if response.should_close() {
            close = true;
        }
        if let Some(name) = done {
            let result = match dialog {
                PresetDialog::Name { rename: false, .. } => {
                    profile::create(&name, &self.bindings).map(Some)
                }
                PresetDialog::Name { rename: true, .. } => {
                    profile::rename(&self.profile, &name).map(Some)
                }
                PresetDialog::Delete => profile::delete(&self.profile).map(|()| None),
            };
            match result {
                Ok(Some(entry)) => {
                    // New: the edited mapping now lives in the new file.
                    // Rename: same mapping, new name.
                    self.profiles = profile::list();
                    settings::save_last_profile(&entry.name);
                    self.profile = entry;
                    self.unsaved = false;
                    self.profile_error = None;
                    close = true;
                }
                Ok(None) => {
                    self.profiles = profile::list();
                    self.apply_profile(ProfileEntry::built_in());
                    close = true;
                }
                Err(e) => match dialog {
                    PresetDialog::Name { error, .. } => *error = Some(format!("{e:#}")),
                    PresetDialog::Delete => {
                        self.profile_error = Some(format!("Could not delete the preset: {e:#}"));
                        close = true;
                    }
                },
            }
        }
        if close {
            self.preset_dialog = None;
        }
    }

    fn select(&mut self, device: CameraDevice) {
        // Drop the old worker first so the device is released before reopening.
        self.worker = None;
        self.got_frame = false;
        self.texture = None;
        self.pose = None;
        self.raw_pose = None;
        self.controls.clear();
        self.readout_pose = None;
        self.readout_controls.clear();
        let ctx = self.ctx.clone();
        self.worker = Some(CameraWorker::start(
            device.index.clone(),
            self.bindings.clone(),
            move || ctx.request_repaint(),
        ));
        self.selected = Some(device);
    }

    /// At start: if the camera failed before showing any video (e.g. the 3D
    /// camera that rejects the requested format), move on to the next one.
    fn try_next_camera_on_failure(&mut self) {
        if self.got_frame || self.fallbacks.is_empty() {
            return;
        }
        let failed = self
            .worker
            .as_ref()
            .and_then(|w| w.shared.lock().unwrap().capture_error.clone());
        if let Some(error) = failed {
            let next = self.fallbacks.remove(0);
            eprintln!("Trying {} ({}) next after: {error}", next.name, next.index);
            self.select(next);
        }
    }

    /// Moves the newest captured frame (if any) into the GPU texture.
    fn upload_latest_frame(&mut self) {
        let Some(worker) = &self.worker else { return };
        let Some(frame) = ({
            let mut s = worker.shared.lock().unwrap();
            s.smoothing = self.smoothing;
            s.calibration = self.calibration;
            s.gamepad_enabled = self.gamepad_enabled;
            s.vr_enabled = self.vr_enabled;
            s.body_height = self.body_height;
            s.vr_width_scale = self.vr_width_scale;
            s.vr_reach_scale = self.vr_reach_scale;
            s.vr_prediction_ms = self.vr_prediction_ms;
            s.vr_smoothing = self.vr_smoothing;
            s.vr_voice = self.vr_voice;
            s.vr_calibrate |= std::mem::take(&mut self.vr_calibrate);
            s.latest.take()
        }) else {
            return;
        };
        if !self.got_frame {
            self.got_frame = true;
            self.fallbacks.clear();
            if let Some(d) = &self.selected {
                settings::save_last_camera(&d.name);
            }
        }
        self.frame_size = egui::vec2(frame.width as f32, frame.height as f32);
        self.pose = frame.pose;
        self.raw_pose = frame.raw_pose;
        self.hands = frame.hands;
        self.placement = frame.placement;
        self.controls = frame.controls;
        if self.readout_at.elapsed() >= READOUT_INTERVAL {
            self.readout_at = std::time::Instant::now();
            self.readout_pose = self.pose.clone();
            self.readout_controls = self.controls.clone();
        }
        let image =
            egui::ColorImage::from_rgb([frame.width as usize, frame.height as usize], &frame.rgb);
        match &mut self.texture {
            Some(t) => t.set(image, egui::TextureOptions::LINEAR),
            None => {
                self.texture = Some(self.ctx.load_texture(
                    "camera",
                    image,
                    egui::TextureOptions::LINEAR,
                ))
            }
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.upload_latest_frame();
        self.try_next_camera_on_failure();
        if let Some(shots) = &mut self.screenshots {
            shots.tick(ui.ctx());
        }

        egui::Panel::top("toolbar").show(ui, |ui| {
            // Wraps instead of cutting off: the gamepad switch must stay visible.
            ui.horizontal_wrapped(|ui| {
                ui.label("Camera:");
                let current = self
                    .selected
                    .as_ref()
                    .map(|d| format!("{} ({})", d.name, d.index))
                    .unwrap_or_else(|| "none".into());
                let mut choice = None;
                egui::ComboBox::from_id_salt("camera")
                    .selected_text(current)
                    .show_ui(ui, |ui| {
                        for d in &self.devices {
                            let label = format!("{} ({})", d.name, d.index);
                            let is_selected = self.selected.as_ref() == Some(d);
                            if ui.selectable_label(is_selected, label).clicked() {
                                choice = Some(d.clone());
                            }
                        }
                    });
                if ui.button("⟳ Refresh").clicked() {
                    self.refresh_devices();
                }
                if let Some(d) = choice
                    && self.selected.as_ref() != Some(&d)
                {
                    self.fallbacks.clear();
                    self.select(d);
                }
                ui.separator();
                self.profile_toolbar(ui);
                ui.separator();
                ui.checkbox(&mut self.show_skeleton, "Show skeleton");
                ui.separator();
                ui.checkbox(&mut self.gamepad_enabled, "🎮 Gamepad output")
                    .on_hover_text(
                        "Create a virtual Xbox-style controller and send the mapped inputs to it",
                    );
                ui.separator();
                ui.checkbox(&mut self.vr_enabled, "🥽 VR output")
                    .on_hover_text(
                        "Send your hand positions to the SteamVR driver (virtual controllers)",
                    );
                if self.vr_enabled {
                    ui.label("Height");
                    let height = ui
                        .add(
                            egui::DragValue::new(&mut self.body_height)
                                .speed(0.01)
                                .range(1.0..=2.3)
                                .fixed_decimals(2)
                                .suffix(" m"),
                        )
                        .on_hover_text("Your body height: scales your hand positions in VR");
                    if height.changed() {
                        settings::save_body_height(self.body_height);
                    }
                    ui.label("Width");
                    let mut percent = self.vr_width_scale * 100.0;
                    let width = ui
                        .add(
                            egui::DragValue::new(&mut percent)
                                .speed(1.0)
                                .range(50.0..=150.0)
                                .fixed_decimals(0)
                                .suffix(" %"),
                        )
                        .on_hover_text(
                            "Scales how far left/right the controllers go: lower it if \
                             they end up outside your real hands",
                        );
                    if width.changed() {
                        self.vr_width_scale = percent / 100.0;
                        settings::save_vr_width_scale(self.vr_width_scale);
                    }
                    ui.label("Reach");
                    let mut percent = self.vr_reach_scale * 100.0;
                    let reach = ui
                        .add(
                            egui::DragValue::new(&mut percent)
                                .speed(1.0)
                                .range(50.0..=200.0)
                                .fixed_decimals(0)
                                .suffix(" %"),
                        )
                        .on_hover_text(
                            "Scales how far forward the controllers go: raise it if your \
                             VR arms feel too short",
                        );
                    if reach.changed() {
                        self.vr_reach_scale = percent / 100.0;
                        settings::save_vr_reach_scale(self.vr_reach_scale);
                    }
                    ui.label("Prediction");
                    let prediction = ui
                        .add(
                            egui::DragValue::new(&mut self.vr_prediction_ms)
                                .speed(1.0)
                                .range(0.0..=200.0)
                                .fixed_decimals(0)
                                .suffix(" ms"),
                        )
                        .on_hover_text(
                            "Delay inside the camera before the app gets the image. SteamVR \
                             moves the hands ahead by this plus the processing time: raise \
                             it if the hands lag, lower it if they overshoot when you stop",
                        );
                    if prediction.changed() {
                        settings::save_vr_prediction_ms(self.vr_prediction_ms);
                    }
                    ui.label("Smoothing");
                    let mut percent = self.vr_smoothing * 100.0;
                    let smoothing = ui
                        .add(
                            egui::DragValue::new(&mut percent)
                                .speed(1.0)
                                .range(0.0..=100.0)
                                .fixed_decimals(0)
                                .suffix(" %"),
                        )
                        .on_hover_text(
                            "How calm the VR hands are: higher = steadier hands at rest but \
                             more lag when you start to move, lower = livelier but more \
                             jitter. Fast moves get through either way",
                        );
                    if smoothing.changed() {
                        self.vr_smoothing = percent / 100.0;
                        settings::save_vr_smoothing(self.vr_smoothing);
                    }
                    if ui
                        .checkbox(&mut self.vr_voice, "🔊 Voice")
                        .on_hover_text(
                            "Speaks the placement hints (\"step back\", \"turn a bit to your \
                             left\") and the calibration countdown, for when you wear the \
                             headset. Uses spd-say (speech-dispatcher)",
                        )
                        .changed()
                    {
                        settings::save_vr_voice(self.vr_voice);
                    }
                    if ui
                        .button("Calibrate")
                        .on_hover_text(
                            "Click, then follow the placement hints on the video until all \
                             three are green; 3 s later stand facing the camera (headset on) \
                             with both arms stretched out sideways for a second: measures \
                             your arm lengths and saves which way \"toward the camera\" is",
                        )
                        .clicked()
                    {
                        self.vr_calibrate = true;
                    }
                }
            });
        });

        egui::Panel::bottom("status").show(ui, |ui| {
            if let Some(e) = &self.profile_error {
                ui.colored_label(Color32::RED, e);
            }
            if let Some(e) = &self.error {
                ui.colored_label(egui::Color32::RED, e);
            } else if let Some(w) = &self.worker {
                let s = w.shared.lock().unwrap();
                ui.horizontal_wrapped(|ui| {
                    ui.label(format!(
                        "{}   |   {:.1} fps   |   pose {:.1} ms   |   hands {:.1} ms",
                        s.status, s.fps, s.inference_ms, s.hand_ms
                    ));
                    if let Some(e) = &s.capture_error {
                        ui.colored_label(Color32::RED, e);
                    }
                    if let Some(e) = &s.pose_error {
                        ui.colored_label(Color32::RED, e);
                    }
                    if s.skipped_frames > 0 {
                        ui.label(format!("|   {} corrupt frames skipped", s.skipped_frames))
                            .on_hover_text("The camera sent frames that could not be decoded; they were dropped");
                    }
                    match &s.gamepad_status {
                        Some(g) if g.contains("error") => {
                            ui.colored_label(Color32::RED, g);
                        }
                        Some(g) => {
                            ui.label("|");
                            ui.colored_label(Color32::from_rgb(60, 220, 90), g);
                        }
                        None => {}
                    }
                });
                // VR on its own line: calibration messages are long.
                if s.vr_status.is_some() {
                    ui.horizontal_wrapped(|ui| {
                        match &s.vr_status {
                            Some(v) if v.contains("error") => {
                                ui.colored_label(Color32::RED, v);
                            }
                            Some(v) => {
                                ui.colored_label(Color32::from_rgb(60, 220, 90), v);
                                let forward = |h: Option<[f32; 3]>| {
                                    h.map_or("–".to_owned(), |h| format!("{:.2} m", h[2]))
                                };
                                ui.label(format!(
                                    "forward L {} R {}",
                                    forward(s.vr_hands[0]),
                                    forward(s.vr_hands[1])
                                ))
                                .on_hover_text(
                                    "Estimated distance of each hand in front of your shoulders",
                                );
                                match &s.vr_calibration {
                                    Some(c) if c.contains("failed") => {
                                        ui.colored_label(Color32::RED, c);
                                    }
                                    Some(c) => {
                                        ui.colored_label(Color32::from_rgb(230, 190, 60), c);
                                    }
                                    None => {
                                        ui.colored_label(
                                            Color32::from_rgb(230, 190, 60),
                                            "not calibrated: click Calibrate",
                                        );
                                    }
                                }
                            }
                            None => {}
                        }
                    });
                }
            } else {
                ui.label("No camera found");
            }
        });

        self.preset_dialog_ui(ui.ctx());

        // Fixed width: a content-sized panel changes width with every value
        // update, which makes the video next to it rescale constantly.
        egui::Panel::right("measurements")
            .resizable(false)
            .exact_size(380.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    self.controls_panel(ui);
                    ui.add_space(12.0);
                    self.measurements_panel(ui);
                })
            });

        egui::CentralPanel::default().show(ui, |ui| match &self.texture {
            Some(t) => {
                // Scale the image to fit the panel while keeping its aspect ratio.
                let area = ui.available_rect_before_wrap();
                let scale =
                    (area.width() / self.frame_size.x).min(area.height() / self.frame_size.y);
                let rect = Rect::from_center_size(area.center(), self.frame_size * scale);
                egui::Image::new(t).paint_at(ui, rect);
                // Neutral line for the position signals (raw x = half × (1 - v)).
                let x = rect.center().x - self.calibration.center_x * rect.width() / 2.0;
                ui.painter().vline(
                    x,
                    rect.y_range(),
                    Stroke::new(1.5, Color32::from_rgba_unmultiplied(255, 255, 0, 120)),
                );
                let pose = if self.show_raw {
                    &self.raw_pose
                } else {
                    &self.pose
                };
                if let Some(pose) = pose {
                    if self.show_skeleton {
                        draw_skeleton(&ui.painter().with_clip_rect(rect), pose, rect, scale);
                        for hand in &self.hands {
                            draw_hand(&ui.painter().with_clip_rect(rect), hand, rect, scale);
                        }
                    }
                    if let Some(placement) = &self.placement {
                        draw_placement(&ui.painter().with_clip_rect(rect), placement, rect);
                    }
                    if self.show_angles {
                        draw_angle_labels(
                            &ui.painter().with_clip_rect(rect),
                            pose,
                            self.readout_pose.as_ref(),
                            rect,
                            scale,
                        );
                    }
                }
            }
            None => {
                ui.centered_and_justified(|ui| ui.label("Waiting for camera…"));
            }
        });
    }
}

impl App {
    fn controls_panel(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.heading("Controls");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.toggle_value(&mut self.editing, "✏ Edit")
                    .on_hover_text("Edit the mapping; changes apply live");
            });
        });
        if self.editing {
            self.mapping_editor(ui);
            return;
        }
        ui.label("Body → gamepad mapping (live)");
        ui.add_space(4.0);
        // Every column has a fixed width and text never wraps, so the layout
        // stays still while the numbers change 30 times per second.
        egui::Grid::new("controls")
            .num_columns(4)
            .striped(true)
            .spacing([8.0, 4.0])
            .show(ui, |ui| {
                for (i, b) in self.bindings.iter().enumerate() {
                    let state = self.controls.get(i).copied().unwrap_or_default();
                    let shown = self.readout_controls.get(i).and_then(|c| c.signal);
                    fixed_width(ui, 44.0, |ui| ui.strong(b.target.label()));
                    let rule = match b.kind {
                        ControlKind::Button { on, off, hold } if hold > 0.0 => {
                            format!("on {on} · off {off} · hold {hold} s")
                        }
                        ControlKind::Button { on, off, .. } => format!("on {on} · off {off}"),
                        ControlKind::Axis {
                            from, to, recenter, ..
                        } if recenter > 0.0 => {
                            format!("{from} → {to} · ↺ {recenter} s")
                        }
                        ControlKind::Axis { from, to, .. } => format!("{from} → {to}"),
                    };
                    fixed_width(ui, 128.0, |ui| {
                        ui.vertical(|ui| {
                            ui.add(egui::Label::new(b.signal.name()).truncate());
                            ui.add(
                                egui::Label::new(egui::RichText::new(rule).small().weak())
                                    .truncate(),
                            );
                        })
                        .response
                    });
                    let unit = b.signal.unit();
                    let value = match shown {
                        Some(v) if unit == "°" => format!("{v:.0}°"),
                        Some(v) => format!("{v:.2}{unit}"),
                        None => "–".to_string(),
                    };
                    fixed_width(ui, 64.0, |ui| {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.add(
                                egui::Label::new(egui::RichText::new(value).monospace()).extend(),
                            )
                        })
                        .inner
                    });
                    fixed_width(ui, 70.0, |ui| match b.kind {
                        ControlKind::Button { .. } => button_light(ui, state.output > 0.5),
                        ControlKind::Axis { bipolar, .. } => axis_bar(ui, state.output, bipolar),
                    });
                    ui.end_row();
                }
            });
    }

    /// The mapping as editable rows. Every change goes to the capture loop
    /// at once, so a threshold can be tuned while watching the live value.
    fn mapping_editor(&mut self, ui: &mut egui::Ui) {
        if self.profile.path.is_none() {
            ui.label(
                egui::RichText::new(
                    "🔒 The original preset can't be changed. Edits apply live; \
                     save them as a new preset.",
                )
                .weak(),
            );
        }
        ui.horizontal(|ui| {
            if self.profile.path.is_some()
                && ui
                    .add_enabled(self.unsaved, egui::Button::new("💾 Save"))
                    .clicked()
            {
                self.save_mapping();
            }
            if ui
                .button("Save as new preset…")
                .on_hover_text("Save the current mapping under a new name")
                .clicked()
            {
                self.preset_dialog = Some(PresetDialog::new());
            }
            if ui
                .add_enabled(self.unsaved, egui::Button::new("↶ Revert"))
                .on_hover_text("Back to the saved preset")
                .clicked()
            {
                self.apply_profile(self.profile.clone());
            }
            if self.unsaved {
                ui.colored_label(Color32::from_rgb(230, 180, 60), "● unsaved");
            }
        });
        ui.add_space(4.0);

        let mut changed = false;
        let mut remove = None;
        for (i, b) in self.bindings.iter_mut().enumerate() {
            let state = self.controls.get(i).copied().unwrap_or_default();
            let shown = self.readout_controls.get(i).and_then(|c| c.signal);
            ui.push_id(i, |ui| {
                egui::Frame::group(ui.style()).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.horizontal(|ui| {
                        changed |= target_combo(ui, &mut b.target);
                        ui.label("←");
                        changed |= signal_combo(ui, &mut b.signal);
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("🗑").on_hover_text("Remove").clicked() {
                                remove = Some(i);
                            }
                            let original = profile::original_kind(b);
                            let reset = ui
                                .add_enabled(
                                    original.is_some_and(|k| k != b.kind),
                                    egui::Button::new("↺").small(),
                                )
                                .on_hover_text("Back to the original values")
                                .on_disabled_hover_text(if original.is_some() {
                                    "Already the original values"
                                } else {
                                    "The original preset has no binding for this signal and target"
                                });
                            if reset.clicked()
                                && let Some(k) = original
                            {
                                b.kind = k;
                                changed = true;
                            }
                        });
                    });
                    ui.horizontal_wrapped(|ui| {
                        changed |= kind_editor(ui, &mut b.kind, b.signal.unit());
                    });
                    ui.horizontal(|ui| {
                        let unit = b.signal.unit();
                        let value = match shown {
                            Some(v) if unit == "°" => format!("{v:.0}°"),
                            Some(v) => format!("{v:.2}{unit}"),
                            None => "–".to_string(),
                        };
                        ui.label("now");
                        fixed_width(ui, 64.0, |ui| {
                            ui.add(
                                egui::Label::new(egui::RichText::new(value).monospace()).extend(),
                            )
                        });
                        match b.kind {
                            ControlKind::Button { .. } => button_light(ui, state.output > 0.5),
                            ControlKind::Axis { bipolar, .. } => {
                                axis_bar(ui, state.output, bipolar)
                            }
                        };
                    });
                });
            });
        }
        if let Some(i) = remove {
            self.bindings.remove(i);
            changed = true;
        }
        if ui.button("+ Add binding").clicked() {
            self.bindings.push(Binding {
                signal: Signal::ArmRaise(Side::Right),
                kind: ControlKind::Button {
                    on: 60.0,
                    off: 45.0,
                    hold: 0.0,
                },
                target: Target::A,
            });
            changed = true;
        }
        if changed {
            self.unsaved = true;
            if let Some(w) = &self.worker {
                w.shared.lock().unwrap().new_bindings = Some(self.bindings.clone());
            }
        }
    }

    /// Writes the edited mapping into the current (custom) preset's file.
    fn save_mapping(&mut self) {
        match profile::save(&self.profile, &self.bindings) {
            Ok(()) => {
                self.profile_error = None;
                self.unsaved = false;
            }
            Err(e) => self.profile_error = Some(format!("Could not save the preset: {e:#}")),
        }
    }

    fn measurements_panel(&mut self, ui: &mut egui::Ui) {
        ui.heading("Joint angles");
        ui.label("2D, in the image plane · 180° = straight");
        ui.add_space(4.0);
        egui::Grid::new("angles")
            .num_columns(3)
            .striped(true)
            .min_col_width(60.0)
            .show(ui, |ui| {
                ui.strong("");
                ui.strong("Left");
                ui.strong("Right");
                ui.end_row();
                for kind in AngleKind::ALL {
                    ui.label(kind.name());
                    for side in [Side::Left, Side::Right] {
                        let text = self
                            .readout_pose
                            .as_ref()
                            .and_then(|p| kind.measure(side, p))
                            .map_or("–".to_string(), |a| format!("{a:.0}°"));
                        let text = format!("{text:>4}");
                        ui.monospace(text);
                    }
                    ui.end_row();
                }
            });
        ui.label("Left/right = the person's own side.");
        ui.checkbox(&mut self.show_angles, "Show angles on image");

        ui.add_space(12.0);
        ui.heading("Position");
        ui.label("0 = your center, ±1 = half the frame width, + = person's right");
        egui::Grid::new("position")
            .num_columns(2)
            .min_col_width(60.0)
            .show(ui, |ui| {
                for signal in [Signal::BodyX, Signal::HeadX] {
                    ui.label(signal.name());
                    let text = self
                        .readout_pose
                        .as_ref()
                        .and_then(|p| signal.value(p))
                        .map(|v| self.calibration.apply(signal, v))
                        .map_or("–".to_string(), |v| format!("{v:+.2}"));
                    ui.monospace(format!("{text:>5}"));
                    ui.end_row();
                }
            });
        ui.horizontal(|ui| {
            let body_x = self.pose.as_ref().and_then(|p| Signal::BodyX.value(p));
            let set = ui.add_enabled(body_x.is_some(), egui::Button::new("Set center"));
            if let (true, Some(x)) = (
                set.on_hover_text("Use where you stand now as neutral")
                    .clicked(),
                body_x,
            ) {
                self.calibration.center_x = x;
            }
            if ui.button("Reset").clicked() {
                self.calibration.center_x = 0.0;
            }
            ui.monospace(format!("center {:+.2}", self.calibration.center_x));
        });

        ui.add_space(12.0);
        ui.heading("Smoothing");
        ui.checkbox(&mut self.show_raw, "Show raw (unsmoothed) pose");
        ui.add(
            egui::Slider::new(&mut self.smoothing.min_cutoff, 0.05..=10.0)
                .logarithmic(true)
                .text("min cutoff (Hz)"),
        )
        .on_hover_text("Smoothing at rest. Lower = steadier, but slower to settle.");
        ui.add(egui::Slider::new(&mut self.smoothing.beta, 0.0..=50.0).text("beta"))
            .on_hover_text(
                "Responsiveness to fast moves. Higher = less lag, more jitter while moving.",
            );
        if ui.button("Reset to defaults").clicked() {
            self.smoothing = SmoothingConfig::default();
        }
    }
}

/// A round indicator: lit when the button is pressed.
/// Lays out `add` in a cell of exactly `width` points.
/// A dialog for managing presets.
enum PresetDialog {
    /// Ask for a name: a new preset from the current mapping, or a rename.
    Name {
        rename: bool,
        name: String,
        error: Option<String>,
    },
    /// Confirm deleting the current preset.
    Delete,
}

impl PresetDialog {
    fn new() -> Self {
        Self::Name {
            rename: false,
            name: String::new(),
            error: None,
        }
    }

    fn rename(current: &str) -> Self {
        Self::Name {
            rename: true,
            name: current.to_string(),
            error: None,
        }
    }
}

/// How a preset appears in the picker: the built-in one marked as locked.
fn preset_label(p: &ProfileEntry) -> String {
    if p.path.is_none() {
        format!("🔒 {} (original)", p.name)
    } else {
        p.name.clone()
    }
}

/// Picker for the gamepad control of a binding. Returns whether it changed.
fn target_combo(ui: &mut egui::Ui, target: &mut Target) -> bool {
    let before = *target;
    egui::ComboBox::from_id_salt("target")
        .width(110.0)
        .selected_text(target.label())
        .show_ui(ui, |ui| {
            for (i, t) in Target::ALL.into_iter().enumerate() {
                if i > 0 && t.is_vr() && !Target::ALL[i - 1].is_vr() {
                    ui.separator(); // gamepad above, VR below
                }
                ui.selectable_value(target, t, t.label());
            }
        });
    *target != before
}

/// Picker for the body signal of a binding. Returns whether it changed.
fn signal_combo(ui: &mut egui::Ui, signal: &mut Signal) -> bool {
    let before = *signal;
    egui::ComboBox::from_id_salt("signal")
        .width(170.0)
        .selected_text(signal.name())
        .show_ui(ui, |ui| {
            for s in Signal::all() {
                ui.selectable_value(signal, s, s.name());
            }
        });
    *signal != before
}

/// Button/axis switch and its numbers. Returns whether anything changed.
fn kind_editor(ui: &mut egui::Ui, kind: &mut ControlKind, unit: &str) -> bool {
    // Degrees are tuned in whole steps, other signals in hundredths.
    let (speed, decimals) = if unit == "°" { (0.5, 0) } else { (0.01, 2) };
    let mut changed = false;
    let was_button = matches!(kind, ControlKind::Button { .. });
    let mut button = was_button;
    egui::ComboBox::from_id_salt("kind")
        .width(64.0)
        .selected_text(if button { "Button" } else { "Axis" })
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut button, true, "Button");
            ui.selectable_value(&mut button, false, "Axis");
        });
    if button != was_button {
        *kind = switch_kind(*kind);
        changed = true;
    }
    let mut num = |ui: &mut egui::Ui, label: &str, v: &mut f32| {
        ui.label(label);
        changed |= ui
            .add(
                egui::DragValue::new(v)
                    .speed(speed)
                    .fixed_decimals(decimals),
            )
            .changed();
    };
    match kind {
        ControlKind::Button { on, off, hold } => {
            num(ui, "on", on);
            num(ui, "off", off);
            ui.label("hold");
            changed |= ui
                .add(
                    egui::DragValue::new(hold)
                        .speed(0.05)
                        .range(0.0..=10.0)
                        .fixed_decimals(2)
                        .suffix(" s"),
                )
                .changed();
        }
        ControlKind::Axis {
            from,
            to,
            bipolar,
            deadzone,
            recenter,
        } => {
            num(ui, "from", from);
            num(ui, "to", to);
            ui.label("dead zone");
            changed |= ui
                .add(
                    egui::DragValue::new(deadzone)
                        .speed(0.01)
                        .range(0.0..=0.95)
                        .fixed_decimals(2),
                )
                .changed();
            ui.label("↺");
            changed |= ui
                .add(
                    egui::DragValue::new(recenter)
                        .speed(0.05)
                        .range(0.0..=10.0)
                        .fixed_decimals(2)
                        .suffix(" s"),
                )
                .on_hover_text("Recenter time: the axis returns to neutral while the signal stays put (0 = off)")
                .changed();
            changed |= ui
                .checkbox(bipolar, "±")
                .on_hover_text("Bipolar: -1..1 like a stick (off: 0..1 like a trigger)")
                .changed();
        }
    }
    changed
}

/// Turns a button into an axis over the same range, or back.
fn switch_kind(kind: ControlKind) -> ControlKind {
    match kind {
        ControlKind::Button { on, off, .. } => ControlKind::Axis {
            from: off,
            to: on,
            bipolar: false,
            deadzone: 0.0,
            recenter: 0.0,
        },
        ControlKind::Axis { from, to, .. } => ControlKind::Button {
            on: from + (to - from) * 0.75,
            off: from + (to - from) * 0.5,
            hold: 0.0,
        },
    }
}

fn fixed_width<R>(ui: &mut egui::Ui, width: f32, add: impl FnOnce(&mut egui::Ui) -> R) -> R {
    let size = egui::vec2(width, ui.spacing().interact_size.y);
    ui.allocate_ui_with_layout(
        size,
        egui::Layout::left_to_right(egui::Align::Center),
        |ui| {
            ui.set_min_width(width);
            ui.set_max_width(width);
            add(ui)
        },
    )
    .inner
}

fn button_light(ui: &mut egui::Ui, pressed: bool) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(18.0, 18.0), egui::Sense::hover());
    let fill = if pressed {
        Color32::from_rgb(60, 220, 90)
    } else {
        Color32::from_gray(60)
    };
    ui.painter().circle_filled(rect.center(), 8.0, fill);
}

/// A horizontal bar for an axis value: centered for -1..1, left-aligned for 0..1.
fn axis_bar(ui: &mut egui::Ui, value: f32, bipolar: bool) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(70.0, 14.0), egui::Sense::hover());
    let painter = ui.painter();
    painter.rect_filled(rect, 3.0, Color32::from_gray(50));
    let (start, end) = if bipolar {
        let center = rect.center().x;
        let x = center + value.clamp(-1.0, 1.0) * rect.width() / 2.0;
        painter.vline(
            center,
            rect.y_range(),
            Stroke::new(1.0, Color32::from_gray(120)),
        );
        (center.min(x), center.max(x))
    } else {
        (
            rect.left(),
            rect.left() + value.clamp(0.0, 1.0) * rect.width(),
        )
    };
    let bar = Rect::from_x_y_ranges(start..=end, rect.y_range());
    painter.rect_filled(bar, 3.0, Color32::from_rgb(60, 160, 255));
}

/// Writes each visible joint angle next to its vertex joint.
/// Draws joint angles next to the joints of `pose` (live positions), with
/// values taken from `values` (the slowly refreshed readout pose).
fn draw_angle_labels(
    painter: &egui::Painter,
    pose: &Pose,
    values: Option<&Pose>,
    rect: Rect,
    scale: f32,
) {
    let Some(values) = values else { return };
    for kind in AngleKind::ALL {
        for side in [Side::Left, Side::Right] {
            let Some(angle) = kind.measure(side, values) else {
                continue;
            };
            let vertex = pose.joint(kind.joints(side).1);
            let pos = Pos2::new(rect.min.x + vertex.x * scale, rect.min.y + vertex.y * scale);
            // The person's left is on the image's right (camera faces them).
            let (offset, align) = match side {
                Side::Left => (egui::vec2(8.0, 0.0), Align2::LEFT_CENTER),
                Side::Right => (egui::vec2(-8.0, 0.0), Align2::RIGHT_CENTER),
            };
            let text = format!("{angle:.0}°");
            let font = FontId::proportional(14.0);
            // Dark outline for readability on any background.
            for d in [egui::vec2(1.0, 1.0), egui::vec2(-1.0, -1.0)] {
                painter.text(pos + offset + d, align, &text, font.clone(), Color32::BLACK);
            }
            painter.text(pos + offset, align, text, font, Color32::YELLOW);
        }
    }
}

/// Draws the hand crop (green when a hand was found, gray otherwise), the
/// presence score and, if found, the 21 landmarks.
fn draw_hand(painter: &egui::Painter, hand: &Hand, rect: Rect, scale: f32) {
    let to_screen = |(x, y): (f32, f32)| Pos2::new(rect.min.x + x * scale, rect.min.y + y * scale);
    let box_color = if hand.found() {
        Color32::from_rgb(60, 220, 90)
    } else {
        Color32::from_gray(140)
    };
    let corners = hand.roi.corners().map(to_screen);
    for i in 0..4 {
        painter.line_segment(
            [corners[i], corners[(i + 1) % 4]],
            Stroke::new(1.0, box_color),
        );
    }
    // Label above the crop's top-left corner: presence, crop size in camera
    // pixels and openness. The label isn't rate-limited like the side panel:
    // it is a debug aid that moves with the hand anyway.
    let top = corners.iter().map(|p| p.y).fold(f32::INFINITY, f32::min);
    let left = corners.iter().map(|p| p.x).fold(f32::INFINITY, f32::min);
    painter.text(
        Pos2::new(left, top - 2.0),
        egui::Align2::LEFT_BOTTOM,
        match hand.openness().filter(|_| hand.found()) {
            Some(o) => format!("{:.2}  {:.0}px  open {o:.1}", hand.presence, hand.roi.size),
            None => format!("{:.2}  {:.0}px", hand.presence, hand.roi.size),
        },
        egui::FontId::monospace(11.0),
        box_color,
    );
    if !hand.found() {
        return;
    }
    let color = Color32::from_rgb(255, 170, 0);
    for (a, b) in HAND_BONES {
        painter.line_segment(
            [to_screen(hand.landmarks[a]), to_screen(hand.landmarks[b])],
            Stroke::new(1.5, color),
        );
    }
    for &p in &hand.landmarks {
        painter.circle_filled(to_screen(p), 2.0, color);
    }
}

/// Draws bones and joints of `pose` over the image shown in `rect`.
/// The placement guide on the video: the band to stand in (shoulders'
/// midpoint) and the three checks, green when good, else the hint in red.
fn draw_placement(painter: &egui::Painter, placement: &placement::Placement, rect: Rect) {
    let green = Color32::from_rgb(60, 220, 90);
    let red = Color32::from_rgb(255, 80, 80);
    let half = placement::MAX_OFF_CENTER * rect.width();
    let band = if placement.centered.is_none() {
        green
    } else {
        red
    };
    for x in [rect.center().x - half, rect.center().x + half] {
        painter.vline(
            x,
            rect.y_range(),
            Stroke::new(1.0, band.gamma_multiply(0.6)),
        );
    }
    let checks = [
        ("Distance", placement.distance),
        ("Centered", placement.centered),
        ("Facing", placement.square),
    ];
    let font = egui::FontId::proportional(16.0);
    let mut pos = rect.min + egui::vec2(10.0, 10.0);
    for (name, hint) in checks {
        let (text, color) = match hint {
            None => (format!("✔ {name}"), green),
            Some(h) => (format!("✖ {name}: {h}"), red),
        };
        let galley = painter.layout_no_wrap(text, font.clone(), color);
        let bg = Rect::from_min_size(pos, galley.size()).expand(3.0);
        painter.rect_filled(bg, 3.0, Color32::from_black_alpha(160));
        painter.galley(pos, galley, color);
        pos.y += 24.0;
    }
}

fn draw_skeleton(painter: &egui::Painter, pose: &Pose, rect: Rect, scale: f32) {
    let to_screen = |x: f32, y: f32| Pos2::new(rect.min.x + x * scale, rect.min.y + y * scale);
    for (a, b) in BONES {
        let (ka, kb) = (pose.joint(a), pose.joint(b));
        if ka.score >= MIN_SCORE && kb.score >= MIN_SCORE {
            painter.line_segment(
                [to_screen(ka.x, ka.y), to_screen(kb.x, kb.y)],
                Stroke::new(3.0, Color32::from_rgb(0, 220, 255)),
            );
        }
    }
    for kp in &pose.keypoints {
        if kp.score >= MIN_SCORE {
            painter.circle_filled(to_screen(kp.x, kp.y), 4.0, Color32::from_rgb(255, 80, 40));
        }
    }
}
