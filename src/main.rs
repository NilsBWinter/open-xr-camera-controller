mod angles;
mod camera;
mod debug_dump;
mod gamepad;
mod hand;
mod mapping;
mod motion;
mod pose;
mod profile;
mod settings;
mod signals;
mod smoothing;

use angles::{AngleKind, Side};
use camera::{CameraDevice, CameraWorker, list_cameras};
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Stroke};
use hand::{HAND_BONES, Hand};
use mapping::{Binding, ControlKind, ControlState, default_bindings};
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
    /// Active body → controller mapping (sent to the worker on camera start
    /// and on a profile switch).
    bindings: Vec<Binding>,
    /// Mapping profiles to pick from, and the active one.
    profiles: Vec<ProfileEntry>,
    profile: ProfileEntry,
    profile_error: Option<String>,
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
            show_skeleton: true,
            show_angles: true,
            show_raw: false,
            smoothing: SmoothingConfig::default(),
            calibration: Calibration::default(),
            gamepad_enabled: false,
            bindings: default_bindings(),
            profiles: profile::list(),
            profile: ProfileEntry::built_in(),
            profile_error: None,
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
            }
            Err(e) => self.profile_error = Some(format!("{e:#}")),
        }
    }

    fn profile_toolbar(&mut self, ui: &mut egui::Ui) {
        ui.label("Profile:");
        let mut choice = None;
        egui::ComboBox::from_id_salt("profile")
            .selected_text(&self.profile.name)
            .show_ui(ui, |ui| {
                for p in &self.profiles {
                    if ui.selectable_label(*p == self.profile, &p.name).clicked() {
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
                "Reload the profiles from {folder} (after editing a file)"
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
        if ui
            .button("Save copy")
            .on_hover_text(format!(
                "Save this mapping as a new profile file in {folder} to edit it"
            ))
            .clicked()
        {
            match profile::save_copy(&self.profile.name, &self.bindings) {
                Ok(entry) => {
                    self.profiles = profile::list();
                    self.apply_profile(entry);
                }
                Err(e) => self.profile_error = Some(format!("Could not save the profile: {e:#}")),
            }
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
                ui.horizontal(|ui| {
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
            } else {
                ui.label("No camera found");
            }
        });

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
    fn controls_panel(&self, ui: &mut egui::Ui) {
        ui.heading("Controls");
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
