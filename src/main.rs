mod camera;

use camera::{CameraDevice, CameraWorker, list_cameras};
use eframe::egui;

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
    texture: Option<egui::TextureHandle>,
    error: Option<String>,
}

impl App {
    fn new(ctx: egui::Context) -> Self {
        let mut app = Self {
            ctx,
            devices: Vec::new(),
            selected: None,
            worker: None,
            texture: None,
            error: None,
        };
        app.refresh_devices();
        if !app.devices.is_empty() {
            app.select(app.devices[0].clone());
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

    fn select(&mut self, device: CameraDevice) {
        // Drop the old worker first so the device is released before reopening.
        self.worker = None;
        self.texture = None;
        let ctx = self.ctx.clone();
        self.worker = Some(CameraWorker::start(device.index.clone(), move || {
            ctx.request_repaint()
        }));
        self.selected = Some(device);
    }

    /// Moves the newest captured frame (if any) into the GPU texture.
    fn upload_latest_frame(&mut self) {
        let Some(worker) = &self.worker else { return };
        let Some(frame) = worker.shared.lock().unwrap().latest.take() else {
            return;
        };
        let image = egui::ColorImage::from_rgb(
            [frame.width as usize, frame.height as usize],
            &frame.rgb,
        );
        match &mut self.texture {
            Some(t) => t.set(image, egui::TextureOptions::LINEAR),
            None => {
                self.texture =
                    Some(self.ctx.load_texture("camera", image, egui::TextureOptions::LINEAR))
            }
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.upload_latest_frame();

        egui::Panel::top("toolbar").show(ui, |ui| {
            ui.horizontal(|ui| {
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
                    self.select(d);
                }
            });
        });

        egui::Panel::bottom("status").show(ui, |ui| {
            if let Some(e) = &self.error {
                ui.colored_label(egui::Color32::RED, e);
            } else if let Some(w) = &self.worker {
                let s = w.shared.lock().unwrap();
                ui.label(format!("{}   |   {:.1} fps", s.status, s.fps));
            } else {
                ui.label("No camera found");
            }
        });

        egui::CentralPanel::default().show(ui, |ui| match &self.texture {
            // Scale the image to fit the panel while keeping its aspect ratio.
            Some(t) => {
                ui.centered_and_justified(|ui| {
                    ui.add(egui::Image::new(t).shrink_to_fit());
                });
            }
            None => {
                ui.centered_and_justified(|ui| ui.label("Waiting for camera…"));
            }
        });
    }
}
