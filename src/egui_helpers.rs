use kiss3d::egui;
use kiss3d::event::{Action, Key, MouseButton, WindowEvent};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    Key(Key),
    Mouse(MouseButton),
}

pub fn check_press(event: WindowEvent, target: crate::Input) -> Option<bool> {
    match event {
        WindowEvent::Key(k, Action::Press, _) if crate::Input::Key(k) == target => Some(true),
        WindowEvent::Key(k, Action::Release, _) if crate::Input::Key(k) == target => Some(false),
        WindowEvent::MouseButton(b, Action::Press, _) if crate::Input::Mouse(b) == target => {
            Some(true)
        }
        WindowEvent::MouseButton(b, Action::Release, _) if crate::Input::Mouse(b) == target => {
            Some(false)
        }
        _ => None,
    }
}

pub fn check_toggle(event: WindowEvent, target: crate::Input, value: bool) -> bool {
    match event {
        WindowEvent::Key(k, Action::Release, _) if crate::Input::Key(k) == target => !value,
        WindowEvent::MouseButton(b, Action::Release, _) if crate::Input::Mouse(b) == target => {
            !value
        }
        _ => value,
    }
}

pub fn labeled_drag_val(ui: &mut egui::Ui, title: &str, value: &mut f64, speed: f64) {
    ui.horizontal(|ui| {
        ui.label(format!("{}:", title));
        ui.add(egui::DragValue::new(value).speed(speed));
    });
}

pub fn mono_grid(ui: &mut egui::Ui, header: &str, grid: &[(&str, String)]) {
    egui::CollapsingHeader::new(header)
        .default_open(true)
        .show(ui, |ui| {
            egui::Grid::new(header)
                .num_columns(2)
                .spacing([8.0, 4.0])
                .show(ui, |ui| {
                    for (label, value) in grid {
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(*label);
                        });
                        ui.monospace(value);
                        ui.end_row();
                    }
                });
        });
}
