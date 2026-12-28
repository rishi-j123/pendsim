use kiss3d::egui;
use kiss3d::egui::{FontFamily, FontId, TextStyle};
use kiss3d::prelude::*;
use std::time::Instant;

pub struct PoleCartConfig {
    pub state: [f64; 4], // [x, dx, t, dt]
    pub l: f64,
    pub f: f64,
    pub pm: f64,
    pub cm: f64,
    pub g: f64,
}

impl Default for PoleCartConfig {
    fn default() -> Self {
        PoleCartConfig {
            state: [0.0, 0.0, 0.0, 0.0],
            l: 1.0,
            f: 0.0,
            pm: 10.0,
            cm: 20.0,
            g: 9.81,
        }
    }
}

pub struct PoleCart {
    pub state: [f64; 4], // [x, dx, t, dt]
    pub l: f64,
    pub f: f64,
    pub pm: f64,
    pub cm: f64,
    pub g: f64,
    pub timer: Instant,
    initial_config: PoleCartConfig,
}

impl PoleCart {
    pub fn new(config: PoleCartConfig) -> Self {
        Self {
            state: config.state,
            l: config.l,
            f: config.f,
            pm: config.pm,
            cm: config.cm,
            g: config.g,
            timer: Instant::now(),
            initial_config: config,
        }
    }

    fn derivatives(&self, s: [f64; 4]) -> [f64; 4] {
        let [_x, dx, t, dt] = s;

        let sin_t = t.sin();
        let cos_t = t.cos();
        let f_eff = self.f - 0.5 * self.pm * self.l * sin_t * dt * dt;
        let denom = 4.0 * (self.cm + self.pm) - 3.0 * self.pm * cos_t * cos_t;

        let ddt = (6.0 * ((self.cm + self.pm) * self.g * sin_t + cos_t * f_eff)) / (self.l * denom);
        let ddx = (4.0 * f_eff + 3.0 * self.pm * self.g * sin_t * cos_t) / denom;

        [dx, ddx, dt, ddt]
    }

    pub fn step_rk4(&mut self) {
        let dt_step = self.timer.elapsed().as_secs_f64();
        self.timer = Instant::now();
        let s = self.state;
        let add = |a: [f64; 4], b: [f64; 4], scale: f64| -> [f64; 4] {
            [
                a[0] + b[0] * scale,
                a[1] + b[1] * scale,
                a[2] + b[2] * scale,
                a[3] + b[3] * scale,
            ]
        };

        let k1 = self.derivatives(s);
        let k2 = self.derivatives(add(s, k1, 0.5 * dt_step));
        let k3 = self.derivatives(add(s, k2, 0.5 * dt_step));
        let k4 = self.derivatives(add(s, k3, dt_step));

        for i in 0..4 {
            self.state[i] += (dt_step / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
    }

    pub fn coordinates(&self) -> (Vec2, Vec2) {
        let pivot = Vec2::new(self.state[0] as f32, 0.0);
        let end = Vec2::new(
            (self.state[0] - self.l * self.state[2].sin()) as f32,
            (self.l * self.state[2].cos()) as f32,
        );
        (pivot, end)
    }

    pub fn reset(&mut self) {
        self.state = self.initial_config.state;
        self.l = self.initial_config.l;
        self.f = self.initial_config.f;
        self.pm = self.initial_config.pm;
        self.cm = self.initial_config.cm;
        self.g = self.initial_config.g;
        self.timer = Instant::now();
    }
}

fn mono_grid(ui: &mut egui::Ui, header: &str, grid: &[(&str, String)]) {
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

#[kiss3d::main]
async fn main() {
    let mut config = PoleCartConfig::default();
    config.state[2] = 0.01;
    let mut pole_cart = PoleCart::new(config);

    let mut window = Window::new("Pendulum Sim").await;
    let mut camera = PanZoomCamera2d::new(Vec2::default(), 150.0);
    let mut scene = SceneNode2d::empty();
    let mut cart = scene
        .add_rectangle(0.25, 0.2)
        .set_color(NAVY)
        .translate(Vec2::new(pole_cart.state[0] as f32, 0.0));
    let mut paused = false;

    let mut left_held = false;
    let mut right_held = false;
    let mut reset = false;
    pole_cart.timer = Instant::now(); // ignore setup time
    while window.render_2d(&mut scene, &mut camera).await {
        for event in window.events().iter() {
            match event.value {
                WindowEvent::Key(Key::Left, Action::Press, _) => left_held = true,
                WindowEvent::Key(Key::Left, Action::Release, _) => left_held = false,
                WindowEvent::Key(Key::Right, Action::Press, _) => right_held = true,
                WindowEvent::Key(Key::Right, Action::Release, _) => right_held = false,
                WindowEvent::Key(Key::R, Action::Press, _) => reset = true,
                WindowEvent::Key(Key::R, Action::Release, _) => reset = false,
                WindowEvent::MouseButton(MouseButton::Button2, Action::Release, _) => {
                    paused = !paused;
                }
                _ => {}
            }
        }

        let force = match (left_held, right_held) {
            (true, false) => -80.0,
            (false, true) => 80.0,
            _ => 0.0,
        };

        if reset {
            pole_cart.reset()
        }

        if !paused {
            pole_cart.f = force;
            pole_cart.step_rk4();
        } else {
            pole_cart.timer = Instant::now()
        }

        let (start, end) = pole_cart.coordinates();
        cart.set_position(start);
        window.draw_line_2d(start, end, BLUE, 5.0);

        window.draw_ui(|ctx| {
            ctx.all_styles_mut(|style| {
                style
                    .text_styles
                    .insert(TextStyle::Body, FontId::new(16.0, FontFamily::Proportional));
                style.text_styles.insert(
                    TextStyle::Heading,
                    FontId::new(20.0, FontFamily::Proportional),
                );
                style.text_styles.insert(
                    TextStyle::Button,
                    FontId::new(16.0, FontFamily::Proportional),
                );
                style.text_styles.insert(
                    TextStyle::Monospace,
                    FontId::new(14.0, FontFamily::Monospace),
                );
            });

            egui::Window::new("Debug")
                .default_width(150.0)
                .show(ctx, |ui| {
                    mono_grid(
                        ui,
                        "Pole Cart State Grid",
                        &[
                            ("x:", format!("{:.5}", pole_cart.state[0])),
                            ("dx:", format!("{:.5}", pole_cart.state[1])),
                            ("t:", format!("{:.5}", pole_cart.state[2])),
                            ("dt:", format!("{:.5}", pole_cart.state[3])),
                            ("l:", format!("{:.5}", pole_cart.l)),
                            ("f:", format!("{:.5}", pole_cart.f)),
                            ("pm:", format!("{:.5}", pole_cart.pm)),
                            ("cm:", format!("{:.5}", pole_cart.cm)),
                            ("g:", format!("{:.5}", pole_cart.g)),
                        ],
                    );
                    mono_grid(
                        ui,
                        "Window State Grid",
                        &[
                            ("Paused:", format!("{}", paused)),
                            ("Left:", format!("{}", left_held)),
                            ("Right:", format!("{}", right_held)),
                        ],
                    )
                });
        })
    }
}
