use std::time::Instant;
use kiss3d::egui;
use kiss3d::egui::{FontFamily, FontId, TextStyle};
use kiss3d::prelude::*;


pub struct PoleCart {
    pub state: [f64; 4], // [x, dx, t, dt]
    pub l: f64,
    pub f: f64,
    pub pm: f64,
    pub cm: f64,
    pub g: f64,
    pub timer: Instant,
}

impl PoleCart {
    pub fn new(x: f64, dx: f64, t: f64, dt: f64, l: f64, pm: f64, cm: f64, g: f64) -> Self {
        Self {
            state: [x, dx, t, dt],
            l,
            f: 0.0,
            pm,
            cm,
            g,
            timer: Instant::now(),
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
            (self.l * self.state[2].cos()) as f32
        );
        (pivot, end)
    }
}

#[kiss3d::main]
async fn main() {
    let mut pole_cart = PoleCart::new(
        0.0,
        0.5,
        0.0,
        0.0,
        1.0,
        10.0,
        20.0,
        9.8,
    );

    let mut window = Window::new("Pendulum Sim").await;
    let mut camera = PanZoomCamera2d::new(Vec2::default(), 150.0);
    let mut scene = SceneNode2d::empty();
    let mut cart = scene
        .add_rectangle(0.25, 0.2)
        .set_color(NAVY)
        .translate(Vec2::new(pole_cart.state[0] as f32, 0.0));
    let mut paused = false;

    pole_cart.timer = Instant::now(); // ignore setup time
    while window.render_2d(&mut scene, &mut camera).await {
        for event in window.events().iter() {
            if let WindowEvent::MouseButton(MouseButton::Button1, Action::Release, _) = event.value {
                paused = !paused;
            }
        }

        if !paused {
            pole_cart.step_rk4();
        } else {
            pole_cart.timer = Instant::now()
        }

        let (start, end) = pole_cart.coordinates();
        cart.set_position(start);
        window.draw_line_2d(start, end, BLUE, 5.0);

        window.draw_ui(|ctx| {
            ctx.all_styles_mut(|style| {
                style.text_styles.insert(
                    TextStyle::Body,
                    FontId::new(16.0, FontFamily::Proportional),
                );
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

            egui::Window::new("Debug").default_width(300.0).show(ctx, |ui| {
                egui::CollapsingHeader::new("State")
                    .default_open(true)
                    .show(ui, |ui| {
                    ui.label(format!("  x: {:.5?}", pole_cart.state[0]));
                    ui.label(format!("dx: {:.5?}", pole_cart.state[1]));
                    ui.label(format!("  t: {:.5?}", pole_cart.state[2]));
                    ui.label(format!("dt: {:.5?}", pole_cart.state[3]));
                }).fully_open()
            });
        })
    }
}
