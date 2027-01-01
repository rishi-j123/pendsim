mod polecart;
mod egui_helpers;

use kiss3d::egui;
use kiss3d::egui::{FontFamily, FontId, TextStyle};
use kiss3d::prelude::*;
use std::f64::consts::PI;
use std::time::Instant;
use polecart::*;
use egui_helpers::*;

#[kiss3d::main]
async fn main() {
    let mut window = Window::new("Pendulum Sim").await;
    let mut camera = PanZoomCamera2d::new(Vec2::default(), 150.0);
    let mut scene = SceneNode2d::empty();
    scene.add_rectangle(0.5, 0.01).set_color(WHITE);
    scene.add_rectangle(0.01, 0.5).set_color(WHITE);

    let mut control = false;
    let mut input = false;
    let mut left_held = false;
    let mut right_held = false;
    let mut paused = false;
    let mut reset = false;
    let mut k_swing = 200.0;
    let mut max_force = 175.0;
    let mut kpx = 10.0;
    let mut kdx = 30.0;

    let mut config = PoleCartConfig::default();
    config.state[0] = -2.0;
    config.state[2] = PI;
    let mut pole_cart = PoleCart::new(config);
    let mut cart = scene
        .add_rectangle(0.25, 0.2)
        .set_color(NAVY)
        .translate(Vec2::new(pole_cart.state[0] as f32, 0.0));

    pole_cart.timer = Instant::now(); // ignore setup time
    while window.render_2d(&mut scene, &mut camera).await {
        for event in window.events().iter() {
            control = check_toggle(event.value, Input::Key(Key::C), control);
            input = check_toggle(event.value, Input::Key(Key::I), input);
            left_held = check_press(event.value, Input::Key(Key::Left)).unwrap_or(left_held);
            right_held = check_press(event.value, Input::Key(Key::Right)).unwrap_or(right_held);
            paused = check_toggle(event.value, Input::Key(Key::Space), paused);
            reset = check_press(event.value, Input::Key(Key::R)).unwrap_or(reset);
        }

        let input_force = match (left_held, right_held) {
            (true, false) => -80.0,
            (false, true) => 80.0,
            _ => 0.0,
        };

        if reset {
            pole_cart.reset()
        }

        if !paused {
            match (input, control) {
                (true, false) => pole_cart.f = input_force,
                (false, true) => pole_cart.control(k_swing, max_force, kpx, kdx),
                (true, true) => {
                    pole_cart.control(k_swing, max_force, kpx, kdx);
                    pole_cart.f += input_force;
                },
                (false, false) => pole_cart.f = 0.0,
            }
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
                    labeled_drag_val(ui, "k_swing", &mut k_swing, 0.05);
                    labeled_drag_val(ui, "max_force", &mut max_force, 0.05);
                    labeled_drag_val(ui, "kpx", &mut kpx, 0.05);
                    labeled_drag_val(ui, "kdx", &mut kdx, 0.05);
                    mono_grid(
                        ui,
                        "Window State Grid",
                        &[
                            ("Paused:", format!("{}", paused)),
                            ("Control:", format!("{}", control)),
                            ("Input:", format!("{}", input)),
                            ("Left:", format!("{}", left_held)),
                            ("Right:", format!("{}", right_held)),
                        ],
                    )
                });
        })
    }
}
