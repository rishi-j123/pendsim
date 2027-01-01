use kiss3d::glamx::Vec2;
use std::cmp::max;
use std::f64::consts::PI;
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

    pub fn control(&mut self, k_swing: f64, max_force: f64, kpx: f64, kdx: f64) {
        self.swing_up(k_swing, max_force, kpx, kdx);
        // if wrap_angle(self.state[2]).abs() > 15.0_f64.to_radians() {
        //     self.swing_up();
        // }
    }

    fn swing_up(&mut self, k_swing: f64, max_force: f64, kpx: f64, kdx: f64) {
        let x = self.state[0];
        let dx = self.state[1];
        let t = self.state[2];
        let tc = t.cos();
        let dt = self.state[3];

        let inertia = (1.0 / 3.0) * self.pm * self.l * self.l;
        let kinetic = 0.5 * inertia * dt * dt;
        let potential = self.pm * self.g * 0.5 * self.l * tc;
        let current = kinetic + potential;

        let desired = self.pm * self.g * 0.5 * self.l;
        let err = current - desired;

        if dt.abs() < 1e-3 && err.abs() > 0.05 {
            println!("kick");
            if self.state[0] > 0.0 {
                self.f = -max_force;
            } else {
                self.f = max_force;
            }
            return;
        }

        let force = -(k_swing * err * dt * tc).clamp(-max_force, max_force);
        let centering_force = -kpx * x - kdx * dx;
        self.f = (force + centering_force).clamp(-max_force, max_force);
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

pub fn wrap_angle(theta: f64) -> f64 {
    (theta + PI).rem_euclid(2.0 * PI) - PI
}
