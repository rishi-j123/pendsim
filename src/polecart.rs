use std::time::Instant;
use kiss3d::glamx::Vec2;

pub struct PoleCartConfig {
    pub state: [f64; 4], // [x, dx, t, dt]
    pub l: f64,
    pub f: f64,
    pub pm: f64,
    pub cm: f64,
    pub g: f64,
}

impl Default for crate::PoleCartConfig {
    fn default() -> Self {
        crate::PoleCartConfig {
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
    initial_config: crate::PoleCartConfig,
}

impl crate::PoleCart {
    pub fn new(config: crate::PoleCartConfig) -> Self {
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

    pub fn control(&mut self) {
        if self.state[3] > 0.0 {
            self.f = 100.0;
        } else if self.state[3] < 0.0 {
            self.f = -100.0;
        } else {
            self.f = 100.0;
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
