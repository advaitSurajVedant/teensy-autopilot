//! PID with derivative on measurement, integrator clamp and output limit.

#[derive(Clone, Copy, Debug)]
pub struct PidGains {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub i_limit: f32,
    pub out_limit: f32,
}

#[derive(Default, Clone, Copy, Debug)]
pub struct Pid {
    integral: f32,
    last: f32,
}

fn clamp(v: f32, limit: f32) -> f32 {
    v.clamp(-limit, limit)
}

impl Pid {
    /// `error = setpoint - measurement`; `measurement_rate` is d(measurement)/dt (e.g. gyro).
    pub fn update(&mut self, g: &PidGains, error: f32, measurement_rate: f32, dt: f32) -> f32 {
        if dt <= 0.0 {
            return self.last;
        }
        self.integral = clamp(self.integral + g.ki * error * dt, g.i_limit);
        self.last = clamp(
            g.kp * error + self.integral - g.kd * measurement_rate,
            g.out_limit,
        );
        self.last
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn integral(&self) -> f32 {
        self.integral
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
