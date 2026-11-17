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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn p_i_d_and_limits() {
        let g = PidGains {
            kp: 2.0,
            ki: 1.0,
            kd: 0.5,
            i_limit: 0.1,
            out_limit: 1.0,
        };
        let mut pid = Pid::default();
        assert!((pid.update(&g, 0.1, 0.0, 0.01) - 0.201).abs() < 1e-6);
        assert!((pid.update(&g, 0.0, 1.0, 0.01) - (0.001 - 0.5)).abs() < 1e-6);
        for _ in 0..1000 {
            pid.update(&g, 1.0, 0.0, 0.01);
        }
        assert!((pid.integral() - 0.1).abs() < 1e-6);
        assert!((pid.update(&g, 5.0, 0.0, 0.01) - 1.0).abs() < 1e-6);
    }
}
