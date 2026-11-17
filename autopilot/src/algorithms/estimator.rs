//! State estimation. V0 trusts the BNO085's own fusion for attitude, uses
//! barometric altitude and the airspeed sensor directly, and corrects for how the
//! board is mounted (est.mount_*).

use crate::messages::{
    AirspeedSample, BaroSample, GpsSample, ImuSample, RangeSample, VehicleState,
};

/// Latest sensor data for one cycle; `*_ok` = device healthy, `baro_fresh` = new sample.
#[derive(Clone, Copy, Debug, Default)]
pub struct SensorInputs {
    pub imu: ImuSample,
    pub imu_ok: bool,
    pub baro: BaroSample,
    pub baro_ok: bool,
    pub baro_fresh: bool,
    pub air: AirspeedSample,
    pub air_ok: bool,
    pub gps: GpsSample,
    pub gps_ok: bool,
    pub range: RangeSample,
    pub range_ok: bool,
}

pub trait Estimator {
    fn update(&mut self, input: &SensorInputs, now: u32, out: &mut VehicleState);
    /// Called on arming: altitude 0 = here.
    fn reset_altitude_reference(&mut self) {}
}

#[derive(Clone, Copy, Debug)]
pub struct AhrsEstimatorConfig {
    pub mount_roll_deg: f32,
    pub mount_pitch_deg: f32,
    pub mount_yaw_deg: f32,
    pub gps_min_sats: i32,
}
impl Default for AhrsEstimatorConfig {
    fn default() -> Self {
        Self {
            mount_roll_deg: 0.0,
            mount_pitch_deg: 0.0,
            mount_yaw_deg: 0.0,
            gps_min_sats: 6,
        }
    }
}
crate::impl_params!(AhrsEstimatorConfig {
    mount_roll_deg: Float "est.mount_roll" [-180, 180] LIVE "IMU mounting roll, deg",
    mount_pitch_deg: Float "est.mount_pitch" [-90, 90] LIVE "IMU mounting pitch, deg",
    mount_yaw_deg: Float "est.mount_yaw" [-180, 180] LIVE "IMU mounting yaw, deg",
    gps_min_sats: Int "est.gps_min_sats" [4, 20] LIVE "satellites for a usable fix",
});

#[derive(Clone, Copy, Debug)]
struct Quat {
    w: f32,
    x: f32,
    y: f32,
    z: f32,
}

fn mul(a: Quat, b: Quat) -> Quat {
    Quat {
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    }
}

fn from_euler(roll: f32, pitch: f32, yaw: f32) -> Quat {
    use libm::{cosf, sinf};
    let (cr, sr) = (cosf(roll / 2.0), sinf(roll / 2.0));
    let (cp, sp) = (cosf(pitch / 2.0), sinf(pitch / 2.0));
    let (cy, sy) = (cosf(yaw / 2.0), sinf(yaw / 2.0));
    Quat {
        w: cr * cp * cy + sr * sp * sy,
        x: sr * cp * cy - cr * sp * sy,
        y: cr * sp * cy + sr * cp * sy,
        z: cr * cp * sy - sr * sp * cy,
    }
}

/// (roll, pitch, yaw) in radians, ZYX convention.
pub fn quaternion_to_euler(w: f32, x: f32, y: f32, z: f32) -> (f32, f32, f32) {
    let roll = libm::atan2f(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    let pitch = libm::asinf((2.0 * (w * y - z * x)).clamp(-1.0, 1.0));
    let yaw = libm::atan2f(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    (roll, pitch, yaw)
}

pub fn pressure_altitude(pressure_pa: f32, reference_pa: f32) -> f32 {
    if pressure_pa <= 0.0 || reference_pa <= 0.0 {
        return 0.0;
    }
    44330.0 * (1.0 - libm::powf(pressure_pa / reference_pa, 0.190_294_9))
}

#[derive(Default)]
pub struct AhrsEstimator {
    pub config: AhrsEstimatorConfig,
    reference_pa: f32,
}

impl Estimator for AhrsEstimator {
    fn update(&mut self, i: &SensorInputs, now: u32, out: &mut VehicleState) {
        const DEG: f32 = core::f32::consts::PI / 180.0;
        out.t_ms = now;
        out.attitude_valid = i.imu_ok;
        if i.imu_ok {
            let c = &self.config;
            let mount = from_euler(
                c.mount_roll_deg * DEG,
                c.mount_pitch_deg * DEG,
                c.mount_yaw_deg * DEG,
            );
            let mount_inv = Quat {
                w: mount.w,
                x: -mount.x,
                y: -mount.y,
                z: -mount.z,
            };
            let q = mul(
                Quat {
                    w: i.imu.qw,
                    x: i.imu.qx,
                    y: i.imu.qy,
                    z: i.imu.qz,
                },
                mount_inv,
            );
            (out.roll, out.pitch, out.yaw) = quaternion_to_euler(q.w, q.x, q.y, q.z);
            let r = mul(
                mul(
                    mount,
                    Quat {
                        w: 0.0,
                        x: i.imu.gx,
                        y: i.imu.gy,
                        z: i.imu.gz,
                    },
                ),
                mount_inv,
            );
            (out.p, out.q, out.r) = (r.x, r.y, r.z);
        }
        out.altitude_valid = i.baro_ok;
        if i.baro_ok && i.baro_fresh {
            if self.reference_pa <= 0.0 {
                self.reference_pa = i.baro.pressure_pa;
            }
            out.alt_m = pressure_altitude(i.baro.pressure_pa, self.reference_pa);
        }
        out.airspeed_valid = i.air_ok;
        if i.air_ok {
            out.airspeed_mps = i.air.airspeed_mps;
        }
        out.gps_valid =
            i.gps_ok && i.gps.fix > 0 && i.gps.satellites as i32 >= self.config.gps_min_sats;
        if out.gps_valid {
            out.lat_deg = i.gps.lat_deg;
            out.lon_deg = i.gps.lon_deg;
            out.gps_alt_m = i.gps.alt_m;
            out.groundspeed_mps = i.gps.speed_mps;
            out.course_deg = i.gps.course_deg;
        }
    }

    fn reset_altitude_reference(&mut self) {
        self.reference_pa = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f32::consts::FRAC_PI_2;

    #[test]
    fn known_rotations_and_altitude() {
        let h = libm::sqrtf(0.5);
        assert!((quaternion_to_euler(h, h, 0.0, 0.0).0 - FRAC_PI_2).abs() < 1e-5);
        assert!((quaternion_to_euler(h, 0.0, 0.0, h).2 - FRAC_PI_2).abs() < 1e-5);
        assert!((pressure_altitude(101_325.0 - 120.0, 101_325.0) - 10.0).abs() < 0.2);
    }

    #[test]
    fn mounting_rotation_is_removed() {
        let mut est = AhrsEstimator::default();
        est.config.mount_yaw_deg = 90.0;
        let h = libm::sqrtf(0.5);
        let mut i = SensorInputs {
            imu_ok: true,
            ..Default::default()
        };
        i.imu.qw = h;
        i.imu.qz = h;
        let mut s = VehicleState::default();
        est.update(&i, 0, &mut s);
        assert!(s.yaw.abs() < 1e-5);
    }
}
