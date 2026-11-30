//! State estimation: sensor samples in, [`VehicleState`] out.
//!
//! To try another estimator: implement [`Estimator`] and change the
//! `FlightEstimator` type in `app/autopilot.rs`. Its parameters come along
//! through `Estimator::Config`.

pub mod ahrs;

pub use ahrs::{AhrsEstimator, AhrsEstimatorConfig};

use crate::core::{Instant, Params};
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
    /// Its parameters (become part of the autopilot's parameter list).
    type Config: Params + Copy + Default;

    fn update(&mut self, cfg: &Self::Config, input: &SensorInputs, now: Instant) -> VehicleState;

    /// Called when the vehicle arms (e.g. altitude 0 = here).
    fn on_arm(&mut self) {}
}
