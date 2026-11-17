//! Every parameter of the autopilot pipeline, grouped by the stage that uses it.

use super::autopilot::{FlightControl, FlightEstimator};
use crate::control::sticks::StickConfig;
use crate::control::Control;
use crate::estimation::Estimator;
use crate::modes::{ArmingConfig, RcMapConfig};
use crate::outputs::OutputsConfig;

#[derive(Clone, Copy, Debug)]
pub struct SystemConfig {
    pub loop_hz: i32,
    pub console_arm: i32,
}
impl Default for SystemConfig {
    fn default() -> Self {
        Self {
            loop_hz: 100,
            console_arm: 0,
        }
    }
}
crate::impl_params!(SystemConfig {
    loop_hz: Int "sys.loop_hz" [20, 400] REBOOT "control loop rate",
    console_arm: Int "sys.console_arm" [0, 1] LIVE "allow arm from USB console",
});

/// RC channel mapping: switches and thresholds (modes) and sticks (control).
#[derive(Clone, Copy, Debug, Default)]
pub struct RcConfig {
    pub map: RcMapConfig,
    pub sticks: StickConfig,
}
crate::impl_params!(RcConfig {
    map.throttle_ch: Int "rc.thr_ch" [1, 8] LIVE "throttle channel",
    map.arm_ch: Int "rc.arm_ch" [1, 8] LIVE "arm switch channel",
    map.mode_ch: Int "rc.mode_ch" [1, 8] LIVE "mode switch channel",
    map.timeout_ms: Int "rc.timeout_ms" [100, 5000] LIVE "RC lost after",
    map.throttle_low_us: Int "rc.thr_low_us" [900, 1300] LIVE "throttle 'low' below",
    sticks.roll_ch: Int "rc.roll_ch" [1, 8] LIVE "roll stick channel",
    sticks.pitch_ch: Int "rc.pitch_ch" [1, 8] LIVE "pitch stick channel",
    sticks.yaw_ch: Int "rc.yaw_ch" [1, 8] LIVE "yaw stick channel",
});

/// sys.*, rc.*, est.*, stab.*, out*.* — the estimator's and control's parameters
/// come from whichever implementation `FlightEstimator` / `FlightControl` are.
#[derive(Clone, Copy, Debug, Default)]
pub struct AutopilotConfig {
    pub system: SystemConfig,
    pub arming: ArmingConfig,
    pub rc: RcConfig,
    pub estimator: <FlightEstimator as Estimator>::Config,
    pub control: <FlightControl as Control>::Config,
    pub outputs: OutputsConfig,
}
crate::impl_param_group!(AutopilotConfig {
    system,
    arming,
    rc,
    estimator,
    control,
    outputs
});
