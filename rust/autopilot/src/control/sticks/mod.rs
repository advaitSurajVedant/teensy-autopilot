//! RC sticks (µs) -> normalized pilot input.

use crate::messages::PilotInput;

#[derive(Clone, Copy, Debug)]
pub struct StickConfig {
    pub roll_ch: i32,
    pub pitch_ch: i32,
    pub yaw_ch: i32,
}
impl Default for StickConfig {
    fn default() -> Self {
        Self {
            roll_ch: 1,
            pitch_ch: 2,
            yaw_ch: 4,
        }
    }
}

/// RC microseconds -> normalized sticks.
pub fn pilot_from_rc(
    ch: &[u16; 8],
    map: &StickConfig,
    throttle_ch: i32,
    valid: bool,
) -> PilotInput {
    let pick = |n: i32| {
        if (1..=8).contains(&n) {
            ch[n as usize - 1]
        } else {
            1500
        }
    };
    let mut p = PilotInput {
        raw: *ch,
        valid,
        ..Default::default()
    };
    if valid {
        p.roll = ((pick(map.roll_ch) as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0);
        p.pitch = ((pick(map.pitch_ch) as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0);
        p.yaw = ((pick(map.yaw_ch) as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0);
        p.throttle = ((pick(throttle_ch) as f32 - 1000.0) / 1000.0).clamp(0.0, 1.0);
    }
    p
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
