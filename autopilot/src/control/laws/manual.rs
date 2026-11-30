//! Manual: sticks straight to the axes.

use crate::messages::{AxisCommand, PilotInput};

pub fn manual(p: &PilotInput) -> AxisCommand {
    AxisCommand {
        roll: p.roll,
        pitch: p.pitch,
        yaw: p.yaw,
        throttle: p.throttle,
    }
}
