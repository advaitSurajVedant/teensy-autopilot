//! Failsafe: no pilot. Surfaces centred, throttle cut.

use crate::messages::AxisCommand;

pub fn failsafe() -> AxisCommand {
    AxisCommand::default()
}
