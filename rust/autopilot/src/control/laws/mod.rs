//! The control laws of the layered control, one per [`ControlMode`].
//! A new mode: add it to `ControlMode`, write its law here, add a match arm,
//! and point a flight state at it in `modes/rules.rs`.

pub mod failsafe;
pub mod manual;
pub mod stabilize;

pub use stabilize::{StabilizeConfig, StabilizeLaw};

use super::layered::ControlLaw;
use super::ControlMode;
use crate::core::Duration;
use crate::messages::{AxisCommand, PilotInput, VehicleState};

#[derive(Default)]
pub struct StandardLaws {
    stabilize: StabilizeLaw,
}

impl ControlLaw for StandardLaws {
    type Config = StabilizeConfig;

    fn reset(&mut self, mode: ControlMode) {
        if mode == ControlMode::Stabilize {
            self.stabilize.reset();
        }
    }

    fn update(
        &mut self,
        cfg: &StabilizeConfig,
        mode: ControlMode,
        state: &VehicleState,
        pilot: &PilotInput,
        dt: Duration,
    ) -> AxisCommand {
        match mode {
            ControlMode::Off => AxisCommand::default(),
            ControlMode::Manual => manual::manual(pilot),
            ControlMode::Stabilize => self.stabilize.update(cfg, state, pilot, dt),
            ControlMode::Failsafe => failsafe::failsafe(),
        }
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
