//! The two-layer control: a control law computes an [`AxisCommand`] (how much
//! roll/pitch/yaw/throttle), a mixer turns it into per-channel [`Actuators`].
//! Change the airframe = change the mixer; change how it flies = change the law.

use super::{Actuators, Control, ControlMode};
use crate::core::params::{ParamInfo, Params};
use crate::core::Duration;
use crate::messages::{AxisCommand, PilotInput, VehicleState};

/// Layer 1: state + pilot -> axis demand.
pub trait ControlLaw {
    type Config: Params + Copy + Default;

    /// Called when `mode` becomes active (clear integrators etc.).
    fn reset(&mut self, _mode: ControlMode) {}

    fn update(
        &mut self,
        cfg: &Self::Config,
        mode: ControlMode,
        state: &VehicleState,
        pilot: &PilotInput,
        dt: Duration,
    ) -> AxisCommand;
}

/// Layer 2: axis demand -> what each output channel does.
pub trait Mixer {
    type Config: Params + Copy + Default;

    fn mix(&self, cfg: &Self::Config, cmd: &AxisCommand, pilot: &PilotInput) -> Actuators;
}

#[derive(Default)]
pub struct Layered<L, M> {
    pub law: L,
    pub mixer: M,
    mode: Option<ControlMode>,
    last: AxisCommand,
}

/// Parameters of both layers, law first.
#[derive(Clone, Copy, Debug, Default)]
pub struct LayeredConfig<LC, MC> {
    pub law: LC,
    pub mixer: MC,
}

impl<L: ControlLaw, M: Mixer> Control for Layered<L, M> {
    type Config = LayeredConfig<L::Config, M::Config>;

    fn update(
        &mut self,
        cfg: &Self::Config,
        mode: ControlMode,
        state: &VehicleState,
        pilot: &PilotInput,
        dt: Duration,
    ) -> Actuators {
        if self.mode != Some(mode) {
            self.law.reset(mode);
            self.mode = Some(mode);
        }
        self.last = self.law.update(&cfg.law, mode, state, pilot, dt);
        self.mixer.mix(&cfg.mixer, &self.last, pilot)
    }

    fn axis_command(&self) -> Option<AxisCommand> {
        Some(self.last)
    }
}

impl<LC: Params, MC: Params> Params for LayeredConfig<LC, MC> {
    fn count(&self) -> usize {
        self.law.count() + self.mixer.count()
    }
    fn info(&self, i: usize) -> &'static ParamInfo {
        let n = self.law.count();
        if i < n {
            self.law.info(i)
        } else {
            self.mixer.info(i - n)
        }
    }
    fn get(&self, i: usize) -> f32 {
        let n = self.law.count();
        if i < n {
            self.law.get(i)
        } else {
            self.mixer.get(i - n)
        }
    }
    fn store(&mut self, i: usize, value: f32) {
        let n = self.law.count();
        if i < n {
            self.law.store(i, value)
        } else {
            self.mixer.store(i - n, value)
        }
    }
}

#[cfg(any(test, feature = "testkit"))]
pub mod tests;
