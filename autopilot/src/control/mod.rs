//! Control: vehicle state + pilot input + mode in, actuator demands out.
//!
//! The autopilot only knows the [`Control`] trait. How it's implemented is up
//! to the implementation:
//!
//! ```text
//!   Layered<StandardLaws, SurfaceMixer>      control law -> AxisCommand -> mixer -> Actuators
//!   (any other type)                         one algorithm straight to Actuators
//! ```
//!
//! To swap the control: implement [`Control`] and change the `FlightControl`
//! type in `app/autopilot.rs`. Its parameters come along through `Control::Config`.
//!
//! Output is per-channel [`Actuator`] demands, not pulse widths: the `outputs`
//! stage turns them into µs using each servo's calibration (min/trim/max/reverse)
//! and holds the disarmed values when not armed.

pub mod laws;
pub mod layered;
pub mod mixer;
pub mod pid;
pub mod sticks;

pub use laws::StandardLaws;
pub use layered::{ControlLaw, Layered, LayeredConfig, Mixer};
pub use mixer::SurfaceMixer;

use crate::core::{Duration, Params};
use crate::messages::{AxisCommand, PilotInput, VehicleState};

/// Number of output channels.
pub const CHANNELS: usize = 12;

/// Which kind of control a flight state wants (set per state in `modes/rules.rs`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ControlMode {
    /// Not flying: nothing to compute (outputs are disarmed anyway).
    #[default]
    Off,
    /// Sticks straight to the airframe.
    Manual,
    /// Sticks command attitude; the control holds it.
    Stabilize,
    /// No pilot: safe surfaces, throttle cut.
    Failsafe,
}

/// What one output channel should do.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum Actuator {
    /// Not driven: no pulses.
    #[default]
    Off,
    /// -1..1 around the channel's trim (control surfaces).
    Centered(f32),
    /// 0..1 from the channel's min to its max (throttle).
    Range(f32),
    /// An exact pulse width in µs (RC passthrough), kept within min..max.
    Pulse(u16),
}

pub type Actuators = [Actuator; CHANNELS];

pub trait Control {
    /// Its parameters (become part of the autopilot's parameter list).
    type Config: Params + Copy + Default;

    /// One control cycle. Called every cycle, whatever the mode.
    fn update(
        &mut self,
        cfg: &Self::Config,
        mode: ControlMode,
        state: &VehicleState,
        pilot: &PilotInput,
        dt: Duration,
    ) -> Actuators;

    /// The roll/pitch/yaw/throttle demand behind the last update, for logs and
    /// telemetry. Controls without that intermediate step return None.
    fn axis_command(&self) -> Option<AxisCommand> {
        None
    }
}
