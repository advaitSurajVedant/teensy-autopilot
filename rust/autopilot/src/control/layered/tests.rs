//! Tests for the two-layer control (law + mixer) and the `Control` interface.
//! PC: `python tools/test.py layered`. Teensy: `python tools/test.py layered --board`.
use super::*;
use crate::control::{Actuator, StandardLaws, SurfaceMixer, CHANNELS};
use crate::testkit::prelude::*;

crate::cases!("control/layered":
    law_then_mixer,
    a_single_algorithm_plugs_into_the_same_place,
    params_are_law_then_mixer,
);

type Standard = Layered<StandardLaws, SurfaceMixer>;

fn pilot() -> PilotInput {
    PilotInput { roll: 0.5, throttle: 0.3, valid: true, ..Default::default() }
}

fn law_then_mixer() -> TestResult {
    let mut control = Standard::default();
    let a = control.update(&Default::default(), ControlMode::Manual, &VehicleState::default(), &pilot(), Duration::from_ms(10));
    ensure_eq!((a[0], a[2]), (Actuator::Centered(0.5), Actuator::Range(0.3)));
    ensure_eq!(
        control.axis_command(),
        Some(AxisCommand { roll: 0.5, throttle: 0.3, ..Default::default() })
    );
    Ok(())
}

/// A made-up one-layer control (no separate mixer): anything that implements
/// `Control` plugs into the autopilot the same way.
#[derive(Default)]
struct DirectControl;

#[derive(Clone, Copy, Debug, Default)]
struct DirectConfig {
    gain: f32,
}
crate::impl_params!(DirectConfig { gain: Float "dir.gain" [0, 10] LIVE "gain" });

impl Control for DirectControl {
    type Config = DirectConfig;
    fn update(&mut self, cfg: &DirectConfig, mode: ControlMode, state: &VehicleState, pilot: &PilotInput, _dt: Duration) -> Actuators {
        let mut a = [Actuator::Off; CHANNELS];
        if mode != ControlMode::Off {
            a[0] = Actuator::Centered(pilot.roll - cfg.gain * state.roll);
            a[1] = Actuator::Range(pilot.throttle);
        }
        a
    }
}

fn a_single_algorithm_plugs_into_the_same_place() -> TestResult {
    let mut direct = DirectControl;
    let a = direct.update(&DirectConfig { gain: 1.0 }, ControlMode::Manual, &VehicleState::default(), &pilot(), Duration::from_ms(10));
    ensure_eq!((a[0], a[1]), (Actuator::Centered(0.5), Actuator::Range(0.3)));
    ensure_eq!(direct.axis_command(), None);
    Ok(())
}

fn params_are_law_then_mixer() -> TestResult {
    let cfg = <Standard as Control>::Config::default();
    ensure_eq!(cfg.info(0).name, "stab.max_roll");
    ensure_eq!(cfg.info(cfg.law.count()).name, "out1.func");
    ensure!(crate::core::params::validate(&cfg).is_ok());
    Ok(())
}
