//! Tests for the control laws (manual, stabilize, failsafe). PC: `python tools/test.py laws`.
//! Teensy: `python tools/test.py laws --board`.
use super::*;
use crate::testkit::prelude::*;

crate::cases!("control/laws":
    manual_passes_sticks_through,
    failsafe_centres_and_cuts_throttle,
    stabilize_levels_the_wings,
    stabilize_holds_the_stick_angle,
);

const DT: Duration = Duration::from_ms(10);

fn sticks(roll: f32, throttle: f32) -> PilotInput {
    PilotInput { roll, throttle, valid: true, ..Default::default() }
}

fn manual_passes_sticks_through() -> TestResult {
    let mut laws = StandardLaws::default();
    let cmd = laws.update(&StabilizeConfig::default(), ControlMode::Manual, &VehicleState::default(), &sticks(0.3, 0.6), DT);
    ensure_eq!(cmd, AxisCommand { roll: 0.3, throttle: 0.6, ..Default::default() });
    Ok(())
}

fn failsafe_centres_and_cuts_throttle() -> TestResult {
    let mut laws = StandardLaws::default();
    let cmd = laws.update(&StabilizeConfig::default(), ControlMode::Failsafe, &VehicleState::default(), &sticks(1.0, 1.0), DT);
    ensure_eq!(cmd, AxisCommand::default());
    Ok(())
}

fn stabilize_levels_the_wings() -> TestResult {
    // Banked 10° right with the stick centred: the law rolls left.
    let mut laws = StandardLaws::default();
    let state = VehicleState { roll: 10f32.to_radians(), ..Default::default() };
    let cmd = laws.update(&StabilizeConfig::default(), ControlMode::Stabilize, &state, &sticks(0.0, 0.5), DT);
    ensure!(cmd.roll < 0.0, "roll command {}", cmd.roll);
    ensure_eq!(cmd.throttle, 0.5);
    Ok(())
}

fn stabilize_holds_the_stick_angle() -> TestResult {
    // Full right stick asks for stab.max_roll (45°). Already at 45°: almost no correction.
    let cfg = StabilizeConfig::default();
    let mut laws = StandardLaws::default();
    let state = VehicleState { roll: cfg.max_roll_deg.to_radians(), ..Default::default() };
    let cmd = laws.update(&cfg, ControlMode::Stabilize, &state, &sticks(1.0, 0.5), DT);
    ensure!(cmd.roll.abs() < 1e-3, "roll command {}", cmd.roll);
    Ok(())
}
