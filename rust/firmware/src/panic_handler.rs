//! On a panic: drive every servo output low immediately, then reset the MCU.
//! After the reset the firmware boots into Disarmed, where outputs get their
//! safe "disarmed" values (motor off, surfaces neutral), instead of hanging with
//! a pin stuck high.
use core::panic::PanicInfo;

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    crate::platform::servo_pwm::emergency_all_low();
    cortex_m::peripheral::SCB::sys_reset();
}
