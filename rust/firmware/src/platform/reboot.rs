//! Reboot into the Teensy's HalfKay bootloader so `teensy_loader_cli -s` (and
//! PlatformIO's upload) can program the board without pressing the button.
//! The host requests it by opening the USB serial port at 134 baud, the same
//! convention the Teensy Arduino core uses.

pub const REBOOT_BAUD: u32 = 134;

pub fn into_bootloader() -> ! {
    cortex_m::interrupt::disable();
    // Same instruction the Teensy core uses (_reboot_Teensyduino_): the
    // bootloader chip watches for this breakpoint and takes over.
    unsafe { core::arch::asm!("bkpt #251") };
    loop {
        cortex_m::asm::nop();
    }
}
