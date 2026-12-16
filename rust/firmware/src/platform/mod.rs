//! Teensy 4.1 hardware glue. Each module is small and owns one peripheral.
pub mod clock;
pub mod i2c;
pub mod reboot;
pub mod sd;
#[cfg(feature = "sd-spi")]
pub mod sd_spi;
#[cfg(not(feature = "sd-spi"))]
pub mod sdio;
pub mod servo_pwm;
pub mod uart;
pub mod usb;
