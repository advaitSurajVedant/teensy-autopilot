//! Firmware identity printed in `#hello` and saved in every bench report.
//! `scripts/pio_cargo.py` sets AP_BUILD_VERSION from `git describe`.

pub const VERSION: &str = match option_env!("AP_BUILD_VERSION") {
    Some(v) => v,
    None => "dev",
};
