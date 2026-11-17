//! Runtime-tunable parameters (same names as the C++ branch).
//!
//! Each module keeps its settings in a plain `Config` struct with a `Default`.
//! [`impl_params!`] exposes chosen fields under a name, so they can be listed and
//! changed from the USB console, a ground station (MAVLink PARAM_SET) or
//! PARAMS.TXT on the SD card:
//!
//! ```ignore
//! impl_params!(Ms5611Config {
//!     osr: Int "baro.osr" [256, 4096] RESTART "oversampling 256..4096",
//! });
//! ```
//! [`impl_param_group!`] joins several configs into one list.

use core::fmt::Write;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParamKind {
    Float,
    Int,
}

/// Takes effect immediately.
pub const LIVE: u8 = 0;
/// Takes effect after `restart <device>`.
pub const RESTART: u8 = 1;
/// Takes effect after a reboot.
pub const REBOOT: u8 = 2;

/// Maximum name length; fits a MAVLink param_id.
pub const MAX_NAME: usize = 16;

#[derive(Debug)]
pub struct ParamInfo {
    pub name: &'static str,
    pub kind: ParamKind,
    pub min: f32,
    pub max: f32,
    pub flags: u8,
    pub help: &'static str,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetResult {
    Ok,
    UnknownName,
    OutOfRange,
    BadValue,
}

impl SetResult {
    pub fn as_str(self) -> &'static str {
        match self {
            SetResult::Ok => "ok",
            SetResult::UnknownName => "unknown parameter",
            SetResult::OutOfRange => "out of range",
            SetResult::BadValue => "not a number",
        }
    }
}

pub trait Params {
    fn count(&self) -> usize;
    fn info(&self, index: usize) -> &'static ParamInfo;
    fn get(&self, index: usize) -> f32;
    /// Stores without checks; use [`Params::set`].
    fn store(&mut self, index: usize, value: f32);

    fn index_of(&self, name: &str) -> Option<usize> {
        (0..self.count()).find(|&i| self.info(i).name == name)
    }

    fn set_index(&mut self, index: usize, value: f32) -> SetResult {
        let info = self.info(index);
        if !value.is_finite() {
            return SetResult::BadValue;
        }
        if value < info.min || value > info.max {
            return SetResult::OutOfRange;
        }
        let value = if info.kind == ParamKind::Int {
            libm::roundf(value)
        } else {
            value
        };
        self.store(index, value);
        SetResult::Ok
    }

    fn set(&mut self, name: &str, value: f32) -> SetResult {
        match self.index_of(name) {
            Some(i) => self.set_index(i, value),
            None => SetResult::UnknownName,
        }
    }

    fn set_from_text(&mut self, name: &str, text: &str) -> SetResult {
        match text.trim().parse::<f32>() {
            Ok(v) => self.set(name, v),
            Err(_) => {
                if self.index_of(name).is_none() {
                    SetResult::UnknownName
                } else {
                    SetResult::BadValue
                }
            }
        }
    }

    /// Applies one `name=value` line from PARAMS.TXT ('#' starts a comment).
    fn apply_line(&mut self, line: &str) -> SetResult {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            return SetResult::Ok;
        }
        match line.split_once('=') {
            Some((name, value)) => self.set_from_text(name.trim(), value),
            None => SetResult::BadValue,
        }
    }

    /// Writes `name=value\n`.
    fn format_line(&self, index: usize, out: &mut dyn Write) -> bool {
        let info = self.info(index);
        let v = self.get(index);
        match info.kind {
            ParamKind::Int => write!(out, "{}={}\n", info.name, v as i32).is_ok(),
            ParamKind::Float => write!(out, "{}={}\n", info.name, v).is_ok(),
        }
    }
}

/// Exposes fields of a config struct as parameters. Field types: `i32` (Int) or `f32` (Float).
#[macro_export]
macro_rules! impl_params {
    ($ty:ty { $( $($field:ident).+ : $kind:ident $name:literal [$min:expr, $max:expr] $flags:ident $help:literal ),* $(,)? }) => {
        impl $crate::core::params::Params for $ty {
            fn count(&self) -> usize {
                const N: usize = [$($name),*].len();
                N
            }
            fn info(&self, index: usize) -> &'static $crate::core::params::ParamInfo {
                static INFO: &[$crate::core::params::ParamInfo] = &[$(
                    $crate::core::params::ParamInfo {
                        name: $name,
                        kind: $crate::core::params::ParamKind::$kind,
                        min: $min as f32,
                        max: $max as f32,
                        flags: $crate::core::params::$flags,
                        help: $help,
                    }
                ),*];
                &INFO[index]
            }
            #[allow(unused_assignments)]
            fn get(&self, index: usize) -> f32 {
                let mut i = 0usize;
                $( if index == i { return self.$($field).+ as f32; } i += 1; )*
                0.0
            }
            #[allow(unused_assignments)]
            fn store(&mut self, index: usize, value: f32) {
                let mut i = 0usize;
                $( if index == i { self.$($field).+ = value as _; return; } i += 1; )*
            }
        }
    };
}

/// Joins several `Params` fields of a struct into one flat parameter list.
#[macro_export]
macro_rules! impl_param_group {
    ($ty:ty { $($field:ident),* $(,)? }) => {
        impl $crate::core::params::Params for $ty {
            fn count(&self) -> usize {
                0 $(+ $crate::core::params::Params::count(&self.$field))*
            }
            #[allow(unused_assignments)]
            fn info(&self, mut index: usize) -> &'static $crate::core::params::ParamInfo {
                $(
                    let n = $crate::core::params::Params::count(&self.$field);
                    if index < n { return $crate::core::params::Params::info(&self.$field, index); }
                    index -= n;
                )*
                panic!("parameter index out of range")
            }
            #[allow(unused_assignments)]
            fn get(&self, mut index: usize) -> f32 {
                $(
                    let n = $crate::core::params::Params::count(&self.$field);
                    if index < n { return $crate::core::params::Params::get(&self.$field, index); }
                    index -= n;
                )*
                0.0
            }
            #[allow(unused_assignments)]
            fn store(&mut self, mut index: usize, value: f32) {
                $(
                    let n = $crate::core::params::Params::count(&self.$field);
                    if index < n { return $crate::core::params::Params::store(&mut self.$field, index, value); }
                    index -= n;
                )*
            }
        }
    };
}

/// Checks a parameter list for duplicate or too-long names (call in tests).
pub fn validate(p: &dyn Params) -> Result<(), &'static str> {
    for i in 0..p.count() {
        let name = p.info(i).name;
        if name.is_empty() || name.len() > MAX_NAME {
            return Err(name);
        }
        if (0..i).any(|j| p.info(j).name == name) {
            return Err(name);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Demo {
        gain: f32,
        osr: i32,
    }
    crate::impl_params!(Demo {
        gain: Float "stab.roll_kp" [0, 10] LIVE "P",
        osr: Int "baro.osr" [256, 4096] RESTART "osr",
    });

    #[test]
    fn set_get_range_and_lines() {
        let mut d = Demo {
            gain: 1.0,
            osr: 4096,
        };
        assert_eq!(d.count(), 2);
        assert_eq!(d.set("stab.roll_kp", 2.5), SetResult::Ok);
        assert_eq!(d.gain, 2.5);
        assert_eq!(d.set("stab.roll_kp", 20.0), SetResult::OutOfRange);
        assert_eq!(d.set_from_text("baro.osr", "1024"), SetResult::Ok);
        assert_eq!(d.osr, 1024);
        assert_eq!(d.set_from_text("baro.osr", "abc"), SetResult::BadValue);
        assert_eq!(d.apply_line("baro.osr = 512\r"), SetResult::Ok);
        assert_eq!(d.osr, 512);
        assert_eq!(d.apply_line("# comment"), SetResult::Ok);
        assert_eq!(d.apply_line("nope=1"), SetResult::UnknownName);
        let mut s: heapless::String<48> = heapless::String::new();
        d.format_line(1, &mut s);
        assert_eq!(s.as_str(), "baro.osr=512\n");
        assert!(validate(&d).is_ok());
    }
}
