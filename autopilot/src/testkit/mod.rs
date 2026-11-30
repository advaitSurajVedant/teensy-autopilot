//! Tests that run in two places: on your PC (`cargo test`) and on the Teensy
//! (`python tools/test.py <part> --board`).
//!
//! Every part keeps its tests in its own `tests.rs`, next to its `mod.rs`:
//!
//! ```ignore
//! use super::*;
//! use crate::testkit::prelude::*;
//!
//! crate::cases!("drivers/ms5611":
//!     crc_matches_datasheet,          // logic tests: PC and Teensy
//!     recovers_after_unplug;
//!     on_board: reads_room_pressure,  // hardware tests: Teensy only, real sensor
//! );
//!
//! fn crc_matches_datasheet() -> TestResult {
//!     ensure_eq!(prom_crc4(DATASHEET_PROM), 0xB);
//!     Ok(())
//! }
//!
//! fn reads_room_pressure(board: &mut Board) -> TestResult {
//!     let mut baro = Ms5611::new();
//!     board.run_i2c(&mut baro, 500, |_| {});
//!     ensure!(baro.health.ok(), "no MS5611 at 0x77");
//!     Ok(())
//! }
//! ```
//!
//! Two kinds of test:
//!
//! | kind | signature | runs on | uses |
//! |---|---|---|---|
//! | logic | `fn() -> TestResult` | PC (`cargo test`) and Teensy | fakes: [`fakes::FakeI2c`], [`fakes::FakeUart`], ... |
//! | on_board | `fn(&mut Board) -> TestResult` | Teensy only | the real bus, UARTs and pins ([`Board`]) |
//!
//! `cases!` turns every logic test into a `#[test]` for `cargo test` and puts all of
//! them in the part's `PART` for the on-board runner (`ALL_TESTS` in `lib.rs` lists
//! every part). Write tests with the `ensure*!` macros instead of `assert!`: they return
//! a [`Fail`] instead of panicking, so on the Teensy a failure is reported and the
//! next test still runs. Test code only uses `core` and `heapless` (no `std`),
//! because it is also compiled for the Teensy.
//!
//! An on_board test can be tried on the PC first against a fake chip with
//! [`board::simulate`] (see the drivers' `board_test_passes_on_a_fake_chip`).
//!
//! | macro | checks |
//! |---|---|
//! | `ensure!(cond)` / `ensure!(cond, "fmt", args)` | a condition |
//! | `ensure_eq!(a, b)` | `a == b`, prints both on failure |
//! | `ensure_near!(a, b, tol)` | two numbers within `tol` |
//! | `some!(option)` | gives the value inside, or fails |

pub mod board;
pub mod fakes;
pub mod runner;

pub use board::Board;

pub mod tests;

use core::fmt::{self, Write};

/// A part and all of its tests (made by `cases!`, listed in `ALL_TESTS`).
#[derive(Clone, Copy)]
pub struct Part {
    /// Folder of the part under `autopilot/src` (or `firmware/src`), e.g. `"control/pid"`.
    pub name: &'static str,
    pub cases: &'static [Case],
}

/// One test.
#[derive(Clone, Copy)]
pub struct Case {
    pub name: &'static str,
    pub run: Run,
}

/// What a test needs to run.
#[derive(Clone, Copy)]
pub enum Run {
    /// Logic only (fakes instead of hardware): runs on the PC and on the Teensy.
    Logic(fn() -> TestResult),
    /// Needs the real board and its peripherals: runs on the Teensy only.
    OnBoard(fn(&mut Board<'_>) -> TestResult),
}

impl Case {
    pub fn on_board(&self) -> bool {
        matches!(self.run, Run::OnBoard(_))
    }
}

pub type TestResult = Result<(), Fail>;

/// Why a test failed: where, what was checked, and the values involved.
#[derive(Debug, Clone)]
pub struct Fail {
    pub file: &'static str,
    pub line: u32,
    pub check: &'static str,
    pub detail: heapless::String<120>,
}

impl Fail {
    pub fn new(file: &'static str, line: u32, check: &'static str) -> Self {
        Self {
            file,
            line,
            check,
            detail: heapless::String::new(),
        }
    }

    /// Adds the values that were compared (cut short if they don't fit).
    pub fn with(mut self, args: fmt::Arguments) -> Self {
        let _ = self.detail.write_fmt(args);
        self
    }
}

impl fmt::Display for Fail {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // rustc's file!() uses host separators, even for cross-compiled firmware.
        // Keep diagnostic paths identical in PC and board reports.
        for ch in self.file.chars() {
            f.write_char(if ch == '\\' { '/' } else { ch })?;
        }
        write!(f, ":{}: failed `{}`", self.line, self.check)?;
        if !self.detail.is_empty() {
            write!(f, ": {}", self.detail)?;
        }
        Ok(())
    }
}

/// Runs one test inside `cargo test`: a failure becomes a panic with the same message.
pub fn on_host(result: TestResult) {
    if let Err(fail) = result {
        panic!("{fail}");
    }
}

/// `cargo test` checks that every part is in [`crate::ALL_TESTS`], so nothing is
/// silently left out of the on-board run.
pub fn check_registered(part: &str) {
    let listed = crate::ALL_TESTS.iter().any(|p| p.name == part);
    assert!(
        listed,
        "part `{part}` is not in ALL_TESTS (autopilot/src/lib.rs): add its tests::PART there \
         so the Teensy runs it too"
    );
}

/// Everything a `tests.rs` needs: `use crate::testkit::prelude::*;`
pub mod prelude {
    pub use super::board::{simulate, Board};
    pub use super::fakes::*;
    pub use super::{Case, Fail, TestResult};
    pub use crate::{ensure, ensure_eq, ensure_near, some};
}

/// Fails the test unless `cond` is true. Optional message with format arguments.
#[macro_export]
macro_rules! ensure {
    ($cond:expr $(,)?) => {
        if !$cond {
            return Err($crate::testkit::Fail::new(file!(), line!(), stringify!($cond)));
        }
    };
    ($cond:expr, $($arg:tt)+) => {
        if !$cond {
            return Err($crate::testkit::Fail::new(file!(), line!(), stringify!($cond))
                .with(format_args!($($arg)+)));
        }
    };
}

/// Fails the test unless `a == b`; the message shows both values.
#[macro_export]
macro_rules! ensure_eq {
    ($a:expr, $b:expr $(,)?) => {
        match (&$a, &$b) {
            (a, b) => {
                if !(*a == *b) {
                    return Err($crate::testkit::Fail::new(
                        file!(),
                        line!(),
                        concat!(stringify!($a), " == ", stringify!($b)),
                    )
                    .with(format_args!("left {:?}, right {:?}", a, b)));
                }
            }
        }
    };
}

/// Fails the test unless `a` and `b` are within `tol` of each other.
#[macro_export]
macro_rules! ensure_near {
    ($a:expr, $b:expr, $tol:expr $(,)?) => {{
        let (a, b, tol) = (($a) as f64, ($b) as f64, ($tol) as f64);
        if !((a - b).abs() <= tol) {
            return Err($crate::testkit::Fail::new(
                file!(),
                line!(),
                concat!(stringify!($a), " ≈ ", stringify!($b)),
            )
            .with(format_args!("{} vs {} (tolerance {})", a, b, tol)));
        }
    }};
}

/// The value inside `Some(..)`, or a failed test if it is `None`.
#[macro_export]
macro_rules! some {
    ($opt:expr $(,)?) => {
        match $opt {
            Some(v) => v,
            None => {
                return Err($crate::testkit::Fail::new(
                    file!(),
                    line!(),
                    concat!(stringify!($opt), " is Some"),
                ))
            }
        }
    };
}

/// Lists a part's tests. Put it at the top of the part's `tests.rs`:
///
/// ```ignore
/// crate::cases!("drivers/ms5611":
///     crc_matches_datasheet, recovers_after_unplug;   // fn() -> TestResult
///     on_board: reads_room_pressure,                  // fn(&mut Board) -> TestResult
/// );
/// ```
///
/// The `on_board:` list is optional (and a part may have only `on_board:` tests).
/// This makes one `#[test]` per logic test for `cargo test`, and `PART` (every
/// test) for the on-board runner.
#[macro_export]
macro_rules! cases {
    // Only hardware tests (e.g. the firmware's platform parts).
    ($part:literal: on_board: $($hw:ident),+ $(,)?) => {
        /// This part's tests, for the on-board runner.
        pub const PART: $crate::testkit::Part = $crate::testkit::Part {
            name: $part,
            cases: &[$($crate::testkit::Case { name: stringify!($hw), run: $crate::testkit::Run::OnBoard($hw) },)+],
        };
    };
    ($part:literal: $($name:ident),+ $(,)? $(; on_board: $($hw:ident),+ $(,)?)?) => {
        /// This part's tests, for the on-board runner (listed in `ALL_TESTS`, lib.rs).
        pub const PART: $crate::testkit::Part = $crate::testkit::Part {
            name: $part,
            cases: &[
                $($crate::testkit::Case { name: stringify!($name), run: $crate::testkit::Run::Logic($name) },)+
                $($($crate::testkit::Case { name: stringify!($hw), run: $crate::testkit::Run::OnBoard($hw) },)+)?
            ],
        };

        #[cfg(test)]
        mod host {
            $(
                #[test]
                fn $name() {
                    $crate::testkit::on_host(super::$name());
                }
            )+

            #[test]
            fn listed_in_all_tests() {
                $crate::testkit::check_registered($part);
            }
        }
    };
}
