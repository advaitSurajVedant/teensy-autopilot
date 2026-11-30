//! The on-board test runner, run on the PC instead: answers the same console
//! commands and prints the same lines as the Teensy's `selftest` firmware, so
//! `tools/test.py --board` can be tried without a board (on_board tests are left
//! out: there is no hardware here).
//!
//!     cargo run -p autopilot --example selftest_host --features testkit -- run pid
//!     cargo run -p autopilot --example selftest_host --features testkit -- list
//!
//!     # or as a fake serial port for tools/test.py (Linux/macOS):
//!     python tools/sim_pty.py cargo run -q -p autopilot --example selftest_host --features testkit
//!     python tools/test.py pid --board --no-upload --port /dev/pts/N

use std::io::{BufRead, Write};
use std::sync::OnceLock;
use std::time::Instant as StdInstant;

use autopilot::core::{Instant, LogOutput};
use autopilot::testkit::runner::{self, Kinds};

struct Stdout;
impl LogOutput for Stdout {
    fn write_str(&mut self, text: &str) {
        let mut out = std::io::stdout().lock();
        let _ = out.write_all(text.as_bytes());
        let _ = out.flush();
    }
}

fn clock() -> Instant {
    static START: OnceLock<StdInstant> = OnceLock::new();
    Instant::from_us(START.get_or_init(StdInstant::now).elapsed().as_micros() as u64)
}

/// One console command, like the firmware's: returns the number of failures.
fn execute(line: &str) -> u32 {
    let mut words = line.split_whitespace();
    let command = words.next().unwrap_or("");
    let filter = words.next().unwrap_or("all");
    // No hardware here: only the logic tests can run.
    let kinds = match Kinds::parse(words.next().unwrap_or("")) {
        Kinds::OnBoard => Kinds::OnBoard, // lists them; running skips them
        _ => Kinds::Logic,
    };
    let parts = [autopilot::ALL_TESTS];
    match command {
        "run" => runner::run(&parts, filter, kinds, None, clock, &mut Stdout).failed,
        "list" => {
            runner::list(&parts, filter, kinds, clock(), &mut Stdout);
            Stdout.write_str("#ok,listed\n");
            0
        }
        "hello" => {
            Stdout.write_str("#hello,selftest_host,rust,dev\n");
            0
        }
        _ => {
            Stdout.write_str("#error,commands: run [filter] [logic|board], list, hello\n");
            0
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if !args.is_empty() {
        // One command from the command line, then exit (status 1 if a test failed).
        let failed = execute(&args.join(" "));
        std::process::exit(if failed == 0 { 0 } else { 1 });
    }
    execute("hello");
    for line in std::io::stdin().lock().lines() {
        let Ok(line) = line else { break };
        if !line.trim().is_empty() {
            execute(&line);
        }
    }
}
