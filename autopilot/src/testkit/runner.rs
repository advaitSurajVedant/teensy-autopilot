//! Runs test cases and prints one log line per test. Used by the Teensy's `selftest`
//! firmware and by `examples/selftest_host.rs`; `tools/test.py` reads the lines.
//!
//! ```text
//! #test_start,<t_us>,<part>,<name>                       printed before each test (shows which one hung)
//! #test,<t_us>,<part>,<name>,<logic|board>,PASS,<run_us>,
//! #test,<t_us>,<part>,<name>,<logic|board>,FAIL,<run_us>,<file:line: what failed>
//! #tests_done,<t_us>,<passed>,<failed>
//! #test_case,<t_us>,<part>,<name>,<logic|board>           one per test, for `list`
//! ```

use super::{Board, Case, Part, Run};
use crate::core::{Instant, LogLine, LogOutput};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Totals {
    pub passed: u32,
    pub failed: u32,
}

/// Which kinds of test to run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kinds {
    All,
    Logic,
    OnBoard,
}

impl Kinds {
    /// `"logic"` or `"board"` select one kind; anything else means both.
    pub fn parse(s: &str) -> Self {
        match s.trim() {
            "logic" => Kinds::Logic,
            "board" => Kinds::OnBoard,
            _ => Kinds::All,
        }
    }

    fn includes(self, case: &Case) -> bool {
        match self {
            Kinds::All => true,
            Kinds::Logic => !case.on_board(),
            Kinds::OnBoard => case.on_board(),
        }
    }
}

/// True if a test belongs to `filter`: `""` or `"all"` matches everything, anything
/// else matches part of the part's folder (`"pid"`, `"drivers/"`) or the test's name.
pub fn matches(part: &Part, case: &Case, filter: &str) -> bool {
    let filter = filter.trim();
    filter.is_empty() || filter == "all" || part.name.contains(filter) || case.name.contains(filter)
}

fn kind_name(case: &Case) -> &'static str {
    if case.on_board() {
        "board"
    } else {
        "logic"
    }
}

fn selected<'p>(
    parts: &'p [&'p [Part]],
    filter: &'p str,
    kinds: Kinds,
) -> impl Iterator<Item = (&'p Part, &'p Case)> + 'p {
    parts
        .iter()
        .flat_map(|list| list.iter())
        .flat_map(|p| p.cases.iter().map(move |c| (p, c)))
        .filter(move |(p, c)| matches(p, c, filter) && kinds.includes(c))
}

/// Prints every test that `filter` selects, without running it.
pub fn list(parts: &[&[Part]], filter: &str, kinds: Kinds, now: Instant, out: &mut dyn LogOutput) -> u32 {
    let mut n = 0;
    for (part, case) in selected(parts, filter, kinds) {
        let mut l = LogLine::start("#test_case", now);
        l.s(part.name).s(case.name).s(kind_name(case));
        out.line(&mut l);
        n += 1;
    }
    n
}

/// Runs the selected tests one after another and prints a line for each. On_board
/// tests need `board`; without one (on the PC) they are left out.
/// `clock` gives the time, so each test's run time is measured on the real CPU.
pub fn run(
    parts: &[&[Part]],
    filter: &str,
    kinds: Kinds,
    mut board: Option<&mut Board<'_>>,
    clock: fn() -> Instant,
    out: &mut dyn LogOutput,
) -> Totals {
    let mut totals = Totals::default();
    for (part, case) in selected(parts, filter, kinds) {
        if case.on_board() && board.is_none() {
            continue;
        }
        let mut l = LogLine::start("#test_start", clock());
        l.s(part.name).s(case.name);
        out.line(&mut l);

        let start = clock();
        let result = match (case.run, board.as_deref_mut()) {
            (Run::Logic(f), _) => f(),
            (Run::OnBoard(f), Some(b)) => f(b),
            (Run::OnBoard(_), None) => unreachable!(),
        };
        let took = clock() - start;

        let mut l = LogLine::start("#test", clock());
        l.s(part.name).s(case.name).s(kind_name(case));
        match result {
            Ok(()) => {
                totals.passed += 1;
                l.s("PASS").u64(took.as_us()).raw(",");
            }
            Err(fail) => {
                totals.failed += 1;
                l.s("FAIL").u64(took.as_us()).raw(",");
                // One CSV field: no commas or newlines inside it.
                let mut why: heapless::String<200> = heapless::String::new();
                let _ = core::fmt::write(&mut why, format_args!("{fail}"));
                for c in why.chars() {
                    let c = match c {
                        ',' => ';',
                        '\n' | '\r' => ' ',
                        c => c,
                    };
                    let mut buf = [0u8; 4];
                    l.raw(c.encode_utf8(&mut buf));
                }
            }
        }
        out.line(&mut l);
    }
    let mut l = LogLine::start("#tests_done", clock());
    l.u(totals.passed).u(totals.failed);
    out.line(&mut l);
    totals
}
