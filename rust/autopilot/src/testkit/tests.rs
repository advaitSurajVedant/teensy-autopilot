//! Tests for the test kit itself: the `ensure*!` macros, the runner's output lines
//! (which tools/test.py reads) and how tests are selected. PC: `python tools/test.py testkit`.
use super::runner::{self, Kinds, Totals};
use super::*;
use crate::core::log_line::NullLog;
use crate::core::Instant;
use crate::testkit::prelude::*;

crate::cases!("testkit":
    a_failure_says_where_and_why,
    runner_prints_one_line_per_test,
    on_board_tests_run_only_with_a_board,
    filter_and_kind_select_tests,
    simulated_boards_have_independent_clocks,
);

fn passes() -> TestResult {
    Ok(())
}
fn fails() -> TestResult {
    ensure_eq!(1 + 1, 3);
    Ok(())
}
fn needs_board(_: &mut Board) -> TestResult {
    Ok(())
}

/// A made-up part with one test of each outcome and kind.
const DEMO: Part = Part {
    name: "demo/part",
    cases: &[
        Case { name: "passes", run: Run::Logic(passes) },
        Case { name: "fails", run: Run::Logic(fails) },
        Case { name: "needs_board", run: Run::OnBoard(needs_board) },
    ],
};

fn zero_clock() -> Instant {
    Instant::ZERO
}

fn simulated_boards_have_independent_clocks() -> TestResult {
    simulate(|_, _, _| false).run(|outer| {
        let before = (outer.now)();
        simulate(|_, _, _| false).run(|inner| {
            for _ in 0..100 {
                (inner.now)();
            }
            Ok(())
        })?;
        let after = (outer.now)();
        ensure_eq!((after - before).as_us(), 50);
        Ok(())
    })
}

fn a_failure_says_where_and_why() -> TestResult {
    let fail = some!(fails().err());
    let mut text: heapless::String<200> = heapless::String::new();
    let _ = core::fmt::write(&mut text, format_args!("{fail}"));
    ensure!(text.starts_with("autopilot/src/testkit/tests.rs:"), "{}", text.as_str());
    ensure!(text.ends_with("failed `1 + 1 == 3`: left 2, right 3"), "{}", text.as_str());
    Ok(())
}

fn runner_prints_one_line_per_test() -> TestResult {
    let mut log = CaptureLog::default();
    let totals = runner::run(&[&[DEMO]], "all", Kinds::All, None, zero_clock, &mut log);
    ensure_eq!(totals, Totals { passed: 1, failed: 1 });
    let out = log.0.as_str();
    ensure!(out.starts_with("#test_start,0,demo/part,passes\n#test,0,demo/part,passes,logic,PASS,0,\n"), "{out}");
    ensure!(out.contains("#test,0,demo/part,fails,logic,FAIL,0,autopilot/src/testkit/tests.rs:"), "{out}");
    ensure!(out.contains(": left 2; right 3\n"), "commas in the message become ';': {out}");
    ensure!(out.ends_with("#tests_done,0,1,1\n"), "{out}");
    Ok(())
}

fn on_board_tests_run_only_with_a_board() -> TestResult {
    let mut log = CaptureLog::default();
    runner::run(&[&[DEMO]], "needs_board", Kinds::All, None, zero_clock, &mut log);
    ensure_eq!(log.0.as_str(), "#tests_done,0,0,0\n"); // no board: left out
    simulate(|_, _, _| false).run(|board| {
        let mut log = CaptureLog::default();
        let totals = runner::run(&[&[DEMO]], "needs_board", Kinds::All, Some(board), zero_clock, &mut log);
        ensure_eq!(totals, Totals { passed: 1, failed: 0 });
        ensure!(log.contains("needs_board,board,PASS"));
        Ok(())
    })
}

fn filter_and_kind_select_tests() -> TestResult {
    let count = |filter: &str, kinds: Kinds| runner::list(&[&[DEMO]], filter, kinds, Instant::ZERO, &mut NullLog);
    ensure_eq!(count("all", Kinds::All), 3);
    ensure_eq!(count("", Kinds::All), 3);
    ensure_eq!(count("demo/", Kinds::All), 3); // part of the folder name
    ensure_eq!(count("fail", Kinds::All), 1); // part of a test name
    ensure_eq!(count("nothing", Kinds::All), 0);
    ensure_eq!(count("all", Kinds::Logic), 2);
    ensure_eq!(count("all", Kinds::OnBoard), 1);
    ensure_eq!(Kinds::parse("board"), Kinds::OnBoard);
    ensure_eq!(Kinds::parse(""), Kinds::All);
    Ok(())
}
