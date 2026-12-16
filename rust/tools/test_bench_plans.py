"""Checks the bench tool without a board: the plans, and what --auto leaves out.

Run from tools/:  python -m unittest test_bench_plans
"""
import argparse
import unittest

import bench
import benchlib
from bench_plans import PLANS


def auto_phases(plan):
    """(phases that run, phases that are skipped) with --auto: a prompt skips the phase after it."""
    run, skipped, skip = [], [], False
    for step in plan.steps:
        if step[0] == "prompt":
            skip = True
        elif step[0] == "phase":
            (skipped if skip else run).append(step[1])
            skip = False
    return run, skipped


class Plans(unittest.TestCase):
    def test_checks_name_real_phases(self):
        for name, plan in PLANS.items():
            checker = benchlib.Checker(benchlib.Session.parse([]))
            plan.checks(checker)
            phases = {s[1] for s in plan.steps if s[0] == "phase"} | {"setup", "end"}
            self.assertLessEqual({r.phase for r in checker.results}, phases, name)

    def test_auto_still_records_something(self):
        for name, plan in PLANS.items():
            if not plan.needs_person:
                self.assertTrue(auto_phases(plan)[0], f"{name} records nothing with --auto")

    def test_auto_leaves_out_checks_of_skipped_phases(self):
        for name, plan in PLANS.items():
            skipped = auto_phases(plan)[1]
            checker = benchlib.Checker(benchlib.Session.parse([]), skipped)
            plan.checks(checker)
            self.assertFalse({r.phase for r in checker.results} & set(skipped), name)

    def test_moving_the_outputs_needs_a_person(self):
        self.assertTrue(PLANS["pwm"].needs_person)
        with self.assertRaises(SystemExit):
            bench.run_plan("pwm", argparse.Namespace(auto=True, no_upload=True, port=None, no_plot=True))

    def test_no_checks_is_not_a_pass(self):
        self.assertFalse(benchlib.Checker(benchlib.Session.parse([])).passed)


if __name__ == "__main__":
    unittest.main()
