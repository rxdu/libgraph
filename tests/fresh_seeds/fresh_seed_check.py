#!/usr/bin/env python3
"""Repeats the random tests of utests on inputs that no run before had.

A test of utests draws its random inputs from a fixed seed, so every run of
the suite looks at the same ones. This check runs those tests again and again
with the environment variable LIBGRAPH_TEST_SEED set to one number after the
other. A test that takes its seed from tests/support/test_seed.hpp then draws
new inputs; the oracle it compares with stays the same.

The first round runs every test of the program and notes which of them took
the seed. The rounds after it run only those.

Usage, with utests built:

    python3 tests/fresh_seeds/fresh_seed_check.py --program build/bin/utests
    python3 tests/fresh_seeds/fresh_seed_check.py --program build/bin/utests \\
        --minutes 20 --first-seed 1000 --jobs 4

A round that fails is reported with the command that repeats it, and no round
starts after five have failed. Exit status:
0 when every round passed, 1 when one failed, 2 when the check could not run:
the program is missing, or no test took the seed.
"""

import argparse
import concurrent.futures
import json
import os
import subprocess
import sys
import tempfile
import time

VARIABLE = "LIBGRAPH_TEST_SEED"
# A round that takes longer counts as failed: a search may loop for ever
ROUND_LIMIT_S = 900
# No round starts after this many have failed: more of them add no news
ENOUGH_FAILURES = 5


def run_round(program, seed, arguments):
    """Runs the program once with this seed. Returns (passed, output)."""
    environment = dict(os.environ, **{VARIABLE: str(seed)})
    try:
        done = subprocess.run(
            [program, "--gtest_brief=1"] + arguments, env=environment,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            universal_newlines=True, errors="replace", timeout=ROUND_LIMIT_S)
    except subprocess.TimeoutExpired as expired:
        output = expired.stdout or ""
        if isinstance(output, bytes):
            output = output.decode(errors="replace")
        return False, output + "\nstopped after %d s" % ROUND_LIMIT_S
    return done.returncode == 0, "%s\nexit status %d" % (done.stdout,
                                                         done.returncode)


def tests_that_took_the_seed(report):
    """Returns the full names of the tests that recorded the property."""
    with open(report) as file:
        suites = json.load(file)["testsuites"]
    return ["%s.%s" % (suite["name"], test["name"])
            for suite in suites for test in suite["testsuite"]
            if "takes_run_seed" in test]


def report_failure(program, seed, output):
    lines = output.strip().splitlines()
    print("\nFAILED with seed %d" % seed)
    print("\n".join("    " + line for line in lines[:60]))
    if len(lines) > 60:
        print("    ... %d more lines" % (len(lines) - 60))
    print("repeat it with:\n    %s=%d %s" % (VARIABLE, seed, program),
          flush=True)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--program", required=True, help="path of utests")
    parser.add_argument("--minutes", type=float, default=1.0,
                        help="start no round after this time (default 1)")
    parser.add_argument("--first-seed", type=int, default=None,
                        help="seed of the first round; each round adds 1 "
                             "(default: made from the clock)")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1,
                        help="rounds to run side by side (default: one for "
                             "each processor)")
    options = parser.parse_args()
    if not os.path.isfile(options.program):
        print("no such program: %s" % options.program)
        return 2
    program = os.path.abspath(options.program)
    first = options.first_seed
    if first is None:
        first = time.time_ns() // 1000
    if first < 1 or options.jobs < 1 or options.minutes <= 0:
        print("--first-seed, --jobs and --minutes must be above 0")
        return 2

    end = time.monotonic() + 60 * options.minutes
    failed = []
    with tempfile.TemporaryDirectory() as folder:
        report = os.path.join(folder, "report.json")
        passed, output = run_round(program, first,
                                   ["--gtest_output=json:" + report])
        if not passed:
            report_failure(options.program, first, output)
            failed.append(first)
        names = tests_that_took_the_seed(report) if os.path.isfile(report) else []
    if not names:
        print("\nno test took the seed: nothing was checked")
        return 1 if failed else 2
    print("%d tests take the seed; first seed %d" % (len(names), first),
          flush=True)

    arguments = ["--gtest_filter=" + ":".join(names)]
    seed = first + 1
    with concurrent.futures.ThreadPoolExecutor(options.jobs) as pool:
        running = {}
        while True:
            while (len(running) < options.jobs and time.monotonic() < end
                   and len(failed) < ENOUGH_FAILURES):
                running[pool.submit(run_round, program, seed, arguments)] = seed
                seed += 1
            if not running:
                break
            done, _ = concurrent.futures.wait(
                running, return_when=concurrent.futures.FIRST_COMPLETED)
            for round_ in done:
                its_seed = running.pop(round_)
                passed, output = round_.result()
                if not passed:
                    report_failure(options.program, its_seed, output)
                    failed.append(its_seed)

    print("\n%d rounds, seeds %d to %d: %s"
          % (seed - first, first, seed - 1,
             "%d failed: %s" % (len(failed), sorted(failed)) if failed
             else "all passed"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
