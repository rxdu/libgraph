#!/usr/bin/env python3
"""Checks that uses of the library that must not compile do not compile.

cases.cpp holds one use for each number. A case is announced by a line

    //! CASE <n>: <what must not compile>

and holds one line that ends with the comment `// MUST FAIL`. The check
compiles the file once for each case, with -DCASE=<n> and -fsyntax-only.
A case passes when the compiler fails and its messages name the marked
line, as the place of the error or as the place the failing template was
used from. A case may add `//! EXPECT: <text>`; the messages must then hold
that text, which is for the message of a static_assert of the library.
A case may add `//! UNTIL: c++14`: it must not compile as that standard or
an earlier one, and must compile as a later one.

CASE 0 is the control. It holds the same objects used in ways that are
allowed, and must compile: a file that fails for another reason, such as a
missing header, would otherwise pass every case.

Usage:
    check_compile_fail.py [--compiler g++] [--std c++11] [--list]

Exit status: 0 if the control compiles and every case fails at its marked
line, 1 otherwise.
"""

import argparse
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SOURCE = os.path.join(HERE, "cases.cpp")

CASE = re.compile(r"^//! CASE (\d+): (.*)$")
EXPECT = re.compile(r"^//! EXPECT: (.*)$")
UNTIL = re.compile(r"^//! UNTIL: c\+\+(\d+)$")
STD = re.compile(r"^(?:c|gnu)\+\+(\w+)$")
# The order of the standards, by the names a compiler takes for each
STANDARDS = [("98", "03"), ("11", "0x"), ("14", "1y"), ("17", "1z"),
             ("20", "2a"), ("23", "2b"), ("26", "2c")]


def rank_of(name):
    """Returns the place of a standard in STANDARDS, or None."""
    for rank, names in enumerate(STANDARDS):
        if name in names:
            return rank
    return None
MARK = "// MUST FAIL"


def read_cases():
    """Returns {number: dict(what, line, expect, until)} for each case."""
    cases = {}
    current = None
    with open(SOURCE) as source:
        for number, text in enumerate(source, start=1):
            text = text.rstrip("\n")
            found = CASE.match(text)
            if found:
                current = int(found.group(1))
                if current in cases:
                    sys.exit("cases.cpp: case %d is announced twice" % current)
                cases[current] = dict(what=found.group(2), line=None,
                                      expect=None, until=None)
                continue
            found = UNTIL.match(text)
            if found and current is not None:
                cases[current]["until"] = rank_of(found.group(1))
                if cases[current]["until"] is None:
                    sys.exit("cases.cpp: case %d names an unknown standard"
                             % current)
            found = EXPECT.match(text)
            if found and current is not None:
                cases[current]["expect"] = found.group(1)
            if text.endswith(MARK) and current is not None:
                if cases[current]["line"] is not None:
                    sys.exit("cases.cpp: case %d marks two lines" % current)
                cases[current]["line"] = number
    for number, case in cases.items():
        if number != 0 and case["line"] is None:
            sys.exit("cases.cpp: case %d marks no line" % number)
    if 0 not in cases:
        sys.exit("cases.cpp: there is no control, CASE 0")
    return cases


def compile_case(compiler, std, number):
    return subprocess.run(
        [compiler, "-std=" + std, "-fsyntax-only",
         "-I" + os.path.join(ROOT, "include"), "-DCASE=%d" % number, SOURCE],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        universal_newlines=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--compiler", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--std", default="c++11")
    parser.add_argument("--list", action="store_true",
                        help="show the cases and compile nothing")
    args = parser.parse_args()

    cases = read_cases()
    standard = STD.match(args.std)
    year = rank_of(standard.group(1)) if standard else None
    if year is None:
        sys.exit("--std %s: expected c++NN or gnu++NN, from c++98 on"
                 % args.std)
    if args.list:
        for number in sorted(cases):
            print("%2d  %s" % (number, cases[number]["what"]))
        return 0

    failures = 0
    control = compile_case(args.compiler, args.std, 0)
    if control.returncode != 0:
        print("FAIL  the control, case 0, does not compile:")
        print(control.stdout)
        failures += 1

    must_compile = 0
    for number in sorted(cases):
        if number == 0:
            continue
        case = cases[number]
        result = compile_case(args.compiler, args.std, number)
        place = "cases.cpp:%d:" % case["line"]
        problem = None
        if case["until"] is not None and year > case["until"]:
            must_compile += 1
            if result.returncode != 0:
                problem = "it must compile as %s and does not" % args.std
        elif result.returncode == 0:
            problem = "it compiles"
        elif place not in result.stdout:
            problem = "the compiler failed, but not at line %d" % case["line"]
        elif case["expect"] and case["expect"] not in result.stdout:
            problem = "the messages do not hold: " + case["expect"]
        if problem:
            failures += 1
            print("FAIL  case %d (%s): %s" % (number, case["what"], problem))
            if result.stdout:
                print(result.stdout)

    print("%d cases, of which %d must compile as %s; %d failures"
          % (len(cases) - 1, must_compile, args.std, failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
