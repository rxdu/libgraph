#!/usr/bin/env python3
"""Compiles the complete C++ code blocks in the documentation.

A block is complete when it includes a library header
(`#include "graph/...`). Each complete block in README.md and under docs/
must compile against the headers in include/. A block without such an
include is a fragment; it is counted and not compiled.

A page claims a program's output with a line that starts with
`**Expected Output` and a fenced block after it. The claim belongs to the
last complete block before it. That program is built and run, and what it
prints must equal the claim; with `**Expected Output (excerpt)` it must
begin with the claim. Spaces at the end of a line are not compared.

Usage:
    check_doc_snippets.py [--compiler g++] [--std c++11] [--list]

Exit status: 0 if every complete block compiles and every claimed output
is what its program prints, 1 otherwise.
"""

import argparse
import glob
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))

# Generated pages; decision records, which show code as it was; and the
# application sketches, which say at their top that they use types and
# functions they do not define
EXCLUDED = ("docs/doxygen/html/", "docs/adr/", "docs/guides/examples.md")

BLOCK = re.compile(r"^(```|~~~)cpp\n(.*?)^\1", re.S | re.M)
COMPLETE = re.compile(r'#include\s+["<]graph/')
CLAIM = re.compile(r"^\*\*Expected Output( \(excerpt\))?[^\n]*\n+(```|~~~)\n(.*?)^\2",
                   re.S | re.M)
RUN_SECONDS = 30


def doc_files():
    files = [os.path.join(ROOT, "README.md")]
    files += sorted(glob.glob(os.path.join(ROOT, "docs", "**", "*.md"),
                              recursive=True))
    result = []
    for path in files:
        rel = os.path.relpath(path, ROOT).replace(os.sep, "/")
        if not rel.startswith(EXCLUDED):
            result.append((rel, path))
    return result


def blocks(path):
    """Yields (line number of the opening fence, code, claim) for each C++
    block. `claim` is None, or (expected output, is an excerpt) when the page
    claims the output of this block."""
    with open(path, encoding="utf-8") as f:
        text = f.read()
    found = [(m.start(), m.group(2)) for m in BLOCK.finditer(text)]
    complete = [start for start, code in found if COMPLETE.search(code)]
    claims = {}
    for match in CLAIM.finditer(text):
        before = [start for start in complete if start < match.start()]
        if before:
            claims[before[-1]] = (match.group(3), match.group(1) is not None)
    for start, code in found:
        yield text.count("\n", 0, start) + 1, code, claims.get(start)


def lines_of(output):
    lines = [line.rstrip() for line in output.splitlines()]
    while lines and not lines[-1]:
        lines.pop()
    return lines


def output_error(compiler, std, source, work, claim):
    """Builds and runs the program in `source`. Returns None when what it
    prints agrees with `claim`, or a list of lines that say how it differs."""
    expected, excerpt = claim
    program = os.path.join(work, "program")
    built = subprocess.run(
        [compiler, "-std=" + std, "-I" + os.path.join(ROOT, "include"),
         source, "-o", program, "-pthread"],
        capture_output=True, text=True)
    if built.returncode != 0:
        return ["the program does not link"]
    try:
        ran = subprocess.run([program], capture_output=True, text=True,
                             timeout=RUN_SECONDS)
    except subprocess.TimeoutExpired:
        return ["the program did not end within %d seconds" % RUN_SECONDS]
    if ran.returncode != 0:
        return ["the program ended with status %d" % ran.returncode]
    want, got = lines_of(expected), lines_of(ran.stdout)
    if excerpt:
        got = got[:len(want)]
    for number, (w, g) in enumerate(zip(want, got), 1):
        if w != g:
            return ["output line %d" % number, "  page:    " + w,
                    "  program: " + g]
    if len(want) != len(got):
        return ["the page claims %d lines and the program prints %d"
                % (len(want), len(got))]
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--compiler", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--std", default="c++11")
    parser.add_argument("--list", action="store_true",
                        help="print every complete block and its result")
    args = parser.parse_args()

    complete = fragments = outputs = 0
    failures = []
    with tempfile.TemporaryDirectory(prefix="libgraph-docs-") as work:
        source = os.path.join(work, "block.cpp")
        for rel, path in doc_files():
            for line, code, claim in blocks(path):
                if not COMPLETE.search(code):
                    fragments += 1
                    continue
                complete += 1
                with open(source, "w", encoding="utf-8") as f:
                    f.write(code)
                result = subprocess.run(
                    [args.compiler, "-std=" + args.std, "-fsyntax-only",
                     "-I" + os.path.join(ROOT, "include"), source],
                    capture_output=True, text=True)
                ok = result.returncode == 0
                if args.list:
                    print("%s  %s:%d" % ("ok  " if ok else "FAIL", rel, line))
                if not ok:
                    errors = [l for l in result.stderr.splitlines()
                              if "error" in l][:3]
                    failures.append((rel, line, "the code block does not "
                                     "compile", errors))
                elif claim is not None:
                    outputs += 1
                    difference = output_error(args.compiler, args.std, source,
                                              work, claim)
                    if args.list:
                        print("%s  %s:%d  output" % (
                            "ok  " if difference is None else "FAIL", rel,
                            line))
                    if difference is not None:
                        failures.append((rel, line, "the program does not "
                                         "print what the page claims",
                                         difference))

    for rel, line, what, details in failures:
        print("%s:%d: %s" % (rel, line, what))
        for detail in details:
            print("    " + detail.replace(source + ":", "line "))
    print("%d complete blocks, %d outputs compared, %d failures; "
          "%d fragments not compiled"
          % (complete, outputs, len(failures), fragments))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
