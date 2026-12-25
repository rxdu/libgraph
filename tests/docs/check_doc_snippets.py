#!/usr/bin/env python3
"""Compiles the complete C++ code blocks in the documentation.

A block is complete when it includes a library header
(`#include "graph/...`). Each complete block in README.md and under docs/
must compile against the headers in include/. A block without such an
include is a fragment; it is counted and not compiled.

Usage:
    check_doc_snippets.py [--compiler g++] [--std c++11] [--list]

Exit status: 0 if every complete block compiles, 1 otherwise.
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
    """Yields (line number of the opening fence, code) for each C++ block."""
    with open(path, encoding="utf-8") as f:
        text = f.read()
    for match in BLOCK.finditer(text):
        yield text.count("\n", 0, match.start()) + 1, match.group(2)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--compiler", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--std", default="c++11")
    parser.add_argument("--list", action="store_true",
                        help="print every complete block and its result")
    args = parser.parse_args()

    complete = fragments = 0
    failures = []
    with tempfile.TemporaryDirectory(prefix="libgraph-docs-") as work:
        source = os.path.join(work, "block.cpp")
        for rel, path in doc_files():
            for line, code in blocks(path):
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
                    failures.append((rel, line, errors))

    for rel, line, errors in failures:
        print("%s:%d: the code block does not compile" % (rel, line))
        for error in errors:
            print("    " + error.replace(source + ":", "line "))
    print("%d complete blocks, %d failed; %d fragments not compiled"
          % (complete, len(failures), fragments))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
