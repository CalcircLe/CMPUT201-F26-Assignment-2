#!/usr/bin/env python3
"""Compile and check the current branch: python3 check.py ms|fs|bonus [--valgrind]."""

import argparse
import difflib
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


SUITES = {
    "ms": "Milestone Test Cases",
    "fs": "Final Submission Test Cases",
    "bonus": "Extension Test Cases",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", choices=SUITES)
    parser.add_argument("--valgrind", action="store_true",
                        help="also require zero memory errors and no live allocations")
    args = parser.parse_args()
    for tool in (["gcc", "valgrind"] if args.valgrind else ["gcc"]):
        if shutil.which(tool) is None:
            parser.error(f"required tool not found: {tool}")

    root = Path(__file__).resolve().parent
    cases = sorted((root / "Testcases" / SUITES[args.suite]).glob("*-input.txt"))
    if not cases:
        parser.error("no input test cases found")

    with tempfile.TemporaryDirectory(prefix="assignment02-check-") as temp:
        executable = str(Path(temp) / "assg")
        build = subprocess.run(
            ["gcc", "-std=c99", "-g", "-Wall", "-Wextra", "-Werror", "-pedantic",
             str(root / "src" / "assg.c"), "-o", executable],
            capture_output=True, text=True,
        )
        if build.returncode:
            print(build.stdout + build.stderr, end="", file=sys.stderr)
            return 1

        command = [executable]
        if args.valgrind:
            command = ["valgrind", "--leak-check=full", "--show-leak-kinds=all",
                       "--errors-for-leak-kinds=all", "--error-exitcode=99"] + command
        passed = 0
        for input_path in cases:
            expected_path = input_path.with_name(
                input_path.name.replace("-input.txt", "-output.txt"))
            try:
                expected = expected_path.read_text().rstrip("\n")
                result = subprocess.run(command, input=input_path.read_text(),
                                        capture_output=True, text=True, timeout=120)
            except (OSError, subprocess.TimeoutExpired) as error:
                print(f"FAIL {input_path.name}: {error}")
                continue

            # Supplied fixtures have inconsistent final blank lines. All other
            # whitespace, coordinate formatting, and output order must match.
            actual = result.stdout.rstrip("\n")
            memory_ok = not args.valgrind or re.search(
                r"in use at exit:\s*0 bytes in 0 blocks", result.stderr) is not None
            if result.returncode == 0 and actual == expected and memory_ok:
                passed += 1
                print(f"PASS {input_path.name}" + (" (Valgrind clean)" if args.valgrind else ""))
                continue

            print(f"FAIL {input_path.name} (exit {result.returncode})")
            if actual != expected:
                print("".join(difflib.unified_diff(
                    (expected + "\n").splitlines(keepends=True),
                    (actual + "\n").splitlines(keepends=True),
                    fromfile=expected_path.name, tofile="actual output")), end="")
            if result.stderr:
                print(result.stderr, end="" if result.stderr.endswith("\n") else "\n")
            if not memory_ok:
                print("Valgrind did not report zero live allocations at exit.")

        print(f"{passed}/{len(cases)} tests passed")
        return 0 if passed == len(cases) else 1


if __name__ == "__main__":
    sys.exit(main())
