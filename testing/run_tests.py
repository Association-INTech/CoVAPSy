#!/usr/bin/env python3
"""Run the CoVAPSy test suites with live, judge-style output.

Usage (from anywhere in the repo):
    python testing/run_tests.py                 # every suite
    python testing/run_tests.py sim             # only src/simulation/tests
    python testing/run_tests.py hl              # only src/high_level/tests
    python testing/run_tests.py sim -k onnx     # anything after the suite name goes to pytest
    python testing/run_tests.py -v              # full tracebacks under failed tests

Exit code is 0 only if every selected suite is accepted (xfail does not count as a failure).
Only the standard library is used here: each suite runs in its own uv environment.
"""

import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HERE = Path(__file__).resolve().parent

# name -> (aliases, working dir, uv command that provides pytest in that suite's environment)
SUITES = {
    "simulation": (("sim", "simulation"), ROOT / "src/simulation", ["uv", "run", "--group", "dev", "pytest"]),
    "high_level": (("hl", "high_level", "high-level"), ROOT / "src/high_level", ["uv", "run", "--with", "pytest", "pytest"]),
}

COLOR = sys.stdout.isatty() and not os.environ.get("NO_COLOR")


def c(code: str, text: str) -> str:
    return f"\033[{code}m{text}\033[0m" if COLOR else text


def main(argv: list[str]) -> int:
    verbose = "-v" in argv
    argv = [a for a in argv if a != "-v"]

    selected = list(SUITES)
    if argv and not argv[0].startswith("-"):
        wanted = argv.pop(0)
        selected = [n for n, (aliases, *_ ) in SUITES.items() if wanted in aliases]
        if not selected:
            print(f"unknown suite {wanted!r}; choose from: " + ", ".join(a[0] for a, *_ in SUITES.values()))
            return 2

    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(HERE), env.get("PYTHONPATH")]))
    if verbose:
        env["JUDGE_VERBOSE"] = "1"
    if COLOR:
        env.setdefault("FORCE_COLOR", "1")

    results = {}
    for name in selected:
        _, cwd, cmd = SUITES[name]
        print(c("1;36", f"\n━━━ {name} ━━━") + c("90", f"  ({cwd.relative_to(ROOT)}/tests)"), flush=True)
        full = cmd + ["-p", "judge_plugin", "-p", "no:cacheprovider", "-q", "tests", *argv]
        results[name] = subprocess.run(full, cwd=cwd, env=env).returncode

    # pytest exit codes: 0 ok, 1 tests failed, 2 interrupted, 3 internal error, 4 usage, 5 no tests
    print(c("1", "\n━━━ verdict ━━━"))
    for name, code in results.items():
        if code == 0:
            print(f"  {c('32', '✓')} {name:<12} {c('32', 'Accepted')}")
        elif code == 5:
            print(f"  {c('33', '-')} {name:<12} {c('33', 'no tests selected')}")
        else:
            print(f"  {c('31', '✗')} {name:<12} {c('31', 'Rejected')}" + c("90", f"  (pytest exit {code})"))
    return 0 if all(code in (0, 5) for code in results.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
