"""pytest plugin: judge-style live output (one verdict line per test, as it finishes).

Loaded by testing/run_tests.py with `-p judge_plugin`. It replaces pytest's own
terminal output, so it also reports collection errors and the final verdict itself.

Env vars:
  JUDGE_VERBOSE=1   print the full traceback under each failed test
  NO_COLOR=1        disable colours (also off automatically when not a terminal)
"""

import os
import sys
import time

import pytest

_COLOR = sys.stdout.isatty() and not os.environ.get("NO_COLOR")
_VERBOSE = os.environ.get("JUDGE_VERBOSE") == "1"


def _c(code: str, text: str) -> str:
    return f"\033[{code}m{text}\033[0m" if _COLOR else text


GREEN, RED, YELLOW, GREY, BOLD, CYAN = "32", "31", "33", "90", "1", "36"

# verdict -> (symbol, colour, label)
VERDICTS = {
    "passed": ("✓", GREEN, "OK"),
    "failed": ("✗", RED, "WA"),       # wrong answer: an assertion failed
    "error": ("!", RED, "RE"),        # runtime error in setup/teardown or collection
    "xfailed": ("~", YELLOW, "XF"),   # expected failure (marked xfail)
    "xpassed": ("?", YELLOW, "XP"),   # marked xfail but passed: remove the mark?
    "skipped": ("-", GREY, "SK"),
}


class Judge:
    def __init__(self, config):
        self.config = config
        self.counts = {k: 0 for k in VERDICTS}
        self.total = 0
        self.done = 0
        self.t0 = time.perf_counter()
        self.first_failure = None

    # -- helpers ------------------------------------------------------------
    def _line(self, verdict: str, nodeid: str, duration: float | None, detail: str | None):
        self.counts[verdict] += 1
        self.done += 1
        sym, col, label = VERDICTS[verdict]
        width = len(str(max(self.total, 1)))
        idx = _c(GREY, f"[{self.done:>{width}}/{self.total}]")
        dur = _c(GREY, f"{duration * 1000:8.0f} ms") if duration is not None else " " * 11
        name = nodeid.split("::", 1)[-1] if "::" in nodeid else nodeid
        file = nodeid.split("::", 1)[0].rsplit("/", 1)[-1]
        test = f"{file}::{name}"
        print(f" {_c(col, sym)} {_c(col + ';' + BOLD, label)} {idx} {test:<80} {dur}", flush=True)
        if detail:
            for ln in detail.rstrip().splitlines():
                print(_c(RED if verdict in ("failed", "error") else GREY, f"        │ {ln}"), flush=True)
        if verdict in ("failed", "error") and self.first_failure is None:
            self.first_failure = (self.done, nodeid)

    @staticmethod
    def _detail(report) -> str:
        if _VERBOSE:
            return report.longreprtext
        crash = getattr(report.longrepr, "reprcrash", None)
        msg = crash.message if crash else str(report.longrepr).strip().splitlines()[-1]
        lines = msg.splitlines()
        short = "\n".join(lines[:3]) + ("\n…" if len(lines) > 3 else "")
        where = f"{crash.path.rsplit('/', 1)[-1]}:{crash.lineno}" if crash else ""
        return f"{short}\n@ {where}" if where else short

    # -- hooks --------------------------------------------------------------
    @pytest.hookimpl
    def pytest_collectreport(self, report):
        if report.failed:
            self.total += 1
            self._line("error", report.nodeid or "<collection>", None, self._detail(report))

    @pytest.hookimpl
    def pytest_collection_finish(self, session):
        self.total += len(session.items)
        print(_c(GREY, f"   running {len(session.items)} test(s)\n"), flush=True)

    @pytest.hookimpl
    def pytest_runtest_logreport(self, report):
        xfail = hasattr(report, "wasxfail")
        if report.when == "call":
            if xfail:
                v = "xfailed" if report.skipped else "xpassed"
            else:
                v = report.outcome  # passed / failed / skipped
            self._line(v, report.nodeid, report.duration, self._detail(report) if report.failed else None)
        elif report.when == "setup" and not report.passed:
            if report.skipped:
                v = "xfailed" if xfail else "skipped"
                self._line(v, report.nodeid, None, None)
            else:
                self._line("error", report.nodeid, None, self._detail(report))
        elif report.when == "teardown" and report.failed:
            # the test already has a line; count teardown crashes as an extra error line
            self.total += 1
            self._line("error", report.nodeid + " (teardown)", None, self._detail(report))

    @pytest.hookimpl
    def pytest_sessionfinish(self, session, exitstatus):
        n = self.counts
        bad = n["failed"] + n["error"]
        ok = n["passed"]
        graded = ok + bad
        elapsed = time.perf_counter() - self.t0
        print()
        if graded == 0:
            print(_c(YELLOW + ";" + BOLD, "   No tests ran"))
        elif bad == 0:
            print(_c(GREEN + ";" + BOLD, f"   ✓ Accepted   {ok}/{graded} passed") + _c(GREY, f"   in {elapsed:.1f}s"))
        else:
            i, nodeid = self.first_failure
            print(_c(RED + ";" + BOLD, f"   ✗ Rejected   {ok}/{graded} passed, first failure on test {i}")
                  + _c(GREY, f"   in {elapsed:.1f}s"))
            print(_c(GREY, f"     rerun it: -k \"{nodeid.split('::')[-1].split('[')[0]}\"   (add -v for the traceback)"))
        extras = [f"{n[k]} {k}" for k in ("xfailed", "xpassed", "skipped") if n[k]]
        if extras:
            print(_c(GREY, "     also: " + ", ".join(extras)))


@pytest.hookimpl(trylast=True)
def pytest_configure(config):
    # Replace pytest's own progress output with ours.
    tr = config.pluginmanager.get_plugin("terminalreporter")
    if tr is not None:
        config.pluginmanager.unregister(tr)
    config.pluginmanager.register(Judge(config), "judge")
