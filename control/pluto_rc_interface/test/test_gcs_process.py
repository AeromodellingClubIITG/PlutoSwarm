"""Tests for the GCS detached process manager, log tailing, and session re-attach."""

import sys
import time

from pluto_rc_interface.gcs_process import (
    LogTail,
    ManagedProcess,
    find_live_session,
    new_run_dir,
    save_session,
)

CHILD = """
import signal, sys, time
def on_int(*_):
    print("child: landing on SIGINT", flush=True)
    sys.exit(3)
signal.signal(signal.SIGINT, on_int)
print("child: ready", flush=True)
sys.stdout.write("partial")
sys.stdout.flush()
time.sleep(0.3)
print(" line", flush=True)
time.sleep(60)
"""


def wait_for(predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return False


def test_detached_process_logs_interrupt_and_reattach(tmp_path):
    run_dir = new_run_dir(tmp_path)
    marker = "gcs_process_test_marker"
    proc = ManagedProcess("mission", run_dir, marker=marker)
    proc.start([sys.executable, "-c", CHILD, marker])
    tail = LogTail(proc.log_path)
    lines = []
    assert wait_for(lambda: lines.extend(tail.read_lines()) or "partial line" in lines), lines
    assert "child: ready" in lines

    # Another GUI finds the live session and adopts the process by pid + command-line marker.
    save_session(run_dir, {"mission": proc}, {"drone_ids": [0, 1]})
    session = find_live_session(tmp_path)
    assert session["live"] == ["mission"] and session["drone_ids"] == [0, 1]
    adopted = ManagedProcess("mission", run_dir, marker=marker)
    assert adopted.attach(session["processes"]["mission"]["pid"])
    assert not ManagedProcess("mission", run_dir, marker="something else").attach(proc.pid)

    # SIGINT goes to the whole process group; the child handles it (the mission lands on SIGINT).
    assert adopted.interrupt()
    assert wait_for(lambda: not proc.running())
    assert proc.returncode == 3
    assert wait_for(lambda: not adopted.running())
    assert wait_for(lambda: lines.extend(tail.read_lines()) or "child: landing on SIGINT" in lines)
    assert find_live_session(tmp_path) is None


def test_log_tail_handles_truncation(tmp_path):
    log = tmp_path / "x.log"
    log.write_text("a\nb\n")
    tail = LogTail(log)
    assert tail.read_lines() == ["a", "b"]
    log.write_text("c\n")   # replaced with a shorter file
    assert tail.read_lines() == ["c"]
    assert LogTail(log, from_start=False).read_lines() == []
