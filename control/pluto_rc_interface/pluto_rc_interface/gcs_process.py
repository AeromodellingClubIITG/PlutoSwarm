"""Detached process management for the Pluto GCS GUI (no Qt, no ROS).

The GUI starts the stack and the mission in their own session, writing to log files in a persistent run
directory. A GUI crash or exit therefore cannot kill them or break their stdout, and a restarted GUI can
re-attach to a run that is still active (see `find_live_session`).
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Sequence

SESSION_FILE = "session.json"


def run_root() -> Path:
    """Directory that holds one sub-directory per GCS run."""
    override = os.environ.get("PLUTO_GCS_RUN_ROOT")
    base = Path(override) if override else Path(os.environ.get("ROS_HOME", Path.home() / ".ros")) / "pluto_gcs" / "runs"
    return base


def new_run_dir(root: Optional[Path] = None) -> Path:
    root = root or run_root()
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    path = root / stamp
    suffix = 1
    while path.exists():
        path = root / f"{stamp}-{suffix}"
        suffix += 1
    path.mkdir(parents=True)
    return path


def _proc_state(pid: int) -> Optional[str]:
    """Single-letter state from /proc/<pid>/stat, or None if the process does not exist."""
    try:
        stat = Path(f"/proc/{pid}/stat").read_text()
    except OSError:
        return None
    return stat[stat.rfind(")") + 2:].split(" ", 1)[0]


def pid_alive(pid: int, marker: str = "") -> bool:
    """True if `pid` runs and is not a zombie; with `marker`, its command line must also contain it."""
    if pid <= 0:
        return False
    state = _proc_state(pid)
    if state is None:
        try:
            os.kill(pid, 0)   # non-Linux fallback
        except OSError:
            return False
        return True
    if state in ("Z", "X"):
        return False
    if marker:
        try:
            cmdline = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
        except OSError:
            return False
        return marker in cmdline
    return True


class ManagedProcess:
    """One detached child (a process group) whose output goes to `<run_dir>/<name>.log`."""

    def __init__(self, name: str, run_dir: Path, marker: str = ""):
        self.name = name
        self.run_dir = Path(run_dir)
        self.marker = marker               # command-line text that identifies the process on re-attach
        self.log_path = self.run_dir / f"{name}.log"
        self.pid = 0
        self.cmd: List[str] = []
        self.started_at = 0.0
        self._popen: Optional[subprocess.Popen] = None
        self._returncode: Optional[int] = None

    def start(self, cmd: Sequence[str], cwd: Optional[Path] = None, env: Optional[dict] = None) -> int:
        if self.running():
            raise RuntimeError(f"{self.name} is already running (pid {self.pid})")
        self.run_dir.mkdir(parents=True, exist_ok=True)
        full_env = dict(os.environ if env is None else env)
        full_env.setdefault("PYTHONUNBUFFERED", "1")
        full_env.setdefault("RCUTILS_COLORIZED_OUTPUT", "0")
        with open(self.log_path, "ab") as log:
            log.write(f"\n===== {datetime.now().isoformat(timespec='seconds')} $ {' '.join(cmd)}\n".encode())
            log.flush()
            self._popen = subprocess.Popen(
                list(cmd), cwd=str(cwd) if cwd else None, env=full_env, stdin=subprocess.DEVNULL,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.pid = self._popen.pid
        self.cmd = list(cmd)
        self.started_at = time.time()
        self._returncode = None
        return self.pid

    def attach(self, pid: int, cmd: Sequence[str] = (), started_at: float = 0.0) -> bool:
        """Adopt a process started by an earlier GUI. Its exit code is not available."""
        if not pid_alive(pid, self.marker):
            return False
        self._popen = None
        self.pid = int(pid)
        self.cmd = list(cmd)
        self.started_at = started_at
        self._returncode = None
        return True

    def running(self) -> bool:
        if self._popen is not None:
            code = self._popen.poll()
            if code is not None:
                self._returncode = code
                return False
            return True
        return pid_alive(self.pid, self.marker)

    @property
    def returncode(self) -> Optional[int]:
        self.running()
        return self._returncode

    def send_signal(self, sig: int) -> bool:
        """Signal the whole process group (ros2 launch / ros2 run and their children)."""
        if not self.running():
            return False
        try:
            os.killpg(self.pid, sig)   # start_new_session: pgid == pid
        except OSError:
            try:
                os.kill(self.pid, sig)
            except OSError:
                return False
        return True

    def interrupt(self) -> bool:
        return self.send_signal(signal.SIGINT)

    def kill(self) -> bool:
        return self.send_signal(signal.SIGKILL)

    def to_json(self) -> dict:
        return {"pid": self.pid, "cmd": self.cmd, "started_at": self.started_at, "marker": self.marker}


class LogTail:
    """Reads lines appended to a log file since the previous call (handles partial lines)."""

    def __init__(self, path: Path, from_start: bool = True, max_backlog: int = 256 * 1024):
        self.path = Path(path)
        self._offset = 0
        self._partial = b""
        if not from_start and self.path.is_file():
            self._offset = self.path.stat().st_size
        elif self.path.is_file():
            self._offset = max(0, self.path.stat().st_size - max_backlog)

    def read_lines(self, limit_bytes: int = 512 * 1024) -> List[str]:
        try:
            size = self.path.stat().st_size
        except OSError:
            return []
        if size < self._offset:   # truncated or replaced
            self._offset, self._partial = 0, b""
        if size == self._offset:
            return []
        with open(self.path, "rb") as f:
            f.seek(self._offset)
            data = f.read(min(limit_bytes, size - self._offset))
        self._offset += len(data)
        data = self._partial + data
        lines = data.split(b"\n")
        self._partial = lines.pop()
        return [line.decode("utf-8", errors="replace").rstrip("\r") for line in lines]


def save_session(run_dir: Path, processes: Dict[str, ManagedProcess], extra: Optional[dict] = None) -> None:
    data = {"run_dir": str(run_dir), "saved_at": time.time(),
            "processes": {name: p.to_json() for name, p in processes.items() if p.pid > 0}}
    if extra:
        data.update(extra)
    tmp = Path(run_dir) / (SESSION_FILE + ".tmp")
    tmp.write_text(json.dumps(data, indent=2))
    tmp.replace(Path(run_dir) / SESSION_FILE)


def load_session(run_dir: Path) -> Optional[dict]:
    try:
        data = json.loads((Path(run_dir) / SESSION_FILE).read_text())
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def find_live_session(root: Optional[Path] = None) -> Optional[dict]:
    """Newest run whose stack or mission is still running, with `live` = names of the running processes."""
    root = root or run_root()
    if not root.is_dir():
        return None
    for run_dir in sorted((p for p in root.iterdir() if p.is_dir()), reverse=True):
        session = load_session(run_dir)
        if not session:
            continue
        live = [name for name, info in session.get("processes", {}).items()
                if pid_alive(int(info.get("pid", 0)), info.get("marker", ""))]
        if live:
            session["live"] = live
            session["run_dir"] = str(run_dir)
            return session
    return None
