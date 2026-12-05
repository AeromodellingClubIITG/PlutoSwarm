"""In-memory samples and phase timings for one GCS mission (input to the trajectory plot and flight report)."""

from dataclasses import dataclass, field
from itertools import pairwise
import math
import time
from typing import Literal, Mapping, Optional, Sequence


@dataclass
class DroneTrace:
    pose: list[tuple[float, float, float, float]]
    target: list[tuple[float, float, float, float]]
    camera: list[tuple[float, float, float, float]] = field(default_factory=list)   # raw ArUco pose
    state: list[tuple[float, dict]] = field(default_factory=list)                   # DroneState fields


class MissionRecording:
    def __init__(self, drone_ids: Sequence[int], kinds: Optional[Mapping[int, str]] = None):
        self.started_at = time.monotonic()
        self.started_wall = time.time()
        self.traces = {drone_id: DroneTrace([], []) for drone_id in drone_ids}
        self.kinds = {drone_id: (kinds or {}).get(drone_id, "unknown") for drone_id in drone_ids}
        self.safety: list[tuple[float, dict]] = []
        self._phase_starts = [(0.0, "preflight")]
        self.duration = 0.0

    def record(self, drone_id: int, stream: Literal["pose", "target", "camera"],
               xyz: tuple[float, float, float], received_at: float) -> None:
        trace = self.traces.get(drone_id)
        if trace is not None and all(math.isfinite(value) for value in xyz):
            samples = {"pose": trace.pose, "target": trace.target, "camera": trace.camera}[stream]
            samples.append((received_at - self.started_at, *xyz))

    def record_state(self, drone_id: int, values: dict, received_at: float) -> None:
        trace = self.traces.get(drone_id)
        if trace is not None:
            trace.state.append((received_at - self.started_at, values))

    def record_safety(self, values: dict, received_at: float) -> None:
        self.safety.append((received_at - self.started_at, values))

    def record_phase(self, phase: str, received_at: float) -> None:
        if phase not in ("", "idle", "done", "abort") and phase != self._phase_starts[-1][1]:
            self._phase_starts.append((received_at - self.started_at, phase))

    def finish(self) -> None:
        self.duration = time.monotonic() - self.started_at

    def phase_regions(self) -> list[tuple[str, float, float]]:
        return [
            (phase, start, end)
            for (start, phase), (end, _) in pairwise([*self._phase_starts, (self.duration, "")])
            if end > start
        ]

    def has_samples(self) -> bool:
        return any(trace.pose or trace.target for trace in self.traces.values())
