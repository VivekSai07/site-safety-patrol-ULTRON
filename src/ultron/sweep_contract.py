"""Finite simulation capture geometry; none of these limits are hardware limits."""

import math
import time
from dataclasses import asdict, dataclass


class SweepStopped(RuntimeError):
    """The evidence sweep stopped: deadline, frame or recovery budget spent, or a repeated station."""

    pass


@dataclass(frozen=True)
class SweepConfig:
    """Simulation capture geometry and budgets of the evidence sweep (not hardware limits)."""

    radius: float = 2.2
    pitch_limit_deg: float = 35.0
    pitch_step_deg: float = 3.0
    pitch_interval_s: float = 0.1
    max_pitch_stations: int = 6
    burst: int = 5
    max_frames: int = 300
    deadline_s: float = 600.0
    settle_s: float = 0.8
    io_timeout_s: float = 10.0
    selection_budget_s: float = 1.0
    package_budget_s: float = 10.0
    overlap: float = 0.2
    max_recovery: int = 1

    def __post_init__(self):
        for name in (
            "radius",
            "pitch_limit_deg",
            "pitch_step_deg",
            "pitch_interval_s",
            "deadline_s",
            "settle_s",
            "io_timeout_s",
            "selection_budget_s",
            "package_budget_s",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        for name in ("burst", "max_frames", "max_pitch_stations", "max_recovery"):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, int)
                or value < (0 if name == "max_recovery" else 1)
            ):
                raise ValueError(f"Invalid {name}")
        if (
            self.radius < 2.2
            or self.pitch_limit_deg > 35
            or self.pitch_step_deg > 3
            or self.pitch_interval_s < 0.1
            or self.burst > 5
            or self.max_pitch_stations > 6
            or self.max_recovery > 1
            or self.max_frames > 300
            or not 0 <= self.overlap < 0.8
        ):
            raise ValueError("Configuration exceeds the finite simulation envelope")

    def to_json(self):
        return asdict(self)


class SweepBudget:
    """Tracks deadline, frames, stations and recoveries; raises SweepStopped when a limit is hit."""

    def __init__(self, config, clock=time.monotonic):
        self.config, self.clock = config, clock
        self.started = clock()
        self.frames = 0
        self.recoveries = 0
        self.visited = set()

    def check(self):
        if self.clock() - self.started >= self.config.deadline_s:
            raise SweepStopped("LADDER_DEADLINE")

    def frame(self):
        self.check()
        if self.frames >= self.config.max_frames:
            raise SweepStopped("FRAME_BUDGET")
        self.frames += 1

    def visit(self, key):
        self.check()
        if key in self.visited:
            raise SweepStopped("REPEATED_CAPTURE_STATION")
        self.visited.add(key)

    def recovery(self):
        self.check()
        if self.recoveries >= self.config.max_recovery:
            raise SweepStopped("RECOVERY_BUDGET")
        self.recoveries += 1


def pitch_stations(bottom, top, camera_height, distance, fov_deg, optical_elevation_deg, config):
    """Cover the angular height with overlapping views, subject to a pitch clamp.

    MuJoCo's +Y body pitch tips +X down. Positive optical elevation therefore
    corresponds to negative body pitch. Projection of the captured image remains
    the coverage authority because the camera origin also moves during pitch.
    """
    if not all(
        math.isfinite(v) for v in (bottom, top, camera_height, distance, fov_deg, optical_elevation_deg)
    ):
        raise ValueError("Finite geometry required")
    if top <= bottom or distance <= 0 or not 0 < fov_deg < 180:
        raise ValueError("Invalid capture geometry")
    low = math.degrees(math.atan2(bottom - camera_height, distance))
    high = math.degrees(math.atan2(top - camera_height, distance))
    usable = fov_deg * 0.8
    step = usable * (1 - config.overlap)
    count = max(1, math.ceil(max(0.0, high - low - usable) / step) + 1)
    if count > config.max_pitch_stations:
        raise SweepStopped("PITCH_STATION_BUDGET")
    if count == 1:
        centers = [(low + high) / 2]
    else:
        first, last = low + usable / 2, high - usable / 2
        centers = [first + (last - first) * i / (count - 1) for i in range(count)]
    return list(
        dict.fromkeys(
            round(max(-config.pitch_limit_deg, min(config.pitch_limit_deg, optical_elevation_deg - c)), 4)
            for c in centers
        )
    )
