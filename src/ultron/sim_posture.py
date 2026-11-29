"""In-process kinematic posture adapter; never connects to Unitree or DDS."""

import math


class SimulatedPosture:
    """Pitch-only Euler-shaped interface for ULTRON's kinematic MuJoCo scene."""

    def __init__(self, simulation, config, budget):
        self.simulation = simulation
        self.config = config
        self.budget = budget

    def euler(self, roll, pitch, yaw, *, cleanup=False):
        """Apply radians to the simulation; interpolation advances simulated time."""
        if not all(math.isfinite(value) for value in (roll, pitch, yaw)):
            raise ValueError("Finite Euler angles required")
        if roll != 0 or yaw != 0:
            raise ValueError("Simulation supports pitch only")
        target = math.degrees(pitch)
        if abs(target) > self.config.pitch_limit_deg + 1e-9:
            raise ValueError("Pitch exceeds configured simulation limit")
        sim = self.simulation
        if not math.isfinite(sim.motion_speed) or sim.motion_speed != 0:
            raise RuntimeError("Cannot pitch while simulated base is moving")
        original = sim.body_pitch_deg
        steps = max(1, math.ceil(abs(target - original) / self.config.pitch_step_deg))
        for i in range(1, steps + 1):
            if not cleanup:
                self.budget.check()
            sim.t += self.config.pitch_interval_s
            sim.place(
                sim.pose, pitch_deg=original + (target - original) * i / steps, update_viewer=not cleanup
            )
