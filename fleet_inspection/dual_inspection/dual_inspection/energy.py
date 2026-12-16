"""Simulation-only state of charge model, in percentage points and simulation seconds."""

from dataclasses import dataclass


RESERVE_PERCENT = 22.0
TARGET_PERCENT = 78.0
MOTION_PER_METRE = 1.35
IDLE_PER_SECOND = 0.035
CHARGE_PER_SECOND = 5.0
DESIGN_SPEED = 0.5


@dataclass
class Battery:
    percent: float
    distance_m: float = 0.0
    charge_count: int = 0

    def drive(self, distance_m):
        self.distance_m += distance_m
        self.percent = max(0.0, self.percent - distance_m * MOTION_PER_METRE)

    def step(self, seconds, charging):
        rate = CHARGE_PER_SECOND if charging else -IDLE_PER_SECOND
        ceiling = TARGET_PERCENT if charging else 100.0
        self.percent = max(0.0, min(ceiling, self.percent + seconds * rate))

    def forecast(self, drive_seconds, dwell_seconds):
        distance_m = drive_seconds * DESIGN_SPEED
        # Include a distance margin for turns within ordinary Nav2 trajectories.
        distance_cost = 1.15 * distance_m * MOTION_PER_METRE
        return self.percent - distance_cost - (drive_seconds + dwell_seconds) * IDLE_PER_SECOND


def choose_candidate(candidates, use_energy):
    eligible = [candidate for candidate in candidates if not use_energy or candidate['eligible']]
    return min(eligible, key=lambda candidate: candidate['estimate_s'], default=None)
