"""Obstacle detours from the DroneDevil bridge, adapted to back out when a detour is itself blocked."""
import math
from dataclasses import dataclass


@dataclass
class ObstacleDetourPlanner:
    """5-ray forward IR state machine: CLEAR -> WARN -> BRAKE -> SIDESTEP -> PASS -> CLEAR."""
    warn_m: float = 0.78
    brake_m: float = 0.48
    sidestep_m: float = 1.25
    state: str = "CLEAR"
    detour_dir: float = 1.0
    approach: float = 0.0
    corner: tuple = (0.0, 0.0)
    goal: tuple | None = None

    def command(self, cur_x, cur_y, wp_x, wp_y, yaw, ir_rays, max_speed):
        """Return forward speed, yaw rate and state. Angles are ENU radians, rays run right to left."""
        min_front = min(ir_rays)
        right_clear, left_clear = min(ir_rays[:2]), min(ir_rays[3:])
        pos = (cur_x, cur_y)
        if self.goal != (wp_x, wp_y):
            self.goal = (wp_x, wp_y)
            if self.state not in ("SIDESTEP", "PASS"):
                self.state = "CLEAR"
        if self.state in ("SIDESTEP", "PASS") and math.dist(pos, self.corner) < 0.12:
            if self.state == "SIDESTEP":
                self.state = "PASS"
                self.corner = (cur_x + 1.4 * math.cos(self.approach), cur_y + 1.4 * math.sin(self.approach))
            else:
                self.state = "CLEAR"
        detour = self.state in ("SIDESTEP", "PASS")
        tx, ty = self.corner if detour else self.goal
        dist = math.dist(pos, (tx, ty))
        bearing = math.atan2(ty - cur_y, tx - cur_x)
        error = math.remainder(bearing - yaw, math.tau)
        rate = max(-2.2, min(2.2, 4 * error))
        # While pivoting, the scan sweeps across unrelated obstacles.
        if abs(error) > math.radians(20):
            return 0.0, rate, "TURN"
        if min_front < self.brake_m:
            if self.state == "SIDESTEP":
                self.detour_dir, distance = -self.detour_dir, 2 * self.sidestep_m
            elif self.state == "PASS":
                distance = 0.4
            else:
                self.approach = bearing
                self.detour_dir = 1 if left_clear >= right_clear else -1
                distance = self.sidestep_m
            side = self.approach + self.detour_dir * math.pi / 2
            self.corner = (cur_x + distance * math.cos(side), cur_y + distance * math.sin(side))
            self.state = "SIDESTEP"
            return 0.0, 0.0, "BRAKE"
        if detour:
            return min(0.45, 0.1 + dist), rate, self.state
        self.state = "WARN" if min_front < self.warn_m else "CLEAR"
        return min(0.28 if self.state == "WARN" else max_speed, 0.15 + dist * 1.1), rate, self.state
