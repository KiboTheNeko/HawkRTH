"""Turns simulator truth into what the drone's sensors would report. Only this file corrupts truth for navigation."""
import math
import random

import numpy as np

from course import COURSE, terrain
from plants import DT, rotation

RAD = math.pi / 180


class Drift:
    """Slowly wandering error (first-order Gauss-Markov)."""

    def __init__(self, rng, sigma, tau, n=1):
        self.rng, self.sigma, self.keep = rng, sigma, math.exp(-DT / tau)
        self.x = rng.normal(0, sigma, n)

    def step(self):
        self.x = self.keep * self.x + self.rng.normal(0, self.sigma * math.sqrt(1 - self.keep ** 2), len(self.x))
        return self.x


class Sensors:
    def __init__(self, seed, compass=True):
        # Separate streams keep GPS, IMU and ToF noise identical between configurations with the same seed.
        r = [np.random.default_rng([seed, i]) for i in range(6)]
        self.r = r
        self.gps_drift = Drift(r[0], 1.5, 300, 2)          # consumer GPS: metres of slow error, small fast noise
        self.accel_bias = r[1].normal(0, 0.02, 3)          # left over after pre-flight calibration
        self.tilt_error = Drift(r[1], 0.5 * RAD, 30, 2)    # attitude filter error
        self.compass_bias = r[2].normal(0, 3 * RAD)
        self.compass_wander = Drift(r[2], 1 * RAD, 10)
        self.gyro_drift = r[3].normal(0, 0.05 * RAD)       # rad/s, used when there is no compass
        self.current_gain = r[4].normal(1, 0.03, 4)        # shunt and motor calibration spread
        self.drag_scale = r[5].normal(1, 0.03)             # how well rotor drag was calibrated on the bench
        self.tof_rng = random.Random(seed)
        self.compass = compass
        self.gyro_yaw_error = None
        self.n = 0

    def read(self, s, gps_on):
        self.n += 1
        tilt = self.tilt_error.step()
        wander = self.compass_wander.step()[0]
        drift = self.gps_drift.step()
        out = dict(roll=s["roll"] + tilt[0], pitch=s["pitch"] + tilt[1], ir=s["ir"])
        out["f"] = s["f"] + self.accel_bias + self.r[1].normal(0, 0.03, 3)
        error = self.compass_bias + wander
        if not self.compass and not gps_on:
            # Compass lost with GPS: coast on the gyro from the last heading.
            self.gyro_yaw_error = error if self.gyro_yaw_error is None else self.gyro_yaw_error + self.gyro_drift * DT
            error = self.gyro_yaw_error
        out["yaw"] = math.remainder(s["yaw"] + error, math.tau)
        out["gps"] = None
        noise = self.r[0].normal(0, 1, 4)
        if gps_on and self.n % 10 == 0:                    # 5 Hz
            out["gps"] = (s["p"][:2] + drift + 0.3 * noise[:2], s["v"][:2] + 0.1 * noise[2:])
        # INA226 channel currents: I = idle + k T^1.5 / V, from actual rotor speed.
        thrust = 3.24e-8 * (s["speed_sum"] / 4) ** 2
        out["current"] = (0.08 + 18.0 * thrust ** 1.5 / 3.9) * self.current_gain + self.r[4].normal(0, 0.02, 4)
        out["tof"] = self._tof(s)
        return out

    def _tof(self, s):
        """Surface-dependent noise, dropouts and multipath, carried over from the DroneDevil reflectance model."""
        raw = s["tof"]
        surface = COURSE["surfaces"][terrain(*s["p"])[1]]
        u, v, w = self.tof_rng.random(), self.tof_rng.random(), self.tof_rng.gauss(0, 1)
        if raw is None or not math.isfinite(raw) or raw < 0.02 or u < surface["p_dropout"]:
            return math.inf
        if u < surface["p_dropout"] + surface["p_multipath"]:
            lo, hi = COURSE["multipath_bias_m"]
            return raw + lo + v * (hi - lo)
        return max(0.02, raw + w * surface["sigma"])


def speed_sum_from_current(current):
    """Invert the current model to recover rotor speed, as the flight controller would."""
    thrust = np.maximum(0, (np.asarray(current) - 0.08) * 3.9 / 18.0) ** (2 / 3)
    return float(np.sqrt(thrust / 3.24e-8).sum())


__all__ = ["Sensors", "speed_sum_from_current", "rotation"]
