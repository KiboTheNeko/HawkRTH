"""BreadCrumb maps the route while GPS works, then GuideDog returns to the raised home pad on sensors alone.

Nothing here can see simulator truth. Inputs are the readings from sensors.py. Units are SI, frames are
ENU relative to the take-off point, and the "map frame" is the frame in which the crumbs were laid.
"""
import copy
import math

import numpy as np

from course import PAD
from planner import ObstacleDetourPlanner
from sensors import rotation, speed_sum_from_current

G = 9.80665
K_DRAG = 0.303          # nominal rotor drag / mass, 1/s
HOVER_SUM = 8376.0      # rotor speed sum K_DRAG was calibrated at, rad/s
TOF_OFFSET = 0.016
CRUMB = 0.10            # m between terrain samples
PAD_R, PAD_H = PAD["radius"], PAD["height"]      # the drone owner built the pad, so its size is known
FEATURES = dict(dead=(), wind=("wind",), current=("wind", "current"),
                terrain=("wind", "current", "terrain"), full=("wind", "current", "terrain", "pad"),
                full_nocurrent=("wind", "terrain", "pad"), gps=("wind", "current"))


class HorizontalEKF:
    """p, v, mean wind, accelerometer bias, tilt-error acceleration, compass bias, drag scale, gust, wind ramp."""
    P, V, W, B, T = (slice(i, i + 2) for i in (0, 2, 4, 6, 8))
    D, K, U, A = 10, 11, slice(12, 14), slice(14, 16)
    N = 16
    GUST_TAU, RAMP_TAU = 3.0, 10.0
    EYE = np.eye(16)

    def __init__(self):
        self.x = np.zeros(self.N)
        self.cov = np.diag(np.square([.05, .05, .05, .05, 2, 2, .02, .02, .085, .085, .052, .03, .1, .1, 0, 0]))
        self.gust = 0.2                              # m/s, turbulence level, learned while GPS works
        self.gust_mean, self.gust_var = None, 0.04
        self.gps_lost = False

    def predict(self, dt, f_level, yaw, wind_map=None):
        x, F = self.x, self.EYE.copy()
        c, s = math.cos(yaw - x[self.D]), math.sin(yaw - x[self.D])
        R, dR = np.array([[c, -s], [s, c]]), np.array([[-s, -c], [c, -s]])
        a_body = f_level[:2] - x[self.B] - x[self.T]
        x[self.P] += x[self.V] * dt
        x[self.V] += R @ a_body * dt
        F[self.P, self.V] = np.eye(2) * dt
        F[self.V, self.B] = F[self.V, self.T] = -R * dt
        F[self.V, self.D] = -dR @ a_body * dt
        keep = math.exp(-dt / 30)
        x[self.T] *= keep
        F[self.T, self.T] = np.eye(2) * keep
        calm = math.exp(-dt / self.GUST_TAU)
        x[self.U] *= calm
        F[self.U, self.U] = np.eye(2) * calm
        x[self.W] += x[self.A] * dt                  # zero unless a WindModels rival opens it up
        F[self.W, self.A] = np.eye(2) * dt
        fade = math.exp(-dt / self.RAMP_TAU)
        x[self.A] *= fade
        F[self.A, self.A] = np.eye(2) * fade
        gust = 2 * self.gust**2 / self.GUST_TAU
        change = 0.01                                # m/s per sqrt(s) that the mean wind may wander
        q = np.array([1e-6, 1e-6, .05**2, .05**2, change**2, change**2, 1e-10, 1e-10,
                      2 * .085**2 / 30, 2 * .085**2 / 30, (.0045)**2, 1e-8, gust, gust, 0, 0]) * dt
        if wind_map is not None:
            # Pull the wind towards what the crumbs recorded here instead of letting it wander off.
            pull = dt / 60
            x[self.W] += (wind_map - x[self.W]) * pull
            F[self.W, self.W] = np.eye(2) * (1 - pull)
        self.cov = F @ self.cov @ F.T
        self.cov.flat[::self.N + 1] += q

    def _update(self, r, H, noise):
        noise = np.asarray(noise)
        S = H @ self.cov @ H.T + np.diag(noise)
        inverse = np.linalg.inv(S)
        K = self.cov @ H.T @ inverse
        if self.gps_lost:
            # Without GPS nothing checks these two, and small model errors would slowly drag them away.
            K[[self.D, self.K]] = 0
        self.x += K @ r
        keep = self.EYE - K @ H
        self.cov = keep @ self.cov @ keep.T + (K * noise) @ K.T
        return -0.5 * (r @ inverse @ r + math.log(np.linalg.det(S)))      # log likelihood, less a constant

    def update_drag(self, f_body, yaw, ratio, sigma=0.15):
        """Rotor drag is what the lateral accelerometers feel, so it measures airspeed.

        sigma is far above the sensor's 0.03 because in Gazebo the rest is wobble that lasts many samples."""
        x = self.x
        c, s = math.cos(yaw - x[self.D]), math.sin(yaw - x[self.D])
        RT, dRT = np.array([[c, s], [-s, c]]), np.array([[-s, c], [-c, -s]])
        k = K_DRAG * ratio * (1 + x[self.K])
        air = x[self.V] - x[self.W] - x[self.U]
        H = np.zeros((2, self.N))
        H[:, self.V], H[:, self.W], H[:, self.U], H[:, self.B] = -k * RT, k * RT, k * RT, np.eye(2)
        H[:, self.D], H[:, self.K] = k * dRT @ air, -K_DRAG * ratio * RT @ air
        return self._update(f_body[:2] - (-k * RT @ air + x[self.B]), H, [sigma**2] * 2)

    def learn_gust(self, dt, f_body, yaw, ratio, ground_vel):
        """Spread of the momentary wind about its 10 s average. Uses raw GPS velocity: the filter's own would hide gusts."""
        x = self.x
        c, s = math.cos(yaw - x[self.D]), math.sin(yaw - x[self.D])
        k = K_DRAG * ratio * (1 + x[self.K])
        wind = ground_vel + np.array([[c, -s], [s, c]]) @ (f_body[:2] - x[self.B]) / k
        if self.gust_mean is None:
            self.gust_mean = wind
        self.gust_mean = self.gust_mean + (wind - self.gust_mean) * dt / 10
        self.gust_var += (0.5 * float(np.square(wind - self.gust_mean).sum()) - self.gust_var) * dt / 20
        self.gust = math.sqrt(max(0.05**2, self.gust_var - 0.2**2))     # GPS and accelerometer noise

    def update_gps(self, pos, vel):
        H = np.zeros((4, self.N))
        H[:2, self.P] = H[2:, self.V] = np.eye(2)
        self._update(np.concatenate([pos, vel]) - H @ self.x, H, [0.6**2] * 2 + [0.1**2] * 2)


class WindModels:
    """Did the wind change, or did my attitude drift? After GPS loss both alter the felt airflow.

    One EKF assumes the wind goes on as before. Every few seconds a rival copy starts that lets the wind ramp from
    that moment on, and it takes over once it has clearly predicted the accelerometers better.
    """
    EVERY, KEEP = 2.5, 5                             # s between rivals, and how many stay in the race
    PRIOR = math.log(0.02)                           # odds that a change begins in one such interval
    RAMP = 0.15                                      # m/s per s, typical rate of a wind change

    def __init__(self, ekf):
        self.out, self.since = ekf, 0.0
        self.models, self.score = [copy.deepcopy(ekf)], [0.0]
        self.map_valid = True

    def step(self, dt, f_level, f_body, yaw, ratio, wind_map):
        self.since += dt
        if self.since > self.EVERY:
            self.since = 0.0
            rival = copy.deepcopy(self.models[0])
            rival.cov[rival.A, rival.A] += np.eye(2) * self.RAMP**2
            self.models.append(rival)
            self.score.append(self.score[0] + self.PRIOR)
            if len(self.models) > self.KEEP + 1:
                worst = 1 + int(np.argmin(self.score[1:-1]))
                del self.models[worst], self.score[worst]
        for i, m in enumerate(self.models):
            m.predict(dt, f_level, yaw, wind_map if self.map_valid and i == 0 else None)
            self.score[i] += m.update_drag(f_body, yaw, ratio)
        w = np.exp(np.array(self.score) - max(self.score))
        w /= w.sum()
        self.out.x = sum(a * m.x for a, m in zip(w, self.models))
        self.out.cov = sum(a * (m.cov + np.outer(m.x - self.out.x, m.x - self.out.x)) for a, m in zip(w, self.models))
        if w[0] < 0.05:
            best = int(np.argmax(w))
            self.models, self.score = [self.models[best]], [0.0]
            self.since, self.map_valid = 0.0, False      # the wind stored in the crumbs is out of date


class Vertical:
    """z, vz, accelerometer bias and terrain height. A sudden, repeated range change is terrain, not motion."""

    def __init__(self):
        self.x = np.array([TOF_OFFSET, 0.0, 0.0, 0.0])
        self.cov = np.diag([1e-4, 1e-4, .05**2, 1e-8])
        self.sigma = 0.012
        self.recent = []
        self.agl = TOF_OFFSET
        self.far = 0

    @property
    def h(self):
        """Terrain height under the drone, relative to the home pad surface."""
        return self.x[3]

    def rest(self, dt, f_up):
        """On the pad the ToF is below its minimum range, but the drone is known to be still."""
        self.x[2] += (f_up - G - self.x[2]) * dt / 2
        self.cov[2, 2] = 0.005**2

    def step(self, dt, f_up, tof, cos_tilt, clear=True):
        """Return the terrain step detected on this tick, or 0. Close to an obstacle (not clear) the tilted beam may hit
        its side, so new steps wait until it has been passed."""
        F = np.eye(4)
        F[0, 1], F[1, 2] = dt, -dt
        self.x = F @ self.x
        self.x[1] += (f_up - G) * dt
        self.x[0] += 0.5 * (f_up - G) * dt * dt
        self.cov = F @ self.cov @ F.T + np.diag([1e-8, .03**2 * dt, 1e-7 * dt, 0])
        if not math.isfinite(tof):
            return 0.0
        agl = (tof + TOF_OFFSET) * cos_tilt
        r = agl - (self.x[0] - self.x[3])
        self.far = self.far + 1 if abs(r) > 0.40 else 0
        if self.far > 25:                            # half a second is no reflection: altitude has come loose
            self.x[0] = agl + self.x[3]
            self.x[1] = 0.0
            self.far, r = 0, 0.0
        if abs(r) > 0.40:                            # long is multipath, short is the side of an obstacle, neither is ground
            return 0.0
        self.recent = (self.recent + [r])[-5:]
        gate = max(0.026, 1.7 * self.sigma)
        middle = float(np.median(self.recent))
        found = 0.0
        if clear and len(self.recent) == 5 and abs(middle) > gate:
            # The median of five samples (100 ms) has moved, so the ground did.
            self.x[3] -= middle
            self.cov[3, 3] += self.sigma**2          # the next samples refine the new height, not the altitude
            self.recent = []
            found, r = -middle, r - middle
        elif abs(r) > 3 * self.sigma:
            return 0.0
        else:
            self.sigma = min(0.035, max(0.009, math.sqrt(0.97 * self.sigma**2 + 0.03 * r * r)))
        self.agl = agl
        H = np.array([1.0, 0, 0, -1.0])
        K = self.cov @ H / (H @ self.cov @ H + self.sigma**2)
        self.x = self.x + K * r
        self.cov = self.cov - np.outer(K, H @ self.cov)
        return found


class TerrainFilter:
    """Particles over [x, y, velocity error x, y, height offset], weighted by the crumb height profile."""
    N = 1500
    VEL_TAU = 40.0           # s, how long an EKF velocity error persists
    LAG = 0.06               # s, a height step is recognised after three of five ToF samples
    CELL, MARGIN = 0.2, 6.0  # m, lookup grid from any position to the nearest crumb

    def __init__(self, pos, pos_cov, vel_cov, trail, seed):
        self.rng = np.random.default_rng(seed)
        self.x = np.zeros((self.N, 5))
        self.x[:, :2] = self.rng.multivariate_normal(pos, pos_cov, self.N)
        self.x[:, 2:4] = self.rng.multivariate_normal([0, 0], vel_cov, self.N)
        self.x[:, 4] = self.rng.normal(0, 0.01, self.N)
        self.w = np.full(self.N, 1 / self.N)
        self.offset_var = 0.01**2       # each measured step adds a little height error, flat ground adds none
        self.offset = 0.0               # height estimate minus the map's, kept for touch_pad
        self.xy = np.array([c[:2] for c in trail])
        h = np.array([c[2] for c in trail])
        # An edge may be logged up to a sample late in each direction, so accept heights within +-0.2 m of trail.
        pad = np.pad(h, 2, mode="edge")
        near = np.stack([pad[i:i + len(h)] for i in range(5)])
        self.lo, self.hi = near.min(0), near.max(0)
        # Around home the pad's exact shape is known, which beats crumbs 0.1 m apart along one line.
        out = np.linalg.norm(self.xy, axis=1)
        ring = (out > PAD_R + 0.2) & (out < PAD_R + 1.1) & (np.arange(len(h)) < 40)
        self.floor = float(np.median(h[ring])) if ring.any() else -PAD_H
        on_pad = out < PAD_R + 0.3                   # these crumbs must not paint a pad-high strip beside the pad
        self.lo[on_pad] = self.hi[on_pad] = self.floor
        self.origin = self.xy.min(0) - self.MARGIN
        nx, ny = (np.ceil((np.ptp(self.xy, axis=0) + 2 * self.MARGIN) / self.CELL)).astype(int) + 1
        gx, gy = (self.origin[i] + self.CELL * np.arange(n) for i, n in enumerate((nx, ny)))
        self.nearest = np.empty((nx, ny), int)
        dy2 = (gy[:, None] - self.xy[:, 1]) ** 2
        for i, x in enumerate(gx):
            self.nearest[i] = ((x - self.xy[:, 0]) ** 2 + dy2).argmin(1)

    def _index(self, xy):
        cell = np.rint((xy - self.origin) / self.CELL).astype(int)
        cell = np.clip(cell, 0, np.array(self.nearest.shape) - 1)
        return self.nearest[cell[..., 0], cell[..., 1]]

    def move(self, dt, vel, vel_cov):
        """vel is the EKF velocity; its covariance sets how far the particles let the true one differ (10 Hz)."""
        self.x[:, :2] += (vel + self.x[:, 2:4]) * dt + self.rng.normal(0, 0.03 * math.sqrt(dt), (self.N, 2))
        keep = math.exp(-dt / self.VEL_TAU)
        spread = np.linalg.cholesky(vel_cov * (1 - keep**2))
        self.x[:, 2:4] = keep * self.x[:, 2:4] + self.rng.normal(size=(self.N, 2)) @ spread.T

    def match(self, h, vel):
        at = self.x[:, :2] - vel * self.LAG
        j = self._index(at)
        side = np.linalg.norm(at - self.xy[j], axis=1)
        lo, hi = self.lo[j], self.hi[j]
        out = np.linalg.norm(at, axis=1)
        home = out < PAD_R + 1.1
        lo[home] = np.where(out[home] < PAD_R - 0.03, 0.0, self.floor)
        hi[home] = np.where(out[home] < PAD_R + 0.03, 0.0, self.floor)
        r = h - self.x[:, 4]
        miss = np.maximum(0, np.maximum(lo - r, r - hi))
        like = 0.05 + 0.95 * np.exp(-0.5 * miss**2 / (0.02**2 + self.offset_var))
        # Looking at the same flat ground again is hardly new evidence, hence the large 0.06.
        gain = self.offset_var / (self.offset_var + 0.06**2)
        self.offset_var = (1 - gain) * self.offset_var + 1e-8
        self.x[:, 4] += gain * np.where(r > hi, miss, -miss) * (miss < 0.08)
        # shortcut: terrain is taken to look the same up to about 6 m beside the trail. Narrow for cluttered ground.
        known = np.exp(-(side / 6) ** 4)
        # Off the trail the map is silent, so those particles score the average and are neither favoured nor punished.
        neutral = (self.w * known) @ like / max(1e-9, self.w @ known)
        self.w *= (known * like + (1 - known) * neutral) ** 0.5
        self.w /= self.w.sum()
        if 1 / np.square(self.w).sum() < self.N / 2:
            pick = np.searchsorted(np.cumsum(self.w), (self.rng.random() + np.arange(self.N)) / self.N)
            self.x = self.x[np.minimum(pick, self.N - 1)]
            self.x += self.rng.normal(0, [0.03, 0.03, 0.004, 0.004, 0.001], self.x.shape)
            self.w[:] = 1 / self.N

    def edge(self, step):
        self.offset_var += (0.005 + 0.06 * abs(step)) ** 2

    def touch_pad(self, vel, ago):
        """A pad-sized step up near home: that many seconds ago the drone crossed the near rim of the pad."""
        self.x = self.x[self.rng.choice(self.N, self.N, p=self.w)]
        self.w[:] = 1 / self.N
        u = vel / np.linalg.norm(vel)
        side = self.rng.uniform(-PAD_R, PAD_R, self.N)
        self.x[:, :2] = (np.outer(side, [-u[1], u[0]]) - np.outer(np.sqrt(PAD_R**2 - side**2), u) + vel * ago
                         + self.rng.normal(0, 0.03, (self.N, 2)))
        self.x[:, 4] = self.rng.normal(self.offset, 0.01, self.N)

    def gaussian(self):
        """Mean and covariance of position and velocity error."""
        x = self.x[:, :4]
        m = self.w @ x
        self.offset = float(self.w @ self.x[:, 4])
        d = x - m
        return m, (d * self.w[:, None]).T @ d


class Navigator:
    CRUISE, RETURN, HEIGHT = 1.0, 1.2, 1.0   # drift grows with time, but it must stop within the 0.85 m the IR sees
    CROSSINGS = 2                   # of the pad before landing; a third lets drift undo what the first two taught
    SETTLE = 0.2                    # s without a further height step before one counts as an edge
    SWEEP, CROSS = 1.8, 0.9         # m/s, looking for the pad and measuring it
    # Pad search: ends of its back-and-forth legs, in sigmas along the least certain axis and pad radii across it.
    LEGS = ((1.3, 0), (-1.3, 0), (-1.5, 1.2), (1.8, 1.2), (1.8, -1.2), (-2.2, -1.2), (-2.2, 2.4), (2.5, 2.4), (2.5, -2.4), (-2.8, -2.4))
    AHEAD = 2.5                     # m, aims this far along the crumbs, so it need not slow down for each one
    LOST = 6.0                      # m, position uncertainty (1 sigma) at which it stops and lands

    def __init__(self, waypoints, config="full", seed=0, drag_scale=1.0):
        self.features = FEATURES[config]
        self.waypoints = [tuple(map(float, w)) for w in waypoints[1:]]
        self.seed = seed
        self.ekf, self.alt = HorizontalEKF(), Vertical()
        self.ekf.x[HorizontalEKF.K] = drag_scale - 1         # bench calibration of the rotor drag
        self.planner = ObstacleDetourPlanner()
        self.state, self.t, self.t_state = "ALIGN", 0.0, 0.0
        self.gps0, self.gps_samples = None, []
        self.trail = []                 # x, y, terrain height, wind x, wind y
        self.pf = None                  # terrain particles after GPS loss
        self.pos, self.vel = np.zeros(2), np.zeros(2)
        self.pos_cov = np.eye(2)
        self.goals, self.goal_i = [], 0
        self.aim, self.search_start, self.lines = None, None, 0
        self.landed_on = "none"
        self.events = []
        self.last_match = np.zeros(2)
        self.ratio = 1.0
        self.rise, self.rise_t = 0.0, 0.0
        self.models = None              # steady and shifting wind hypotheses, started at GPS loss
        self.drift, self.pf_dt, self.pf_travel = np.zeros(2), 0.0, np.zeros(2)

    # ---- estimation -------------------------------------------------------------------------------------------
    def _estimate(self, dt, m, gps_on):
        rot = rotation(m["roll"], m["pitch"], 0.0)
        f_level = rot @ m["f"]
        if self.state == "ALIGN":                    # rotors off: no airflow to feel yet, only GPS to average
            self.alt.rest(dt, f_level[2])
            if m["gps"] is not None:
                self.gps_samples.append(m["gps"][0])
            return 0.0
        clear = min(m["ir"]) > self.planner.warn_m and self.planner.state not in ("SIDESTEP", "PASS")
        step = self.alt.step(dt, f_level[2], m["tof"], rot[2, 2], clear)
        if "current" in self.features:
            self.ratio += 0.02 * (speed_sum_from_current(m["current"]) / HOVER_SUM - self.ratio)
        if self.models is None:
            self.ekf.predict(dt, f_level, m["yaw"])
            self.ekf.update_drag(m["f"], m["yaw"], self.ratio)
        else:
            near = int(self.pf._index(self.pos))
            wind_map = np.mean([c[3:5] for c in self.trail[max(0, near - 25):near + 26]], axis=0)
            self.models.step(dt, f_level, m["f"], m["yaw"], self.ratio, wind_map)
        if gps_on and m["gps"] is not None:
            if self.state != "TAKEOFF":
                self.ekf.learn_gust(0.2, m["f"], m["yaw"], self.ratio, m["gps"][1])
            self.ekf.update_gps(m["gps"][0] - self.gps0, m["gps"][1])
        v = self.ekf.x[self.ekf.V].copy()
        if self.pf is not None:
            if step:
                self.pf.edge(step)
            self.pos = self.pos + (v + self.drift) * dt
            self.pf_travel += v * dt
            self.pf_dt += dt
            if self.pf_dt > 0.095:                   # particles at 10 Hz, dead reckoning between
                self.pf.move(self.pf_dt, self.pf_travel / self.pf_dt, self.ekf.cov[self.ekf.V, self.ekf.V])
                self.pf_dt, self.pf_travel = 0.0, np.zeros(2)
                if ("terrain" in self.features and self.state in ("RETURN", "SEARCH", "CROSS", "LAND")
                        and np.linalg.norm(self.pos - self.last_match) > (0.04 if self.state == "CROSS" else 0.1)):
                    self.last_match = self.pos.copy()
                    self.pf.match(self.alt.h, v + self.drift)
                mean, cov = self.pf.gaussian()
                self.pos, self.drift, self.pos_cov = mean[:2], mean[2:], cov[:2, :2]
            self.vel = v + self.drift
        else:
            if not gps_on and "wind" not in self.features:
                v = v - self.ekf.x[self.ekf.W] - self.ekf.x[self.ekf.U]      # airspeed only: pretends the air is still
                self.pos = self.pos + v * dt
                self.vel = v
            else:
                self.pos, self.vel = self.ekf.x[self.ekf.P].copy(), v
            self.pos_cov = self.ekf.cov[:2, :2]
        return step

    @property
    def air(self):
        """Airspeed vector, which rotor drag measures directly."""
        x, e = self.ekf.x, self.ekf
        return x[e.V] - x[e.W] - x[e.U]

    @property
    def wind(self):
        """Whatever moves the drone beyond its own airspeed is wind."""
        return self.ekf.x[self.ekf.W] if self.pf is None else self.vel - self.air - self.ekf.x[self.ekf.U]

    # ---- guidance ---------------------------------------------------------------------------------------------
    def _go(self, state):
        self.events.append((round(self.t, 2), state))
        self.state, self.t_state = state, self.t

    def _follow(self, m, speed, reach):
        """Head for the first goal further off than reach, with obstacle detours. True once at the last goal."""
        while self.goal_i < len(self.goals) - 1 and math.dist(self.goals[self.goal_i], self.pos) < reach:
            self.goal_i += 1
        goal = self.goals[self.goal_i]
        if math.dist(goal, self.pos) < 0.3:
            return np.zeros(2), 0.0, True
        yaw = m["yaw"] - self.ekf.x[self.ekf.D]
        v, rate, _ = self.planner.command(*self.pos, *goal, yaw, m["ir"], speed)
        want = v * np.array([math.cos(yaw), math.sin(yaw)])
        if min(m["ir"]) < self.planner.warn_m and np.linalg.norm(self.vel) > v + 0.1:
            # Brake hard: the velocity loop settles too slowly to stop in the room left.
            want += 1.5 * (want - self.vel)
        return want, rate, False

    def _toward(self, target, speed):
        d = target - self.pos
        return d * speed / max(0.1, np.linalg.norm(d))

    def _hold(self, target, limit=0.5):
        v = 1.2 * (np.asarray(target) - self.pos)
        size = np.linalg.norm(v)
        return v if size < limit else v * limit / size

    def step(self, dt, m, gps_on, lose_gps):
        self.t += dt
        step = self._estimate(dt, m, gps_on)
        # One tall edge can be reported in parts, and a part can look like the pad, so judge the settled total.
        self.rise, self.rise_t, edge = self.rise + step, self.t if step else self.rise_t, 0.0
        if self.t - self.rise_t > self.SETTLE:
            edge, self.rise = self.rise, 0.0
        v, rate, climb = np.zeros(2), 0.0, 1.0 * (self.HEIGHT - self.alt.x[0])
        in_state = self.t - self.t_state

        if (self.state in ("RETURN", "SEARCH") and self.pf is not None
                and np.linalg.eigvalsh(self.pos_cov)[-1] > self.LOST**2):
            # Better down here than flown away blind; next to home the best guess of home is better still.
            self._land("lost", self.pos if self.state == "RETURN" else (0.0, 0.0))

        if self.state == "ALIGN":
            climb = -0.2
            if in_state > 8:
                self.gps0 = np.mean(self.gps_samples, axis=0)
                self._go("TAKEOFF")
        elif self.state == "TAKEOFF":
            v = self._hold((0, 0))
            if abs(self.HEIGHT - self.alt.x[0]) < 0.05 and in_state > 6:
                self.goals = self.waypoints
                self._crumb()
                self._go("OUTBOUND")
        elif self.state == "OUTBOUND":
            v, rate, done = self._follow(m, self.CRUISE, 0.3)
            self._crumb()
            if lose_gps or done:
                self._go("BRAKE")
        elif self.state == "BRAKE":
            if in_state > 1.5:
                if not gps_on and "wind" in self.features:
                    e = self.ekf
                    e.gps_lost = True
                    self.models = WindModels(e)
                    self.pf = TerrainFilter(self.pos, np.eye(2) * 0.05, e.cov[e.V, e.V], self.trail, self.seed)
                self.goals = [c[:2] for c in self.trail][::-1]
                self.goal_i = 0
                self.planner = ObstacleDetourPlanner()
                self._go("RETURN")
        elif self.state == "RETURN":
            v, rate, done = self._follow(m, self.RETURN, self.AHEAD)
            near = np.linalg.norm(self.pos) < 1.5 + 3 * math.sqrt(np.linalg.eigvalsh(self.pos_cov)[-1])
            if "pad" in self.features and near and self._pad_edge(edge):
                pass
            elif done:
                self._search() if "pad" in self.features else self._land("estimate")
        elif self.state == "SEARCH":
            # shortcut: sideways flight without looking, fine while obstacles stay out of the search area.
            # Legs are relative to the drone, by dead reckoning: the position estimate jumps as places are ruled out.
            self.legs = [leg - self.vel * dt for leg in self.legs]
            if len(self.legs) > 1 and np.linalg.norm(self.legs[0]) < 0.3:
                self.legs.pop(0)
            v = self.legs[0] * self.SWEEP / max(0.1, np.linalg.norm(self.legs[0]))
            if not self._pad_edge(edge) and self.t - self.search_start > 120:
                self._land("estimate")
        elif self.state == "CROSS":                  # back and forth over the pad along the least certain axis
            size, axes = np.linalg.eigh(self.pos_cov)
            if self.aim is None or np.linalg.norm(self.aim - self.pos) < 0.12:
                axis = axes[:, 1]
                self.aim = -(PAD_R + 0.25) * axis * (np.sign(self.pos @ axis) or 1)
                self.lines += 1
            v = self._toward(self.aim, self.CROSS)
            if self.lines > self.CROSSINGS or in_state > 20:
                self._land("pad")
            elif size[1] > 1.2**2 and in_state > 3:
                self._search()                       # it was some other bump
        elif self.state == "LAND":
            v = self._hold(self.target, 0.6)
            off = np.linalg.norm(self.pos - self.target)
            if off < 0.12 or in_state > 3:
                climb = -0.6
            if self.alt.x[0] - self.alt.h < 0.05 or in_state > 25:
                self._go("LANDED")
        if self.state == "LANDED":
            v, rate, climb = np.zeros(2), 0.0, -0.3
        return np.array([v[0], v[1], np.clip(climb, -0.6, 0.6)]), rate

    def _crumb(self):
        if not self.trail or math.dist(self.pos - self.vel * TerrainFilter.LAG, self.trail[-1][:2]) >= CRUMB:
            self.trail.append((*(self.pos - self.vel * TerrainFilter.LAG), self.alt.h, *self.ekf.x[self.ekf.W]))

    # ---- home pad ---------------------------------------------------------------------------------------------
    def _search(self):
        if self.search_start is None:
            self.search_start = self.t
        size, axes = np.linalg.eigh(self.pos_cov)
        along, across = axes[:, 1] * math.sqrt(size[1]), axes[:, 0] * PAD_R
        self.legs = [a * along + b * across - self.pos for a, b in self.LEGS]
        self._go("SEARCH")

    def _pad_edge(self, step):
        if not 0.035 < step < 0.075 or np.linalg.norm(self.vel) < 0.1:
            return False
        self.pf.touch_pad(self.vel, self.SETTLE + TerrainFilter.LAG)
        self.aim = self.pos + 1.6 * PAD_R * self.vel / np.linalg.norm(self.vel)     # finish this crossing first
        mean, cov = self.pf.gaussian()
        self.aim += mean[:2] - self.pos
        self.pos, self.drift, self.pos_cov, self.lines = mean[:2], mean[2:], cov[:2, :2], 1
        self._go("CROSS")
        return True

    def _land(self, on, target=(0.0, 0.0)):
        self.landed_on = on
        self.target = np.array(target)
        self._go("LAND")
