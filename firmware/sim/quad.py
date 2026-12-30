"""Physics of a 0.6 kg quad on the course of scripts/course.py, spoken to by ArduPilot's JSON simulator interface.

ArduPilot sends motor PWM over UDP and waits for the answer, so simulated time only passes when both sides are ready.
"""
import math
import random
import socket
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))

from course import COURSE, ir_scan, obstacle_gap, terrain
from sensors import Sensors

G = 9.80665
STEP = 1 / 800
MASS, INERTIA, ARM = 0.6, (0.0034, 0.0034, 0.0060), 0.0707     # kg, kg m^2, m along each body axis
HOVER_RPM = 11000.0
MAX_THRUST = 3.2 * MASS * G / 4                                # N per motor
K_DRAG = 0.303                                                 # 1/s in hover, grows with rotor speed
K_TORQUE = 0.016                                               # m, reaction torque / thrust
MOTOR_TAU = 0.03
EXPO, SPIN_MIN, SPIN_MAX = 0.65, 0.15, 0.95
REST = 0.05                                                    # m, height of the ToF sensor when landed
# x forward, y right, turn direction of the reaction torque: motors 1 to 4 of ArduPilot's quad X
MOTORS = ((1, 1, 1), (-1, -1, 1), (1, -1, -1), (-1, 1, -1))


class Quad:
    """World frame ENU as in the course, body frame forward-right-down as in ArduPilot."""

    def __init__(self, port, seed, wind):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(20)
        self.wind = wind                    # function returning the wind (east, north) now
        self.w = (0.0, 0.0)
        self.ground = terrain(0, 0)[0]
        self.p, self.v = [0.0, 0.0, self.ground + REST], [0.0, 0.0, 0.0]
        self.q, self.rate = [math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)], [0.0, 0.0, 0.0]          # attitude: body to NED, facing east
        self.thrust = [0.0] * 4
        self.t, self.n = 0.0, 0
        self.sensors = Sensors(seed)        # only for its ToF surface model
        self.tof, self.rays, self.gap = math.inf, [1.0] * 5, math.inf
        self.landed = True
        self.throttle = 1000
        # rad/s: what start-up calibration leaves, then a random walk of 0.002 deg/s per root second
        self.rng = random.Random(seed)
        self.gyro_bias = [math.radians(self.rng.gauss(0, 0.05)) for _ in range(3)]

    @property
    def matrix(self):
        w, x, y, z = self.q
        return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
                (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
                (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))

    @property
    def yaw(self):
        """Anticlockwise from east, like everything in scripts/."""
        m = self.matrix
        return math.pi / 2 - math.atan2(m[1][0], m[0][0])

    @property
    def tilt(self):
        """True roll and pitch in degrees, ArduPilot's signs."""
        m = self.matrix
        return math.degrees(math.atan2(m[2][1], m[2][2])), math.degrees(-math.asin(max(-1, min(1, m[2][0]))))

    def exchange(self):
        """Wait for motor commands, move on by one step and answer with the sensor readings."""
        data, peer = self.sock.recvfrom(256)
        while True:                         # drop everything but the newest request
            self.sock.setblocking(False)
            try:
                data, peer = self.sock.recvfrom(256)
            except BlockingIOError:
                break
            finally:
                self.sock.settimeout(20)
        pwm = struct.unpack_from("<HHI4H", data)[3:]
        force = self._step(pwm)
        rpm = [HOVER_RPM * math.sqrt(4 * max(0, f) / (MASS * G)) for f in self.thrust]
        p, v, q, a = self.p, self.v, self.q, force
        r = [x + b for x, b in zip(self.rate, self.gyro_bias)]
        rng = [self.tof, *(d if d < 0.85 else 10 for d in self.rays)]
        self.sock.sendto((
            f'\n{{"timestamp":{self.t:.6f},"imu":{{"gyro":[{r[0]:.6f},{r[1]:.6f},{r[2]:.6f}],"accel_body":[{a[0]:.5f},{a[1]:.5f},{a[2]:.5f}]}},'
            f'"position":[{p[1]:.5f},{p[0]:.5f},{-p[2]:.5f}],"velocity":[{v[1]:.5f},{v[0]:.5f},{-v[2]:.5f}],'
            f'"attitude":[0,0,0],"quaternion":[{q[0]:.7f},{q[1]:.7f},{q[2]:.7f},{q[3]:.7f}],'
            + ",".join(f'"rng_{i + 1}":{d if math.isfinite(d) else math.nan:.4f}' for i, d in enumerate(rng))
            + f',"rc":{{"rc_1":1500,"rc_2":1500,"rc_3":{self.throttle},"rc_4":1500,"rc_5":1000,"rc_6":1000,"rc_7":1000,"rc_8":1000}},'
            '"battery":{"voltage":15.8,"current":8.0},"rpm":{'
            + ",".join(f'"rpm_{i + 1}":{x:.1f}' for i, x in enumerate(rpm)) + '}}\n').encode(), peer)

    def _step(self, pwm):
        dt, m = STEP, self.matrix
        lag = dt / MOTOR_TAU
        for i in range(4):
            x = min(1.0, max(0.0, ((pwm[i] - 1000) / 1000 - SPIN_MIN) / (SPIN_MAX - SPIN_MIN)))
            self.thrust[i] += (MAX_THRUST * ((1 - EXPO) * x + EXPO * x * x) - self.thrust[i]) * lag
        T = self.thrust
        if self.n % 16 == 0:                # 50 Hz
            self.w = self.wind()
        spin = sum(math.sqrt(max(0.0, f)) for f in T) / (4 * math.sqrt(MASS * G / 4))
        air = (self.v[1] - self.w[1], self.v[0] - self.w[0], -self.v[2])      # NED
        k = K_DRAG * spin
        # Specific force in the body frame: thrust upwards, rotor drag in the rotor plane
        body = [-k * sum(m[j][i] * air[j] for j in range(3)) for i in range(2)] + [-sum(T) / MASS]
        torque = [-ARM * sum(f * y for f, (_, y, _) in zip(T, MOTORS)), ARM * sum(f * x for f, (x, _, _) in zip(T, MOTORS)),
                  K_TORQUE * sum(f * s for f, (_, _, s) in zip(T, MOTORS))]
        if self.p[2] < self.ground + REST + 0.4 or self.n % 16 == 0:
            self.ground, _ = terrain(*self.p)
        # Legs: a stiff damped spring with friction that also levels it. The accelerometer has to feel the touchdown.
        sink = self.ground + REST - self.p[2]
        push = max(0.0, 2000 * sink - 55 * self.v[2]) if sink > 0 else 0.0
        self.landed = push > 0
        if self.landed:
            slide = math.hypot(self.v[0], self.v[1])
            grip = min(0.6 * push, 50 * MASS * slide) / (slide + 1e-9)
            world = (-grip * self.v[1], -grip * self.v[0], -push)
            body = [body[i] + sum(m[j][i] * world[j] for j in range(3)) / MASS for i in range(3)]
            level = min(2.0, push / (MASS * G))
            for i, lean in enumerate((m[2][1], -m[2][0])):
                torque[i] -= level * INERTIA[i] * (900 * lean + 45 * self.rate[i])
            torque[2] -= level * INERTIA[2] * 20 * self.rate[2]
        ned = [sum(m[i][j] * body[j] for j in range(3)) for i in range(3)]
        for i, acc in enumerate((ned[1], ned[0], -(ned[2] + G))):
            self.v[i] += acc * dt
            self.p[i] += self.v[i] * dt
        a, b, c = self.rate
        Ix, Iy, Iz = INERTIA
        self.rate = [a + dt * ((torque[0] + (Iy - Iz) * b * c) / Ix - a), b + dt * ((torque[1] + (Iz - Ix) * a * c) / Iy - b),
                     c + dt * ((torque[2] + (Ix - Iy) * a * b) / Iz - c)]
        a, b, c = (0.5 * dt * r for r in self.rate)
        w, x, y, z = self.q
        q = [w - a * x - b * y - c * z, x + a * w + c * y - b * z, y + b * w - c * x + a * z, z + c * w + b * x - a * y]
        size = math.sqrt(sum(e * e for e in q))
        self.q = [e / size for e in q]
        self.t += dt
        self.n += 1
        if self.n % 16 == 0:
            self.gyro_bias = [b + math.radians(self.rng.gauss(0, 0.002 * math.sqrt(16 * dt))) for b in self.gyro_bias]
            up = self.matrix[2][2]
            self.tof = self.sensors._tof(dict(p=self.p, tof=(self.p[2] - self.ground) / max(0.5, up)))
        if self.n % 32 == 0 and self.p[2] > 0.3:
            self.rays = ir_scan(*self.p, self.yaw)
            self.gap = min(self.gap, obstacle_gap(*self.p))
        return body
