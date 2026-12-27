"""Two interchangeable vehicles: Gazebo (real rotor physics) and a fast point-mass model for statistics.

Both take a world-frame velocity command plus yaw rate and return the same truth dictionary every 20 ms.
"""
import math
import threading
import time

import numpy as np

from course import COURSE, ROOT, ir_scan, terrain

DT = 0.02
G = 9.80665
K_DRAG = 0.303        # 1/s: rotorDragCoefficient * hover rotor speed sum / mass
HOVER_SPEED_SUM = 4 * math.sqrt(0.058 * G / 4 / 3.24e-8)


def rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (f(a) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


class FastPlant:
    """Point mass with thrust lag, tilt-coupled drag and the same course geometry. Not a substitute for Gazebo."""
    DRAG_FEED = 1 / 2.7            # s, velocity command that holds a drag acceleration: one over the loop gain

    def __init__(self):
        self.p = np.array([0.0, 0.0, terrain(0, 0)[0] + 0.016])
        self.v = np.zeros(3)
        self.a = np.zeros(3)
        self.yaw = 0.0
        self.t = 0.0

    def step(self, cmd_world, yaw_rate, wind):
        want = np.clip(np.array([2.7, 2.7, 4.0]) * (cmd_world - self.v), [-4, -4, -3], [4, 4, 3])
        self.a += (want - self.a) * DT / 0.12
        air = self.v - np.array([wind[0], wind[1], 0])
        net = self.a - K_DRAG * air * [1, 1, 0]          # rotors push, drag pulls
        self.v = self.v + net * DT
        self.p = self.p + self.v * DT
        self.yaw = math.remainder(self.yaw + yaw_rate * DT, math.tau)
        self.t += DT
        ground, _ = terrain(*self.p)
        if self.p[2] < ground + 0.015:
            self.p[2] = ground + 0.015
            self.v[:] = self.a[:] = 0
            net = np.zeros(3)
        force = net + [0, 0, G]                          # specific force, world frame
        thrust = force + K_DRAG * air
        size = np.linalg.norm(thrust)
        zb = thrust / size
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        roll = math.asin(np.clip(zb[0] * sy - zb[1] * cy, -1, 1))
        pitch = math.atan2(zb[0] * cy + zb[1] * sy, zb[2])
        rot = rotation(roll, pitch, self.yaw)
        # Rotor drag acts in the rotor plane, so remove its component along body z.
        body = rot.T @ (size * zb - K_DRAG * air)
        return dict(t=self.t, p=self.p.copy(), v=self.v.copy(), roll=roll, pitch=pitch, yaw=self.yaw, f=body,
                    speed_sum=HOVER_SPEED_SUM * math.sqrt(size / G),
                    tof=(self.p[2] - 0.016 - ground) / max(0.5, zb[2]), ir=ir_scan(*self.p, self.yaw))

    def close(self):
        pass


class GazeboPlant:
    """Runs the Gazebo server in-process and steps it in lockstep with navigation."""
    DRAG_FEED = 0.045              # s, measured: leaves no steady velocity offset in 2 m/s wind

    def __init__(self):
        import gz.math7  # noqa: F401  registers the pose and vector types returned by gz.sim8
        from gz.common5 import set_verbosity
        from gz.msgs10.imu_pb2 import IMU
        from gz.msgs10.laserscan_pb2 import LaserScan
        from gz.msgs10.twist_pb2 import Twist
        from gz.msgs10.wind_pb2 import Wind
        from gz.sim8 import Joint, Link, Model, TestFixture, World, world_entity
        from gz.transport13 import Node
        set_verbosity(1)
        self.Twist, self.Wind = Twist, Wind
        self.lock = threading.Lock()
        self.imu, self.tof, self.ir, self.truth = [], None, None, {}
        self.fixture = TestFixture(str(ROOT / f'worlds/{COURSE["world"]}.sdf'))
        found = {}

        def setup(_info, ecm):
            if found:
                return
            model = Model(World(world_entity(ecm)).model_by_name(ecm, "guidedog_quad"))
            found["link"] = Link(model.link_by_name(ecm, "base_link"))
            found["link"].enable_velocity_checks(ecm, True)
            found["joints"] = [Joint(model.joint_by_name(ecm, f"rotor_{i}_joint")) for i in range(4)]
            for j in found["joints"]:
                j.enable_velocity_check(ecm, True)

        def post(info, ecm):
            pose, vel = found["link"].world_pose(ecm), found["link"].world_linear_velocity(ecm)
            if pose is None or vel is None:
                return
            speeds = [j.velocity(ecm) for j in found["joints"]]
            rot = pose.rot()
            self.truth = dict(t=info.sim_time.total_seconds(), p=np.array([pose.x(), pose.y(), pose.z()]),
                              v=np.array([vel.x(), vel.y(), vel.z()]), roll=rot.roll(), pitch=rot.pitch(), yaw=rot.yaw(),
                              speed_sum=sum(10 * abs(s[0]) for s in speeds if s))   # rotorVelocitySlowdownSim = 10

        self.fixture.on_pre_update(setup)
        self.fixture.on_post_update(post)
        self.fixture.finalize()
        self.server = self.fixture.server()
        self.node = Node()
        self.node.subscribe(IMU, "/guidedog/imu", self._imu)
        self.node.subscribe(LaserScan, "/guidedog/tof_down", lambda m: self._range("tof", m.ranges[0]))
        self.node.subscribe(LaserScan, "/guidedog/ir_front", lambda m: self._range("ir", list(m.ranges)))
        self.cmd = self.node.advertise("/guidedog/cmd_vel", Twist)
        self.wind_pub = self.node.advertise(f'/world/{COURSE["world"]}/wind', Wind)
        self.last_wind = None
        # Rendering starts asynchronously; settle on the pad until both range sensors have reported.
        deadline = time.monotonic() + 60
        while self.tof is None or self.ir is None or not self.imu:
            self.server.run(True, 10, False)
            time.sleep(0.02)
            if time.monotonic() > deadline:
                raise RuntimeError("Gazebo sensors did not start")
        self.t0 = self.truth["t"]

    def _imu(self, m):
        a = m.linear_acceleration
        with self.lock:
            self.imu.append((a.x, a.y, a.z))

    def _range(self, name, value):
        with self.lock:
            setattr(self, name, value)

    def step(self, cmd_world, yaw_rate, wind):
        s = self.truth
        # The plugin rotates commands by the full attitude, so hand it a body-frame vector.
        body = rotation(s["roll"], s["pitch"], s["yaw"]).T @ cmd_world
        m = self.Twist()
        m.linear.x, m.linear.y, m.linear.z = map(float, body)
        m.angular.z = float(yaw_rate)
        self.cmd.publish(m)
        if self.last_wind is None or abs(wind[0] - self.last_wind[0]) + abs(wind[1] - self.last_wind[1]) > 0.01:
            w = self.Wind()
            w.linear_velocity.x, w.linear_velocity.y, w.enable_wind = float(wind[0]), float(wind[1]), True
            self.wind_pub.publish(w)
            self.last_wind = tuple(wind)
        self.server.run(True, 10, False)
        with self.lock:
            f = np.mean(self.imu, axis=0) if self.imu else self.last_f
            self.imu.clear()
            tof, ir = self.tof, [r if math.isfinite(r) and r > 0 else 0.85 for r in self.ir]
        self.last_f = f
        return dict(self.truth, t=self.truth["t"] - self.t0, f=f, tof=tof, ir=ir)

    def close(self):
        pass
