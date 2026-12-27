#!/usr/bin/env python3
"""Shows a flight log in RViz, either while it is being written (--speed 0) or as a paced replay."""
import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from course import CITY, COURSE, PAD

RED, BLUE, GREEN, WHITE = (0.9, 0.2, 0.15), (0.15, 0.45, 0.95), (0.1, 0.65, 0.35), (1.0, 1.0, 1.0)


def rows(path, live):
    """Yield complete CSV rows, waiting for more while the flight is still going."""
    while not path.exists():
        time.sleep(0.2)
    with path.open() as f:
        fields, tail, quiet = None, "", 0
        while True:
            piece = f.readline()
            if not piece:
                quiet += 1
                if not live or quiet > 200:          # 20 s without data: the flight has ended
                    return
                time.sleep(0.1)
                continue
            tail, quiet = tail + piece, 0
            if not tail.endswith("\n"):
                continue
            values, tail = next(csv.reader([tail])), ""
            if fields is None:
                fields = values
                continue
            r = dict(zip(fields, values))
            yield {k: v if k == "state" else float(v) for k, v in r.items()}


class Viewer:
    def __init__(self):
        self.node = rclpy.create_node("guidedog_viewer")
        keep = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = {k: self.node.create_publisher(PathMsg, f"/guidedog/{k}_path", keep) for k in ("true", "estimated")}
        self.scene_pub = self.node.create_publisher(MarkerArray, "/guidedog/course", keep)
        self.live_pub = self.node.create_publisher(MarkerArray, "/guidedog/navigation", keep)
        self.path = {k: PathMsg() for k in self.path_pub}
        self.crumbs, self.arrows, self.loss = [], [], None
        self.scene_pub.publish(MarkerArray(markers=self._course()))

    def _marker(self, ns, i, kind, xyz, size, rgb, alpha=1.0, yaw=0.0, roll=0.0):
        m = Marker(ns=ns, id=i, type=kind, action=Marker.ADD)
        m.header.frame_id = "map"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, xyz)
        q = m.pose.orientation
        q.x, q.y = math.sin(roll / 2) * math.cos(yaw / 2), math.sin(roll / 2) * math.sin(yaw / 2)
        q.z, q.w = math.cos(roll / 2) * math.sin(yaw / 2), math.cos(roll / 2) * math.cos(yaw / 2)
        m.scale.x, m.scale.y, m.scale.z = map(float, size)
        m.color = ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(alpha))
        return m

    def _course(self):
        out = [self._marker("ground", 0, Marker.CUBE, (30, 9, -0.03), (160, 120, 0.04), (0.55, 0.56, 0.58)),
               self._marker("pad", 0, Marker.CYLINDER, (0, 0, PAD["height"] / 2), (2 * PAD["radius"],) * 2 + (PAD["height"],), (1, 0.75, 0.1))]
        for i, (x0, x1, y0, y1, h, kind) in enumerate(COURSE["slabs"]):
            out.append(self._marker("terrain", i, Marker.CUBE, ((x0 + x1) / 2, (y0 + y1) / 2, h / 2), (x1 - x0, y1 - y0, h),
                                    COURSE["surfaces"][kind]["rgb"]))
        for i, (x, y, hx, hy) in enumerate(COURSE["pillars"]):
            out.append(self._marker("pillars", i, Marker.CUBE, (x, y, 1), (2 * hx, 2 * hy, 2), (0.75, 0.35, 0.1)))
        shapes = dict(box=Marker.CUBE, sphere=Marker.SPHERE, cylinder=Marker.CYLINDER, axle=Marker.CYLINDER)
        for i, p in enumerate(CITY):
            if p.rgb:
                a, b, h = p.size
                axle = p.shape == "axle"
                out.append(self._marker("city", i, shapes[p.shape], (p.x, p.y, p.z + h / 2), (a, h, b) if axle else p.size, p.rgb,
                                        yaw=math.pi / 2 * p.turned, roll=math.pi / 2 * axle))
        return out

    def add(self, r):
        for name, x, y, z in (("true", r["x"], r["y"], r["z"]), ("estimated", r["est_x"], r["est_y"], r["est_z"])):
            p = PoseStamped()
            p.header.frame_id = self.path[name].header.frame_id = "map"
            p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
            self.path[name].poses.append(p)
        here = (r["est_x"], r["est_y"])
        if r["state"] == "OUTBOUND" and (not self.crumbs or math.dist(here, self.crumbs[-1][:2]) > 0.3):
            self.crumbs.append((*here, r["crumb_h"]))
            if len(self.crumbs) % 10 == 1:
                self.arrows.append((*here, r["est_wind_x"], r["est_wind_y"]))
        if r["state"] == "BRAKE" and self.loss is None:
            self.loss = (r["x"], r["y"], r["z"])

    def publish(self, r):
        for k, pub in self.path_pub.items():
            pub.publish(self.path[k])
        out = [self._marker("drone", 0, Marker.CUBE, (r["x"], r["y"], r["z"]), (0.6, 0.6, 0.2), RED, 1, r["yaw"]),
               self._marker("estimate", 0, Marker.SPHERE, (r["est_x"], r["est_y"], r["est_z"]), (0.5, 0.5, 0.5), BLUE)]
        if self.crumbs:
            m = self._marker("crumbs", 0, Marker.SPHERE_LIST, (0, 0, 0), (0.22, 0.22, 0.22), WHITE)
            for x, y, h in self.crumbs:
                f = min(1.0, max(0.0, h / 0.3))
                m.points.append(Point(x=x, y=y, z=h + 0.12))
                m.colors.append(ColorRGBA(r=f, g=0.75 - 0.4 * f, b=0.9 * (1 - f), a=1.0))
            out.append(m)
        for i, (x, y, wx, wy) in enumerate([*self.arrows, (*(r["est_x"], r["est_y"]), r["est_wind_x"], r["est_wind_y"])]):
            now = i == len(self.arrows)
            size = math.hypot(wx, wy)
            if size > 0.15:
                out.append(self._marker("wind now" if now else "crumb wind", 0 if now else i, Marker.ARROW, (x, y, 1.6 if now else 0.9),
                                        (1.2 * size, 0.18 if now else 0.1, 0.18 if now else 0.1), GREEN, 1 if now else 0.7, math.atan2(wy, wx)))
        cov = np.array([[r["cov_xx"], r["cov_xy"]], [r["cov_xy"], r["cov_yy"]]])
        size, axes = np.linalg.eigh(cov)
        a, b = 2 * 2.448 * np.sqrt(np.maximum(size, 1e-6))
        out.append(self._marker("95% ellipse", 0, Marker.CYLINDER, (r["est_x"], r["est_y"], 0.5), (a, b, 0.02), BLUE, 0.3,
                                math.atan2(axes[1, 0], axes[0, 0])))
        if self.loss:
            out.append(self._marker("gps lost", 0, Marker.CYLINDER, (*self.loss[:2], 1.2), (0.25, 0.25, 2.4), (0.8, 0.1, 0.7)))
            t = self._marker("gps lost", 1, Marker.TEXT_VIEW_FACING, (self.loss[0], self.loss[1], 3.2), (0, 0, 1.4), (0.8, 0.1, 0.7))
            t.text = "GPS LOST"
            out.append(t)
        t = self._marker("status", 0, Marker.TEXT_VIEW_FACING, (32, 25, 9), (0, 0, 1.6), WHITE)
        miss = math.hypot(r["est_x"] - r["x"], r["est_y"] - r["y"])
        t.text = (f"{r['state']}  t {r['t']:.0f} s  GPS {'ON' if r['gps'] else 'LOST'}\n"
                  f"estimate off by {miss:.2f} m, home {math.hypot(r['x'], r['y']):.2f} m away")
        out.append(t)
        self.live_pub.publish(MarkerArray(markers=out))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv", type=Path)
    p.add_argument("--speed", type=float, default=8, help="replay speed; 0 follows a flight as it is logged")
    a = p.parse_args()
    rclpy.init()
    view = Viewer()
    start, last, r = time.monotonic(), 0.0, None
    for r in rows(a.csv, a.speed == 0):
        view.add(r)
        if a.speed:
            time.sleep(max(0, start + r["t"] / a.speed - time.monotonic()))
        if time.monotonic() - last > 0.2:            # 5 Hz is plenty and keeps long paths cheap
            last = time.monotonic()
            view.publish(r)
    if r:
        view.publish(r)
        print(f"Flight over: {r['state']}, {math.hypot(r['x'], r['y']):.2f} m from home", flush=True)
    try:
        rclpy.spin(view.node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
