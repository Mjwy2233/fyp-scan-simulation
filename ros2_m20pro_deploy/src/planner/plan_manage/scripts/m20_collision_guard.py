"""Final M20 velocity check against recent filtered base_link returns (no ROS dependency)."""

from collections import deque
import math

import numpy as np


def cloud_xyz(msg):
    """Read the packed output of base_link_cloud_filter, including non-XYZ fields."""
    if (msg.header.frame_id != "base_link" or msg.height != 1 or not msg.width
            or msg.point_step < 12 or msg.width * msg.point_step != len(msg.data)):
        raise ValueError("expected nonempty packed base_link cloud")
    fields = {f.name: f for f in msg.fields}
    arrays = []
    for name in ("x", "y", "z"):
        f = fields.get(name)
        if f is None or f.datatype not in (7, 8):
            raise ValueError("expected floating point XYZ")
        dtype = np.dtype((">" if msg.is_bigendian else "<") + ("f4" if f.datatype == 7 else "f8"))
        if f.offset + dtype.itemsize > msg.point_step:
            raise ValueError("invalid point field")
        arrays.append(np.ndarray((msg.width,), dtype, msg.data, f.offset, (msg.point_step,)))
    points = np.column_stack(arrays)
    if not np.isfinite(points).all():
        raise ValueError("non-finite point")
    return points


class CollisionGuard:
    """Independent of the SCAN executor. All times here are monotonic seconds."""

    def __init__(self, timeout=0.35, memory=4.0, decel=0.65, reaction=0.25):
        if not all(math.isfinite(v) and v > 0 for v in (timeout, memory, decel, reaction)):
            raise ValueError("invalid guard limits")
        self.timeout, self.memory = timeout, memory
        self.decel, self.reaction = decel, reaction
        # Expire by capture time rather than frame count: 4 s is already
        # 40 frames at 10 Hz, and the merged scanner can run faster.
        self.frames = deque()
        self.pose = None
        self.stamp = None
        self.fault = "waiting_cloud"

    def update_pose(self, xyz, yaw):
        jumped = self.pose is not None and (math.dist(self.pose[:3], xyz) > 0.45 or
                                      abs(math.remainder(yaw - self.pose[3], 2*math.pi)) > 0.45)
        if jumped:
            self.frames.clear()
            self.fault = "pose_jump"
        self.pose = (*xyz, yaw)
        return jumped

    def observe(self, points, stamp, now, age):
        if self.pose is None or not len(points):
            self.fault = "waiting_pose_or_points"
            return
        if not math.isfinite(age) or not -0.10 <= age <= self.timeout:
            self.fault = "cloud_stamp"
            return
        if self.stamp is not None and stamp <= self.stamp:
            self.fault = "cloud_not_advancing"
            return
        self.stamp = stamp
        self.fault = ""
        px, py, pz, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        x, y, z = points.T
        keep = (x*x + y*y <= 2.0**2) & (z >= -0.35) & (z <= 0.32)
        x, y, z = x[keep], y[keep], z[keep]
        # Remember actual hit positions, never a body-relative shadow moving with the robot.
        world = np.column_stack((px + c*x - s*y, py + s*x + c*y, pz + z))
        self._expire(now)
        self.frames.append((now - max(0.0, age), world))

    def _expire(self, now):
        while self.frames and now - self.frames[0][0] > self.memory:
            self.frames.popleft()

    def health(self, now):
        if self.fault:
            return self.fault
        if not self.frames or now - self.frames[-1][0] > self.timeout:
            return "cloud_timeout"
        return ""

    def _swept(self, x, y, velocity, age):
        vx, vy, yaw_rate = velocity
        v = math.hypot(vx, vy)
        # Travel during command latency plus constant-deceleration stopping distance.
        dt = self.reaction + age + max(v / (2*self.decel), abs(yaw_rate) / 2.0)
        # No point farther away than the body radius plus arc length
        # can enter the sweep. Cull once before iterating over poses.
        nearby = x*x + y*y <= (math.hypot(0.49, 0.33) + v*dt)**2
        if not np.any(nearby):
            return False
        x, y = x[nearby], y[nearby]
        # Sweep the padded rectangle, including the corners during pure rotation.
        steps = max(1, math.ceil((v + 0.55*abs(yaw_rate)) * dt / 0.05))
        for i in range(steps + 1):
            t = dt * i / steps
            angle = yaw_rate * t
            c, s = math.cos(angle), math.sin(angle)
            if abs(yaw_rate) < 1e-5:
                dx, dy = vx*t, vy*t
            else:
                dx = (vx*s - vy*(1-c)) / yaw_rate
                dy = (vy*s + vx*(1-c)) / yaw_rate
            u, w = x - dx, y - dy
            if np.any((np.abs(c*u + s*w) <= 0.49) & (np.abs(-s*u + c*w) <= 0.33)):
                return True
        return False

    def check(self, now, command, measured, stair=False):
        reason = self.health(now)
        if reason or not any(command):
            return reason
        if not all(math.isfinite(v) and abs(v) <= 2.5 for v in (*command, *measured)):
            return "invalid_velocity"
        self._expire(now)
        if not self.frames:
            return "cloud_timeout"
        px, py, pz, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        # Reproject recent hits in all directions. An obstacle seen only once
        # can move from the front to the blind side while the body turns.
        lower = -0.10 if stair else -0.32
        wx, wy, wz = np.concatenate([pts for _, pts in self.frames]).T
        keep = (wz - pz >= lower) & (wz - pz <= 0.28)
        if np.any(keep):
            dx, dy = wx[keep] - px, wy[keep] - py
            x, y = c*dx + s*dy, -s*dx + c*dy
            age = now - self.frames[-1][0]
            if self._swept(x, y, command, age) or (any(measured) and self._swept(x, y, measured, age)):
                return "obstacle"
        return ""
