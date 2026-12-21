"""Final M20 velocity check against recent filtered base_link returns (no ROS dependency)."""

from collections import deque
import math

import numpy as np

from m20_stair_terrain import rotation_matrix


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
        self.flights = []
        self.reach = 0.
        self.poses = deque(maxlen=64)
        self.confirmed = None
        self.matches = 0
        self.extra_hits = 0
        self.zone_id = None
        self.stamp = None
        self._stale_stamp_streak = 0
        self.fault = "waiting_cloud"

    def update_pose(self, xyz, yaw, quaternion=None, stamp=None):
        jumped = self.pose is not None and (math.dist(self.pose[:3], xyz) > 0.45 or
                                      abs(math.remainder(yaw - self.pose[3], 2*math.pi)) > 0.45)
        if jumped:
            self.frames.clear()
            self.poses.clear()
            self.confirmed = None
            self.fault = "pose_jump"
        self.pose = (*xyz, yaw)
        if quaternion is not None and stamp is not None:
            self.poses.append((stamp, self.pose, quaternion))
        return jumped

    def flight_state(self):
        f = self.confirmed
        if f is not None and f.zone_id == self.zone_id and f in self.flights:
            return f.position(self.pose)
        return None

    def stays_centered(self):
        """Coast straight only if the current heading stays inside the lane."""
        state = self.flight_state()
        if not state:
            return False
        x, y, _, angle = state
        remaining = self.confirmed.length - x
        end_y = y+math.tan(self.pose[3]-self.confirmed.heading)*remaining
        return angle < .10 and max(abs(y), abs(end_y)) < .08

    def up_limit(self, now, cruise, slow):
        state = self.flight_state()
        if (not state or cruise <= slow or self.health(now) or
                now-self.frames[-1][0] > .16):
            return slow
        x, y, dz, angle = state
        if x < -.15 or abs(y) > .10 or abs(dz) > .10 or angle > .15:
            return slow
        # Return to the slow profile before the landing, even when a local
        # spline still commands a straight line. Allow for command latency.
        # Measure from the leading edge, not the centre. Reserve 10 cm
        # for sampling at the last observed tread and command discretization.
        if self.reach-x < .80 and self.confirmed.length-x > 1.:
            return slow
        room = min(self.confirmed.length, self.reach)-x-.49-.10
        t = self.reaction + now-self.frames[-1][0]
        dv = t*self.decel
        return max(slow, min(cruise, math.sqrt(dv*dv+2*self.decel*max(0., room)+slow**2)-dv))

    def observe(self, points, stamp, now, age):
        if self.pose is None or not len(points):
            self.fault = "waiting_pose_or_points"
            return
        if not math.isfinite(age) or not -0.10 <= age <= self.timeout:
            self.fault = "cloud_stamp"
            return
        if self.stamp is not None and stamp <= self.stamp:
            self._stale_stamp_streak += 1
            if self._stale_stamp_streak >= 3:
                self.fault = "cloud_not_advancing"
            return
        self._stale_stamp_streak = 0
        self.stamp = stamp
        self.fault = ""
        self.confirmed = None
        self.matches = self.extra_hits = 0
        pose = self.pose
        rotation = None
        synced = False
        if self.poses:
            when, pose, q = min(self.poses, key=lambda sample: abs(sample[0]-stamp))
            synced = abs(when-stamp) <= .05
            rotation = rotation_matrix(q)
        if rotation is None:
            c, s = math.cos(pose[3]), math.sin(pose[3])
            rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        # Apply pitch and roll before the height gate. A yaw-only transform
        # writes treads and rails into memory at the wrong height on a slope.
        local = points @ rotation.T
        near = (local[:, 0]**2 + local[:, 1]**2 <= 2.**2)
        local = local[near]
        world = local + pose[:3]
        # 实时避障高程：离地 0.20~0.60m（base_link 离地 0.50m -> [-0.30, +0.10]）
        raw = (local[:, 2] >= -.30) & (local[:, 2] <= .10)
        flight, terrain, extra = None, None, None
        if synced and self.flights:
            candidates = [(f, f.position(pose, preview=True)) for f in self.flights]
            active = [(f, p) for f, p in candidates if p is not None]
            if len(active) == 1:
                flight, state = active[0]
                terrain, extra, confident, self.reach = flight.classify(world, state[0])
                if confident:
                    self.confirmed = flight
                    self.matches = int(terrain.sum())
                self.extra_hits = int(extra.sum())
        hits = world[raw]
        # Keep the unmodified returns for the fallback guard. Never relabel
        # hits from another flight or an earlier route as known terrain.
        reduced = hits if self.confirmed is None else world[raw & ~terrain]
        obstacles = None if extra is None or not extra.any() else world[extra]
        self._expire(now)
        self.frames.append((now-max(0., age), hits, flight, reduced, obstacles))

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
        nearby = x*x + y*y <= (math.hypot(0.43, 0.27) + v*dt)**2
        if not np.any(nearby):
            return False
        x, y = x[nearby], y[nearby]
        # Sweep the body rectangle (0.86m x 0.54m, matching M20 0.82m x 0.51m + ~2cm margin).
        # Require >= 3 points inside footprint to avoid single-point floor/dust false stops.
        steps = max(1, math.ceil((v + 0.50*abs(yaw_rate)) * dt / 0.05))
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
            if int(np.count_nonzero((np.abs(c*u + s*w) <= 0.43) & (np.abs(-s*u + c*w) <= 0.27))) >= 3:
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
        # 实时避障高程：离地 0.20~0.60m（base_link 离地 0.50m -> [-0.30, +0.10]）
        lower = -0.30
        active = self.confirmed if stair and self.flight_state() else None
        wx, wy, wz = np.concatenate([reduced if active is not None and active is f else raw
                                   for _, raw, f, reduced, _ in self.frames]).T
        keep = (wz - pz >= lower) & (wz - pz <= 0.10)
        more = [obs for _, _, _, _, obs in self.frames if obs is not None]
        if np.any(keep) or more:
            dx, dy = wx[keep] - px, wy[keep] - py
            if more:
                hits = np.concatenate(more)
                # Do not creep up to a low obstacle by repeatedly reducing
                # the speed request after a stop. Retain a 15 cm front gap.
                if stair and command[0] > 0.:
                    ax, ay = hits[:, 0]-px, hits[:, 1]-py
                    front = c*ax + s*ay
                    if np.any((front >= 0.) & (front < .64) & (np.abs(-s*ax+c*ay) < .33)):
                        return "obstacle"
                dx, dy = np.r_[dx, hits[:, 0]-px], np.r_[dy, hits[:, 1]-py]
            x, y = c*dx + s*dy, -s*dx + c*dy
            age = now - self.frames[-1][0]
            if self._swept(x, y, command, age) or (any(measured) and self._swept(x, y, measured, age)):
                return "obstacle"
        return ""
