"""Match only supported, known ascending treads. Does not edit the live grid."""
import math

import numpy as np


def rotation_matrix(q):
    """Local to odometry frame, quaternion in ROS (x, y, z, w) order."""
    x, y, z, w = q
    k = 2. / (x*x+y*y+z*z+w*w)
    return np.array([[1-k*(y*y+z*z), k*(x*y-z*w), k*(x*z+y*w)],
                     [k*(x*y+z*w), 1-k*(x*x+z*z), k*(y*z-x*w)],
                     [k*(x*z-y*w), k*(y*z+x*w), 1-k*(x*x+y*y)]])


def _runs(path):
    """Straight, ascending ground segments only. Split at landings and bends."""
    i = 0
    while i+1 < len(path):
        a = path[i]
        d = path[i+1]-a
        length = np.linalg.norm(d[:2])
        if length < .04 or not .18*length <= d[2] <= .70*length:
            i += 1
            continue
        axis, grade = d[:2]/length, d[2]/length
        i += 1
        while i+1 < len(path):
            step = path[i+1]-path[i]
            along = step[:2] @ axis
            delta = path[i+1]-a
            if (along <= 0. or along < .995*np.linalg.norm(step[:2]) or
                    abs(step[2]/along-grade) > .09 or abs(delta[2]-grade*(delta[:2] @ axis)) > .05):
                break
            i += 1
        if 1.4 <= np.linalg.norm(path[i, :2]-a[:2]) <= 12.:
            yield a, path[i]


def build_flights(points, path, zones, body_height):
    if points is None or not zones or len(path) < 2:
        return []
    path = np.asarray(path, dtype=float)
    if not np.isfinite(path).all() or path.shape != (len(path), 3):
        return []
    flights = []
    for a, b in _runs(path):
        candidates = [z for z in zones if all(
            z[dim+"_min"] <= v <= z[dim+"_max"] for p in (a, b)
            for dim, v in zip("xyz", p))]
        if len(candidates) != 1:
            continue
        flight = Flight(points, a, b, candidates[0]["id"], body_height)
        if flight.supported:
            flights.append(flight)
        if len(flights) >= 12:
            break
    return flights


class Flight:
    """A small lookup per flight. Axes are run, elevation and lateral position."""
    def __init__(self, points, a, b, zone_id, body_height):
        self.zone_id = zone_id
        self.a, self.height = a, body_height
        self.length = float(np.linalg.norm(b[:2]-a[:2]))
        self.grade = (b[2]-a[2])/self.length
        self.u = (b[:2]-a[:2])/self.length
        self.n = np.array([-self.u[1], self.u[0]])
        self.heading = math.atan2(*self.u[::-1])
        self.supported = False
        # Filter before projecting. Only the central strip can be terrain.
        lo, hi = np.minimum(a, b)-.5, np.maximum(a, b)+.5
        local = points[np.all((points >= lo) & (points <= hi), axis=1)]-a
        x, y, z = local[:, :2] @ self.u, local[:, :2] @ self.n, local[:, 2]
        ok = (x >= -.01) & (x <= self.length+.01) & (np.abs(y) < .48) & (np.abs(z-self.grade*x) <= .105)
        x, y, z = x[ok], y[ok], z[ok]
        if not len(x):
            return
        ix, iy, iz = self._index(x, y, z)
        # A pole, package, wall or narrow patch in the prior must not
        # become a tread. Require the same height across both wheel tracks.
        rows = np.zeros((int(self.length*40)+8, int((b[2]-a[2])*50)+20, 8), bool)
        for dx in (-1, 0, 1):
            for dz in (-1, 0, 1):
                rows[ix+dx, iz+dz, np.clip(((y+.4)*10).astype(int), 0, 7)] = True
        valid = rows[ix, iz]
        mask = (valid.sum(axis=1) >= 5) & valid[:, :2].any(axis=1) & valid[:, -2:].any(axis=1)
        if not mask.any():
            return
        # Reject partially surveyed runs rather than extending a plane through a gap.
        coverage = np.diff(np.r_[0., np.sort(x[mask]), self.length])
        if coverage.max() > .15:
            return
        self.supported = True
        self.lookup = np.zeros((*rows.shape[:2], 25), bool)
        ix, iy, iz = ix[mask], iy[mask], iz[mask]
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    self.lookup[ix+dx, iz+dz, iy+dy] = True

    @staticmethod
    def _index(x, y, z):
        return (np.rint(x*40).astype(int)+3, np.rint(y*20).astype(int)+12,
                np.rint(z*50).astype(int)+9)

    def position(self, pose, preview=False):
        delta = np.asarray(pose[:3])-self.a
        x, y = delta[:2] @ self.u, delta[:2] @ self.n
        dz = delta[2]-self.height-self.grade*np.clip(x, 0., self.length)
        angle = abs(math.remainder(pose[3]-self.heading, 2*math.pi))
        # Tag supported returns in the incoming flight while looking
        # across a landing. Do not authorize a turn or climb from this pose.
        if preview and -1.4 <= x <= .10 and abs(y) <= .65 and abs(dz) <= .13:
            return x, y, dz, angle
        if -.65 <= x <= self.length+.15 and abs(y) <= .16 and abs(dz) <= .13 and angle <= .32:
            return x, y, dz, angle
        return None

    def classify(self, world, progress):
        """Return matched tread samples, extra obstacle hits and scan support."""
        d = world-self.a
        x, y, z = d[:, :2] @ self.u, d[:, :2] @ self.n, d[:, 2]
        residual = z-x*self.grade
        inside = (x >= 0.) & (x <= self.length) & (np.abs(y) < .48)
        candidate = inside & (np.abs(residual) <= .115)
        match = np.zeros(len(d), bool)
        ix, iy, iz = self._index(x[candidate], y[candidate], z[candidate])
        match[candidate] = self.lookup[ix, iz, iy]
        # Never infer ground merely from absence of hits. Demand live agreement
        # across the path, at several different distances in front of the robot.
        ahead = (x > progress+.25) & (x < progress+1.55)
        seen = match & ahead
        confident = (seen.sum() >= 8 and np.ptp(x[seen]) >= .28 and
                     y[seen].min() < -.12 and y[seen].max() > .12)
        # Low, unmodelled protrusions and head-height obstacles may be
        # outside the old body-relative slice when pointed up the stairs.
        extra = inside & ~match & (residual > .08) & (residual <= .85)
        # Only accelerate over a continuous, recently surveyed stretch.
        # Gaps or narrow, one-sided patches shorten the available braking room.
        reach = progress
        if confident:
            for edge in np.arange(.48, 1.51, .16):
                strip = seen & (x > progress+edge-.08) & (x < progress+edge+.18)
                if not ((strip & (y < -.12)).any() and (strip & (y > .12)).any()):
                    break
                reach = min(progress+edge, x[strip].max())
        # Just before the next riser even a 12 cm object may sit below
        # the residual gate. Also compare to the local tread under the hit.
        low = inside & ~match & (residual >= -.04) & (residual <= .08)
        if low.any():
            ix, iy, iz = self._index(x[low], y[low], z[low])
            extra[low] = np.logical_or.reduce([self.lookup[ix, np.maximum(0, iz-dz), iy]
                                               for dz in range(4, 10)])
        return match, extra, confident, reach
