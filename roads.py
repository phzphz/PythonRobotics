"""Reference polylines, continuous projections and targets for the bend study."""
from dataclasses import dataclass
from math import ceil, cos, copysign, pi, sin, sqrt

import numpy as np
from scipy.integrate import cumulative_trapezoid

from tracking import Point, Pose


@dataclass(frozen=True)
class Projection:
    point: Point
    s: float
    yaw: float
    error: float
    segment: int


class Road:
    """A non-intersecting route with straight entry and exit, plus a control-only extension."""

    def __init__(self, name, xy, yaw, curvature, exit_m):
        self.name = name
        self.xy = np.asarray(xy, dtype=float)
        self.yaw = np.unwrap(yaw)
        self.curvature = np.asarray(curvature)
        delta = np.diff(self.xy, axis=0)
        ds = np.hypot(delta[:, 0], delta[:, 1])
        if len(ds) == 0 or np.any(ds <= 0) or not np.isfinite(ds).all():
            raise ValueError("Road segments must have positive finite length")
        self.s = np.r_[0.0, ds.cumsum()]
        self.length = float(self.s[-1])
        self.exit_m = exit_m
        self.tangent = np.array([cos(self.yaw[-1]), sin(self.yaw[-1])])
        # Scoring uses the finite polyline. Both controllers can see beyond the finish.
        self.points = np.vstack([self.xy, self.xy[-1] + 10 * self.tangent])
        self.vectors = np.diff(self.points, axis=0)
        self.sizes = np.r_[ds, 10.0]
        self.unit = self.vectors / self.sizes[:, None]

    def project(self, point: Point, *, extended=False) -> Projection:
        count = len(self.sizes) if extended else len(self.sizes) - 1
        base = self.points[:count]
        u = self.unit[:count]
        dx, dy = point[0] - base[:, 0], point[1] - base[:, 1]
        along = np.clip(dx * u[:, 0] + dy * u[:, 1], 0.0, self.sizes[:count])
        distances_sq = (dx - u[:, 0] * along)**2 + (dy - u[:, 1] * along)**2
        i = int(distances_sq.argmin())
        s = float(self.s[i] + along[i])
        foot = base[i] + along[i] * u[i]
        yaw = float(np.interp(s, self.s, self.yaw))
        side = u[i, 0] * dy[i] - u[i, 1] * dx[i]
        error = copysign(sqrt(distances_sq[i]), side)
        return Projection((float(foot[0]), float(foot[1])), s, yaw, error, i)

    def preview(self, rear: Pose, foot: Projection, radius: float) -> Point:
        """First forward exit of the lookahead circle, starting at the projection."""
        if radius <= 0:
            raise ValueError("Lookahead must be positive")
        if abs(foot.error) >= radius:
            # Same fallback as the straight-line implementation.
            s = foot.s + radius
            i = int(np.searchsorted(self.s, s, side="right") - 1)
            target = self.points[i] + self.unit[i] * (s - self.s[i])
        else:
            j = foot.segment + 1
            x, y = self.points[j:].T
            outside = np.flatnonzero((x - rear.x)**2 + (y - rear.y)**2 >= radius**2)
            if not len(outside):
                raise ValueError("Lookahead exceeds the route extension")
            i = j + int(outside[0]) - 1
            # Solve the segment-circle intersection for the outgoing root.
            ax, ay = self.points[i] - (rear.x, rear.y)
            ux, uy = self.unit[i]
            cross = ax * uy - ay * ux
            along = -(ax * ux + ay * uy) + sqrt(max(0.0, radius**2 - cross**2))
            target = self.points[i] + along * self.unit[i]
        return float(target[0]), float(target[1])

    def gate_distance(self, rear: Pose) -> float:
        return float((np.array([rear.x, rear.y]) - self.xy[-1]) @ self.tangent)


def _s_bend(length, peak_yaw):
    """Integrate the unit tangent with heading peak_yaw * sin(pi*s/length)^2."""
    s = np.linspace(0, length, ceil(length / 0.005) + 1)
    yaw = peak_yaw * np.sin(pi * s / length)**2
    k = peak_yaw * pi / length * np.sin(2 * pi * s / length)
    x = cumulative_trapezoid(np.cos(yaw), s, initial=0)
    y = cumulative_trapezoid(np.sin(yaw), s, initial=0)
    return np.column_stack((s, x, y, yaw, k))


def _lane_change(length, shift):
    """Quintic lateral shift with zero slope and curvature at each join."""
    x = np.linspace(0, length, ceil(length / 0.005) + 1)
    u = x / length
    y = shift * u**3 * (10 - 15*u + 6*u**2)
    dy = 30 * shift * u**2 * (1 - u)**2 / length
    ddy = 60 * shift * u * (1 - u) * (1 - 2*u) / length**2
    s = cumulative_trapezoid(np.hypot(1, dy), x, initial=0)
    return np.column_stack((s, x, y, np.arctan(dy), ddy / (1 + dy**2)**1.5))


def _arc(radius, angle):
    yaw = np.linspace(0, angle, ceil(radius * angle / 0.005) + 1)
    return np.column_stack((radius * yaw, radius * np.sin(yaw),
                            radius * (1 - np.cos(yaw)), yaw, np.full_like(yaw, 1/radius)))


def make_road(name, spacing=0.1, entry=12.0, exit_m=18.0):
    """Each piece has its own uniform arc-length grid, retaining the joins."""
    if not all(np.isfinite(x) and x > 0 for x in (spacing, entry, exit_m)):
        raise ValueError("Sampling and straight lengths must be positive")
    if name == "arc":
        parts = [_arc(15.0, pi/2)]
    elif name == "s_bend":
        parts = [_s_bend(48.0, pi/3)]
    elif name == "lane_changes":
        parts = [_lane_change(16.0, shift) for shift in (3.5, -3.5, 3.5)]
    elif name == "practice":
        parts = [_s_bend(32.0, -0.70), _s_bend(26.0, 0.44)]
    else:
        raise ValueError(f"Unknown road {name}")

    def straight(length):
        return np.array([[0, 0, 0, 0, 0], [length, length, 0, 0, 0]], dtype=float)

    pieces = []
    origin = np.zeros(2)
    heading = 0.0
    for part in [straight(entry), *parts, straight(exit_m)]:
        length = part[-1, 0]
        grid = np.linspace(0, length, ceil(length / spacing) + 1)
        x, y, yaw, k = (np.interp(grid, part[:, 0], col) for col in part.T[1:])
        c, s = cos(heading), sin(heading)
        xy = np.column_stack((c*x - s*y, s*x + c*y)) + origin
        block = np.column_stack((xy, heading + yaw, k))
        if pieces:
            pieces[-1][-1, 3] = k[0]  # Outgoing curvature at a join.
        pieces.append(block[1:] if pieces else block)
        origin = xy[-1]
        heading += yaw[-1]
    path = np.vstack(pieces)
    return Road(name, path[:, :2], path[:, 2], path[:, 3], exit_m)


def geometry(road):
    ds = np.diff(road.s)
    max_k = float(np.max(np.abs(road.curvature)))
    return dict(road=road.name, length_m=road.length, points=len(road.xy),
                min_spacing_m=float(ds.min()), max_spacing_m=float(ds.max()),
                min_radius_m=1 / max_k, peak_curvature_per_m=max_k)
