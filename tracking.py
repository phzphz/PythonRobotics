"""Rear-axle bicycle model and steering laws. Metres, seconds and radians."""

from dataclasses import dataclass
from math import atan2, cos, isfinite, pi, radians, sin, tan

Point = tuple[float, float]


def wrap(angle: float) -> float:
    """Smallest signed angle, positive counterclockwise."""
    return (angle + pi) % (2 * pi) - pi


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float = 0.0

    def left_component(self, dx: float, dy: float) -> float:
        """Project a world vector onto the car's left-pointing unit vector."""
        return -sin(self.yaw) * dx + cos(self.yaw) * dy


@dataclass(frozen=True)
class Bicycle:
    wheelbase: float = 2.9
    dt: float = 0.1
    steer_limit: float = radians(30)

    def __post_init__(self):
        if not all(isfinite(x) and x > 0 for x in (self.wheelbase, self.dt, self.steer_limit)):
            raise ValueError("Model parameters must be positive and finite")
        if self.steer_limit >= pi / 2:
            raise ValueError("Steering limit must be below 90 degrees")

    def front_axle(self, rear: Pose) -> Point:
        return (rear.x + self.wheelbase * cos(rear.yaw),
                rear.y + self.wheelbase * sin(rear.yaw))

    def step(self, rear: Pose, speed: float, command: float, *,
             duration: float | None = None) -> tuple[Pose, float]:
        """Apply the common steering limit and advance one forward Euler step."""
        duration = self.dt if duration is None else duration
        if not 0 < duration <= self.dt:
            raise ValueError("A partial step must be positive and no longer than dt")
        if speed < 0 or not all(isfinite(x) for x in (speed, command, rear.x, rear.y, rear.yaw)):
            raise ValueError("Expected a finite state, finite steering and forward speed")
        steer = max(-self.steer_limit, min(self.steer_limit, command))
        distance = speed * duration
        next_rear = Pose(
            rear.x + distance * cos(rear.yaw),
            rear.y + distance * sin(rear.yaw),
            wrap(rear.yaw + distance * tan(steer) / self.wheelbase),
        )
        return next_rear, steer


def pure_pursuit(car: Bicycle, rear: Pose, target: Point) -> float:
    """Aim at a forward target. The chord length is measured from the rear axle."""
    dx, dy = target[0] - rear.x, target[1] - rear.y
    distance_squared = dx * dx + dy * dy
    if distance_squared == 0:
        raise ValueError("Pure Pursuit needs a target distinct from the rear axle")
    return atan2(2 * car.wheelbase * rear.left_component(dx, dy), distance_squared)


def stanley(car: Bicycle, rear: Pose, speed: float, nearest: Point,
            road_yaw: float, gain: float) -> float:
    """Correct the heading and the signed displacement from the front axle."""
    fx, fy = car.front_axle(rear)
    toward_path = rear.left_component(nearest[0] - fx, nearest[1] - fy)
    return wrap(road_yaw - rear.yaw) + atan2(gain * toward_path, speed)
