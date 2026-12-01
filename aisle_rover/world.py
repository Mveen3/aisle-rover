"""A one-meter grid, an ideal forward range sensor and a circular two-wheel robot."""

from dataclasses import dataclass
from math import atan2, cos, floor, hypot, sin

from .planner import Cell

DT = 0.1            # seconds per simulation step
TRACK = 0.36        # meters between wheels
RADIUS = 0.20       # meters
RANGE = 0.80        # sensor reach in meters from chassis center
RAY_STEP = 0.01     # distance between beam samples, in meters

# ASCII maps are drawn north-up. Coordinates and planner rows start in the southwest.
DETOUR = ("#########", "#.......#", "#.#####.#", "#S..B..G#", "#########")
SCENARIOS = {
    "clear": tuple(row.replace("B", ".") for row in DETOUR),
    "detour": DETOUR,
    "blocked": ("#########", "#S..B..G#", "#########"),
}


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float = 0.0

    @property
    def cell(self) -> Cell:
        return floor(self.x), floor(self.y)


@dataclass(frozen=True)
class Command:
    linear: float = 0.0
    angular: float = 0.0


STOP = Command()


def center(cell: Cell) -> tuple[float, float]:
    return cell[0] + 0.5, cell[1] + 0.5


def wrap(angle: float) -> float:
    return atan2(sin(angle), cos(angle))


def advance(pose: Pose, distance: float, turn: float) -> Pose:
    """Integrate a constant-curvature planar motion, including a straight line."""
    half = turn / 2
    chord = distance * (sin(half) / half if abs(half) > 1e-9 else 1.0)
    return Pose(pose.x + chord * cos(pose.yaw + half),
                pose.y + chord * sin(pose.yaw + half), wrap(pose.yaw + turn))


def odometry(pose: Pose, left: float, right: float) -> Pose:
    return advance(pose, (left + right) / 2, (right - left) / TRACK)


def beam_cell(pose: Pose, distance: float) -> Cell:
    return floor(pose.x + distance * cos(pose.yaw)), floor(pose.y + distance * sin(pose.yaw))


class World:
    def __init__(self, layout: tuple[str, ...]):
        self.layout = tuple(reversed(layout))
        self.width, self.height = len(layout[0]), len(layout)
        cells = {(x, y): char for y, row in enumerate(self.layout) for x, char in enumerate(row)}
        self.shelves = {cell for cell, char in cells.items() if char == "#"}
        self.obstacles = self.shelves | {cell for cell, char in cells.items() if char == "B"}
        self.start = next(cell for cell, char in cells.items() if char == "S")
        self.goal = next(cell for cell, char in cells.items() if char == "G")
        self.pose = Pose(*center(self.start))
        self.distance = 0.0

    def forward_range(self) -> float | None:
        for sample in range(1, round(RANGE / RAY_STEP) + 1):
            distance = sample * RAY_STEP
            if beam_cell(self.pose, distance) in self.obstacles:
                return distance
        return None

    def touches_obstacle(self, pose: Pose) -> bool:
        for x, y in self.obstacles:
            dx = max(x - pose.x, 0, pose.x - (x + 1))
            dy = max(y - pose.y, 0, pose.y - (y + 1))
            if hypot(dx, dy) <= RADIUS:
                return True
        return False

    def move(self, command: Command) -> tuple[float, float]:
        distance, turn = command.linear * DT, command.angular * DT
        next_pose = advance(self.pose, distance, turn)
        if self.touches_obstacle(next_pose):
            raise RuntimeError("simulated chassis contacted an obstacle")
        self.pose = next_pose
        self.distance += abs(distance)
        return distance - turn * TRACK / 2, distance + turn * TRACK / 2
