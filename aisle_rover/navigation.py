"""Plan from the known map, turn and drive, then update from the next reading."""

from math import atan2, hypot

from . import planner
from .planner import Cell
from .world import Command, DT, Pose, SCENARIOS, STOP, World, beam_cell, center, odometry, wrap

ARRIVAL = 0.04      # meters from waypoint center
ALIGNMENT = 0.025   # radians
MAX_STEPS = 2000


def steer(pose: Pose, target: Cell) -> Command:
    x, y = center(target)
    dx, dy = x - pose.x, y - pose.y
    distance = hypot(dx, dy)
    if distance <= ARRIVAL:
        return STOP
    error = wrap(atan2(dy, dx) - pose.yaw)
    if abs(error) > ALIGNMENT:
        return Command(angular=max(-2.0, min(2.0, 3 * error)))
    return Command(linear=min(0.8, 2 * distance))


class Navigator:
    def __init__(self, width: int, height: int, shelves: set[Cell], start: Cell, goal: Cell):
        self.width, self.height = width, height
        self.occupied = set(shelves)
        self.pose = Pose(*center(start))
        self.goal = goal
        self.status = "moving"
        self.discoveries: list[Cell] = []
        self.plans: list[list[Cell]] = []
        self.replan()

    def grid(self) -> list[str]:
        return ["".join("#" if (x, y) in self.occupied else "." for x in range(self.width))
                for y in range(self.height)]

    def replan(self) -> None:
        # A sensor may discover that the destination itself is occupied.
        path = [] if self.goal in self.occupied else planner.plan(self.grid(), self.pose.cell, self.goal)
        self.plans.append(path)
        self.next_index = 0
        if not path:
            self.status = "unreachable"

    def command(self, reading: float | None) -> Command:
        if self.status != "moving":
            return STOP
        path = self.plans[-1]
        if reading is not None:
            hit = beam_cell(self.pose, reading)
            if hit not in self.occupied:
                self.occupied.add(hit)
                self.discoveries.append(hit)
                if hit in path[self.next_index:]:
                    self.replan()
                    return STOP
        while self.next_index < len(path):
            velocity = steer(self.pose, path[self.next_index])
            if velocity != STOP:
                return velocity
            self.next_index += 1
        self.status = "reached"
        return STOP


class Mission:
    def __init__(self, scenario: str):
        self.world = World(SCENARIOS[scenario])
        w = self.world
        self.nav = Navigator(w.width, w.height, w.shelves, w.start, w.goal)
        self.velocity = STOP
        self.steps = 0
        self.trail = [w.pose]

    def step(self) -> None:
        if self.nav.status != "moving":
            self.velocity = STOP
            return
        self.velocity = self.nav.command(self.world.forward_range())
        left, right = self.world.move(self.velocity)
        self.nav.pose = odometry(self.nav.pose, left, right)
        self.trail.append(self.world.pose)
        self.steps += 1
        if self.nav.status == "moving" and self.steps >= MAX_STEPS:
            self.nav.status = "timed_out"
            self.velocity = STOP

    def run(self) -> None:
        while self.nav.status == "moving":
            self.step()

    def summary(self) -> dict:
        x, y = center(self.world.goal)
        return {
            "status": self.nav.status,
            "replans": len(self.nav.plans) - 1,
            "discovered_cells": self.nav.discoveries,
            "distance_m": round(self.world.distance, 3),
            "goal_error_m": round(hypot(x - self.world.pose.x, y - self.world.pose.y), 4),
            "simulated_seconds": round(self.steps * DT, 1),
            "final_command": [self.velocity.linear, self.velocity.angular],
        }
