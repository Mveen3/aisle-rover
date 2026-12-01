"""Run one warehouse mission in the terminal."""

import argparse
import json

from .navigation import Mission
from .world import SCENARIOS


def floorplan(mission: Mission) -> str:
    world = mission.world
    visited = {pose.cell for pose in mission.trail}
    rows = []
    for y in reversed(range(world.height)):
        row = []
        for x in range(world.width):
            cell = (x, y)
            if cell == world.pose.cell:
                char = "R"
            elif cell in mission.nav.discoveries:
                char = "B"
            elif cell == world.start:
                char = "S"
            elif cell == world.goal:
                char = "G"
            elif cell in visited:
                char = "*"
            else:
                char = "#" if cell in mission.nav.occupied else "."
            row.append(char)
        rows.append("".join(row))
    return "\n".join(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=SCENARIOS, default="detour", nargs="?")
    parser.add_argument("--json", action="store_true", help="print machine-readable results")
    args = parser.parse_args()
    mission = Mission(args.scenario)
    mission.run()
    stats = mission.summary()
    if args.json:
        print(json.dumps(stats, indent=2))
    else:
        print(floorplan(mission))
        print("S start   G goal   R rover   * traveled   # shelf/wall   B detected box")
        for cell in mission.nav.discoveries:
            print(f"Forward sensor located an obstacle in cell {cell}.")
        if mission.nav.status == "unreachable":
            print("No free route to the goal. Rover stopped.")
        print(f"{args.scenario}: {stats['status']} | {stats['replans']} replans | "
              f"{stats['distance_m']:.2f} m traveled | {stats['simulated_seconds']} s simulated")
        print(f"Distance to goal: {stats['goal_error_m']:.3f} m | final velocity: {stats['final_command']}")
    return 2 if mission.nav.status == "timed_out" else 0


if __name__ == "__main__":
    raise SystemExit(main())
