# Project handover

## A five-minute walkthrough

1. Run `make demo` from the project directory. Find the box, the explored dead end, and the upper aisle on the printed map. The `R` marks the rover's final cell.
2. Open `aisle_rover/world.py`. Read the five lines of the `DETOUR` layout. The world knows both the shelves and the box. The navigator receives only a copy of the shelves. The beam returns a distance to its first occupied sample.
3. Open `cpp/planner.cpp` and follow the priority queue from start to goal. Each move costs one. A* prioritizes distance already traveled plus estimated distance remaining. The parent of each cell lets it reconstruct the path.
4. Read `steer`, `Navigator.command`, then `Mission.step` in `aisle_rover/navigation.py`. One tick reads the sensor, chooses a velocity, moves the simulated body, and integrates wheel travel into the estimated pose.
5. Compare `python3 -m aisle_rover.demo blocked` with the detour. Both discover the same box. In the single-aisle map A* exhausts its queue, so the rover stays stopped. The ROS subscriber test shows how another component can observe the same behavior.

## Three calculations to know

- **A* score.** For a candidate cell, `f = g + h`. Here `g` is the number of moves so far and `h = abs(x - goal_x) + abs(y - goal_y)`. One move can reduce only one coordinate difference by one. Walls may increase the real distance, so this estimate never overstates the remaining cost.
- **Wheel odometry.** Let `L` and `R` be the distances traveled by the left and right wheels in a tick, with track width `b = 0.36 m`. Forward travel is `(R + L) / 2` and heading change is `(R - L) / b`. Equal wheel distances drive straight. Equal and opposite distances turn the robot in place.
- **Range to grid.** From pose `(x, y, θ)` and measured range `r`, the hit point is `(x + r cos θ, y + r sin θ)`. Taking the floor of each coordinate gives the occupied cell on this one-meter grid.

## Questions an interviewer may ask

**Why does the rover return toward the start?** The shelves seal off the upper aisle everywhere except its ends. At detection the rover has already passed the left opening. Reaching the goal requires backtracking to that opening.

**Why use A* here?** Breadth-first search would also give a shortest route on this unit-cost grid. A* adds a goal-directed estimate and keeps the design simple. The project measures path validity and mission outcomes. It makes no claim about beating BFS on runtime.

**Why split C++ and Python?** C++ owns one independently testable algorithm. Python handles the experiment, turns range readings into map updates, and exposes the run through ROS. The text interface is easy to debug, and the planner is called only when the route changes or the mission starts.

**How do you know the rover actually sensed the box?** The acceptance test checks that the first path crosses a cell missing from the navigator's occupied set. It then checks that a sensor update adds that cell, the command goes to zero, the new path avoids it, and the recorded drive crosses the upper aisle.

**What would change on hardware?** Wheel slip and range errors would affect the estimated pose and hit cell. Braking distance, timestamps, sensor placement, and footprint clearance would need measurement. A first field test would use a marked aisle and compare measured stopping distance and final pose against ground truth. The current tests use ideal sensors and instantaneous velocity changes.

## Explain it in 30 seconds

“The rover starts with a shelf map and uses A* to plan a route. Python drives a simulated differential-drive base from waypoint to waypoint and tracks its position from the wheels. When a forward range reading reveals an unexpected box, the rover stops, marks that cell occupied, and asks A* for a new path. In the demo it reaches the shelf through the upper aisle. When I remove that aisle, it reports the goal is unreachable and stays stopped.”

## Application form

**Project title** — Aisle Rover | Warehouse Robot Navigation Simulator

**Technologies** — C++17, Python, ROS 2, Linux, GoogleTest, CMake/colcon

**Resume bullets**

- Built a 2D warehouse rover simulator with C++17 A* path planning, Python differential-drive control and wheel odometry, and ROS 2 navigation topics.
- Verified obstacle detection, replanning, and stopping behavior across three simulated layouts with 16 automated tests. The detour run reached the goal after one replan with 3.43 cm of final position error.

**One-line form entry** — Built a C++17/Python warehouse rover simulator that detects an unmapped obstacle, replans with A*, and publishes its path and wheel odometry through ROS 2.

## Reproduce the evidence

Run the three demos with `--json` for the recorded distances and final commands. Rebuild the planner with `make` after editing C++. The test commands and expected cases are in the [README](../README.md). To regenerate the figure after changing a layout, use a Python environment with Matplotlib and run `python -m scripts.plot_route` from the project root.

The ROS node uses the standard path and odometry definitions. The C++ tests use GoogleTest assertions. [ROS path definition](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Path.msg) · [ROS odometry definition](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg) · [GoogleTest primer](https://google.github.io/googletest/primer.html)
