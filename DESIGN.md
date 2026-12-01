# Aisle Rover design

## 1. Project choice

The Addverb Robotics Engineer JD calls for modern C++, Python, Linux, ROS, tests, and the mathematical modeling, planning, and control of mobile robots. A rover sent to one warehouse shelf demonstrates those skills in a problem small enough to sketch. Its starting pose and shelf map are given. An unlisted box makes replanning necessary. The robot is a simulated two-wheel base.

## 2. Scope and acceptance criteria

| Floor layout | What should happen |
| --- | --- |
| Clear aisle | Drive directly from the start to the shelf, finish within 5 cm of its center, and stop. |
| Box and alternate aisle | Detect the box before contact, add its cell to the map, stop for a new plan, and follow the detour to the same shelf. |
| Box and no alternate aisle | Detect the box, exhaust the planner's legal moves, report `unreachable`, and remain stopped. |

Each map uses 1 m cells and four-way travel. The controller knows the shelves and the goal. Only the simulator knows the box position at startup. The simulator checks a circular robot footprint against the world after each motion step.

## 3. Architecture

```text
Python world (shelves + box) ── forward range ──► Python navigator
        ▲                                             │
        │                                      estimated pose + hit
        │                                             ▼
        │                                      known occupancy grid
        │                                             │
        │                                      C++17 A* planner
        │                                             │ cell centers
        │                                             ▼
        └── linear / angular velocity ◄──── waypoint controller
        └── left / right wheel travel ─────► wheel odometry ─► navigator

Terminal output and ROS 2 topics observe this same loop.
```

| Component | Contract and design decision |
| --- | --- |
| Planner | Takes a rectangular occupancy grid, start, and goal. Returns a shortest four-connected path including both endpoints, or reports no route. Unit edge costs make Manhattan distance an admissible heuristic. |
| Language boundary | Python invokes the C++ executable at startup and when a discovery blocks the route. Its text input can be replayed by hand. Ordinary motion ticks reuse the current path. |
| World and odometry | The world integrates commanded motion for a disk robot, casts one short forward ray, and reports ideal wheel travel. The navigator integrates wheel travel from a known start. Distances are meters, angles radians, and headings increase counterclockwise. |
| Controller | Turn toward the next cell center, then drive toward it. Cap speed and scale it down as the error shrinks. A discovery on the route emits a zero command for that tick and replans from the robot's current cell. |
| ROS 2 | A Python node publishes the known map, latest planned path, odometry, velocity command, and mission status. It runs the built-in simulator and has no connection to robot hardware. |
| Tests | GoogleTest checks planner behavior. Python checks geometry, control, sensor isolation, and each full mission. A ROS integration test uses a second node to receive actual messages. |

The simulated encoders have no slip or noise. Position tracking starts at a known pose. SLAM, legged locomotion, embedded firmware, and field acceptance on hardware remain outside this project's scope.
