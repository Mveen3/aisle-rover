# Aisle Rover

A warehouse rover starts with a floor plan and a destination. On the way to the shelf, its forward sensor sees a box missing from the map. The rover stops, marks the occupied cell, and finds another route.

![Initial straight path and the recorded drive around the detected box](docs/route.png)

## Run the demo

From this directory on Linux with GNU Make, a C++17 compiler and Python 3.10 or newer, run

```bash
make demo
python3 -m aisle_rover.demo clear
python3 -m aisle_rover.demo blocked --json
```

The first command compiles the C++ planner and runs the detour. The terminal draws the route and prints distance, elapsed **simulation time**, and the final velocity. The demo uses the Python standard library and runs headlessly.

## Measured results

| Scenario | Mission outcome | Replans | Distance driven | Distance to goal at stop |
| --- | --- | ---: | ---: | ---: |
| Clear aisle | Reached shelf | 0 | 5.966 m | 3.38 cm |
| Box with alternate aisle | Reached shelf | 1 | 13.797 m | 3.43 cm |
| Box in the only aisle | Reported unreachable and stopped | 1 | 1.745 m | 4.255 m |

These are deterministic results from the three included layouts. In the detour, the rover first drives toward the box, then doubles back and takes the upper aisle. That explains why the recorded drive is longer than the six-meter initial plan. All three runs finished with zero commanded linear and angular velocity. The simulator checked the 0.20 m chassis radius against obstacles at every motion step.

## How the loop works

1. The C++17 A* planner receives the known walls, current cell, and goal. It returns a shortest sequence of neighboring free cells.
2. Python turns the rover toward the next cell center, drives toward it, and estimates the next pose from left and right wheel travel.
3. A forward beam senses up to 0.80 m. Python projects the measured range into the map using the estimated pose. A new occupied cell on the route causes a stop and a new call to A*.
4. Within 0.04 m of the final center, the controller declares arrival. An empty path produces an `unreachable` status and a zero command.

Read the design decisions and the acceptance criteria in [DESIGN.md](DESIGN.md). The source walkthrough, equations, interview questions, and resume wording are in the [handover](docs/HANDOVER.md).

## Run the tests

This delivered workspace includes a local ROS 2 Lyrical and GoogleTest runtime for the host's system Python. From a Bash shell in the project directory, run

```bash
source build/local-env.bash
make test ros-test PYTHON=/usr/bin/python3
```

For a fresh source checkout, `make test` requires the GoogleTest development libraries and `pkg-config` (Ubuntu packages `libgtest-dev` and `pkg-config`). For `make ros-test`, source a ROS 2 installation with `rclpy`, `std_msgs`, `geometry_msgs`, and `nav_msgs`. The binary dependencies under `build/` are local to the delivered workspace and can be regenerated from distribution packages. The source archive contains the project and documentation.

| Suite | Verified cases |
| --- | --- |
| GoogleTest | 6 C++ cases covering shortest paths, valid steps, start at goal, disconnected cells, grid shape, and invalid input |
| Python unittest | 9 cases covering wheel geometry, turning, sensor direction and range, footprint contact, planner exit codes, and the three missions |
| ROS 2 integration | 1 subscriber test receiving the changing map, both paths, odometry, velocity, and arrival status through ROS middleware |

The same suites passed through the installed ROS package using `colcon test` on Ubuntu 26.04 with ROS 2 Lyrical.

## Run as a ROS 2 package

In a standard ROS 2 Lyrical workspace, place this project under `src/aisle_rover/`. With ROS 2, colcon, ament CMake, the message packages, and the test dependencies in `package.xml` installed, run these commands from the workspace root.

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-select aisle_rover
source install/setup.bash
colcon test --packages-select aisle_rover --return-code-on-test-failure
colcon test-result --verbose
ros2 run aisle_rover rover_node --ros-args -p scenario:=detour
```

The node advances 0.1 simulated seconds per 0.01-second timer tick. Its message timestamps use the ROS node clock. At mission end it stops the timer and holds the final map, path, and status for late subscribers. Press Ctrl+C to exit. In the supplied workspace you can also start the same node with `/usr/bin/python3 -m aisle_rover.ros_node` after sourcing `build/local-env.bash`.

| Topic | ROS 2 type | What to inspect |
| --- | --- | --- |
| `/rover/map` | `nav_msgs/msg/OccupancyGrid` | Cell (4, 1) changes from free to occupied in the detour |
| `/rover/path` | `nav_msgs/msg/Path` | The replacement path passes through the upper aisle |
| `/rover/odom` | `nav_msgs/msg/Odometry` | Wheel-based pose in the map frame and velocity in the base frame |
| `/rover/cmd_vel` | `geometry_msgs/msg/Twist` | Linear movement, turns, then a stop |
| `/rover/status` | `std_msgs/msg/String` | `moving`, then `reached` or `unreachable` for the included layouts |

To read the final status from another sourced ROS terminal, use `ros2 topic echo /rover/status --qos-durability transient_local --once`. The map and path also retain their latest messages. Velocity and odometry are streams to watch while the rover is moving.

The simulator starts at a known pose on a known shelf map and uses ideal encoders and range readings. Its results demonstrate 2D mobile-robot software in simulation. Physical hardware, legged locomotion, and SLAM would require separate evidence.
