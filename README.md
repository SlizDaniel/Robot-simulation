# Robot Simulator

A C++17 simulator for a rectangular mobile robot in a 2D world. It includes a reusable library, a terminal demo, an HTTP server, and a browser scene editor. The robot can drive straight or along an arc, sense obstacles and walls with simulated distance sensors, and use a reactive obstacle avoidance controller.

## Build

You need a C++17 compiler and CMake 3.16 or newer. CMake downloads nlohmann/json, cpp-httplib, and (when tests are enabled) GoogleTest during the first configuration.

From the repository root:

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --parallel
```

This builds the `robot_simulator` library, `robot_simulator_app` terminal demo, `robot_simulator_server`, and `robot_simulator_tests`. Use `-DBUILD_TESTING=OFF` if you do not need the C++ tests.

## Run the demos

Terminal demo:

```bash
./build/robot_simulator_app
```

It runs a fixed scene with three ultrasonic distance sensors and the obstacle avoidance controller, printing each step and sensor reading. It takes no command line arguments.

Browser demo: start the server **from the repository root**, then open <http://127.0.0.1:8080/>.

```bash
./build/robot_simulator_server
```

The browser UI lets you edit or import a scene, initialize it, and then send the robot to a goal, explore toward an unseen one, scan, or drive it manually. It shows the map the robot has built, the planned route, sensor readings, and recorded trajectory, and can hide the true obstacles. The server holds one session in memory; restarting it clears that session. The UI can export a scene to JSON for later import. See [frontend/README.md](frontend/README.md) for UI details.

### Navigation demonstration

In the browser, import [`scenarios/navigation_detour.json`](scenarios/navigation_detour.json), select **Initialize**, enter goal `X = 4.5`, `Y = 0.5`, then select **Wyznacz trasę** and **Start**. The planned route bends around the obstacle; the trajectory shows the robot's actual movement and ends with `GoalReached` within 0.05 scene units of the goal.

To see an unreachable goal, import [`scenarios/navigation_unreachable.json`](scenarios/navigation_unreachable.json) and initialize it. First plan a reachable goal at `(-3.5, 0.5)`, then request `(4.5, 0.5)`. The second request returns HTTP 422 and leaves the first route active.

### Run the browser demo with Docker

Install [Docker](https://docs.docker.com/get-docker/) and start its engine. From the repository root, build the image and run the server:

```bash
docker build -t robot-simulator .
docker run --rm -p 127.0.0.1:8080:8080 robot-simulator
```

Open <http://127.0.0.1:8080/> to use the UI, or check the server with `curl http://127.0.0.1:8080/api/health`. Keep the `docker run` terminal open while using the UI; press Ctrl+C to stop the server. Port 8080 must be free on your machine. If your Docker installation requires administrator access, prefix the two Docker commands with `sudo`.

The image contains the compiled C++ server and the browser UI; you do not need a local C++ toolchain or Node.js to run it. The first image build downloads the base image, build packages, and CMake dependencies, so it needs internet access. Rebuild the image after changing the C++ code or frontend files. `--rm` removes the stopped container, but keeps the image; simulation state is held in memory and is lost when the container stops. The published port is bound to the host's loopback address, so the browser demo is accessible only from that host.

## Run the tests

**C++:**

```bash
ctest --test-dir build --output-on-failure
```

**Python API:** You need Python 3.10 or newer, [uv](https://docs.astral.sh/uv/), a built `robot_simulator_server`, and a free `127.0.0.1:8080` port. Run from the repository root:

```bash
uv run pytest
```

`pyproject.toml` declares the test dependencies and configures pytest to run `tests/api` without unrelated system plugins. `uv.lock` records dependency versions. uv creates and updates `.venv` automatically; the API tests start and stop their own server.

**Browser:** You need Node.js, npm, and Playwright's Chromium. Build the C++ server first and leave port `127.0.0.1:8080` free for the real-server test.

```bash
cd frontend
npm ci
npx playwright install chromium
npm test
npm run test:e2e
```

`npm test` checks the UI with controlled API responses; `npm run test:e2e` starts its own C++ server and exercises the real endpoints.

**ASan/UBSan on Linux with GCC or Clang:** From the repository root, build separately and run the C++ and real-server browser tests with the instrumented binary:

```bash
cmake -S . -B build-sanitize -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug \
  '-DCMAKE_CXX_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer' \
  '-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address,undefined'
cmake --build build-sanitize --parallel 2
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 \
  UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 \
  ctest --test-dir build-sanitize --output-on-failure
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 \
  UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 \
  ROBOT_SIMULATOR_SERVER_BINARY="$PWD/build-sanitize/robot_simulator_server" \
  npm --prefix frontend run test:e2e
```

## Simulation model

- `Pose{x, y, theta}` gives an object's **center** and heading. Angles and angular velocities use radians.
- `Rectangle{width, length}` has its **length along local X** and width along local Y. The environment is centered at `(0, 0)`, spanning `[-length/2, length/2]` on X and `[-width/2, width/2]` on Y.
- Use consistent length and time units throughout a scene. `Velocity` contains linear speed in length/time and angular speed in radians/time.
- `Simulation::update()` checks poses along the robot's motion, including the next pose, against the world boundary and obstacles. It then either accepts the step or stops the robot at its previous pose. Touching an obstacle counts as a collision; touching the world boundary is allowed. Accepted poses are recorded in the robot's trajectory.
- `Simulation::runSteps(n)` stops after `n` accepted updates or the first rejected update. `SimulationUpdate` reports whether a step was accepted, its stop reason, and one result per attached sensor.
- Distance sensors cast a positive, odd number of rays, including a central ray. They report the nearest obstacle or world boundary and distinguish in-range detections from out-of-range echoes. Sensor readings are deterministic and contain no simulated noise.
- `Environment::addObstacle()` assigns each stored obstacle an ID equal to its insertion index. `Obstacle::getObstacleId()` returns an optional ID; newly constructed obstacles have no ID. IDs are local to each environment.

### Obstacle grid

`Environment` stores obstacle IDs in a square grid for robot collision checks. Construct it with `Environment(size, grid_size)`, where `grid_size` is the side length of a cell in the scene's length units; the default is `1`. It must be positive, and the environment's width and length must each be divisible by it.

Add all obstacles before constructing `Simulation`. The simulation constructor sorts all stored obstacles into grid cells once. An obstacle is listed in every cell covered by the axis-aligned bounding box of its four corners, including cells it only touches at a boundary. Obstacles completely outside the environment are not indexed; those crossing its boundary are indexed in the cells they touch.

For each robot collision check, the environment gathers obstacle IDs from cells covered by the robot and runs the existing SAT collision test on those candidates. The grid can reduce the number of SAT checks; it does not change what counts as a collision. Distance sensors still check obstacles independently of the grid. If an obstacle is added after grid construction, collision checks use the full obstacle list until a new simulation builds the grid again.

The number of sampled poses grows with the robot's linear and angular speed and the step duration. `Simulation::update()` allows 10,000 pose samples by default; C++ callers can pass a limit from 1 to 1,000,000. A step exceeding its limit, or whose sample count cannot be calculated safely, is rejected before movement rather than checked with fewer samples. These are discrete checks: very brief contact between sampled poses can still be missed. The simulator does not calculate the time or point of contact. The obstacle avoidance controller reacts to sensor readings but does not plan a route.

Minimal library usage:

```cpp
#include <robot_simulation/environment.hpp>
#include <robot_simulation/robot.hpp>
#include <robot_simulation/simulation.hpp>

using namespace robot_simulation;
Environment world(Rectangle{20.0, 30.0});
Robot robot(Pose{0.0, 0.0, 0.0}, Velocity{2.0, 0.0}, Rectangle{2.0, 4.0});
Simulation simulation(0.5, robot, world);
SimulationUpdate result = simulation.update();
```

`Simulation` holds references to the robot and environment, so both must outlive it.

Public headers are in `include/robot_simulation/`, implementations in `src/`, C++ tests in `tests/`, and API tests in `tests/api/`. Example scene JSON is in [`scenarios/defaul.json`](scenarios/defaul.json) (the filename is spelled `defaul` in this repository).

## Sensing and mapping assumptions

### World and robot

- One length unit is **one meter**. The sensor range is fixed in that unit, so use meters in scenes that rely on sensing.
- The world is flat and static. Obstacles and the environment boundary both reflect sound.
- The robot knows its exact pose, and moves and turns exactly as commanded. There is no odometry error.

### Sensors

The sensors model an HC-SR04 ultrasonic sensor: a 15 degree cone with a range of 0.02 to 4 m. A reading gives the distance to the nearest echo, **not its direction within the cone**. A reading used for mapping casts 15 rays across the cone and returns one of:

| Status | Meaning |
|---|---|
| `Hit` | something echoed within range |
| `NoHit` | nothing within 4 m |
| `Invalid` | no usable reading, for example an object closer than 0.02 m; the map is not changed |

`SceneConfig::sensor_mounts` lists the sensor poses relative to the robot's center, by default at +45, 0 and -45 degrees. Any number from one up works. It is set from C++; scene JSON files always use the default.

### Observed map

The observed map is what the robot has discovered, as opposed to the true scene. Each cell is `Unknown`, `Free` or `Occupied`.

- Every reading changes a score in the cells it covers. Cells in the cone closer than the echo count as free (-1). Cells near the arc at the echo distance count as possibly occupied (+2), because the object can be anywhere along it.
- A cell is `Occupied` while its score is above zero and `Free` otherwise. Scores are limited to ±10, and later readings from other headings can correct a wrong guess.
- Once a map exists, unknown cells fully under the robot are marked free with full confidence after every accepted step.
- A map holds at most 1,000,000 cells.

### Scanning and driving

| Activity | Behaviour |
|---|---|
| `observe(resolution)` | one reading from the sensor mounted closest to straight ahead, without moving |
| `startScan()` | turns one full circle on the spot, reading that sensor every 5 degrees (72 readings) at π/3 rad/s, with 0.1 m cells |
| Manual velocity | drives without reading the sensors; only the floor under the robot is added to the map |
| Reactive mode (default) | slows or turns on live readings, using the scene's `ray_count` rays per sensor; does not use the map |
| Navigation | A* on a grid built from the **true** obstacle geometry; does not use the sensors or the observed map |

`stop()` cancels a running scan, a collision marks it `Blocked`, and reaching the map limit marks it `Failed`. Manual velocity and navigation are rejected during a scan. `observe` is available from C++ only; scanning, manual velocity, stopping, and exploration are also available over the HTTP API.

### Differences from a real sensor

The model is meant for developing mapping logic and is not evidence that it works on hardware:

- A real wall struck at an angle often returns no echo. Here it always does.
- There is no noise, and no material absorbs sound.
- The cone is sharp and even. A real sensor fades towards its edges.
- Readings are instant, and several sensors never interfere with each other.
- Gaps narrower than the cone may stay hidden, and objects thinner than the spacing between rays can be missed.
- Reactive mode usually casts fewer rays than mapping does, so it can miss thin objects that the map shows.

## HTTP API

The server serves the browser UI and API on port 8080 by default:

| Method and path | Purpose |
| --- | --- |
| `GET /api/health` | Server health |
| `POST /api/simulation/init` | Create or replace the session from scene JSON |
| `GET /api/simulation/config` | Current scene and attached sensor descriptions |
| `GET /api/simulation/state` | Current simulation snapshot |
| `GET /api/simulation/path` | Current navigation status and planned waypoints |
| `GET /api/simulation/map` | Observed occupancy grid |
| `GET /api/simulation/trajectory?from=0` | Recorded robot poses, in pages of up to 500 |
| `POST /api/simulation/goal` | Plan and start navigation to a world-coordinate goal |
| `POST /api/simulation/scan` | Start a full-circle scan |
| `POST /api/simulation/velocity` | Drive with a manual velocity |
| `POST /api/simulation/stop` | Stop the robot and cancel the active scan, route, or exploration |
| `POST /api/simulation/explore` | Explore toward a goal that may not be mapped yet |
| `POST /api/simulation/step` | Attempt one step |
| `POST /api/simulation/reset` | Restore the initialized scene |

For example, with the server running, initialize it from the included scene:

```bash
curl -H 'Content-Type: application/json' --data-binary @scenarios/defaul.json http://127.0.0.1:8080/api/simulation/init
```

Submit a navigation goal after initialization:

```bash
curl -H 'Content-Type: application/json' -d '{"x":-4.0,"y":0.0}' http://127.0.0.1:8080/api/simulation/goal
```

The goal response contains `waypoints` (world-coordinate cell centers followed by the exact goal) and a `navigation` object. The `navigation` object also appears in `/init`, `/state`, `/step`, and `/reset` snapshots. It contains `status` (`Idle`, `FollowingPath`, `GoalReached`, `Blocked`, or `Failed`), zero-based `active_waypoint_index`, `waypoint_count`, and `goal` (`null` while idle). `GoalReached` means the robot's center is within 0.05 scene length units of the goal; the robot stops there. `Failed` means the path did not reach its goal within the step limit. Call `/step` to move the robot; submitting a goal only plans the path. The endpoint uses 20 grid columns, zero safety margin, and a 10,000-step limit per goal. C++ callers can set a limit from 1 to 1,000,000 through `SimulationRunner::navigateTo()`. The endpoint returns 400 for malformed coordinates, 409 when the session is unavailable or stopped, and 422 when the goal or route is unsafe or unreachable.

`/goal` also accepts `map_source`: `ground_truth` (default) plans on the true obstacles, and `observed` plans on the observed map. Another value returns 400, and `observed` returns 409 before anything is mapped.

`/scan`, `/velocity`, `/stop`, and `/explore` only start or cancel an activity. Call `/step` repeatedly to carry it out. Each returns a snapshot. Every snapshot, including those from `/init`, `/state`, `/step`, and `/reset`, also contains `control_mode` (`Reactive`, `Manual`, `Navigation`, `Idle`, or `Scanning`), `scan_status` (`Idle`, `Scanning`, `Complete`, `Cancelled`, `Blocked`, or `Failed`), `exploration_status` (`Idle`, `Exploring`, `Reached`, `GaveUp`, or `Cancelled`), and `exploration_scan_count`.

- `/velocity` takes `linear_velocity` (at most 5 scene units per second either way) and `angular_velocity` (at most 2π rad/s either way). The velocity applies until another command or `/stop`.
- `/explore` takes `x` and `y`, and optionally `safety_margin` (default 0), `min_scan_distance` (default 1), and `max_scans` (default 30). The robot scans, drives toward the goal through mapped free space, and scans again until `exploration_status` is no longer `Exploring`.

These four endpoints return 400 for a malformed body, 409 when the session is unavailable, stopped, or busy with a conflicting activity, and 422 for values the simulator rejects. `/stop` is also accepted after a rejected step.

```bash
curl -H 'Content-Type: application/json' -d '{"x":4.0,"y":0.0}' http://127.0.0.1:8080/api/simulation/explore
curl -X POST http://127.0.0.1:8080/api/simulation/step
```

`GET /path` returns the same `navigation` and `waypoints` shape as `/goal`, using the current status and active route. Before a goal or after reset, `waypoints` is empty. A rejected goal leaves the active route unchanged.

`GET /map` returns the raw observed grid, without any inflation: `resolution` (cell side length), `origin` (`x` and `y` of the lower-left corner of the map), `width` and `height` in cells, `revision` (increases when the map changes), and `cells`. Cells are listed row by row, starting at the lowest `y`, with `-1` for unknown, `0` for free, and `100` for occupied. Before anything is mapped, `width`, `height`, and `revision` are 0, `cells` is empty, and `resolution` and `origin` are `null`. The request does not change the simulation. A map is created by `/scan` or `/explore`.

`GET /trajectory` returns `poses` (`x`, `y`, `theta`), `from`, `next_index`, and `total_count`. The initial pose is at index 0; each accepted step appends one pose. Pass `?from=<next_index>` to fetch the next page, stopping when `next_index == total_count`. Each response contains at most 500 poses; `from` defaults to 0 and may equal `total_count` for an empty page. Invalid or out-of-range indices return HTTP 400. Reset or reinitialization starts a new trajectory at the initial pose.

The navigation grid clips its final row when a rectangular scene does not divide evenly by the cell width. It applies the same conservative clearance to that row. The separate `Environment` collision grid still requires scene dimensions divisible by its grid size.

`/config`, `/state`, `/path`, `/map`, `/trajectory`, `/goal`, `/scan`, `/velocity`, `/stop`, `/explore`, `/step`, and `/reset` return HTTP 409 until a scene is initialized. After a rejected step, `/step` returns 409 until reset or reinitialization. Sensor IDs in step results match the descriptions returned by `/config`. The server uses port 8080 by default; pass a port as its first argument to use another one.

After navigation reaches `GoalReached` or `Failed`, `/step` returns HTTP 409 without advancing time or trajectory. Submit another `/goal` to start a new route, or use `/reset` to restore the initial scene.

If a step needs too many collision samples or its sample count cannot be calculated safely, `/step` returns HTTP 422 with an error message. The session remains available and the robot does not move.

## License

This repository does not currently include a license file.
