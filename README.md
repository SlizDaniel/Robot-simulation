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

It runs a fixed scene with three front distance sensors and the obstacle avoidance controller, printing each step and sensor reading. It takes no command line arguments.

Browser demo: start the server **from the repository root**, then open <http://127.0.0.1:8080/>.

```bash
./build/robot_simulator_server
```

The browser UI lets you edit or import a scene, initialize it, step or start the simulation, and inspect sensor readings and the trajectory. The server holds one session in memory; restarting it clears that session. The UI can export a scene to JSON for later import. See [frontend/README.md](frontend/README.md) for UI details.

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

The number of collision checks grows with the robot's linear and angular speed and the step duration. These are discrete checks: very brief contact between sampled poses can still be missed. The simulator does not calculate the time or point of contact. The obstacle avoidance controller reacts to sensor readings but does not plan a route.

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

## HTTP API

The server serves the browser UI and API on port 8080 by default:

| Method and path | Purpose |
| --- | --- |
| `GET /api/health` | Server health |
| `POST /api/simulation/init` | Create or replace the session from scene JSON |
| `GET /api/simulation/config` | Current scene and attached sensor descriptions |
| `GET /api/simulation/state` | Current simulation snapshot |
| `POST /api/simulation/goal` | Plan and start navigation to a world-coordinate goal |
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

The goal response contains `waypoints` (world-coordinate cell centers followed by the exact goal) and a `navigation` object. The `navigation` object also appears in `/init`, `/state`, `/step`, and `/reset` snapshots. It contains `status` (`Idle`, `FollowingPath`, `GoalReached`, or `Blocked`), zero-based `active_waypoint_index`, `waypoint_count`, and `goal` (`null` while idle). Call `/step` to move the robot; submitting a goal only plans the path. The endpoint uses 20 grid columns and zero safety margin. It returns 400 for malformed coordinates, 409 when the session is unavailable or stopped, and 422 when the goal or route is unsafe or unreachable.

`/config`, `/state`, `/goal`, `/step`, and `/reset` return HTTP 409 until a scene is initialized. After a rejected step, `/step` returns 409 until reset or reinitialization. Sensor IDs in step results match the descriptions returned by `/config`. The server uses port 8080 by default; pass a port as its first argument to use another one.

## License

This repository does not currently include a license file.
