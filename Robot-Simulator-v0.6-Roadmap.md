# Robot Simulator v0.6 — Autonomous Navigation & Path Planning

Project: https://github.com/SlizDaniel/Robot-simulation  
Planning baseline: v0.5, November 24, 2026  
Status: proposed development specification; implementation and validation pending.

## 1. Objective and architectural decisions

Transform the existing reactive robot simulator into a tool capable of planning, executing and evaluating autonomous navigation missions in a known static environment.

**Key principle:** introduce Python for genuinely new functionality, not to rewrite working C++ classes, HTTP communication or existing UI functionality. Retain C++ as the simulation engine; Python becomes the high-level planning and experimentation layer. Preserve v0.5 behavior and existing tests. Prefer small, independently testable changes over broad refactoring.

End-to-end target: initialize a scene → retrieve an occupancy grid → select a destination → compute A* path in Python → submit world-coordinate waypoints to C++ → execute waypoint controller → visualize planned path and actual trajectory → evaluate mission outcome.

| Responsibility | Language | Change |
|---|---|---|
| Kinematics, environment geometry, SAT collision detection, raycasting, sensors | C++ | Preserve; improve collision checking |
| Existing reactive obstacle avoidance | C++ | Preserve as separate operating mode |
| Occupancy grid generation and obstacle inflation | C++ | New; reuse existing geometry |
| A* global path planning and path simplification | Python | New flagship feature |
| Waypoint following and navigation execution state | C++ | New |
| REST API, JSON serialization | C++ | Extend only where needed |
| Mission orchestration and minimal HTTP client | Python | New integration layer |
| Navigation CLI, scenario runner, benchmarks | Python | New |
| Grid/path/trajectory/progress visualization | JavaScript | Extend existing frontend |
| Tests | C++ / Python / JavaScript | GoogleTest / pytest / Playwright |

No new Python web server is required for v0.6. CLI initiates missions; browser monitors them. Existing step-driven execution stays in place. During a Python-driven mission, the browser must not independently advance the simulation (disable its auto-step controls or enforce a single execution owner). No duplicate simulation engine or comprehensive SDK rewrite.

## 2. Stage 1 — Collision reliability (C++)

Priority: essential. Suggested branch: `feature/collision-substeps`.

Start with a failing GoogleTest demonstrating collision tunneling: initial and final robot poses are clear, but the movement crosses a thin obstacle. Verify the current implementation before assuming the defect still exists.

Implementation hints:
- Keep existing SAT collision checks; validate intermediate poses along the same kinematic motion model used by the engine.
- Estimate maximum footprint displacement using `(|v| + r * |omega|) * dt`, where r is the robot circumscribed radius; choose substeps based on a documented maximum displacement. Include at least one substep.
- Validate translation, rotation and curved movement; handle zero velocity and finite/positive configuration values. Bound resource use; reject unsafe configurations instead of silently reducing required checks.
- Compute candidate poses without mutating the live robot. Commit only after all checks succeed. Preserve the existing rejected-step semantics for pose, trajectory, time and stop reason; explicitly document any change.
- Sampling reduces tunneling risk but is not exact continuous collision detection. Do not claim an absolute guarantee for arbitrary thin geometry.

Acceptance tests: thin obstacle crossing, rotation-only collision, curved movement collision, safe movement, out-of-bounds motion, rejected state preservation, one logical step regardless of substep count. All prior C++ tests pass.

## 3. Stage 2 — Occupancy grid (C++)

Priority: essential. Suggested branch: `feature/occupancy-grid`.

Proposed components: `occupancy_grid.hpp/.cpp`, `occupancy_grid_builder.hpp/.cpp` (adapt names and locations to actual repository conventions).

Requirements:
- Generate a discrete grid from the existing known Environment; this is ground-truth rasterization, not sensor-based mapping.
- Store dimensions, resolution, origin and occupied/free cells. Use row-major order: index = row * width + col. Define whether row increases with world Y; recommended row increases with Y, frontend handles display inversion.
- Convert world coordinates to indices using floor((coordinate - origin)/resolution). Convert a cell back to its center. Reject coordinates outside actual world bounds, including partial edge cells where necessary.
- Mark cells conservatively when their area intersects obstacle geometry or unsafe clearance. Inflate obstacles by robot circumscribed radius plus configurable margin. Apply clearance to environment boundaries too. Reuse existing C++ geometry rather than duplicating it in Python.
- Validate resolution, dimensions and maximum cell count. Avoid unbounded allocation. Grid represents static scene; rebuild/invalidate when geometry, robot dimensions or grid settings change.
- Expose via REST API (see section 6).

Acceptance tests: empty environment, occupied and free cells, rotated obstacles if supported, inflation, boundaries, nonzero origin if supported, coordinate conversion round-trip for cell centers, invalid inputs, deterministic generation.

## 4. Stage 3 — A* planner (Python)

Priority: essential. Suggested branch: `feature/python-astar`.

Initialize a dedicated Python package using uv. Proposed modules: `planning/grid.py`, `planning/astar.py`, `planning/path.py`, `models.py`, `exceptions.py`.

Algorithm:
- Implement A* yourself using `heapq`, dictionaries for best g-cost and parent links, and a documented deterministic tie-breaker.
- Start with four-connected neighbors and Manhattan heuristic. Use consistent movement units (cell units or meters); convert for reporting.
- f(n) = g(n) + h(n). Update a neighbor when a better g-cost is found; handle stale priority queue entries.
- Reconstruct the path through parent links when the goal is reached. Handle start==goal explicitly.
- Validate grid shape and indices; distinguish invalid start/goal from a valid but unreachable destination.
- Return a typed planning result containing cells, path cost, explored count and planning duration (use `time.perf_counter`).
- Optional after baseline works: eight-connected movement, diagonal cost sqrt(2), octile heuristic, no diagonal corner cutting (both adjacent orthogonal cells must be free).
- Simplify by removing collinear intermediate points first. More aggressive line-of-sight shortcuts are optional and must check all touched cells conservatively. Do not assume a shortcut is safe because its endpoints are free.
- Convert path to world coordinates using the shared grid contract; ensure connectors from actual robot position and to exact requested goal are safe. If exact goal cannot be safely reached, report failure or explicitly distinguish a cell-center goal from the requested goal.

Tests (pytest): straight path, forced detour, start==goal, invalid endpoints, no path, known optimal cost, deterministic behavior, non-unit resolution, diagonal corner cutting if enabled, safe simplification. Compare small maps against BFS/Dijkstra reference results where useful.

## 5. Stage 4 — Waypoint controller (C++)

Priority: essential. Suggested branch: `feature/waypoint-controller`.

Proposed files: `waypoint_controller.hpp/.cpp`, `navigation_state.hpp`.

- Accept a sequence of world-coordinate positions. Track active waypoint index; finish within configured tolerance of final requested goal.
- Compute dx, dy, distance = hypot(dx,dy), desired heading = atan2(dy,dx), heading error wrapped to [-pi,pi].
- Use proportional control: omega = clamp(K_omega * heading_error, -omega_max, omega_max); v = clamp(K_v * distance, 0, v_max). Rotate in place for large heading error initially; reduce speed near target. Tune gains against dt and robot constraints.
- Start with stop/rotate/advance behavior rather than sophisticated path tracking. Do not cut corners in narrow passages. Waypoint tolerance must be compatible with grid clearance and final goal tolerance.
- Set velocity to zero on terminal states. Detect no progress and bound execution steps. Distinguish goal reached, blocked, and failed.
- Proposed navigation status: Idle, FollowingPath, GoalReached, Blocked, Failed. Keep separate from simulation execution lifecycle (running/paused/stopped).
- Preserve AvoidObstaclesController as another mode. Reuse appropriate safety checks, but do not silently steer away from the path and claim successful tracking. Stop/report blocked if required. Dynamic replanning is out of scope.
- Refactor Controller and SimulationRunner only where necessary for selecting controllers, providing velocity commands and exposing status. Check whether the runner currently overwrites commanded velocity each step; if so, adjust only as needed.
- Define behavior for path replacement, reset, scene changes and empty/invalid paths; reset must clear controller progress and invalidate stale paths.

Tests: single waypoint, target behind robot, angle wrap, multiple waypoints, velocity limits, stop at goal, no progress, collision/failure, reset, original controller compatibility.

## 6. Stage 5 — Mission integration (C++ + Python)

Priority: essential. Extend the existing cpp-httplib REST server; do not replace it. Endpoint names below are proposed and should be aligned with actual routes before coding.

| Method | Proposed route | Purpose |
|---|---|---|
| GET | `/api/simulation/grid` | Return occupancy grid and scene identity |
| POST | `/api/simulation/path` | Validate and submit world-coordinate waypoint path |
| GET | `/api/simulation/path` | Return active path and identity |
| GET | `/api/simulation/trajectory` | Return authoritative executed trajectory |
| GET | Existing state route | Add navigation status, active waypoint, goal and progress |
| POST | Existing step/reset/init routes | Preserve semantics; extend for navigation |

Example grid response (illustrative contract):
```json
{"scene_revision": 7, "resolution": 0.5, "origin": {"x": 0.0, "y": 0.0}, "width": 3, "height": 2, "cells": [0,0,1,0,0,0]}
```
Cells: 0 free, 1 occupied; length = width * height. Define world bounds separately if grid extent differs.

Example path submission:
```json
{"scene_revision": 7, "start_pose": {"x": 0.25, "y": 0.25, "theta": 0.0}, "goal": {"x": 1.25, "y": 0.75}, "waypoints": [{"x": 0.75, "y": 0.25}, {"x": 0.75, "y": 0.75}, {"x": 1.25, "y": 0.75}]}
```

- Use scene revision and start pose (or state revision) to reject a stale plan after scene/pose changes. Validate under the existing server synchronization strategy.
- Validate finite values, types, bounds, path length, nonempty list where appropriate, goal and occupied/unsafe segments. Reject invalid paths atomically without modifying active navigation. Return consistent HTTP errors; document codes (e.g. 400 malformed, 409 stale/conflict, 422 invalid path if consistent with existing API).
- Keep existing v0.5 response fields and defaults; navigation is additive and opt-in.
- Expose actual trajectory from backend rather than reconstructing it only in browser. Bound response/history size or document a supported mission limit; use incremental retrieval if needed later.
- Minimal Python HTTP module: only calls needed for missions, explicit timeouts, consistent exceptions, typed results. No general-purpose SDK goal. Use existing HTTP library where practical.
- Python MissionRunner: retrieve consistent scene/state/grid → plan → submit → call existing step endpoint until terminal status or limit → collect metrics. Avoid double-stepping or unbounded loops. Surface failures; do not label a timeout as successful navigation.

Integration acceptance: run complete mission against real C++ server, reject stale paths, reset safely, preserve existing reactive mode, handle network/server errors. Server fixture should poll health with deadline and detect early process exit; ensure cleanup and port isolation.

## 7. Stage 6 — Navigation CLI (Python / Typer)

Priority: core integration, keep minimal. Suggested commands:
```bash
robot-nav plan --goal 10 15
robot-nav navigate --goal 10 15
robot-nav run-scenario corridor.json
robot-nav benchmark --scenarios scenarios/
```
Use explicit server URL, timeouts, step limit and useful nonzero exit codes for failures. Provide `--help`, human-readable status and optional machine-readable JSON results. Test CLI using Typer CliRunner with mocked mission boundary; integration tests use real server. Do not duplicate all existing browser controls.

## 8. Stage 7 — Scenario automation and benchmarking (Python)

Priority: essential baseline; advanced parameter optimization optional.

Create repeatable scenarios: empty environment, single obstacle detour, corridor, maze, narrow passage, invalid occupied goal, and valid but disconnected/unreachable goal. Use scene format already supported by server, with a small mission metadata wrapper if needed. Define expected result for each scenario and fixed parameters/seeds where applicable.

Metrics: planning wall-clock time, explored cells, planned path length, actual distance traveled, simulation time, number of steps, final goal error, navigation status, collision/failure reason, success rate across defined runs. Minimum obstacle clearance is optional unless a reliable geometric metric is exposed; sensor range alone is not exact footprint clearance.

Use CSV/JSON output; add pandas/Matplotlib for analysis if useful, NumPy only when needed. Compare grid resolutions and controller gains. Separate correctness assertions from machine-dependent timing results; do not make CI fail on arbitrary runtime thresholds. Include actual measured results in README, not invented figures.

## 9. Stage 8 — Frontend extension (JavaScript)

Priority: essential visualization; mostly delegate to Codex, then review.

Preserve current UI and add toggleable occupancy grid, inflated obstacles if separately represented, planned path, waypoint markers, active waypoint, goal, actual backend trajectory and navigation status/progress. Display exact coordinates using shared grid convention. Browser can monitor CLI-driven mission without issuing step requests. Browser-based planning and a new Python web service are deferred.

Playwright: existing UI regression, path overlay after API submission, progress/terminal state, reset clears stale visualization, monitor mode does not advance mission independently.

## 10. Repository layout (proposed)

```text
Robot-simulation/
  include/                      # Existing C++ headers + new navigation/grid headers
  src/                          # Existing C++ engine/server + new modules
  frontend/                     # Existing UI + visualization extensions
  tests/                        # Existing C++/API tests + new regression tests
  scenarios/                    # Repeatable mission configurations
  python/
    pyproject.toml
    uv.lock
    src/robot_navigation/
      __init__.py
      planning/
        __init__.py
        grid.py
        astar.py
        path.py
      models.py
      exceptions.py
      client.py
      mission.py
      scenario.py
      benchmark.py
      cli.py
    tests/
  CMakeLists.txt
  README.md
  .github/workflows/
```

Python setup (once package directory is created):
```bash
cd python
uv init --package --name robot-navigation
uv add requests typer
uv add --dev pytest
uv run pytest
# Optional analysis dependencies, when needed:
uv add pandas matplotlib numpy
```
Use a single Python dependency management strategy where practical; if existing API tests live outside python/, run them explicitly with the new environment or retain their current setup until migration is justified. Add `robot-nav` console script in pyproject.toml pointing to the CLI entry point. Commit uv.lock and use `uv sync --locked` in CI. Keep pytest discovery scoped to intended tests (avoid CMake build trees). No pip/venv workflow required.

Existing C++ workflow (verify current target names locally):
```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

## 11. CI, release checklist and definition of done

- [ ] Confirm latest main commit and current baseline tests pass; create feature branches.
- [ ] Reproduce and fix collision tunneling; regression tests pass.
- [ ] C++ occupancy grid with inflation, bounds and coordinate conversions works.
- [ ] Python A* computes valid optimal grid paths for baseline four-connected cases.
- [ ] Invalid and unreachable targets produce distinct, predictable outcomes.
- [ ] Safe waypoint conversion/simplification works.
- [ ] C++ waypoint controller reaches targets and handles failures/reset.
- [ ] Existing avoidance mode remains functional.
- [ ] API grid/path/state/trajectory contracts documented and tested.
- [ ] Stale/invalid paths rejected; no concurrent double-stepping.
- [ ] Python mission runner and Typer CLI operate against real server.
- [ ] Scenario suite includes successes and expected failures.
- [ ] Benchmark exports actual results and at least one meaningful comparison.
- [ ] Frontend displays planned path, actual trajectory and navigation progress.
- [ ] GoogleTest, pytest and Playwright pass in GitHub Actions.
- [ ] Run ASan/UBSan where supported; investigate failures.
- [ ] README includes architecture, installation/build/run commands, CLI usage, example scenario, limitations and demo GIF/screenshots.
- [ ] Version metadata consistent (CMake, API, package if applicable, docs); tag and publish v0.6.0.

Release gate: demonstrate a complete obstacle-detour mission that reaches the goal within documented tolerance without collision, and an unreachable mission that fails cleanly. Existing v0.5 workflows remain usable. No unresolved critical reliability defects in supported scenarios.

## 12. Development order and scope control

| Stage | Language | Rough planning effort |
|---|---|---:|
| 1. Collision reliability | C++ | 4 h |
| 2. Occupancy grid | C++ | 6 h |
| 3. A* | Python | 8 h |
| 4. Waypoint controller | C++ | 8 h |
| 5. Mission integration | Mixed | 7 h |
| 6. CLI | Python | 3 h |
| 7. Benchmarks | Python | 6 h |
| 8. Frontend | JavaScript | 3 h |
| 9. Testing and release | Mixed | 5 h |

Total original planning estimate: ~50 hours, not a commitment; integration/debugging may take substantially longer. Intended effort roughly 45% C++, 45% Python, 10% frontend/other; not a line-count target.

If scope becomes too large, defer eight-connected A*, advanced smoothing, parameter optimization, detailed plots, and extra frontend polish. Keep four-connected A*, safe waypoint following, CLI missions, core visualization and regression coverage as the minimum release.

Implement core C++ geometry/control, Python planner, mission logic and tests yourself for learning. Delegate repetitive serialization, UI work and CI boilerplate to Codex with review. Use small PRs/commits; tests first where possible.

## 13. Future versions (tentative)

- v0.7: sensor-based occupancy mapping and simulated LiDAR.
- v0.8: dynamic obstacles and autonomous replanning.
- v0.9: localization, sensor noise and probabilistic methods.
- v1.0: mature platform and possible ROS2 integration.

Not required for v0.6: SLAM, ROS2, multiple robots, WebSockets, Docker, FastAPI, pybind11, reinforcement learning or sophisticated vehicle dynamics. Known static world only; grid path feasibility does not guarantee perfect physical tracking.

## 14. Immediate next action

```bash
git switch main
git pull --ff-only
git switch -c feature/collision-substeps
```
Inspect actual simulation step implementation, robot kinematics and simulation tests. Add a failing tunneling test before modifying the algorithm. After stage 1, generate the C++ occupancy grid; then implement Python A* against synthetic grids before integrating with the server. Python development can begin in parallel once the grid contract is agreed.

## 15. Context handoff for future ChatGPT/Codex sessions

The user is an Automation and Robotics student developing Robot-simulation as a personal portfolio project and working as an Embedded QA Intern with Python, pytest, Typer, Linux and uv. The project already has a C++ simulation engine, reactive obstacle avoidance, distance sensors, REST/JSON API, browser frontend and CI/testing. The user wants new Python functionality, not rewrites of working C++ code or communication layers. The agreed v0.6 direction is C++ occupancy grid and waypoint control, Python A* global planning, mission automation and benchmarking, and additive UI/API changes. Teach implementation step by step, prefer hints and incremental tasks, and let the user implement core algorithms. Use uv for Python. Verify actual repository files before prescribing exact modifications; earlier repository review was source-level and did not verify a local build or exact latest commit.

Potential CV wording after successful delivery (do not claim before implementation): Developed a hybrid C++/Python mobile robot simulator with occupancy grid generation, A* path planning, waypoint-based navigation, REST integration and automated navigation benchmarking.
