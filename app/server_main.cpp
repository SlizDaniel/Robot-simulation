#include <robot_simulation/simulation_runner.hpp>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <mutex>
#include <httplib.h>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
    struct ServerState {
        std::mutex mutex;
        std::unique_ptr<robot_simulation::SimulationRunner> runner;
    };

    robot_simulation::json navigationToJson(const robot_simulation::SimulationRunner& runner) {
        const auto status = runner.getNavigationStatus();
        const char* status_name = "Idle";
        switch (status) {
            case robot_simulation::NavigationStatus::Idle: status_name = "Idle"; break;
            case robot_simulation::NavigationStatus::FollowingPath: status_name = "FollowingPath"; break;
            case robot_simulation::NavigationStatus::GoalReached: status_name = "GoalReached"; break;
            case robot_simulation::NavigationStatus::Blocked: status_name = "Blocked"; break;
            case robot_simulation::NavigationStatus::Failed: status_name = "Failed"; break;
        }
        const auto& path = runner.getNavigationPath();
        robot_simulation::json navigation = {
            {"status", status_name},
            {"active_waypoint_index", runner.getActiveWaypointIndex()},
            {"waypoint_count", path.size()},
            {"goal", nullptr}
        };
        if (!path.empty()) {
            navigation["goal"] = {{"x", path.back().x}, {"y", path.back().y}};
        }
        return navigation;
    }

    robot_simulation::json pathToJson(const robot_simulation::SimulationRunner& runner) {
        robot_simulation::json waypoints = robot_simulation::json::array();
        for (const auto& point : runner.getNavigationPath()) {
            waypoints.push_back({{"x", point.x}, {"y", point.y}});
        }
        return {{"navigation", navigationToJson(runner)}, {"waypoints", std::move(waypoints)}};
    }

    std::string snapshotWithNavigation(const robot_simulation::SimulationRunner& runner) {
        auto snapshot = robot_simulation::json::parse(robot_simulation::SnapshotToJson(
            runner.getSimulationSnapshot()));
        snapshot["navigation"] = navigationToJson(runner);
        return snapshot.dump();
    }

    std::string observedMapToJson(const robot_simulation::SimulationRunner& runner) {
        try {
            return robot_simulation::ObservedGridToJson(runner.getObservedGrid());
        } catch (const std::logic_error&) {
            return robot_simulation::ObservedGridToJson(robot_simulation::ObservedGrid(1.0));
        }
    }
}

int main(int argc, char* argv[]) {
        int port = 8080;
        if (argc > 2) {
            std::cerr << "Usage: robot_simulator_server [port]\n";
            return 1;
        }
        if (argc == 2) {
            try {
                const std::string argument(argv[1]);
                std::size_t parsed = 0;
                port = std::stoi(argument, &parsed);
                if (parsed != argument.size() || port < 1 || port > 65535) {
                    throw std::invalid_argument("Invalid port");
                }
            } catch (const std::exception&) {
                std::cerr << "Port must be an integer from 1 to 65535\n";
                return 1;
            }
        }
        httplib::Server server;
        ServerState state;

        server.Get("/api/health",
            [](const httplib::Request&,
            httplib::Response& response) {

                response.set_content(
                    R"({"status":"ok","backend":"cpp"})",
                    "application/json"
                );
            }
        );

        std::cout << "Server: http://127.0.0.1:" << port << "\n";

        server.Post("/api/simulation/init", [&state](const httplib::Request& req, httplib::Response& res) {
            try {
                const auto json_data = robot_simulation::json::parse(req.body);
                const auto parsed_config_data = robot_simulation::parseJsonToSimulationConfiguration(json_data);
                auto runner_ = std::make_unique<robot_simulation::SimulationRunner>(parsed_config_data);
                const auto snapshot_json = snapshotWithNavigation(*runner_);

                {
                    std::lock_guard<std::mutex> lock(state.mutex);
                    state.runner = std::move(runner_);
                }
                res.set_content(snapshot_json, "application/json");
            } catch (const robot_simulation::json::exception& error) {
                res.status = 400;
                res.set_content(robot_simulation::json{{"error", error.what()}}.dump(),
                                "application/json");
            } catch (const std::invalid_argument& error) {
                res.status = 400;
                res.set_content(robot_simulation::json{{"error", error.what()}}.dump(),
                                "application/json");
            }
        });

        server.Get("/api/simulation/state", [&state](const httplib::Request&, httplib::Response& res) {
            std::lock_guard<std::mutex> lock(state.mutex);

            if (!state.runner) {
                res.status = 409;
                res.set_content(
                    robot_simulation::json{{"error", "Simulation is not initialized"}}.dump(),
                    "application/json");
                return;
            }

            const auto snapshot_json = snapshotWithNavigation(*state.runner);
            res.set_content(snapshot_json, "application/json");
        });

        server.Get("/api/simulation/path", [&state](const httplib::Request&, httplib::Response& res) {
            std::lock_guard<std::mutex> lock(state.mutex);
            if (!state.runner) {
                res.status = 409;
                res.set_content(R"({"error":"Simulation is not initialized"})", "application/json");
                return;
            }
            res.set_content(pathToJson(*state.runner).dump(), "application/json");
        });

        server.Get("/api/simulation/map", [&state](const httplib::Request&, httplib::Response& res) {
            std::lock_guard<std::mutex> lock(state.mutex);
            if (!state.runner) {
                res.status = 409;
                res.set_content(R"({"error":"Simulation is not initialized"})", "application/json");
                return;
            }
            res.set_content(observedMapToJson(*state.runner), "application/json");
        });

        server.Get("/api/simulation/trajectory", [&state](const httplib::Request& req, httplib::Response& res) {
            std::lock_guard<std::mutex> lock(state.mutex);
            if (!state.runner) {
                res.status = 409;
                res.set_content(R"({"error":"Simulation is not initialized"})", "application/json");
                return;
            }

            std::size_t from = 0;
            if (req.has_param("from")) {
                const std::string value = req.get_param_value("from");
                const auto parsed = std::from_chars(value.data(), value.data() + value.size(), from);
                if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size()) {
                    res.status = 400;
                    res.set_content(R"({"error":"from must be a nonnegative integer"})", "application/json");
                    return;
                }
            }

            const auto& trajectory = state.runner->getTrajectory();
            if (from > trajectory.size()) {
                res.status = 400;
                res.set_content(R"({"error":"from exceeds trajectory length"})", "application/json");
                return;
            }
            constexpr std::size_t page_size = 500;
            const std::size_t next_index = from + std::min(page_size, trajectory.size() - from);
            robot_simulation::json poses = robot_simulation::json::array();
            for (std::size_t index = from; index < next_index; ++index) {
                const auto& pose = trajectory[index];
                poses.push_back({{"x", pose.x}, {"y", pose.y}, {"theta", pose.theta}});
            }
            res.set_content(robot_simulation::json{
                {"from", from}, {"next_index", next_index},
                {"total_count", trajectory.size()}, {"poses", std::move(poses)}
            }.dump(), "application/json");
        });

        server.Post("/api/simulation/goal", [&state](const httplib::Request& req, httplib::Response& res) {
            robot_simulation::json body;
            try {
                body = robot_simulation::json::parse(req.body);
            } catch (const robot_simulation::json::exception& error) {
                res.status = 400;
                res.set_content(robot_simulation::json{{"error", error.what()}}.dump(),
                                "application/json");
                return;
            }
            if (!body.is_object() || !body.contains("x") || !body.contains("y") ||
                !body["x"].is_number() || !body["y"].is_number()) {
                res.status = 400;
                res.set_content(R"({"error":"Goal requires numeric x and y"})",
                                "application/json");
                return;
            }
            const robot_simulation::Point goal{body["x"].get<double>(), body["y"].get<double>()};
            if (!std::isfinite(goal.x) || !std::isfinite(goal.y)) {
                res.status = 400;
                res.set_content(R"({"error":"Goal coordinates must be finite"})",
                                "application/json");
                return;
            }

            std::lock_guard<std::mutex> lock(state.mutex);
            if (!state.runner || state.runner->isStopped()) {
                res.status = 409;
                res.set_content(robot_simulation::json{{"error", !state.runner ?
                    "Simulation is not initialized" : "Simulation is stopped; reset required"}}.dump(),
                    "application/json");
                return;
            }
            try {
                state.runner->navigateTo(goal);
                res.set_content(pathToJson(*state.runner).dump(), "application/json");
            } catch (const std::invalid_argument& error) {
                res.status = 422;
                res.set_content(robot_simulation::json{{"error", error.what()}}.dump(),
                    "application/json");
            } catch (const std::out_of_range& error) {
                res.status = 422;
                res.set_content(robot_simulation::json{{"error", error.what()}}.dump(),
                    "application/json");
            } catch (const std::runtime_error& error) {
                res.status = 422;
                res.set_content(robot_simulation::json{{"error", error.what()}}.dump(),
                    "application/json");
            }
        });

        server.Get("/api/simulation/config", [&state](const httplib::Request&, httplib::Response& res) {
            robot_simulation::SceneConfig config;
            std::vector<robot_simulation::SensorDescription> sensors;

            {
                std::lock_guard<std::mutex> lock(state.mutex);

                if (!state.runner) {
                    res.status = 409;
                    res.set_content(
                        robot_simulation::json{{"error", "Simulation is not initialized"}}.dump(),
                        "application/json");
                    return;
                }

                config = state.runner->getSceneConfig();
                sensors = state.runner->getSensorDescriptions();
            }

            res.set_content(robot_simulation::ConfigurationWithSensorsToJson(config, sensors),
                            "application/json");
        });

        server.Post("/api/simulation/step", [&state](const httplib::Request&, httplib::Response& res) {
            std::string snapshot_json;

            {
                std::lock_guard<std::mutex> lock(state.mutex);

                if (!state.runner) {
                    res.status = 409;
                    res.set_content(
                        robot_simulation::json{{"error", "Simulation is not initialized"}}.dump(),
                        "application/json");
                    return;
                }

                if (state.runner->isStopped()) {
                    res.status = 409;
                    res.set_content(
                        robot_simulation::json{{"error", "Simulation is stopped; reset required"}}.dump(),
                        "application/json");
                    return;
                }

                try {
                    state.runner->update();
                } catch (const std::invalid_argument& error) {
                    res.status = 422;
                    res.set_content(robot_simulation::json{{"error", error.what()}}.dump(),
                                    "application/json");
                    return;
                } catch (const std::logic_error& error) {
                    res.status = 409;
                    res.set_content(robot_simulation::json{{"error", error.what()}}.dump(),
                                    "application/json");
                    return;
                }
                snapshot_json = snapshotWithNavigation(*state.runner);
            }

            res.set_content(snapshot_json, "application/json");
        });

        server.Post("/api/simulation/reset", [&state](const httplib::Request&, httplib::Response& res) {
            std::string snapshot_json;

            {
                std::lock_guard<std::mutex> lock(state.mutex);

                if (!state.runner) {
                    res.status = 409;
                    res.set_content(
                        robot_simulation::json{{"error", "Simulation is not initialized"}}.dump(),
                        "application/json");
                    return;
                }

                state.runner->reset();
                snapshot_json = snapshotWithNavigation(*state.runner);
            }

            res.set_content(snapshot_json, "application/json");
        });

        if (!server.set_mount_point("/", "./frontend")) {
        std::cerr << "Cannot find frontend directory\n";
        return 1;
        }

        if (!server.listen("0.0.0.0", port)) {
            std::cerr << "Failed to start server\n";
            return 1;
        }

        return 0;
}
