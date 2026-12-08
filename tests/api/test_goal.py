import math

import pytest
import requests


def navigation_scene(scene):
    scene["environment"] = {"width": 20.0, "length": 20.0}
    scene["robot"]["pose"] = {"x": -3.5, "y": -3.5, "theta": 0.0}
    scene["robot"]["size"] = {"width": 0.2, "length": 0.2}
    scene["simulation"]["dt"] = 0.1
    scene["obstacles"] = []
    return scene


def test_goal_plans_and_step_reaches_destination(server, scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=navigation_scene(scene), timeout=5
    )
    assert initialized.status_code == 200
    assert initialized.json()["navigation"] == {
        "status": "Idle",
        "active_waypoint_index": 0,
        "waypoint_count": 0,
        "goal": None,
    }
    assert requests.get(f"{server}/api/simulation/state", timeout=5).json() == initialized.json()

    goal = requests.post(
        f"{server}/api/simulation/goal", json={"x": 3.5, "y": -3.5}, timeout=5
    )
    assert goal.status_code == 200
    waypoints = goal.json()["waypoints"]
    assert waypoints[-1] == {"x": 3.5, "y": -3.5}
    assert goal.json()["navigation"]["status"] == "FollowingPath"
    assert goal.json()["navigation"]["waypoint_count"] == len(waypoints)

    for _ in range(200):
        step = requests.post(f"{server}/api/simulation/step", timeout=5)
        assert step.status_code == 200
        assert step.json()["update"]["step_accepted"] is True
        if step.json()["navigation"]["status"] == "GoalReached":
            break
    else:
        pytest.fail("Navigation did not reach the goal within 200 steps")

    final = requests.get(f"{server}/api/simulation/state", timeout=5).json()
    assert final == step.json()
    assert final["robot_pose"]["x"] == pytest.approx(3.5)
    assert final["robot_pose"]["y"] == pytest.approx(-3.5)
    assert final["navigation"]["active_waypoint_index"] == len(waypoints)

    reset = requests.post(f"{server}/api/simulation/reset", timeout=5)
    assert reset.status_code == 200
    assert reset.json()["navigation"]["status"] == "Idle"
    assert reset.json()["navigation"]["goal"] is None


def test_goal_detours_around_obstacle_without_collision(server, scene):
    scene = navigation_scene(scene)
    scene["robot"]["pose"] = {"x": -4.5, "y": 0.5, "theta": 0.0}
    scene["obstacles"] = [{
        "pose": {"x": 0.0, "y": 0.0, "theta": 0.0},
        "size": {"width": 1.0, "length": 1.0},
    }]
    initialized = requests.post(f"{server}/api/simulation/init", json=scene, timeout=5)
    assert initialized.status_code == 200

    goal = {"x": 4.5, "y": 0.5}
    planned = requests.post(f"{server}/api/simulation/goal", json=goal, timeout=5)
    assert planned.status_code == 200
    assert planned.json()["navigation"]["status"] == "FollowingPath"
    assert any(point["y"] != goal["y"] for point in planned.json()["waypoints"])

    for _ in range(500):
        response = requests.post(f"{server}/api/simulation/step", timeout=5)
        assert response.status_code == 200
        snapshot = response.json()
        assert snapshot["update"]["step_accepted"] is True
        assert snapshot["update"]["stop_reason"] == "None"
        assert snapshot["stopped"] is False
        if snapshot["navigation"]["status"] == "GoalReached":
            break
    else:
        pytest.fail("Obstacle detour did not reach the goal within 500 steps")

    assert math.hypot(snapshot["robot_pose"]["x"] - goal["x"],
                      snapshot["robot_pose"]["y"] - goal["y"]) <= 0.05


def test_invalid_or_unreachable_goal_preserves_active_path(server, scene):
    scene = navigation_scene(scene)
    scene["robot"]["pose"] = {"x": -4.5, "y": 0.5, "theta": 0.0}
    scene["obstacles"] = [{
        "pose": {"x": 0.0, "y": 0.0, "theta": 0.0},
        "size": {"width": 20.0, "length": 1.0},
    }]
    assert requests.post(f"{server}/api/simulation/init", json=scene, timeout=5).status_code == 200

    accepted = requests.post(
        f"{server}/api/simulation/goal", json={"x": -3.5, "y": 0.5}, timeout=5
    )
    assert accepted.status_code == 200
    original_navigation = accepted.json()["navigation"]

    malformed = requests.post(
        f"{server}/api/simulation/goal", json={"x": "0", "y": 0}, timeout=5
    )
    assert malformed.status_code == 400
    occupied = requests.post(
        f"{server}/api/simulation/goal", json={"x": 0.0, "y": 0.0}, timeout=5
    )
    assert occupied.status_code == 422
    unreachable = requests.post(
        f"{server}/api/simulation/goal", json={"x": 4.5, "y": 0.5}, timeout=5
    )
    assert unreachable.status_code == 422
    assert requests.get(f"{server}/api/simulation/state", timeout=5).json()["navigation"] == original_navigation
