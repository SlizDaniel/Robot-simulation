import requests


def test_path_is_idle_after_initialization(server, detour_scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=detour_scene, timeout=5
    )
    assert initialized.status_code == 200

    path = requests.get(f"{server}/api/simulation/path", timeout=5)
    assert path.status_code == 200
    assert path.json() == {
        "navigation": initialized.json()["navigation"],
        "waypoints": [],
    }
    assert path.json()["navigation"] == {
        "status": "Idle",
        "active_waypoint_index": 0,
        "waypoint_count": 0,
        "goal": None,
    }


def test_path_matches_goal_response_and_reports_progress(server, detour_scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=detour_scene, timeout=5
    )
    assert initialized.status_code == 200

    goal = {"x": 4.5, "y": 0.5}
    planned = requests.post(f"{server}/api/simulation/goal", json=goal, timeout=5)
    assert planned.status_code == 200
    initial_path = planned.json()
    assert initial_path["navigation"]["status"] == "FollowingPath"
    assert initial_path["navigation"]["goal"] == goal
    assert initial_path["navigation"]["waypoint_count"] == len(initial_path["waypoints"])
    assert initial_path["waypoints"][-1] == goal
    assert any(point["y"] != goal["y"] for point in initial_path["waypoints"])

    path = requests.get(f"{server}/api/simulation/path", timeout=5)
    assert path.status_code == 200
    assert path.json() == initial_path

    initial_index = initial_path["navigation"]["active_waypoint_index"]
    for _ in range(100):
        stepped = requests.post(f"{server}/api/simulation/step", timeout=5)
        assert stepped.status_code == 200
        assert stepped.json()["update"]["step_accepted"] is True
        if stepped.json()["navigation"]["active_waypoint_index"] > initial_index:
            break
    else:
        raise AssertionError("Navigation did not advance to the next waypoint")

    path = requests.get(f"{server}/api/simulation/path", timeout=5)
    assert path.status_code == 200
    assert path.json()["waypoints"] == initial_path["waypoints"]
    assert path.json()["navigation"] == stepped.json()["navigation"]
    state = requests.get(f"{server}/api/simulation/state", timeout=5)
    assert state.status_code == 200
    assert path.json()["navigation"] == state.json()["navigation"]


def test_unreachable_goal_preserves_path_and_session(server, unreachable_scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=unreachable_scene, timeout=5
    )
    assert initialized.status_code == 200
    accepted = requests.post(
        f"{server}/api/simulation/goal", json={"x": -3.5, "y": 0.5}, timeout=5
    )
    assert accepted.status_code == 200

    path_before = requests.get(f"{server}/api/simulation/path", timeout=5).json()
    state_before = requests.get(f"{server}/api/simulation/state", timeout=5).json()
    rejected = requests.post(
        f"{server}/api/simulation/goal", json={"x": 4.5, "y": 0.5}, timeout=5
    )
    assert rejected.status_code == 422
    assert "error" in rejected.json()

    path_after = requests.get(f"{server}/api/simulation/path", timeout=5)
    state_after = requests.get(f"{server}/api/simulation/state", timeout=5)
    assert path_after.status_code == 200
    assert state_after.status_code == 200
    assert path_after.json() == path_before
    assert state_after.json() == state_before


def test_valid_goal_replaces_active_path(server, detour_scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=detour_scene, timeout=5
    )
    assert initialized.status_code == 200
    first = requests.post(
        f"{server}/api/simulation/goal", json={"x": 4.5, "y": 0.5}, timeout=5
    )
    assert first.status_code == 200

    second_goal = {"x": -3.5, "y": 0.5}
    second = requests.post(
        f"{server}/api/simulation/goal", json=second_goal, timeout=5
    )
    assert second.status_code == 200
    assert second.json()["navigation"]["status"] == "FollowingPath"
    assert second.json()["navigation"]["goal"] == second_goal
    assert second.json()["waypoints"][-1] == second_goal
    assert second.json()["waypoints"] != first.json()["waypoints"]

    path = requests.get(f"{server}/api/simulation/path", timeout=5)
    assert path.status_code == 200
    assert path.json() == second.json()


def test_reset_and_reinitialization_clear_path(server, detour_scene, scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=detour_scene, timeout=5
    )
    assert initialized.status_code == 200
    goal = {"x": 4.5, "y": 0.5}
    assert requests.post(
        f"{server}/api/simulation/goal", json=goal, timeout=5
    ).status_code == 200

    reset = requests.post(f"{server}/api/simulation/reset", timeout=5)
    assert reset.status_code == 200
    path_after_reset = requests.get(f"{server}/api/simulation/path", timeout=5)
    assert path_after_reset.status_code == 200
    assert path_after_reset.json() == {
        "navigation": reset.json()["navigation"], "waypoints": []
    }
    assert path_after_reset.json()["navigation"]["status"] == "Idle"

    assert requests.post(
        f"{server}/api/simulation/goal", json=goal, timeout=5
    ).status_code == 200
    reinitialized = requests.post(
        f"{server}/api/simulation/init", json=scene, timeout=5
    )
    assert reinitialized.status_code == 200
    path_after_reinit = requests.get(f"{server}/api/simulation/path", timeout=5)
    assert path_after_reinit.status_code == 200
    assert path_after_reinit.json() == {
        "navigation": reinitialized.json()["navigation"], "waypoints": []
    }
    assert path_after_reinit.json()["navigation"]["status"] == "Idle"
