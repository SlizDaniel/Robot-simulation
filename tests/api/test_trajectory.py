import pytest
import requests


def test_trajectory_records_initial_pose_and_accepted_steps(server, scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=scene, timeout=5
    )
    assert initialized.status_code == 200
    initial_pose = initialized.json()["robot_pose"]

    initial = requests.get(f"{server}/api/simulation/trajectory", timeout=5)
    assert initial.status_code == 200
    assert initial.json() == {
        "from": 0, "next_index": 1, "total_count": 1, "poses": [initial_pose]
    }

    poses = [initial_pose]
    for _ in range(2):
        stepped = requests.post(f"{server}/api/simulation/step", timeout=5)
        assert stepped.status_code == 200
        assert stepped.json()["update"]["step_accepted"] is True
        poses.append(stepped.json()["robot_pose"])

    complete = requests.get(f"{server}/api/simulation/trajectory", timeout=5)
    assert complete.status_code == 200
    assert complete.json() == {
        "from": 0, "next_index": 3, "total_count": 3, "poses": poses
    }
    remaining = requests.get(
        f"{server}/api/simulation/trajectory", params={"from": 1}, timeout=5
    )
    assert remaining.status_code == 200
    assert remaining.json() == {
        "from": 1, "next_index": 3, "total_count": 3, "poses": poses[1:]
    }
    at_end = requests.get(
        f"{server}/api/simulation/trajectory", params={"from": 3}, timeout=5
    )
    assert at_end.status_code == 200
    assert at_end.json() == {
        "from": 3, "next_index": 3, "total_count": 3, "poses": []
    }


def test_trajectory_is_paginated_after_500_poses(server, scene):
    scene["obstacles"] = []
    scene["robot"]["velocity"] = {"linear_velocity": 0.0, "angular_velocity": 0.0}
    initialized = requests.post(
        f"{server}/api/simulation/init", json=scene, timeout=5
    )
    assert initialized.status_code == 200
    initial_pose = initialized.json()["robot_pose"]

    with requests.Session() as client:
        for _ in range(500):
            stepped = client.post(f"{server}/api/simulation/step", timeout=5)
            assert stepped.status_code == 200
            assert stepped.json()["update"]["step_accepted"] is True
        assert stepped.json()["simulation_step"] == 500

        first = client.get(f"{server}/api/simulation/trajectory", timeout=5)
        second = client.get(
            f"{server}/api/simulation/trajectory", params={"from": 500}, timeout=5
        )

    assert first.status_code == 200
    assert first.json() == {
        "from": 0, "next_index": 500, "total_count": 501,
        "poses": [initial_pose] * 500,
    }
    assert second.status_code == 200
    assert second.json() == {
        "from": 500, "next_index": 501, "total_count": 501,
        "poses": [initial_pose],
    }


@pytest.mark.parametrize("from_index", ["-1", "1.5", "abc", "2"])
def test_trajectory_rejects_invalid_from(server, scene, from_index):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=scene, timeout=5
    )
    assert initialized.status_code == 200

    response = requests.get(
        f"{server}/api/simulation/trajectory", params={"from": from_index}, timeout=5
    )
    assert response.status_code == 400
    assert "error" in response.json()


def test_trajectory_reset_and_reinitialization_restart_at_initial_pose(
    server, scene, detour_scene
):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=scene, timeout=5
    )
    assert initialized.status_code == 200
    assert requests.post(f"{server}/api/simulation/step", timeout=5).status_code == 200

    reset = requests.post(f"{server}/api/simulation/reset", timeout=5)
    assert reset.status_code == 200
    after_reset = requests.get(f"{server}/api/simulation/trajectory", timeout=5)
    assert after_reset.status_code == 200
    assert after_reset.json() == {
        "from": 0, "next_index": 1, "total_count": 1,
        "poses": [initialized.json()["robot_pose"]],
    }

    assert requests.post(f"{server}/api/simulation/step", timeout=5).status_code == 200
    reinitialized = requests.post(
        f"{server}/api/simulation/init", json=detour_scene, timeout=5
    )
    assert reinitialized.status_code == 200
    after_reinit = requests.get(f"{server}/api/simulation/trajectory", timeout=5)
    assert after_reinit.status_code == 200
    assert after_reinit.json() == {
        "from": 0, "next_index": 1, "total_count": 1,
        "poses": [reinitialized.json()["robot_pose"]],
    }


def test_rejected_step_does_not_append_to_trajectory(server, fail_scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=fail_scene, timeout=5
    )
    assert initialized.status_code == 200
    before = requests.get(f"{server}/api/simulation/trajectory", timeout=5).json()

    rejected = requests.post(f"{server}/api/simulation/step", timeout=5)
    assert rejected.status_code == 200
    assert rejected.json()["update"]["step_accepted"] is False
    after = requests.get(f"{server}/api/simulation/trajectory", timeout=5)
    assert after.status_code == 200
    assert after.json() == before


def test_terminal_step_does_not_append_to_trajectory(server, detour_scene):
    initialized = requests.post(
        f"{server}/api/simulation/init", json=detour_scene, timeout=5
    )
    assert initialized.status_code == 200
    pose = initialized.json()["robot_pose"]
    reached = requests.post(
        f"{server}/api/simulation/goal", json={"x": pose["x"], "y": pose["y"]}, timeout=5
    )
    assert reached.status_code == 200
    assert reached.json()["navigation"]["status"] == "GoalReached"
    before = requests.get(f"{server}/api/simulation/trajectory", timeout=5).json()

    rejected = requests.post(f"{server}/api/simulation/step", timeout=5)
    assert rejected.status_code == 409
    after = requests.get(f"{server}/api/simulation/trajectory", timeout=5)
    assert after.status_code == 200
    assert after.json() == before
