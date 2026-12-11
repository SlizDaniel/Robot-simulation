import subprocess
import time
import socket
from pathlib import Path
import json
import pytest
import requests


@pytest.fixture(scope="session")
def server():
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    base_url = f"http://127.0.0.1:{port}"
    process = subprocess.Popen(["./build/robot_simulator_server", str(port)])
    time.sleep(1)

    try:
        if process.poll() is not None:
            pytest.fail(f"Server exited with status {process.returncode}")
        response = requests.get(f"{base_url}/api/health", timeout=2)
        response.raise_for_status()
        assert response.status_code == 200

        state_response = requests.get(
            f"{base_url}/api/simulation/state",
            timeout=5
        )
        assert state_response.status_code == 409
        assert state_response.json()["error"] != None

        config_response = requests.get(
            f"{base_url}/api/simulation/config",
            timeout=5
        )
        assert config_response.status_code == 409
        assert "error" in config_response.json()

        yield base_url

    except requests.RequestException as error:
        pytest.fail(f"Server failed: {error}")

    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5)

@pytest.fixture
def scene():
    conf = json.loads(
        Path("scenarios/defaul.json").read_text()
    )
    return conf

@pytest.fixture
def fail_scene():
    conf = json.loads(
        Path("scenarios/out_of_environment.json").read_text()
    )
    return conf

@pytest.fixture
def detour_scene():
    return json.loads(Path("scenarios/navigation_detour.json").read_text())

@pytest.fixture
def unreachable_scene():
    return json.loads(Path("scenarios/navigation_unreachable.json").read_text())
