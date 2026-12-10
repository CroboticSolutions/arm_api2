"""moveit2_iface.launch.py: an unknown or unset robot fails loudly."""
import importlib.util
from pathlib import Path

import pytest

LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "moveit2_iface.launch.py"


@pytest.fixture(scope="module")
def launch_module():
    spec = importlib.util.spec_from_file_location("moveit2_iface_launch", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_robot_name_is_required(launch_module):
    args = launch_module.generate_launch_description().get_launch_arguments()
    robot_name = next(a for a in args if a.name == "robot_name")
    assert robot_name.default_value is None


def test_unknown_robot_has_no_silent_joint_limits(launch_module):
    with pytest.raises(RuntimeError, match="no joint limits source"):
        launch_module.get_joint_limits_params("not_a_robot")


def test_missing_joint_limits_file_is_an_error(launch_module, tmp_path):
    with pytest.raises(RuntimeError, match="missing or empty"):
        launch_module.get_joint_limits_params("not_a_robot", str(tmp_path / "none.yaml"))


def test_explicit_joint_limits_path_wins(launch_module, tmp_path):
    path = tmp_path / "joint_limits.yaml"
    path.write_text("joint_limits:\n  j1:\n    has_acceleration_limits: true\n")
    params = launch_module.get_joint_limits_params("not_a_robot", str(path))
    assert params["robot_description_planning"]["joint_limits"]["j1"]


def test_every_config_dir_has_a_joint_limits_entry(launch_module):
    config = LAUNCH.parents[1] / "config"
    robots = {d.name for d in config.iterdir() if d.is_dir()}
    assert robots <= set(launch_module.JOINT_LIMITS_SOURCES)
