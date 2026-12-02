"""Expand the real ROS 2 launch graph without starting robots or processes.

The installed description adapter and planner launch are deliberately included,
so stale filenames, model exports or argument contracts fail here. Only the
external world launch and state-publisher xacro output are fixtures. LaunchService
runs real deferred timer events with zero delays; ExecuteProcess is recorded after
launch_ros resolves namespaces and parameter sources.
"""

from pathlib import Path
from xml.etree import ElementTree as ET

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchService
from launch.actions import ExecuteProcess, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import Command
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage, FindPackageShare
import pytest
import yaml
import xacro


CONTROLLER = Path(__file__).resolve().parents[1]


@pytest.fixture
def installed_planner():
    """The explicit controller-only build remains independent of MPC/models."""
    try:
        planner = get_package_share_directory("wolf_planner")
        descriptions = Path(get_package_share_directory("wolf_description_utils"))
        assert (descriptions / "launch" / "planner.launch.py").is_file()
        return planner
    except PackageNotFoundError:
        pytest.skip("optional wolf_planner is not installed; run again in the combined workspace")


def _parameters(command):
    """Read actual generated parameter arguments, preserving their precedence."""
    result = {}

    def merge(tree):
        if not isinstance(tree, dict):
            return
        if "ros__parameters" in tree:
            result.update(tree["ros__parameters"])
        else:
            for child in tree.values():
                merge(child)

    for index, argument in enumerate(command[:-1]):
        if argument == "--params-file":
            merge(yaml.safe_load(Path(command[index + 1]).read_text()))
        elif argument == "-p":
            name, value = command[index + 1].split(":=", 1)
            result[name] = yaml.safe_load(value)
    return result


@pytest.fixture
def expand(monkeypatch, tmp_path):
    nodes = {}
    package_lookups = []
    processes = []
    description = tmp_path / "wolf_description_utils"
    (description / "launch").mkdir(parents=True)
    (description / "launch" / "world.launch.xml").write_text("<launch/>")
    try:
        adapter = Path(get_package_share_directory("wolf_description_utils")) / "launch/planner.launch.py"
        if adapter.is_file():
            (description / "launch/planner.launch.py").symlink_to(adapter)
    except PackageNotFoundError:
        pass  # The controller-only test must not require planner/model packages.
    timer_init = TimerAction.__init__

    def immediate_timer(action, **kwargs):
        # Keep native deferred event/scoping semantics; only remove wall-clock waits.
        kwargs["period"] = 0.0
        timer_init(action, **kwargs)

    def package_share(_substitution, package):
        package_lookups.append(package)
        if package == "wolf_controller":
            return str(CONTROLLER)
        if package in ("wolf_planner", "wolf_controller_utils"):
            # The real installed launch and configuration are the integration boundary.
            return get_package_share_directory(package)
        if package == "wolf_description_utils":
            return str(description)
        if package.endswith("_description"):
            return str(tmp_path / package)
        raise AssertionError(f"Unexpected package lookup: {package}")

    def xacro_output(substitution, context):
        command = perform_substitutions(context, substitution.command)
        assert command.startswith("xacro ")
        assert "floating_base_link:=false" in command
        assert "gazebo:=false" in command
        return '<robot name="launch_test"/>'

    def capture_process(action, context):
        if not isinstance(action, Node):
            processes.append([perform_substitutions(context, item) for item in action.cmd])
            return None
        executable = action.cmd[0][0]
        assert isinstance(executable, ExecutableInPackage)
        package = perform_substitutions(context, executable.package)
        name = perform_substitutions(context, executable.executable)
        command = [name, *[perform_substitutions(context, item) for item in action.cmd[1:]]]
        nodes[action.node_name] = {
            "package": package,
            "executable": name,
            "namespace": action.expanded_node_namespace,
            "command": command,
            "parameters": _parameters(command),
            "remappings": action.expanded_remapping_rules or [],
            # Catch stale or uninstalled Wolf executable names without launching them.
            "executable_path": executable.perform(context)
            if package in ("wolf_controller", "wolf_planner") else None,
        }
        if package == "wolf_planner":
            # The launch owns and removes the exported model on shutdown.
            nodes[action.node_name]["urdf"] = Path(
                nodes[action.node_name]["parameters"]["urdf_file"]
            ).read_text()
        return None

    monkeypatch.setattr(FindPackageShare, "find", package_share)
    monkeypatch.setattr(Command, "perform", xacro_output)
    monkeypatch.setattr(ExecuteProcess, "execute", capture_process)
    monkeypatch.setattr(TimerAction, "__init__", immediate_timer)

    def run(entrypoint=None, **arguments):
        service = LaunchService(noninteractive=True)
        context = service.context
        context.launch_configurations.update(arguments)
        launch = AnyLaunchDescriptionSource(str(
            entrypoint or CONTROLLER / "launch" / "wolf_controller_bringup.launch.xml"
        )).get_launch_description(context)

        service.include_launch_description(launch)
        assert service.run() == 0
        return nodes, package_lookups, processes

    return run


@pytest.mark.parametrize("robot_name", ["", "spot1", "fleet/spot1"])
@pytest.mark.parametrize("use_sim_time", ["false", "true"])
def test_combined_bringup_namespace_and_clock(expand, installed_planner, robot_name, use_sim_time):
    nodes, _, _ = expand(
        robot_name=robot_name, launch_planner="true", use_sim_time=use_sim_time,
        planner_type="adaptive", planner_autostart="true", plot_node_gui="true",
    )
    namespace = "/" + robot_name
    prefix = namespace.rstrip("/")
    planner = nodes[prefix + "/wolf_planner"]
    assert planner["package"] == "wolf_planner"
    assert planner["executable"] == "wolf_planner_node"
    assert planner["parameters"]["planner_type"] == "adaptive"
    assert planner["parameters"]["autostart"] is True
    assert planner["parameters"]["allow_goal_commands"] is False
    assert planner["parameters"]["velocity_gait"] == "trot"
    assert planner["parameters"]["idle_gait"] == "stance"
    assert not any(name.endswith("/wolf_planner_rviz") for name in nodes)

    for node in nodes.values():
        assert node["namespace"] == namespace
        assert node["parameters"]["use_sim_time"] is (use_sim_time == "true")

    state_publisher = nodes[prefix + "/robot_state_publisher"]
    assert state_publisher["parameters"]["frame_prefix"] == (robot_name + "/" if robot_name else "")
    assert state_publisher["remappings"] == []  # Relative joint_states already uses the namespace.
    for name in ("joint_state_broadcaster_spawner", "wolf_controller_spawner"):
        command = nodes[prefix + "/" + name]["command"]
        assert command[command.index("-c") + 1] == prefix + "/controller_manager"
    assert nodes[prefix + "/keyboard_node"]["executable_path"].endswith(
        "/wolf_controller/keyboard_node")
    assert nodes[prefix + "/wolf_plot_node"]["executable_path"].endswith(
        "/wolf_controller/plot_node")


def test_planner_defaults_and_config_overrides(expand, installed_planner, tmp_path):
    extra_params = tmp_path / "planner.yaml"
    extra_params.write_text("/**:\n  ros__parameters:\n    startup_timeout: 42.0\n")
    config = Path(installed_planner) / "config" / "robots" / "go1"
    files = {}
    for name, filename in (
        ("urdf_file", "go1.urdf"), ("task_file", "task.info"),
        ("reference_file", "reference.info"), ("gait_file", "gait.info"),
    ):
        target = tmp_path / filename
        target.write_bytes((config / filename).read_bytes())
        files[name] = str(target)
    nodes, _, _ = expand(
        launch_planner="true", robot_model="go1", planner_params_file=str(extra_params),
        **{"planner_" + name: value for name, value in files.items()},
    )
    planner = nodes["/wolf_planner"]
    assert planner["parameters"]["planner_type"] == "default"
    assert planner["parameters"]["autostart"] is True
    assert planner["parameters"]["startup_timeout"] == 42.0
    for name, value in files.items():
        assert planner["parameters"][name] == value
    parameter_paths = [
        planner["command"][i + 1] for i, arg in enumerate(planner["command"])
        if arg == "--params-file"
    ]
    assert parameter_paths[-1] == str(extra_params)


def test_paired_defaults_use_the_robot_owned_model(expand, installed_planner):
    nodes, _, _ = expand(robot_model="go1", sensors="true")
    config = Path(get_package_share_directory("wolf_planner")) / "config" / "robots" / "go1"
    params = nodes["/wolf_planner"]["parameters"]
    for name, filename in (
        ("task_file", "task.info"),
        ("reference_file", "reference.info"), ("gait_file", "gait.info"),
    ):
        assert params[name] == str(config / filename)
        assert Path(params[name]).is_file()
    assert params["autostart"] is True
    assert not Path(params["urdf_file"]).exists()  # Launch shutdown cleaned its temporary export.
    assert "camera_optical_frame" in nodes["/wolf_planner"]["urdf"]
    assert "<ros2_control" not in nodes["/wolf_planner"]["urdf"]


@pytest.mark.parametrize("robot_name", ["", "spot1"])
def test_controller_only_does_not_resolve_planner(expand, robot_name):
    nodes, package_lookups, processes = expand(
        robot_name=robot_name, gazebo="false", spawn_robot="false", launch_planner="false",
    )
    prefix = "/" + robot_name if robot_name else ""
    assert "wolf_planner" not in package_lookups
    assert all(node["package"] != "wolf_planner" for node in nodes.values())
    assert prefix + "/wolf_controller_spawner" in nodes
    assert prefix + "/keyboard_node" in nodes
    assert prefix + "/spawn_robot" not in nodes
    assert len(processes) == 1
    assert "replace_yaml_placeholders.py" in " ".join(processes[0])


@pytest.mark.parametrize("robot", ["spot", "go1"])
@pytest.mark.parametrize("sensors", ["false", "true"])
def test_robot_entrypoint_pairs_the_selected_physical_model(expand, installed_planner, robot, sensors):
    share = Path(get_package_share_directory(robot + "_description"))
    nodes, _, processes = expand(entrypoint=share / "launch/controller.launch.xml", sensors=sensors)
    planners = [node for node in nodes.values() if node["package"] == "wolf_planner"]
    assert len(planners) == 1
    planner = planners[0]
    parameters = planner["parameters"]
    assert parameters["autostart"] is True
    assert parameters["planner_type"] == "default"
    assert parameters["use_sim_time"] is True
    assert parameters["allow_goal_commands"] is False
    assert parameters["velocity_gait"] == "trot"
    assert "/wolf_controller_spawner" in nodes
    assert len(processes) == 1  # Parameter resolution only: no posture or motion command.
    assert "replace_yaml_placeholders.py" in " ".join(processes[0])

    planned = ET.fromstring(planner["urdf"])
    controlled = ET.fromstring(xacro.process_file(
        str(share / "robots" / (robot + ".urdf.xacro")),
        mappings={"sensors": sensors, "floating_base_link": "false"},
    ).toxml())
    for tag in ("link", "joint"):
        def physical(root):
            return {item.get("name"): ET.canonicalize(ET.tostring(item), strip_text=True)
                    for item in root.findall(tag)}
        assert physical(planned) == physical(controlled)
    assert planned.find("joint[@type='floating']") is None
    assert planned.find("ros2_control") is None
    assert planned.find("gazebo") is None
    assert not Path(parameters["urdf_file"]).exists()


@pytest.mark.parametrize("robot", ["spot", "go1"])
def test_robot_entrypoint_forwards_paired_overrides(expand, installed_planner, robot):
    entrypoint = Path(get_package_share_directory(robot + "_description")) / "launch/controller.launch.xml"
    nodes, _, _ = expand(entrypoint=entrypoint, robot_name="fleet/robot", use_sim_time="false",
                         planner_type="adaptive", planner_autostart="false")
    planner = nodes["/fleet/robot/wolf_planner"]
    assert planner["parameters"]["planner_type"] == "adaptive"
    assert planner["parameters"]["autostart"] is False
    for node in nodes.values():
        assert node["namespace"] == "/fleet/robot"
        assert node["parameters"]["use_sim_time"] is False


@pytest.mark.parametrize("robot", ["spot", "go1"])
def test_robot_entrypoint_controller_only(expand, robot):
    try:
        share = Path(get_package_share_directory(robot + "_description"))
    except PackageNotFoundError:
        pytest.skip("robot descriptions are not installed; run again in the combined workspace")
    nodes, lookups, _ = expand(entrypoint=share / "launch/controller.launch.xml", launch_planner="false")
    assert "/wolf_controller_spawner" in nodes
    assert not any(node["package"] == "wolf_planner" for node in nodes.values())
    assert "wolf_planner" not in lookups
