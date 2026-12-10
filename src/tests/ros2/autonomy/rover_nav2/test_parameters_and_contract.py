"""The real Nav2 servers with our files: no undeclared key, the contract, the fail safe.

Nothing but the transforms is faked. ROS ignores a misspelt key without a word, so every server is
configured and asked which parameters it declared.
"""

import time
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TwistStamped
from launch import LaunchContext
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_common.launch import RewrittenYaml
from nav2_transforms import send_transforms
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.srv import ListParameters
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rover_nav2.rover_values import rewrites
from rover_node_kit.node.qos import LATCHED
from rover_test_utils import (
    NodeProcess,
    Probe,
    contract_problems,
    load_contract,
    unknown_parameters,
    wait_for,
)
from rover_test_utils.clock import ClockPublisher
from rover_test_utils.params import flatten
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros

SHARE = Path(get_package_share_directory("rover_nav2"))
SERVERS = [
    "controller_server",
    "smoother_server",
    "planner_server",
    "route_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "bt_navigator",
    "waypoint_follower",
]
COSTMAPS = ["local_costmap", "global_costmap"]
# parameter block: package, executable. navigation.launch.py starts none of these.
NOT_LAUNCHED = {
    "amcl": ("nav2_amcl", "amcl"),
    "map_server": ("nav2_map_server", "map_server"),
    "map_saver": ("nav2_map_server", "map_saver_server"),
    "docking_server": ("opennav_docking", "opennav_docking"),
}


def ask(probe, srv_type, name, request, timeout=30.0):
    """Call a service that only reads. An answer can get lost while a node starts, so ask again."""
    client = probe.create_client(srv_type, name)
    try:
        assert client.wait_for_service(timeout), f"no service {name}"
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            future = client.call_async(request)
            try:
                wait_for(future.done, 2.0, name)
                return future.result()
            except AssertionError:
                client.remove_pending_request(future)
        raise AssertionError(f"no answer from {name} in {timeout} s")
    finally:
        probe.destroy_client(client)


class Remote:
    """A node in another process, as unknown_parameters expects to see one."""

    def __init__(self, probe, name):
        self._probe, self._name = probe, name

    def get_parameters_by_prefix(self, prefix):
        name = f"{self._name}/list_parameters"
        answer = ask(self._probe, ListParameters, name, ListParameters.Request())
        return dict.fromkeys(answer.result.names)


def block(path, node):
    entry = yaml.safe_load(path.read_text())[node]
    entry = entry.get(node, entry)
    return flatten(entry["ros__parameters"])


def is_active(probe):
    name = "/lifecycle_manager_navigation/is_active"
    return ask(probe, Trigger, name, Trigger.Request(), timeout=60.0).success


def test_a_namespace_is_refused(ros):
    """The nodes are not moved into it, so they would start without their settings."""
    command = ["ros2", "launch", "rover_nav2", "navigation.launch.py", "sim:=true", "namespace:=x"]
    with NodeProcess(command) as launch:
        code = launch.wait_exit(30.0)
        assert code not in (None, 0), launch.output()[-5000:]
        assert "namespace:=x is not supported" in launch.output()


@pytest.fixture(scope="module", params=["nav2_params_sim.yaml", "nav2_params.yaml"])
def stack(request, ros):
    """navigation.launch.py, active, on the clock its file asks for."""
    sim = request.param == "nav2_params_sim.yaml"
    sim_time = Parameter("use_sim_time", value=sim)
    probe = Probe("nav2_probe", parameter_overrides=[sim_time])
    command = ["ros2", "launch", "rover_nav2", "navigation.launch.py", f"sim:={str(sim).lower()}"]
    with ros.running(ClockPublisher(), probe):
        send_transforms(probe, "base_footprint" if sim else "base_link")
        with NodeProcess(command) as launch:
            try:
                wait_for(lambda: is_active(probe), 60.0, "Nav2 to become active", interval=0.5)
            except AssertionError as error:
                raise AssertionError(f"{error}\n{launch.output()[-5000:]}") from None
            yield probe, rendered(request.param)
            launch.stop(timeout=30.0)


@pytest.mark.limit(100)
def test_the_launched_servers_declare_every_key(stack):
    probe, path = stack
    undeclared = {}
    for node in SERVERS:
        undeclared[node] = unknown_parameters(Remote(probe, f"/{node}"), block(path, node))
    for node in COSTMAPS:
        remote = Remote(probe, f"/{node}/{node}")
        undeclared[node] = unknown_parameters(remote, block(path, node))
    assert {k: v for k, v in undeclared.items() if v} == {}


@pytest.mark.limit(100)
def test_the_graph_matches_the_contract(stack):
    probe, path = stack
    if not sim_file(path):
        pytest.skip("the contract describes the sim file")
    nodes = {name for name, _ in probe.get_node_names_and_namespaces()} - {probe.get_name()}
    contract = load_contract(SHARE / "contract.yaml", on=("sim: true",))
    problems = contract_problems(probe, contract, nodes, timeout=2.0)
    # Topics internal to Nav2 are left out of the contract on purpose.
    assert [p for p in problems if not p.endswith("not in the contract")] == []
    actions = {f"/{a['name']}/_action/status" for a in contract["actions"]}
    assert actions <= {topic for topic, _ in probe.get_topic_names_and_types()}
    assert sorted(i.node_name for i in probe.get_publishers_info_by_topic("/cmd_vel_nav")) == [
        "collision_monitor",
        "goal_cancel",
    ]


@pytest.mark.limit(100)
def test_a_silent_obstacle_source_stops_the_rover(stack):
    """The comment on collision_monitor in the parameter files."""
    probe, path = stack
    if not sim_file(path):
        pytest.skip("one file is enough")

    def command():
        msg = TwistStamped()
        msg.header.stamp = probe.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x = 0.2
        return msg

    def empty_cloud():
        msg = PointCloud2(height=1, point_step=12)
        msg.header.stamp = probe.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.fields = [
            PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, n in enumerate("xyz")
        ]
        return msg

    def speeds():
        return [m.twist.linear.x for m in probe.messages("/cmd_vel_nav", last=5)]

    probe.listen("/cmd_vel_nav", TwistStamped)
    probe.every(0.05, command, TwistStamped, "/cmd_vel_smoothed")
    probe.wait_for_messages("/cmd_vel_nav", 5)
    assert speeds() == [0.0] * 5
    probe.every(0.1, empty_cloud, PointCloud2, "/lidar/points")
    wait_for(lambda: speeds() == [pytest.approx(0.2)] * 5, 10.0, "the command to pass")


@pytest.mark.limit(100)
def test_a_red_zone_on_the_ground_becomes_lethal_in_the_local_costmap(stack):
    """red_zone_layer: points at ground height from the red_zone node are marked."""
    probe, path = stack
    base = "base_footprint" if sim_file(path) else "base_link"
    zone = [(x, y, 0.0) for x in (2.0, 2.05, 2.1, 2.15, 2.2) for y in (-0.1, -0.05, 0.0, 0.05, 0.1)]

    def cloud():
        header = Header(stamp=probe.get_clock().now().to_msg(), frame_id=base)
        return point_cloud2.create_cloud_xyz32(header, zone)

    def cost_at(grid, x, y):
        info = grid.info
        col = int((x - info.origin.position.x) / info.resolution)
        row = int((y - info.origin.position.y) / info.resolution)
        return grid.data[row * info.width + col]

    def lethal():
        grids = probe.messages("/local_costmap/costmap", last=1)
        # 100 is lethal; the cells of the zone, not its inflated border
        cells = [cost_at(grids[0], x, y) for x, y, _ in zone] if grids else []
        return 100 in cells

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
    latched.durability = LATCHED.durability
    probe.listen("/local_costmap/costmap", OccupancyGrid, latched)
    sensor = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    probe.every(0.1, cloud, PointCloud2, "/red_zone/points", sensor)
    wait_for(lethal, 20.0, "the red zone to be lethal in the local costmap")
    grid = probe.messages("/local_costmap/costmap", last=1)[0]
    assert cost_at(grid, -2.0, 0.0) < 100, "only the zone is marked"


def rendered(name):
    """The parameter file as the launch file hands it to Nav2."""
    source = str(SHARE / "config" / name)
    filled = RewrittenYaml(source_file=source, param_rewrites=rewrites(), convert_types=True)
    return Path(filled.perform(LaunchContext()))


def sim_file(path):
    """The sim file is the one with a base_footprint robot frame."""
    params = yaml.safe_load(path.read_text())["bt_navigator"]["ros__parameters"]
    return params["robot_base_frame"] == "base_footprint"


def server_command(package, executable, node, params_file):
    path = Path(get_package_prefix(package)) / "lib" / package / executable
    return [str(path), "--ros-args", "-r", f"__node:={node}", "--params-file", str(params_file)]


def configure(probe, node):
    """Ask for the transition and wait for the state, the answer to it may get lost."""
    client = probe.create_client(ChangeState, f"/{node}/change_state")
    try:
        assert client.wait_for_service(15.0), f"no service of {node}"
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_CONFIGURE
        client.call_async(request)

        def inactive():
            answer = ask(probe, GetState, f"/{node}/get_state", GetState.Request(), 10.0)
            return answer.current_state.id == State.PRIMARY_STATE_INACTIVE

        wait_for(inactive, 15.0, f"{node} to be configured")
    finally:
        probe.destroy_client(client)


@pytest.mark.parametrize("name", ["nav2_params.yaml", "nav2_params_sim.yaml"])
@pytest.mark.parametrize("node", NOT_LAUNCHED)
def test_the_servers_that_are_not_launched_declare_every_key(ros, node, name):
    path = rendered(name)
    command = server_command(*NOT_LAUNCHED[node], node, path)
    probe = Probe("nav2_probe")
    with ros.running(ClockPublisher(), probe):
        # opennav_docking 1.3.x can segfault while configuring, so try again
        for attempt in range(3):
            with NodeProcess(command) as server:
                try:
                    configure(probe, node)
                    assert unknown_parameters(Remote(probe, f"/{node}"), block(path, node)) == []
                    # Not killed: a dead server stays visible and would take the next request.
                    server.stop()
                    return
                except AssertionError:
                    if server.alive() or attempt == 2:
                        raise


def test_every_key_of_the_depth_cloud_file_is_declared(ros):
    path = SHARE / "config" / "depth_cloud.yaml"
    command = server_command("rtabmap_util", "point_cloud_xyz", "depth_cloud", path)
    probe = Probe("nav2_probe")
    with ros.running(probe):
        with NodeProcess(command) as server:
            params = block(path, "depth_cloud")
            assert unknown_parameters(Remote(probe, "/depth_cloud"), params) == []
            server.stop()
