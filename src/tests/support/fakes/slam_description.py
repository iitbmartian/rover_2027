"""What slam.launch.py would start with some arguments, read without starting anything."""

import importlib.util
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import perform_substitutions

SHARE = get_package_share_directory("rover_slam")
LAUNCH_FILE = os.path.join(SHARE, "launch", "slam.launch.py")


def nodes(**arguments):
    """{executable: {package, params, remaps, args, namespace}} for these launch arguments."""
    spec = importlib.util.spec_from_file_location("slam_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    entities = module.generate_launch_description().entities
    context = LaunchContext()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            default = perform_substitutions(context, entity.default_value)
            context.launch_configurations[entity.name] = arguments.pop(entity.name, default)
    assert not arguments, f"not launch arguments: {sorted(arguments)}"
    opaque = next(e for e in entities if isinstance(e, OpaqueFunction))
    return dict(_read(node, context) for node in opaque.execute(context))


def _read(node, context):
    # launch_ros has no public way to ask a Node for its parameters before it runs
    node._perform_substitutions(context)
    params = {}
    for path, _ in node._Node__expanded_parameter_arguments or []:
        with open(path) as f:
            params.update(yaml.safe_load(f)["/**"]["ros__parameters"])
    # the command is the program, then the node's own arguments, then what launch_ros adds
    own = len(node._Node__arguments or [])
    args = [perform_substitutions(context, part) for part in node.cmd[1 : 1 + own]]
    namespace = node.expanded_node_namespace
    return node.node_executable, {
        "package": node.node_package,
        "params": params,
        "remaps": dict(node.expanded_remapping_rules or []),
        "args": args,
        "namespace": "" if namespace == node.UNSPECIFIED_NODE_NAMESPACE else namespace.strip("/"),
    }
