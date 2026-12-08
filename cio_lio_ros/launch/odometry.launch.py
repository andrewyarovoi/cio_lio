# Copyright (c) 2026 Jacopo Cioni.
# SPDX-License-Identifier: Apache-2.0 AND MIT
#
# Licensed under the Apache License, Version 2.0 (the "License"); you may not use this file except in compliance
# with the License. You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software distributed under the License is distributed
# on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the License for
# the specific language governing permissions and limitations under the License.
#
# This file is derived from RKO-LIO (https://github.com/PRBonn/rko_lio), distributed under the following
# license:
#
# MIT License
#
# Copyright (c) 2025 Meher V.R. Malladi.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""cio_lio odometry launch file (TASK.md Tasks 91 and 92).

Parameters come from config_file and from the command line: any name:=value that is not one of the launch arguments
below goes to the node as a parameter (the command line wins over the file). The node declares and documents every
parameter (ros2 param describe <node> <name>) and refuses unknown ones; the LIO parameters are described in
cio_lio_core/lio_config_fields.hpp. config_file is a cio_lio YAML (flat keys, or nested blocks such as
lidar_timestamps:) or a ROS parameter file (<node>: ros__parameters:).

The launch options mode, odom_at_imu_rate, use_composition, namespace, rviz, rviz_config_file and log_level can be
written in config_file too (Task 92); given on the command line as well, the command line wins. config_file itself is
a command-line argument only. use_composition:=true (Task 94) loads the online node as a component in a
component_container instead of running its executable.

The output topics have fixed relative names (cio_lio/odom, cio_lio/local_map, cio_lio/frame, cio_lio/markers,
cio_lio/odom_at_imu_rate, cio_lio/lidar_acceleration): put them in a namespace with namespace:=<ns>, or rename them with
a `remappings:` block in the YAML, default name -> new name.
"""

import re
import sys
from pathlib import Path

import launch_ros.actions
import launch_ros.descriptions
import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

# (name, default, description) of the launch arguments shown by `ros2 launch cio_lio_ros odometry.launch.py -s`.
LAUNCH_ARGUMENTS = [
    ("mode", "online", "'online' (subscribe to live topics) or 'offline' (drain a rosbag at full speed)"),
    ("odom_at_imu_rate", "false",
     "With mode:=online, run the sequential node that also publishes IMU-rate odometry on cio_lio/odom_at_imu_rate"),
    ("use_composition", "false",
     "With mode:=online, load the node as a component (cio_lio::ros::OnlineNode, or OnlineImuRateNode with "
     "odom_at_imu_rate) in a component_container"),
    ("config_file", "", "YAML file with the parameters (cio_lio YAML, or ROS parameter file with ros__parameters); "
     "it may also set the other launch options, the command line wins"),
    ("namespace", "", "ROS namespace of the node and of its topics"),
    ("rviz", "false", "Launch RViz as well"),
    ("rviz_config_file", "config/default.rviz",
     "RViz config file; any value other than the default is passed to rviz as is"),
    ("log_level", "info", "ROS log level [debug|info|warn|error|fatal]"),
    ("imu_topic", "", "IMU input topic (required, here or in config_file)"),
    ("lidar_topic", "", "LiDAR PointCloud2 input topic (required, here or in config_file)"),
    ("base_frame", "os_sensor", "Frame of the odometry estimate (defaults to os_sensor)"),
    ("bag_path", "", "[offline only] ROS bag to process (required with mode:=offline)"),
    ("skip_to_time", "0.0", "[offline only] Skip to this time in the bag [s]"),
]
# Launch arguments that are also node parameters: passed on when given.
NODE_ARGUMENTS = {"imu_topic", "lidar_topic", "base_frame", "bag_path", "skip_to_time"}
# Keys for the launch file only, never passed to the node.
LAUNCH_ONLY_KEYS = {"mode", "odom_at_imu_rate", "use_composition", "config_file", "namespace", "rviz", "rviz_config_file",
                    "log_level"}
# Task 94: the components registered by CMakeLists.txt (rclcpp_components_register_node).
COMPONENTS = {False: "cio_lio::ros::OnlineNode", True: "cio_lio::ros::OnlineImuRateNode"}
# Task 92: the launch options that config_file may set as well (the command line wins).
FILE_LAUNCH_KEYS = LAUNCH_ONLY_KEYS - {"config_file"}
# Output-topic parameters before Task 91, now remappings of the fixed names.
TOPIC_PARAMETERS = {
    "odom_topic": "cio_lio/odom",
    "map_topic": "cio_lio/local_map",
    "deskewed_scan_topic": "cio_lio/frame",
    "seq.odom_at_imu_rate_topic": "cio_lio/odom_at_imu_rate",
}
REQUIRED = ["imu_topic", "lidar_topic"]
EXTRINSICS = ["extrinsic_lidar2base_quat_xyzw_xyz", "extrinsic_imu2base_quat_xyzw_xyz"]
# PyYAML reads 1e-4 (an exponent without a dot) as a string.
EXPONENT_NUMBER = re.compile(r"^[+-]?(\d+\.?\d*|\.\d+)[eE][+-]?\d+$")


def fail(lines):
    print("\n" + "=" * 40 + "\n[ERROR] " + "\n".join(lines) + "\n" + "=" * 40 + "\n")
    sys.exit(1)


def warn(message):
    print(f"[WARN] {message}")


def coerce_cli_value(text):
    """A command-line value as the type it reads as: bool, int, float, list, otherwise the string itself."""
    stripped = text.strip()
    if stripped.lower() in ("true", "false"):
        return stripped.lower() == "true"
    for cast in (int, float):
        try:
            return cast(stripped)
        except ValueError:
            pass
    if stripped.startswith("["):
        return [normalize(item) for item in yaml.safe_load(stripped)]
    return text


def normalize(value):
    """YAML values with the numbers PyYAML leaves as strings (1e-4) read as numbers."""
    if isinstance(value, str) and EXPONENT_NUMBER.match(value.strip()):
        return float(value)
    if isinstance(value, list):
        return [normalize(item) for item in value]
    return value


def flatten(values, prefix=""):
    """Nested blocks (lidar_timestamps: {force_relative: true}) as the dotted names the node declares."""
    flat = {}
    for key, value in values.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            flat.update(flatten(value, f"{name}."))
        else:
            flat[name] = normalize(value)
    return flat


def load_config_file(path):
    """(parameters, remappings) of a cio_lio YAML or of a ROS parameter file."""
    if not path:
        return {}, {}
    with open(path, "r") as f:
        content = yaml.safe_load(f) or {}
    # A ROS parameter file: <node name or /**>: {ros__parameters: {...}}.
    if content and all(isinstance(value, dict) and "ros__parameters" in value for value in content.values()):
        merged = {}
        for value in content.values():
            merged.update(value["ros__parameters"])
        content = merged
    remappings = content.pop("remappings", None) or {}
    if not isinstance(remappings, dict):
        fail(["remappings must be a mapping, default topic name: new name"])
    return flatten(content), {str(key): str(value) for key, value in remappings.items()}


def command_line_parameters(context):
    """name:=value pairs of the command line that are meant for the node."""
    parameters = {}
    for argument in getattr(context, "argv", []):
        if ":=" not in argument:
            continue
        name, text = argument.split(":=", 1)
        if name in LAUNCH_ONLY_KEYS:
            continue
        parameters[name] = coerce_cli_value(text)
    return parameters


def command_line_names(context):
    """Names given on the command line as name:=value."""
    return {argument.split(":=", 1)[0] for argument in getattr(context, "argv", []) if ":=" in argument}


def launch_options(context, file_options):
    """Task 92: each launch option from the command line if given there, else from config_file, else its default."""
    given = command_line_names(context)
    options = {}
    for name in FILE_LAUNCH_KEYS:
        if name not in given and name in file_options:
            value = file_options[name]
            options[name] = str(value).lower() if isinstance(value, bool) else str(value)
        else:
            options[name] = LaunchConfiguration(name).perform(context)
    return options


def split_launch_options(params):
    """The launch options of config_file, taken out of its node parameters."""
    if "config_file" in params:
        params.pop("config_file")
        warn("config_file in the config file is ignored: it is a command-line argument only.")
    return {key: params.pop(key) for key in sorted(FILE_LAUNCH_KEYS & params.keys())}


def build_parameters(context, params, remappings, mode, odom_at_imu_rate):
    params.update(command_line_parameters(context))

    # Output-topic parameters before Task 91: remappings of the fixed names.
    for key, default_name in TOPIC_PARAMETERS.items():
        if key in params:
            target = str(params.pop(key))
            remappings.setdefault(default_name, target)
            warn(f"{key} is deprecated (Task 91): remapping {default_name} -> {target}; "
                 f"write it as `remappings: {{{default_name}: {target}}}`.")

    # Parameters of the other pipelines.
    is_offline = mode == "offline"
    is_seq = not is_offline and odom_at_imu_rate
    dropped = []
    for key in list(params):
        if (key.startswith("seq.") and not is_seq) or \
           ((key.startswith("async.") or key == "debug_watchdog_s") and is_seq) or \
           (key in ("bag_path", "skip_to_time", "publish_bag_progress") and not is_offline):
            dropped.append(key)
            params.pop(key)
    if dropped:
        warn(f"not used by the {mode}{' imu-rate' if is_seq else ''} pipeline, ignored: {dropped}")
    if is_offline and odom_at_imu_rate:
        warn("odom_at_imu_rate:=true has no effect with mode:=offline; running the async offline pipeline.")

    legacy = [key for key in params if key.startswith("lts_")]
    if legacy:
        warn(f"legacy lidar timestamp parameters {legacy} are unknown to the node: rename them to "
             "lidar_timestamps.<suffix> (e.g. lts_force_absolute -> lidar_timestamps.force_absolute).")

    missing = [name for name in REQUIRED + (["bag_path"] if is_offline else []) if not params.get(name)]
    if missing:
        fail([f"missing required parameter(s): {', '.join(missing)}",
              "Provide them on the command line (name:=value) or in the config file."])
    given = [name for name in EXTRINSICS if params.get(name) not in ("", None)]
    if given and len(given) != len(EXTRINSICS):
        fail([f"extrinsic parameters incomplete: if one of {', '.join(EXTRINSICS)} is set, both must be.",
              "If you only need one, set the other explicitly to identity [0, 0, 0, 1, 0, 0, 0]."])
    return params, remappings


def prepare_rviz_config(rviz_config_file: Path, parameters: dict) -> Path:
    """The RViz config: a custom one as is, or the default one patched with base_frame and odom_frame."""
    default_config = Path("config/default.rviz")
    if rviz_config_file != default_config:
        return rviz_config_file

    rviz_config_file = Path(get_package_share_directory("cio_lio_ros")) / rviz_config_file
    use_body = bool(parameters.get("publish_in_body_frame", False))
    target_frame = parameters.get("body_frame", "body") if use_body else parameters.get("base_frame", "os_sensor")
    odom_frame = parameters.get("odom_frame", "odom")
    if not target_frame and not odom_frame:
        return rviz_config_file

    with open(rviz_config_file, "r") as f:
        rviz_cfg = yaml.safe_load(f)
    try:
        if target_frame:
            rviz_cfg["Visualization Manager"]["Views"]["Current"]["Target Frame"] = target_frame
        if odom_frame:
            rviz_cfg["Visualization Manager"]["Global Options"]["Fixed Frame"] = odom_frame
    except Exception as e:
        raise RuntimeError(
            f"Could not patch RViz config with frames (target_frame={target_frame}, odom_frame={odom_frame}): {e}"
        )

    import tempfile

    tmp = tempfile.NamedTemporaryFile(mode="w", suffix=".rviz", delete=False)
    yaml.safe_dump(rviz_cfg, tmp)
    tmp.flush()
    # since its the default rviz config file, we also want to viz the deskewed scan and local map
    parameters["publish_deskewed_scan"] = True
    parameters["publish_local_map"] = True
    return Path(tmp.name)


def launch_setup(context, *args, **kwargs):
    file_params, remappings = load_config_file(LaunchConfiguration("config_file").perform(context))
    options = launch_options(context, split_launch_options(file_params))
    mode = options["mode"].lower()
    if mode not in ("online", "offline"):
        raise RuntimeError(f"Unknown mode '{mode}'. Valid: online | offline.")
    odom_at_imu_rate = options["odom_at_imu_rate"].lower() == "true"
    namespace = options["namespace"]

    params, remappings = build_parameters(context, file_params, remappings, mode, odom_at_imu_rate)

    rviz_enabled = options["rviz"].lower() == "true"
    if rviz_enabled:
        rviz_config_file = prepare_rviz_config(Path(options["rviz_config_file"]), params)

    print("\n" + "=" * 40 + "\n")
    print("Using Launch configuration:\n")
    print(yaml.dump(params, sort_keys=False, default_flow_style=False, indent=4))
    if remappings:
        print("Remappings:\n" + yaml.dump(remappings, default_flow_style=False, indent=4))
    print("=" * 40 + "\n")
    print(f"RViz enabled: {rviz_enabled}")

    if mode == "online":
        node_executable = "online_imu_rate_node" if odom_at_imu_rate else "online_node"
    else:
        node_executable = "cio_lio_offline_node"

    node_options = {"namespace": namespace} if namespace else {}
    use_composition = options["use_composition"].lower() == "true"
    if use_composition and mode != "online":
        warn("use_composition:=true has no effect with mode:=offline (no offline component); running the executable.")
        use_composition = False
    if use_composition:
        # Task 94: the same node as a component, e.g. to share a process with a robot's other components.
        nodes = [
            launch_ros.actions.ComposableNodeContainer(
                name="cio_lio_container",
                namespace=namespace,
                package="rclcpp_components",
                executable="component_container",
                composable_node_descriptions=[
                    launch_ros.descriptions.ComposableNode(
                        package="cio_lio_ros",
                        plugin=COMPONENTS[odom_at_imu_rate],
                        parameters=[params],
                        remappings=list(remappings.items()),
                        **node_options,
                    )
                ],
                output="screen",
                arguments=["--ros-args", "--log-level", options["log_level"]],
                emulate_tty=True,
            )
        ]
    else:
        nodes = [
            launch_ros.actions.Node(
                package="cio_lio_ros",
                executable=node_executable,
                parameters=[params],
                remappings=list(remappings.items()),
                output="screen",
                arguments=["--ros-args", "--log-level", options["log_level"]],
                emulate_tty=True,
                **node_options,
            )
        ]
    if rviz_enabled:
        nodes.append(
            launch_ros.actions.Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", rviz_config_file.as_posix()],
                output="screen",
                **node_options,
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=description)
         for name, default, description in LAUNCH_ARGUMENTS]
        + [OpaqueFunction(function=launch_setup)]
    )
