"""What `launch/icp.launch.py` starts: the simulator in the hall `production`, the driver, the monitor, RViz.
`launch/slam.launch.py` (task 3) starts the simulator with the tf tree of a mapper, the SLAM monitor and RViz,
and no driver: the students drive themselves, slam_toolbox they start in a second terminal.

The simulator's own `lab.launch.py` (repository `ir-mecanum-lab`) is included with config/production.json and
with its own RViz switched off: this lab brings an RViz config of its own (`rviz/icp.rviz`). The driver
(nodes/route_node.py) drives the loop, the monitor (nodes/monitor_node.py) prints how good odometry and ICP
are. The students' node is not started here; they run it themselves in a second terminal.
"""
import os
import shutil
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, \
    OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from . import paths

ARGS = [
    ("robot", "muster", "robot name"),
    ("speed", "0.5", "speed of the driver along the loop, m/s"),
    ("rviz", "auto", "RViz 2 with the lab's view: auto | true | false"),
    ("headless", "true", "without the simulator window: you see only what the robot measures (false: the hall)"),
    ("seconds", "", "end after N s of simulation time (empty = until Ctrl-C)"),
]
NODE = "ros2 run ohm_icp icp_node.py --ros-args -p task:=1"
SLAM_ARGS = [
    ("robot", "muster", "robot name (config/slam_toolbox.yaml names it too)"),
    ("drive", "false", "true: the driver drives the loop (for a demo); false: you drive"),
    ("speed", "0.5", "speed of the driver along the loop, m/s"),
    ("rviz", "auto", "RViz 2 with the view of task 3: auto | true | false"),
    ("headless", "true", "without the simulator window: you see only what the robot measures (false: the hall)"),
    ("seconds", "", "end after N s of simulation time (empty = until Ctrl-C)"),
]
SLAM = "ros2 launch slam_toolbox online_async_launch.py slam_params_file:=config/slam_toolbox.yaml use_sim_time:=true"
TELEOP = "ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/{robot}/cmd_vel"


def rviz_config(robot: str, name: str = "icp") -> str:
    """Fill the `{robot}` placeholder of the lab's RViz template rviz/<name>.rviz; returns the generated file."""
    with open(paths.lab_file("rviz", f"{name}.rviz"), encoding="utf-8") as handle:
        text = handle.read()
    target = f"/tmp/ohm_icp_{'' if name == 'icp' else name + '_'}{robot}.rviz"
    with open(target, "w", encoding="utf-8") as handle:
        handle.write(text.replace("{robot}", robot))
    return target


def given_node(name: str, robot: str, *parameters: str) -> ExecuteProcess:
    """One of nodes/*.py, started with the Python of this launch, from the checkout or the install."""
    command = [sys.executable, paths.lab_file("nodes", name), "--ros-args", "-p", f"robot:={robot}"]
    for parameter in parameters:
        command += ["-p", parameter]
    return ExecuteProcess(cmd=command, name=name[:-3], output="screen", emulate_tty=True)


def _after_exit(event, _context):
    """The simulator ended (window closed, `seconds:=` reached): driver, monitor and RViz end with it."""
    if event.action.name.startswith("mecanum_sim"):
        return [Shutdown(reason="the simulator ended")]
    return None


def _start(context, slam: bool = False):
    arg = lambda name: LaunchConfiguration(name).perform(context)   # noqa: E731
    simulator = paths.simulator_root()
    robot = arg("robot")
    forwarded = {"config": paths.lab_file("config", "production.json"), "robot": robot, "rviz": "false",
                 "truth": "true", "headless": arg("headless")}
    if slam:            # slam_toolbox owns map -> odom; a beam without echo as inf, which slam_toolbox skips
        forwarded.update(tf_tree="slam", lidar_no_echo="inf")
    if arg("seconds"):
        forwarded["seconds"] = arg("seconds")
    if slam:
        driver = arg("drive").lower() == "true"
        actions = [LogInfo(msg=f"[icp] task 3: robot '{robot}' in the hall 'production' (simulator {simulator}). "
                               f"Terminal 2, in the folder ohm_icp: {SLAM}. Terminal 3, to drive: "
                               + TELEOP.format(robot=robot))]
    else:
        driver = True
        actions = [LogInfo(msg=f"[icp] robot '{robot}' drives the loop in the hall 'production' "
                               f"(simulator {simulator}); start your node in a second terminal: {NODE}")]
    actions += [IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(simulator, "launch", "lab.launch.py")),
                    launch_arguments=forwarded.items()),
                given_node("slam_monitor_node.py" if slam else "monitor_node.py", robot),
                RegisterEventHandler(OnProcessExit(on_exit=_after_exit))]
    if driver:
        actions.append(given_node("route_node.py", robot, f"speed:={arg('speed')}"))
    wanted = arg("rviz").lower()
    if wanted == "true" or (wanted == "auto" and shutil.which("rviz2")):
        actions.append(ExecuteProcess(cmd=["rviz2", "--display-config", rviz_config(robot, "slam" if slam else "icp"),
                                           "--ros-args", "-p", "use_sim_time:=true"],
                                      name="rviz2", output="screen"))
    elif wanted == "auto":
        actions.append(LogInfo(msg="[icp] rviz2 is not installed: sudo apt install ros-$ROS_DISTRO-rviz2"))
    return actions


def describe(slam: bool = False) -> LaunchDescription:
    return LaunchDescription([DeclareLaunchArgument(name, default_value=default, description=text)
                              for name, default, text in (SLAM_ARGS if slam else ARGS)]
                             + [OpaqueFunction(function=_start, kwargs={"slam": slam})])
