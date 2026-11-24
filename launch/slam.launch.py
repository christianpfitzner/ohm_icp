"""Lab "ICP", task 3: the simulator in the hall `production` for slam_toolbox; you drive, RViz shows the map.

    ros2 launch ohm_icp slam.launch.py
    ros2 launch slam_toolbox online_async_launch.py slam_params_file:=config/slam_toolbox.yaml use_sim_time:=true
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/muster/cmd_vel

`--show-args` lists the arguments; ohm_icp/launching.py does the work.
"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))   # checkout, even via a symlink
if HERE not in sys.path:
    sys.path.append(HERE)
from ohm_icp.launching import describe                         # noqa: E402


def generate_launch_description():
    return describe(slam=True)
