# ohm_icp

Lab *ICP* for the simulator [ir-mecanum-lab](https://github.com/christianpfitzner/ir-mecanum-lab): scan matching
after Besl and McKay, first alone, then with the odometry as the start; then a map with `slam_toolbox`.
Handout: [docs/icp.pdf](docs/icp.pdf), the same text in the [wiki](https://github.com/christianpfitzner/ohm_icp/wiki).
Questions: [Discussions](https://github.com/christianpfitzner/ohm_icp/discussions), category *Q&A*.

## Install

Students: fork this repository first and clone your fork instead.

```bash
sudo apt install ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-teleop-twist-keyboard ros-$ROS_DISTRO-nav2-map-server ros-$ROS_DISTRO-tf2-tools
cd ~/ros2_ws/src
git clone git@github.com:christianpfitzner/ir-mecanum-lab.git
git clone git@github.com:christianpfitzner/ohm_icp.git
cd ~/ros2_ws
colcon build --symlink-install --packages-select mecanum_lab_interfaces mecanum_lab ohm_icp
source install/setup.bash
```

## Run

| command | what |
|---|---|
| `python3 student/synthetic.py --d-max 0.3` | task 1, no ROS: your ICP on two made-up scans of a room, one iteration per key (`--x --y --deg`, `--metric line`) |
| `ros2 launch ohm_icp icp.launch.py` | simulator in the hall `production`, the robot drives a loop, monitor, RViz |
| `ros2 run ohm_icp icp_node.py --ros-args -p task:=1` | your ICP: task 1 alone, task 2 with the odometry as the start |
| `ros2 launch ohm_icp slam.launch.py` | task 3: simulator for `slam_toolbox`, no driver (`drive:=true` for a demo), RViz with the map |
| `ros2 launch slam_toolbox online_async_launch.py slam_params_file:=config/slam_toolbox.yaml use_sim_time:=true` | task 3, in the folder `ohm_icp`: `slam_toolbox` |
| `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/muster/cmd_vel` | task 3: you drive |
| `ros2 run nav2_map_server map_saver_cli -f hall_map --ros-args -p use_sim_time:=true` | task 3: save the map |
| `ros2 run ohm_icp plot_run.py` | plots of the newest run in `runs/` |
| `python3 hint.py 1.3` | the next of three hints for `STUDENT 1.3`; without a block: the hints opened so far |

Your code: `student/icp.py`, `student/scan_odometry.py`. Launch arguments: `speed:=`, `robot:=`, `rviz:=`,
`headless:=` (default `true`: no simulator window, the students do not see the hall), `seconds:=`.

## Parameters of the node

| parameter | default | |
|---|---|---|
| `task` | 1 | 1 ICP alone · 2 ICP with the odometry as the start |
| `every` | 10 | match every n-th scan (20 scans per second) |
| `d_max` | 0.3 | m, pairs farther apart do not count; 0 = all count |
| `max_iter`, `eps` | 50, 1e-7 | at most this many iterations; stop when the error (m²) changed by less |
| `metric` | point | `point` point-to-point, `line` point-to-line (extra task Z.1, Z.2) |

## Tests

```bash
python3 check.py 1.3                  # one block; 1 a task, nothing all; in the folder ohm_icp
ros2 run ohm_icp check.py 1.3         # the same from any folder
```

On GitHub every push runs these checks too: tab *Actions*, the run, its summary (in a fork switch Actions on there once).
