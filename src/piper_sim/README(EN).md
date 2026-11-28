# piper_sim

[中文](README.md)

![ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange.svg)

|ROS |STATE|
|---|---|
|![ros](https://img.shields.io/badge/ROS-jazzy-blue.svg)|![Pass](https://img.shields.io/badge/Pass-blue.svg)|

## 1 Gazebo Simulation (Gazebo Sim / Harmonic)

Gazebo Classic does not exist on ROS 2 Jazzy. The simulation uses Gazebo Sim (Harmonic) via `ros_gz_sim` and `gz_ros2_control`.

### 1.0 Environment Setup

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers
```

### 1.1 Piper Gazebo Simulation (With Gripper)

```bash
cd piper_ros
source install/setup.bash
ros2 launch piper_gazebo piper_gazebo.launch.py            # optional: world:=<file.sdf>
```

The launch file:

- starts `gz sim` with `empty.sdf`
- spawns the robot from `robot_description`
- bridges `/clock`
- spawns `joint_state_broadcaster`, `arm_controller`, `gripper_controller` and `gripper8_controller`
- runs `joint8_ctrl.py`, which mirrors joint7 onto joint8

### 1.2 Piper Gazebo Simulation (Without Gripper)

```bash
ros2 launch piper_gazebo piper_no_gripper_gazebo.launch.py
```

**Note:** To control the simulated arm with MoveIt, start Gazebo first, then MoveIt with `piper_moveit.launch.py` (not `demo.launch.py`). Its `use_sim_time` argument defaults to `true`.

## 2 MuJoCo Simulation

### 2.1 Install MuJoCo

The scripts use the official `mujoco` Python bindings. The old `mujoco-py` does not work with Python 3.12.

```bash
pip install --user --break-system-packages mujoco
```

### 2.2 Piper MuJoCo Simulation (With Gripper)

```bash
cd piper_ros
source install/setup.bash
ros2 run piper_mujoco piper_mujoco_ctrl.py
```

By default the arm follows `/joint_states`, for example from the RViz sliders:

```bash
ros2 launch piper_description display_urdf.launch.py
```

### 2.3 Piper MuJoCo Simulation (Without Gripper)

```bash
ros2 run piper_mujoco piper_no_gripper_mujoco_ctrl.py
ros2 launch piper_description display_no_gripper_urdf.launch.py
```

### 2.4 Stand-in for the real driver (dry runs)

The node can mimic `piper_ctrl_single_node`'s topic interface. In this mode:

- commands arrive on `joint_ctrl_single`, with `velocity[6]` as the speed %
- feedback is published on `joint_states_single`

Tools written against the driver, such as `piper_step_response --sim`, can then be tested without hardware:

```bash
ros2 run piper_mujoco piper_mujoco_ctrl.py --ros-args \
    -p command_topic:=/joint_ctrl_single -p feedback_topic:=/joint_states_single
```

Parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `command_topic` | `/joint_states` | topic the arm follows |
| `feedback_topic` | `''` | publish joint feedback here (`''` = off) |
| `viewer` | `true` | open the MuJoCo viewer (`false` = headless) |
| `rate_hz` | `200` | control and feedback rate |
| `max_joint_speed` | `3.0` | rad/s at 100% speed. A rough emulation of the arm's speed rate, **not** an identified model |
| `gravity_compensation` | `true` | cancel gravity like the real joint controllers |
| `initial_positions` | `[0]*6` | start pose (rad) |

### Control Parameter Introduction

[Control parameters for the gripper version](../piper_description/mujoco_model/piper_description.xml)

[Control parameters for the non-gripper version](../piper_description/mujoco_model/piper_no_gripper_description.xml)

- `damping="100"` adjusts joint damping
- `kp="10000"` adjusts the joint control gain
- `forcerange="-100 100"` adjusts the joint control torque range
