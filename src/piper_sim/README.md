# piper_sim

[EN](README(EN).md)

![ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange.svg)

|ROS |STATE|
|---|---|
|![ros](https://img.shields.io/badge/ROS-jazzy-blue.svg)|![Pass](https://img.shields.io/badge/Pass-blue.svg)|

## 1 Gazebo仿真 (Gazebo Sim / Harmonic)

ROS 2 Jazzy 不再支持 Gazebo Classic，仿真改用 Gazebo Sim (Harmonic)，通过 `ros_gz_sim` 和 `gz_ros2_control` 实现。

### 1.0 环境配置

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers
```

### 1.1 piper Gazebo仿真（带夹爪）

```bash
cd piper_ros
source install/setup.bash
ros2 launch piper_gazebo piper_gazebo.launch.py            # 可选: world:=<file.sdf>
```

### 1.2 piper Gazebo仿真（不带夹爪）

```bash
ros2 launch piper_gazebo piper_no_gripper_gazebo.launch.py
```

**注意：** 若要用MoveIt控制，需先启动Gazebo，再启动MoveIt，并使用 `piper_moveit.launch.py` 而不是 `demo.launch.py`（其 `use_sim_time` 参数默认为 `true`）。

## 2 MuJoCo仿真

### 2.1 安装MuJoCo

脚本使用官方 `mujoco` Python 绑定（旧的 `mujoco-py` 不支持 Python 3.12）：

```bash
pip install --user --break-system-packages mujoco
```

### 2.2 piper MuJoCo仿真（带夹爪）

```bash
cd piper_ros
source install/setup.bash
ros2 run piper_mujoco piper_mujoco_ctrl.py
```

默认跟随 `/joint_states`，例如使用rviz滑条控制：

```bash
ros2 launch piper_description display_urdf.launch.py
```

### 2.3 piper MuJoCo仿真（不带夹爪）

```bash
ros2 run piper_mujoco piper_no_gripper_mujoco_ctrl.py
ros2 launch piper_description display_no_gripper_urdf.launch.py
```

### 2.4 作为真实驱动节点的替代（演练）

MuJoCo节点可以模拟 `piper_ctrl_single_node` 的话题接口（命令 `joint_ctrl_single`，`velocity[6]` 为速度百分比；反馈 `joint_states_single`），从而在无硬件情况下测试工具（例如 `piper_step_response --sim`）：

```bash
ros2 run piper_mujoco piper_mujoco_ctrl.py --ros-args \
    -p command_topic:=/joint_ctrl_single -p feedback_topic:=/joint_states_single
```

参数：`command_topic`（默认 `/joint_states`）、`feedback_topic`（默认为空=不发布）、`viewer`（默认 `true`）、`rate_hz`（默认 200）、`max_joint_speed`（100%速度时的 rad/s，仅为粗略模拟）、`gravity_compensation`（默认 `true`）、`initial_positions`。

### 控制参数介绍

[带夹爪版本的控制参数](../piper_description/mujoco_model/piper_description.xml)

[不带夹爪版本的控制参数](../piper_description/mujoco_model/piper_no_gripper_description.xml)

- `damping="100"` 调整关节阻尼
- `kp="10000"` 调整关节控制增益
- `forcerange="-100 100"` 调整关节控制力矩范围
