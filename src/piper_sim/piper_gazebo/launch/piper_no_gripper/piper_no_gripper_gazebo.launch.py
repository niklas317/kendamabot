"""Piper (no gripper) in Gazebo Sim (Harmonic) with gz_ros2_control (ROS 2 Jazzy)."""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory


def _load_common():
    path = os.path.join(get_package_share_directory('piper_gazebo'),
                        'launch', 'piper_with_gripper', 'piper_gazebo.launch.py')
    spec = importlib.util.spec_from_file_location('piper_gazebo_common', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def generate_launch_description():
    return _load_common().generate_piper_gz_launch(
        'piper_no_gripper_description_gazebo.xacro',
        ['arm_controller'],
        with_gripper_mirror=False)
