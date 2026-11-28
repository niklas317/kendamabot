"""Piper (with gripper) in Gazebo Sim (Harmonic) with gz_ros2_control (ROS 2 Jazzy)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_piper_gz_launch(urdf_name, controllers, with_gripper_mirror):
    description_share = get_package_share_directory('piper_description')
    xacro_file = os.path.join(description_share, 'urdf', urdf_name)
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    world_arg = DeclareLaunchArgument(
        'world', default_value='empty.sdf',
        description='Gazebo Sim world (file name or path)')

    # Let Gazebo resolve package:// / model:// URIs to the description share.
    resource_path = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        [os.path.dirname(description_share), os.pathsep,
         EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -v 3 ', LaunchConfiguration('world')],
            'on_exit_shutdown': 'true',
        }.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True,
                     'publish_frequency': 15.0}])

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'piper', '-z', '0.0'])

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=[name, '--controller-manager', '/controller_manager'],
            parameters=[{'use_sim_time': True}])

    jsb = spawner('joint_state_broadcaster')
    # Order: robot spawned -> joint_state_broadcaster -> trajectory controllers
    after_spawn = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb]))
    after_jsb = RegisterEventHandler(OnProcessExit(
        target_action=jsb, on_exit=[spawner(c) for c in controllers]))

    actions = [world_arg, resource_path, gz_sim, clock_bridge, robot_state_publisher,
               spawn, after_spawn, after_jsb]

    if with_gripper_mirror:
        # joint8 mirrors joint7 (the two gripper fingers)
        actions.append(Node(
            package='piper_gazebo',
            executable='joint8_ctrl.py',
            output='screen',
            parameters=[{'use_sim_time': True}]))

    return LaunchDescription(actions)


def generate_launch_description():
    return generate_piper_gz_launch(
        'piper_description_gazebo.xacro',
        ['arm_controller', 'gripper_controller', 'gripper8_controller'],
        with_gripper_mirror=True)
