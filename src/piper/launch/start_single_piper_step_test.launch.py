"""Driver bring-up for step-response tests on the REAL arm.

Differences to start_single_piper.launch.py (on purpose):
  * auto_enable is false: the arm is enabled by piper_step_response after
    an operator confirmation (enable_srv).
  * NO remap of joint_ctrl_single -> /joint_states: nothing that publishes
    /joint_states (RViz sliders, joint_state_publisher, MoveIt) can move the arm.
    Only piper_step_response publishes on /joint_ctrl_single.
  * gripper_exist is false: no gripper commands are sent (feedback is still read).

Then, in a second terminal:
  ros2 run piper piper_step_response --firmware <version>
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    """Driver only, safe defaults for step tests."""
    can_port = DeclareLaunchArgument('can_port', default_value='can0',
                                     description='CAN interface of the arm')
    log_level = DeclareLaunchArgument('log_level', default_value='info')

    driver = Node(
        package='piper',
        executable='piper_single_ctrl',
        name='piper_ctrl_single_node',
        output='screen',
        ros_arguments=['--log-level', LaunchConfiguration('log_level')],
        parameters=[{
            'can_port': LaunchConfiguration('can_port'),
            'auto_enable': False,
            'gripper_exist': False,
            'gripper_val_mutiple': 1,
        }],
        # deliberately no remappings
    )
    return LaunchDescription([can_port, log_level, driver])
