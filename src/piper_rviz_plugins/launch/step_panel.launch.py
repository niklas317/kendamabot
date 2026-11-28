"""RViz view for running Piper step-response tests (sim or real).

    ros2 launch piper_rviz_plugins step_panel.launch.py [mode:=sim|real] [can_port:=can0]

Starts:
  * piper_step_server  - owns the backend (MuJoCo / real driver) and the step runner
  * robot_state_publisher on /piper_step/joint_states (feedback relayed by the server,
    deliberately NOT /joint_states so nothing here can command the arm)
  * a second robot_state_publisher (frame prefix goal/) for the transparent goal-pose ghost
  * rviz2 with the StepResponsePanel and the robot model

Nothing moves until you press Connect and Start in the panel.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description = os.path.join(get_package_share_directory('piper_description'),
                               'urdf', 'piper_description.xacro')
    rviz_cfg = os.path.join(get_package_share_directory('piper_rviz_plugins'),
                            'rviz', 'step_panel.rviz')

    args = [
        DeclareLaunchArgument('mode', default_value='sim', choices=['sim', 'real'],
                              description='initial mode (can be switched in the panel)'),
        DeclareLaunchArgument('can_port', default_value='can0'),
        DeclareLaunchArgument('sim_viewer', default_value='false',
                              description='also open the MuJoCo viewer in sim mode'),
        DeclareLaunchArgument('config', default_value=os.path.join(
            get_package_share_directory('piper'), 'config', 'step_tests.yaml'),
            description='default step test matrix'),
    ]

    server = Node(
        package='piper', executable='piper_step_server', name='piper_step_server',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'can_port': LaunchConfiguration('can_port'),
            'sim_viewer': ParameterValue(LaunchConfiguration('sim_viewer'), value_type=bool),
            'config': LaunchConfiguration('config'),
        }])

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='piper_step_rsp', output='log',
        parameters=[{'robot_description': ParameterValue(
            Command(['xacro ', description]), value_type=str)}],
        remappings=[('joint_states', '/piper_step/joint_states')])

    # Render on the NVIDIA dGPU (PRIME offload) and set the font DPI explicitly;
    # without these RViz is scaled far too large on the development laptop.
    # Ghost robot for the goal pose: same model, frames prefixed with goal/, fed by the
    # panel on /piper_step/goal_joint_states and anchored at world.
    goal_rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='piper_goal_rsp', output='log',
        parameters=[{'robot_description': ParameterValue(
            Command(['xacro ', description]), value_type=str),
            'frame_prefix': 'goal/'}],
        remappings=[('joint_states', '/piper_step/goal_joint_states'),
                    ('robot_description', '/piper_goal/robot_description')])
    # (the static transform world -> goal/world is published by piper_step_server)

    rviz_display_args = [
        DeclareLaunchArgument('nvidia_prime', default_value='true', choices=['true', 'false'],
                              description='PRIME render offload to the NVIDIA GPU '
                                          '(set false on machines without one)'),
        DeclareLaunchArgument('qt_font_dpi', default_value='200',
                              description='QT_FONT_DPI for RViz'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='start RViz (false: server + model publishers only)'),
    ]
    use_rviz = LaunchConfiguration('rviz')
    common = {'package': 'rviz2', 'executable': 'rviz2', 'name': 'rviz2', 'output': 'log',
              'arguments': ['-d', rviz_cfg]}
    font_env = {'QT_FONT_DPI': LaunchConfiguration('qt_font_dpi')}
    prime = LaunchConfiguration('nvidia_prime')
    with_prime = IfCondition(PythonExpression(
        ["'", use_rviz, "' == 'true' and '", prime, "' == 'true'"]))
    without_prime = IfCondition(PythonExpression(
        ["'", use_rviz, "' == 'true' and '", prime, "' != 'true'"]))
    rviz_nvidia = Node(
        **common, condition=with_prime,
        additional_env={**font_env, '__NV_PRIME_RENDER_OFFLOAD': '1',
                        '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'})
    rviz_plain = Node(**common, condition=without_prime, additional_env=font_env)

    nodes = [server, rsp, goal_rsp, rviz_nvidia, rviz_plain]
    return LaunchDescription(args + rviz_display_args + nodes)
