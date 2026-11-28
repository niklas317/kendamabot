#!/usr/bin/env python3
# coding=utf-8
"""MuJoCo simulation of the Piper arm (official `mujoco` bindings, ROS 2 Jazzy).

Two ways to use it:

* Visualiser (default, same as before): follow positions on /joint_states,
  e.g. from MoveIt or joint_state_publisher_gui.

* Piper-driver stand-in, for dry runs of tools written against
  piper_ctrl_single_node:
      ros2 run piper_mujoco piper_mujoco_ctrl.py --ros-args \
          -p command_topic:=/joint_ctrl_single -p feedback_topic:=/joint_states_single
  Commands use the driver's JointState convention (velocity[6] = speed %),
  and the arm's internal speed limiting is roughly emulated: targets move
  at most `max_joint_speed * speed%/100` rad/s. This is NOT an identified
  model of the real arm, just enough to exercise a tool end to end.
"""
import math
import os
import threading
import time

import mujoco
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']


class MujocoModel(Node):
    def __init__(self, with_gripper_default=True):
        super().__init__('mujoco_joint_controller')
        self.declare_parameter('with_gripper', with_gripper_default)
        self.declare_parameter('command_topic', '/joint_states')
        self.declare_parameter('feedback_topic', '')       # '' = do not publish
        self.declare_parameter('viewer', True)
        self.declare_parameter('rate_hz', 200.0)
        self.declare_parameter('max_joint_speed', 3.0)     # rad/s at 100 %
        self.declare_parameter('initial_positions', [0.0] * 6)
        self.declare_parameter('gravity_compensation', True)
        self.gravity_compensation = self.get_parameter('gravity_compensation').value

        self.with_gripper = self.get_parameter('with_gripper').value
        command_topic = self.get_parameter('command_topic').value
        feedback_topic = self.get_parameter('feedback_topic').value
        self.max_joint_speed = float(self.get_parameter('max_joint_speed').value)
        rate_hz = float(self.get_parameter('rate_hz').value)

        model_file = 'piper_description.xml' if self.with_gripper else 'piper_no_gripper_description.xml'
        model_path = os.path.join(get_package_share_directory('piper_description'),
                                  'mujoco_model', model_file)
        self.get_logger().info(f'Loading MuJoCo model: {model_path}')
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)

        # joint name -> (qpos addr, dof addr, actuator id)
        self.joints = {}
        for j in range(self.model.njnt):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)
            act = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            if act < 0:
                continue
            self.joints[name] = (self.model.jnt_qposadr[j], self.model.jnt_dofadr[j], act)

        init = list(self.get_parameter('initial_positions').value)
        for name, q in zip(ARM_JOINTS, init):
            qadr, _, act = self.joints[name]
            self.data.qpos[qadr] = q
            self.data.ctrl[act] = q
        mujoco.mj_forward(self.model, self.data)

        self.lock = threading.Lock()
        self.goal = {n: self.data.qpos[self.joints[n][0]] for n in self.joints}
        self.setpoint = dict(self.goal)
        self.speed_scale = 1.0
        self.rate_limited = False

        self.create_subscription(JointState, command_topic, self.command_callback, 10)
        self.feedback_pub = (self.create_publisher(JointState, feedback_topic, 10)
                             if feedback_topic else None)
        self.get_logger().info(f'Commands on {command_topic}; feedback on '
                               f'{feedback_topic or "<disabled>"}')

        self.viewer = None
        if self.get_parameter('viewer').value:
            from mujoco import viewer as mj_viewer   # needs a display
            self.viewer = mj_viewer.launch_passive(self.model, self.data)

        self.dt_ctrl = 1.0 / rate_hz
        self.wall_start = time.monotonic()
        self.sim_start = self.data.time
        self.timer = self.create_timer(self.dt_ctrl, self.control_loop)

    def command_callback(self, msg):
        with self.lock:
            for i, name in enumerate(msg.name):
                if i >= len(msg.position) or not math.isfinite(msg.position[i]):
                    continue
                q = msg.position[i]
                if name == 'gripper':
                    # driver convention: gripper stroke (m) = joint7 + |joint8|
                    name, q = 'joint7', q / 2.0
                if name in self.goal:
                    self.goal[name] = q
            if self.with_gripper and 'joint7' in self.goal:
                self.goal['joint8'] = -self.goal['joint7']
            # piper driver convention: velocity[6] = speed percentage
            if len(msg.velocity) == 7 and msg.velocity[6] > 0:
                self.speed_scale = min(max(msg.velocity[6], 1.0), 100.0) / 100.0
                self.rate_limited = True
            else:
                self.rate_limited = False

    def control_loop(self):
        with self.lock:
            max_step = self.max_joint_speed * self.speed_scale * self.dt_ctrl
            for name, (_, _, act) in self.joints.items():
                goal = self.goal[name]
                if self.rate_limited and name in ARM_JOINTS:
                    sp = self.setpoint[name]
                    sp += max(-max_step, min(max_step, goal - sp))
                else:
                    sp = goal
                self.setpoint[name] = sp
                self.data.ctrl[act] = sp
            # advance physics to wall-clock time (real-time)
            target = self.sim_start + (time.monotonic() - self.wall_start)
            while self.data.time < target:
                if self.gravity_compensation:
                    # cancel gravity/Coriolis like the real arm's joint controllers do;
                    # otherwise the weak position actuators sag by several degrees
                    self.data.qfrc_applied[:] = self.data.qfrc_bias
                mujoco.mj_step(self.model, self.data)
        if self.viewer is not None:
            if not self.viewer.is_running():
                self.get_logger().info('Viewer closed, shutting down')
                rclpy.shutdown()
                return
            self.viewer.sync()
        if self.feedback_pub is not None:
            self.publish_feedback()

    def publish_feedback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_JOINTS)
        for name in ARM_JOINTS:
            qadr, dadr, act = self.joints[name]
            msg.position.append(float(self.data.qpos[qadr]))
            msg.velocity.append(float(self.data.qvel[dadr]))
            msg.effort.append(float(self.data.actuator_force[act]))
        if self.with_gripper:
            qadr, dadr, act = self.joints['joint7']
            msg.name.append('gripper')
            msg.position.append(float(2.0 * self.data.qpos[qadr]))
            msg.effort.append(float(self.data.actuator_force[act]))
        self.feedback_pub.publish(msg)


def main(args=None, with_gripper_default=True):
    rclpy.init(args=args)
    node = MujocoModel(with_gripper_default=with_gripper_default)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():      # a real error, not a shutdown race
            raise
    finally:
        if node.viewer is not None:
            node.viewer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
