#!/usr/bin/env python3
# -*-coding:utf8-*-
"""Backend for the RViz step-response panel (piper_rviz_plugins/StepResponsePanel).

Owns the backend process for the selected mode and runs step-response
sequences (piper.step_response.run_sequence) with the same watchdog as the CLI.

  mode 'sim'  -> MuJoCo stand-in   (ros2 run piper_mujoco piper_mujoco_ctrl.py ...)
  mode 'real' -> safe driver       (ros2 launch piper start_single_piper_step_test.launch.py)

Only one backend runs at a time; switching modes stops the current one.
Before connecting and before every run the server checks WHO publishes
/joint_states_single and subscribes /joint_ctrl_single. In sim mode it refuses
to run if the real driver (piper_ctrl_single_node) is on the bus, and in real
mode it refuses anything except the real driver.

Interface (std_msgs/String, JSON):
  /piper_step/command  in   {"cmd": "set_mode", "mode": "sim"|"real"}
                            {"cmd": "connect", "can_port": "can0"}
                            {"cmd": "disconnect"}
                            {"cmd": "dry_run", "config": path}
                            {"cmd": "start", "config": path, "firmware": str, "notes": str,
                             "payload": str, "record": bool, "auto_confirm": bool (sim only)}
                            {"cmd": "goto", "goal": [6 x rad], "speed_pct": int, "config": path}
                            {"cmd": "answer", "id": int, "yes": bool}
                            {"cmd": "stop"}                 abort -> hold position
                            {"cmd": "disable_motors"}       real only, not while running
  /piper_step/status   out  latched JSON snapshot, 5 Hz and on change
  /piper_step/log      out  human readable log lines
  /piper_step/joint_states  out  feedback relayed for robot_state_publisher (incl. joint7/8)
"""
import argparse
import json
import os
import signal
import subprocess
import threading
import time

from geometry_msgs.msg import TransformStamped
from piper.joint_utils import ARM_JOINTS, validate_arm_command
from piper.step_response import (build_schedule, call_enable, check_status, ConfigError,
                                 default_out_dir, format_schedule, load_config, run_goto,
                                 run_sequence, StepResponseNode)
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

DRIVER_NODE = {'sim': 'mujoco_joint_controller', 'real': 'piper_ctrl_single_node'}
FEEDBACK_TOPIC = '/joint_states_single'
COMMAND_TOPIC = '/joint_ctrl_single'


class PanelUI:
    """Operator interaction through /piper_step/status prompts and answers."""

    def __init__(self, server, sim, auto_confirm):
        self.server, self.sim, self.auto = server, sim, auto_confirm and sim
        self.srn = None

    def _ask(self, kind, text):
        s = self.server
        with s.lock:
            s.prompt_seq += 1
            s.prompt = {'id': s.prompt_seq, 'kind': kind, 'text': text}
            s.answer = None
            s.answer_event.clear()
        s.log(f'? {text}')
        s.publish_status()
        while not s.answer_event.wait(0.1):
            if (self.srn is not None and self.srn.aborted) or not rclpy.ok():
                break
        with s.lock:
            answer = bool(s.answer)
            s.prompt = None
        s.log(f'  -> {"yes" if answer else "no"}')
        s.publish_status()
        return answer

    def confirm(self, prompt, allow_auto=True):
        if self.auto and allow_auto:
            self.server.log(f'{prompt} [auto-yes, sim]')
            return True
        return self._ask('confirm', prompt)

    def proceed(self, prompt):
        if self.auto:
            return True
        return self._ask('proceed', prompt)

    def say(self, msg, error=False):
        for line in str(msg).splitlines():
            self.server.log(line, error)

    def progress(self, **kw):
        with self.server.lock:
            self.server.progress.update(kw)
        self.server.publish_status()


class StepServer(Node):

    def __init__(self):
        super().__init__('piper_step_server')
        from ament_index_python.packages import get_package_share_directory
        self.declare_parameter('mode', 'sim')
        self.declare_parameter('can_port', 'can0')
        self.declare_parameter('config', os.path.join(
            get_package_share_directory('piper'), 'config', 'step_tests.yaml'))
        self.declare_parameter('sim_viewer', False)
        self.declare_parameter('connect_timeout_s', 20.0)

        self.lock = threading.RLock()
        self.op_lock = threading.Lock()        # serialises connect/disconnect/mode/disable
        self.mode = self.get_parameter('mode').value
        if self.mode not in DRIVER_NODE:
            self.mode = 'sim'
        self.can_port = self.get_parameter('can_port').value
        self.backend = 'disconnected'          # disconnected|connecting|connected|lost|error
        self.backend_msg = ''
        self.external = False
        self.proc = None
        self.proc_log = None
        self.last_fb = None
        self.last_status_msg = None
        self.last_status_t = None
        self.run_state = 'idle'                # idle|running|done|aborted|failed
        self.progress = {}
        self.prompt = None
        self.prompt_seq = 0
        self.answer = None
        self.answer_event = threading.Event()
        self.run_thread = None
        self.srn = None
        self.last_relay = 0.0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, '/piper_step/status', latched)
        self.log_pub = self.create_publisher(String, '/piper_step/log', 100)
        self.relay_pub = self.create_publisher(JointState, '/piper_step/joint_states', 10)
        self.create_subscription(String, '/piper_step/command', self._on_command, 10)
        # anchor of the goal-pose ghost robot (robot_state_publisher with frame_prefix goal/)
        self.goal_anchor = StaticTransformBroadcaster(self)
        anchor = TransformStamped()
        anchor.header.stamp = self.get_clock().now().to_msg()
        anchor.header.frame_id, anchor.child_frame_id = 'world', 'goal/world'
        anchor.transform.rotation.w = 1.0
        self.goal_anchor.sendTransform(anchor)
        self.create_subscription(JointState, FEEDBACK_TOPIC, self._on_feedback, 10)
        from piper_msgs.msg import PiperStatusMsg
        self.create_subscription(PiperStatusMsg, '/arm_status', self._on_arm_status, 10)
        self.create_timer(0.2, self.publish_status)
        self.create_timer(1.0, self._health_check)
        self.log(f'piper_step_server ready (mode {self.mode.upper()})')

    # ------------------------------------------------------------------ util
    def log(self, msg, error=False):
        # rclpy forbids changing the severity of one call site, hence two calls
        if error:
            self.get_logger().error(msg)
        else:
            self.get_logger().info(msg)
        self.log_pub.publish(String(data=('ERROR: ' if error else '') + msg))

    def publish_status(self):
        now = time.monotonic()
        with self.lock:
            arm_reason = (check_status(self.last_status_msg)
                          if self.last_status_msg is not None else None)
            st = {
                'mode': self.mode,
                'backend': self.backend,
                'backend_msg': self.backend_msg,
                'external': self.external,
                'can_port': self.can_port,
                'feedback_age': (now - self.last_fb) if self.last_fb else None,
                'arm_status_age': (now - self.last_status_t) if self.last_status_t else None,
                'arm_ok': None if self.last_status_msg is None else arm_reason is None,
                'arm_msg': arm_reason or '',
                'run': self.run_state,
                'progress': dict(self.progress),
                'prompt': self.prompt,
                'config': self.get_parameter('config').value,
                'peak_effort': list(self.srn.peak_effort) if self.srn else [],
            }
        self.status_pub.publish(String(data=json.dumps(st)))

    def _running(self):
        return self.run_thread is not None and self.run_thread.is_alive()

    def _background(self, fn, *args):
        """Run a long operation off the executor thread, one at a time."""
        if not self.op_lock.acquire(blocking=False):
            self.log('Busy - wait for the current operation to finish.', True)
            return

        def wrapper():
            try:
                fn(*args)
            except Exception as e:      # never kill the server on a UI action
                self.log(f'{fn.__name__} failed: {e}', True)
            finally:
                self.op_lock.release()
                self.publish_status()
        threading.Thread(target=wrapper, daemon=True).start()

    # ------------------------------------------------------------- callbacks
    def _on_feedback(self, msg):
        now = time.monotonic()
        with self.lock:
            self.last_fb = now
        if now - self.last_relay < 0.02:      # relay at <= 50 Hz for RViz
            return
        self.last_relay = now
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in ARM_JOINTS):
            return
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(ARM_JOINTS) + ['joint7', 'joint8']
        g = msg.position[idx['gripper']] if 'gripper' in idx else 0.0
        out.position = [msg.position[idx[j]] for j in ARM_JOINTS] + [g / 2.0, -g / 2.0]
        self.relay_pub.publish(out)

    def _on_arm_status(self, msg):
        with self.lock:
            self.last_status_msg, self.last_status_t = msg, time.monotonic()

    def _on_command(self, msg):
        try:
            c = json.loads(msg.data)
            cmd = c['cmd']
        except (ValueError, KeyError, TypeError):
            self.log(f'Bad command: {msg.data!r}', True)
            return
        if cmd == 'stop':
            self._stop_run('operator STOP (panel)')
        elif cmd == 'answer':
            with self.lock:
                if self.prompt and self.prompt['id'] == c.get('id'):
                    self.answer = bool(c.get('yes'))
                    self.answer_event.set()
        elif cmd == 'set_mode':
            self._background(self._set_mode, c.get('mode'))
        elif cmd == 'connect':
            self._background(self._connect, c.get('can_port') or self.can_port)
        elif cmd == 'disconnect':
            self._background(self._disconnect)
        elif cmd == 'dry_run':
            self._dry_run(c.get('config') or self.get_parameter('config').value)
        elif cmd == 'start':
            self._start_run(c)
        elif cmd == 'goto':
            self._start_goto(c)
        elif cmd == 'disable_motors':
            self._background(self._disable_motors)
        else:
            self.log(f'Unknown command {cmd!r}', True)
        self.publish_status()

    # ------------------------------------------------------- graph identity
    def _graph_check(self, mode):
        """Return None if the bus matches `mode`, else a reason."""
        want = DRIVER_NODE[mode]
        pubs = {i.node_name for i in self.get_publishers_info_by_topic(FEEDBACK_TOPIC)}
        subs = {i.node_name for i in self.get_subscriptions_info_by_topic(COMMAND_TOPIC)}
        foreign = pubs - {want}
        if foreign == {'_NODE_NAME_UNKNOWN_'}:
            return (f'unidentified publisher on {FEEDBACK_TOPIC} (node starting/exiting or '
                    f'discovery incomplete) - refusing until it is identified')
        if foreign:
            return (f'{FEEDBACK_TOPIC} is published by {sorted(foreign)} '
                    f'but mode is {mode.upper()} (expected only {want})')
        if want not in pubs:
            return f'{want} is not publishing {FEEDBACK_TOPIC}'
        if want not in subs:
            return (f'{want} does not subscribe {COMMAND_TOPIC} - started with a launch file '
                    f'that remaps the command input?')
        return None

    def _health_check(self):
        with self.lock:
            backend, mode = self.backend, self.mode
            fb_age = time.monotonic() - self.last_fb if self.last_fb else None
        if self.proc is not None and self.proc.poll() is not None and backend != 'disconnected':
            self._set_backend('error', f'backend process exited (code {self.proc.returncode}), '
                              f'see {self.proc_log}')
            self.proc = None
            self._stop_run('backend process exited')
            return
        if backend not in ('connected', 'lost'):
            return
        reason = self._graph_check(mode)
        if reason:
            self._set_backend('error', reason)
            self._stop_run(reason)
        elif fb_age is None or fb_age > 1.0:
            self._set_backend('lost', 'no feedback for > 1 s')
        elif backend == 'lost':
            self._set_backend('connected', 'feedback back')

    def _set_backend(self, state, msg=''):
        with self.lock:
            changed = (state, msg) != (self.backend, self.backend_msg)
            self.backend, self.backend_msg = state, msg
        if changed:
            self.log(f'backend: {state}' + (f' ({msg})' if msg else ''),
                     error=state in ('error', 'lost'))
            self.publish_status()

    # --------------------------------------------------------------- backends
    def _set_mode(self, mode):
        if mode not in DRIVER_NODE:
            self.log(f'Unknown mode {mode!r}', True)
            return
        if self._running():
            self.log('Cannot switch mode while a run is active.', True)
            return
        if mode == self.mode:
            return
        if self.backend != 'disconnected':
            self._disconnect()
        with self.lock:
            self.mode = mode
            self.run_state, self.progress = 'idle', {}
        self.log(f'Mode -> {mode.upper()}')

    def _can_up(self, port):
        try:
            with open(f'/sys/class/net/{port}/flags') as f:
                return int(f.read().strip(), 16) & 0x1 == 0x1
        except (OSError, ValueError):
            return False

    def _connect(self, can_port):
        if self._running():
            self.log('Already running.', True)
            return
        if self.backend in ('connected', 'connecting'):
            self.log('Already connected.')
            return
        mode = self.mode
        self._stop_backend_process()          # leftovers from an earlier error state
        self.external = False
        with self.lock:
            self.can_port = can_port
            self.last_fb = None
            self.last_status_msg = self.last_status_t = None
        self._set_backend('connecting')
        timeout = float(self.get_parameter('connect_timeout_s').value)

        # attach to an already running backend of the right kind
        time.sleep(1.0)
        pubs = {i.node_name for i in self.get_publishers_info_by_topic(FEEDBACK_TOPIC)}
        if pubs - {DRIVER_NODE[mode]}:
            self._set_backend('error', f'{FEEDBACK_TOPIC} already published by '
                              f'{sorted(pubs)} - not a {mode.upper()} backend. Stop it first.')
            return
        self.external = DRIVER_NODE[mode] in pubs
        if self.external:
            self.log(f'Attaching to running {DRIVER_NODE[mode]}')
        else:
            if mode == 'real':
                if not self._can_up(can_port):
                    self._set_backend('error', f'CAN interface {can_port} is missing or down. '
                                      f'Run from the workspace root: bash legacy/can_activate.sh {can_port} 1000000')
                    return
                cmd = ['ros2', 'launch', 'piper', 'start_single_piper_step_test.launch.py',
                       f'can_port:={can_port}']
            else:
                viewer = 'true' if self.get_parameter('sim_viewer').value else 'false'
                cmd = ['ros2', 'run', 'piper_mujoco', 'piper_mujoco_ctrl.py', '--ros-args',
                       '-p', f'command_topic:={COMMAND_TOPIC}',
                       '-p', f'feedback_topic:={FEEDBACK_TOPIC}', '-p', f'viewer:={viewer}']
            log_dir = os.path.expanduser('~/piper_step_data/logs')
            os.makedirs(log_dir, exist_ok=True)
            self.proc_log = os.path.join(log_dir, f'backend_{mode}.log')
            self.log(f'Starting {mode.upper()} backend: {" ".join(cmd)}')
            with open(self.proc_log, 'w') as logf:
                self.proc = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT,
                                             start_new_session=True)

        # wait until the right node publishes fresh feedback (and arm_status on real)
        end = time.monotonic() + timeout
        reason = 'timeout'
        while time.monotonic() < end:
            if self.proc is not None and self.proc.poll() is not None:
                self._set_backend('error', f'backend exited (code {self.proc.returncode}), '
                                  f'see {self.proc_log}')
                self.proc = None
                return
            if self.mode != mode:
                return
            with self.lock:
                fb_ok = self.last_fb is not None and time.monotonic() - self.last_fb < 0.5
                st_ok = mode == 'sim' or (self.last_status_t is not None and
                                          time.monotonic() - self.last_status_t < 1.0)
            reason = self._graph_check(mode)
            if fb_ok and st_ok and reason is None:
                self._set_backend('connected', 'attached' if self.external else 'started')
                return
            time.sleep(0.2)
        self._set_backend('error', f'connect failed: {reason or "no fresh feedback"}')
        self._stop_backend_process()

    def _stop_backend_process(self):
        proc, self.proc = self.proc, None
        if proc is None or proc.poll() is not None:
            return
        pgid = os.getpgid(proc.pid)
        for sig, wait in ((signal.SIGINT, 8.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                return
            try:
                proc.wait(timeout=wait)
                return
            except subprocess.TimeoutExpired:
                continue

    def _disconnect(self):
        if self._running():
            self.log('Stop the run before disconnecting.', True)
            return
        if self.mode == 'real' and self.backend in ('connected', 'lost'):
            self.log('Disconnecting from the real arm: it keeps its last state '
                     '(if enabled it stays enabled and holds position).')
        if not self.external:
            self._stop_backend_process()
        self.external = False
        self._set_backend('disconnected')

    def _disable_motors(self):
        if self.mode != 'real' or self.backend != 'connected':
            self.log('Disable motors: only when connected to the real arm.', True)
            return
        if self._running():
            self.log('Disable motors: not while a run is active.', True)
            return
        self.log('Disabling motors (arm will go limp)...')
        ok = call_enable(self, False)
        self.log('Motors disabled.' if ok else 'Disable failed (enable_srv).', not ok)

    # ------------------------------------------------------------------ runs
    def _dry_run(self, config):
        try:
            test, safety = load_config(config)
            base, rest, groups = build_schedule(test, safety)
        except (ConfigError, KeyError, ValueError, OSError) as e:
            self.log(f'CONFIG REJECTED: {e}', True)
            return
        self.log(f'Dry run of {config}:')
        for line in format_schedule(base, rest, groups, test).splitlines():
            self.log(line)

    def _ready_for_motion(self):
        """Check that motion may start (common to runs and gotos)."""
        if self._running():
            self.log('A run is already active.', True)
            return False
        if self.op_lock.locked():
            self.log('Busy - wait for the current operation to finish.', True)
            return False
        if self.backend != 'connected':
            self.log(f'Not connected to the {self.mode.upper()} backend.', True)
            return False
        reason = self._graph_check(self.mode)
        if reason:
            self.log(f'Refusing to start: {reason}', True)
            return False
        return True

    def _start_run(self, c):
        if not self._ready_for_motion():
            return
        mode = self.mode
        firmware = (c.get('firmware') or '').strip()
        if mode == 'real' and not firmware:
            self.log('Enter the firmware version before running on the real arm.', True)
            return
        config = c.get('config') or self.get_parameter('config').value
        try:
            test, safety = load_config(config)
            base, rest, groups = build_schedule(test, safety)
        except (ConfigError, KeyError, ValueError, OSError) as e:
            self.log(f'CONFIG REJECTED: {e}', True)
            return
        sim = mode == 'sim'
        opts = argparse.Namespace(sim=sim, record=bool(c.get('record', True)),
                                  out_dir=default_out_dir(sim), firmware=firmware or None,
                                  payload=c.get('payload') or 'none', notes=c.get('notes', ''),
                                  config=config)
        ui = PanelUI(self, sim, bool(c.get('auto_confirm', False)))
        with self.lock:
            self.run_state, self.progress = 'running', {'phase': 'starting', 'kind': 'steps'}
        self.log(f'=== {mode.upper()} run: {config} ===')
        if sim:
            self.log('SIM: effort thresholds are not enforced.')

        def runner():
            code = 3
            try:
                self.srn = srn = StepResponseNode(self, test, safety, sim)
                ui.srn = srn
                code = run_sequence(srn, base, rest, groups, opts, ui)
            except Exception as e:
                self.log(f'run failed: {e}', True)
            finally:
                if self.srn is not None:
                    self.srn.close()
                with self.lock:
                    self.run_state = {0: 'done', 4: 'aborted'}.get(code, 'failed')
                    self.prompt = None
                self.log(f'=== run finished: {self.run_state} ===', code not in (0,))
                self.publish_status()
        self.run_thread = threading.Thread(target=runner, daemon=True)
        self.run_thread.start()

    def _start_goto(self, c):
        if not self._ready_for_motion():
            return
        mode, sim = self.mode, self.mode == 'sim'
        goal_list = c.get('goal') or []
        ok, goal = validate_arm_command(list(ARM_JOINTS), [float(v) for v in goal_list])
        if not ok:
            self.log(f'Goal rejected: {goal}', True)
            return
        try:
            speed = int(c.get('speed_pct', 10))
        except (TypeError, ValueError):
            speed = 0
        if not 1 <= speed <= 100:
            self.log(f'Speed {c.get("speed_pct")!r} outside [1, 100] %', True)
            return
        config = c.get('config') or self.get_parameter('config').value
        try:
            test, safety = load_config(config)      # safety thresholds for the watchdog
        except (ConfigError, KeyError, ValueError, OSError) as e:
            self.log(f'CONFIG REJECTED: {e}', True)
            return
        ui = PanelUI(self, sim, auto_confirm=False)
        with self.lock:
            self.run_state, self.progress = 'running', {'phase': 'starting', 'kind': 'goto'}
        self.log(f'=== {mode.upper()} goto at {speed}% ===')

        def runner():
            code = 3
            try:
                self.srn = srn = StepResponseNode(self, test, safety, sim)
                ui.srn = srn
                code = run_goto(srn, goal, speed, sim, ui)
            except Exception as e:
                self.log(f'goto failed: {e}', True)
            finally:
                if self.srn is not None:
                    self.srn.close()
                with self.lock:
                    self.run_state = {0: 'done', 4: 'aborted'}.get(code, 'failed')
                    self.prompt = None
                self.log(f'=== goto finished: {self.run_state} ===', code != 0)
                self.publish_status()
        self.run_thread = threading.Thread(target=runner, daemon=True)
        self.run_thread.start()

    def _stop_run(self, reason):
        srn = self.srn
        if self._running() and srn is not None:
            srn.abort(reason)
        with self.lock:
            if self.prompt is not None:
                self.answer = False
                self.answer_event.set()

    def shutdown(self):
        """Hold the arm if a run is active, then stop spawned backends."""
        if self._running():
            self._stop_run('step server shutting down')
            self.run_thread.join(timeout=10.0)
        if not self.external:
            self._stop_backend_process()


def _raise_keyboard_interrupt(*_):
    raise KeyboardInterrupt


def main(args=None):
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    # handle SIGINT ourselves so a running sequence can still command a hold
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    server = StepServer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(server)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)   # launch shutdown
    try:
        while rclpy.ok():
            time.sleep(0.2)
            if not spin.is_alive():
                # executor died (exception in a callback): no watchdog any more -> hold + exit
                server.get_logger().fatal('executor thread died - holding and shutting down')
                if server.srn is not None:
                    server.srn.abort('step server executor died')
                break
    except KeyboardInterrupt:
        pass
    finally:
        # launch may deliver SIGINT/SIGTERM more than once: never interrupt the hold/cleanup
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        server.shutdown()
        executor.shutdown(timeout_sec=2.0)
        spin.join(timeout=3.0)        # never destroy the node under a spinning executor
        server.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
