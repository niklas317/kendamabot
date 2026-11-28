#!/usr/bin/env python3
# -*-coding:utf8-*-
"""Record position-mode joint step responses on the Piper arm.

Talks to piper_ctrl_single_node (or the MuJoCo stand-in with --sim):
  publishes  joint_ctrl_single     sensor_msgs/JointState  (full 7-joint command,
                                                            velocity[6] = speed %)
             step_response/events  std_msgs/String (JSON, one per step edge)
  subscribes joint_states_single   sensor_msgs/JointState  (feedback)
             arm_status            piper_msgs/PiperStatusMsg (real arm only)

Safety design (see docs/step_response_procedure.md):
  * everything is validated before anything moves (limits minus margin,
    hard caps on amplitude / speed, start pose close to base pose)
  * the full target is streamed continuously; on any watchdog trip the
    target becomes the measured position (hold) at a low speed
  * the arm is NEVER disabled by this tool (it would drop) - use the
    hardware e-stop in an emergency
"""
import argparse
import datetime
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

from piper.joint_utils import ARM_JOINTS, JOINT_LIMITS
import yaml

# Absolute caps, independent of the YAML file.
HARD_MAX_AMPLITUDE_DEG = 30.0
HARD_MAX_SPEED_PCT = 100

RECORD_TOPICS = [
    '/joint_states_single', '/joint_states_feedback', '/joint_ctrl',
    '/joint_ctrl_single', '/arm_status', '/end_pose_stamped',
    '/step_response/events', '/rosout',
]


class ConfigError(Exception):
    pass


# --------------------------------------------------------------------------
# Pure helpers (unit-tested, no ROS)
# --------------------------------------------------------------------------
def load_config(path):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    try:
        return cfg['step_test'], cfg['safety']
    except (TypeError, KeyError) as e:
        raise ConfigError(f'{path}: missing section {e}')


def _pose_from_deg(values, what):
    if len(values) != 6:
        raise ConfigError(f'{what} needs 6 values, got {len(values)}')
    return {j: math.radians(float(v)) for j, v in zip(ARM_JOINTS, values)}


def build_schedule(test, safety):
    """Expand the matrix into groups of steps and validate every target.

    Returns (base_pose, rest_pose, groups); groups is a list of dicts
    {joint, speed_pct, steps: [{amplitude, direction, rep, out_target, back_target}]}.
    Raises ConfigError on anything unsafe.
    """
    base = _pose_from_deg(test['base_pose_deg'], 'base_pose_deg')
    rest = _pose_from_deg(test.get('rest_pose_deg', [0.0] * 6), 'rest_pose_deg')
    margin = math.radians(float(safety['limit_margin_deg']))
    max_amp = min(float(safety['max_amplitude_deg']), HARD_MAX_AMPLITUDE_DEG)
    max_speed = min(int(safety['max_speed_pct']), HARD_MAX_SPEED_PCT)
    if len(safety['max_effort_nm']) != 6:
        raise ConfigError('safety.max_effort_nm needs 6 values')

    for j, q in rest.items():
        lo, hi = JOINT_LIMITS[j]
        if not lo - 1e-6 <= q <= hi + 1e-6:
            raise ConfigError(f'rest_pose {j}={math.degrees(q):.1f} deg outside limits')
    for j, q in base.items():
        lo, hi = JOINT_LIMITS[j]
        if not lo + margin <= q <= hi - margin:
            raise ConfigError(f'base_pose {j}={math.degrees(q):.1f} deg is not '
                              f'{safety["limit_margin_deg"]} deg inside the limits')

    groups = []
    for joint in test['joints']:
        if joint not in ARM_JOINTS:
            raise ConfigError(f'unknown joint {joint}')
        for speed in test['speeds_pct']:
            speed = int(speed)
            if not 1 <= speed <= max_speed:
                raise ConfigError(f'speed {speed}% outside [1, {max_speed}]')
            steps = []
            for amp_deg in sorted(float(a) for a in test['amplitudes_deg']):
                if not 0.0 < amp_deg <= max_amp:
                    raise ConfigError(f'amplitude {amp_deg} deg outside (0, {max_amp}]')
                for rep in range(int(test['repeats'])):
                    for direction in test['directions']:
                        if direction not in (1, -1):
                            raise ConfigError(f'direction must be 1 or -1, got {direction}')
                        target = dict(base)
                        target[joint] = base[joint] + direction * math.radians(amp_deg)
                        lo, hi = JOINT_LIMITS[joint]
                        if not lo + margin <= target[joint] <= hi - margin:
                            raise ConfigError(
                                f'{joint} target {math.degrees(target[joint]):.1f} deg '
                                f'(base {math.degrees(base[joint]):.1f} '
                                f'{"+" if direction > 0 else "-"} {amp_deg}) violates '
                                f'limits minus {safety["limit_margin_deg"]} deg margin')
                        steps.append({'amplitude': math.radians(amp_deg),
                                      'direction': direction, 'rep': rep,
                                      'out_target': target, 'back_target': dict(base)})
            groups.append({'joint': joint, 'speed_pct': speed, 'steps': steps})
    return base, rest, groups


def schedule_duration(test, groups):
    n_steps = sum(len(g['steps']) for g in groups)
    return len(groups) * float(test['pre_wait_s']) + n_steps * 2 * float(test['hold_s'])


def check_tracking(q, target, segment_start, tracking_margin, drift_tol):
    """Return None if ok, else a reason.

    Per joint bound:
    moving joint: |q - target| <= |start - target| + tracking_margin
    other joints: |q - target| <= drift_tol
    """
    for j in ARM_JOINTS:
        travel = abs(segment_start[j] - target[j])
        bound = travel + tracking_margin if travel > 1e-6 else drift_tol
        err = abs(q[j] - target[j])
        if err > bound:
            return (f'{j} tracking error {math.degrees(err):.2f} deg > '
                    f'{math.degrees(bound):.2f} deg')
    return None


def check_status(status):
    """status: PiperStatusMsg-like. Return None if ok, else a reason."""
    if status.arm_status != 0:
        return f'arm_status = 0x{status.arm_status:02X} (not normal)'
    if status.err_code != 0:
        return f'err_code = 0x{status.err_code:X}'
    for i in range(1, 7):
        if getattr(status, f'joint_{i}_angle_limit'):
            return f'joint {i} angle limit flag'
        if getattr(status, f'communication_status_joint_{i}'):
            return f'joint {i} communication error flag'
    return None


# --------------------------------------------------------------------------
# ROS side: command streaming + watchdog, attached to an existing rclpy node
# --------------------------------------------------------------------------
class StepResponseNode:
    """Command streaming and watchdog for one run.

    Attaches its publishers/subscriptions to an existing rclpy node so it can
    be used from the CLI and from piper_step_server. Call close() afterwards.
    """

    def __init__(self, node, test, safety, sim):
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        self.JointState = JointState
        self.String = String
        self.test, self.safety, self.sim = test, safety, sim
        self.node = node
        self.log = node.get_logger()

        self.lock = threading.Lock()
        self.q = None                 # latest measured position dict
        self.effort = None
        self.last_fb = None           # monotonic time of last feedback
        self.status = None
        self.last_status = None
        self.streaming = False
        self.target = None
        self.segment_start = None
        self.speed_pct = int(test['slow_speed_pct'])
        self.check_tracking = False
        self.aborted = False
        self.abort_reason = None
        self.peak_effort = [0.0] * 6

        self.tracking_margin = math.radians(float(safety['tracking_margin_deg']))
        self.drift_tol = math.radians(float(safety['other_joint_drift_deg']))
        self.max_effort = [float(e) for e in safety['max_effort_nm']]

        self._pubs = [node.create_publisher(JointState, 'joint_ctrl_single', 10),
                      node.create_publisher(String, 'step_response/events', 10)]
        self.cmd_pub, self.event_pub = self._pubs
        self._subs = [node.create_subscription(JointState, 'joint_states_single',
                                               self._on_feedback, 10)]
        if not sim:
            from piper_msgs.msg import PiperStatusMsg
            self._subs.append(node.create_subscription(PiperStatusMsg, 'arm_status',
                                                       self._on_status, 10))
        self._timer = node.create_timer(1.0 / float(test['command_rate_hz']),
                                        self._on_cmd_timer)

    def close(self):
        with self.lock:
            self.streaming = False
        self.node.destroy_timer(self._timer)
        for s in self._subs:
            self.node.destroy_subscription(s)
        for p in self._pubs:
            self.node.destroy_publisher(p)

    # ---------------- callbacks -----------------
    def _on_feedback(self, msg):
        q = {}
        eff = [0.0] * 6
        for i, name in enumerate(msg.name):
            if name in ARM_JOINTS:
                q[name] = msg.position[i]
                if i < len(msg.effort):
                    eff[ARM_JOINTS.index(name)] = msg.effort[i]
        if len(q) != 6:
            return
        with self.lock:
            self.q, self.effort, self.last_fb = q, eff, time.monotonic()
            for i in range(6):
                self.peak_effort[i] = max(self.peak_effort[i], abs(eff[i]))
            if self.aborted or not self.streaming:
                return
            reason = None
            # Simulated efforts are not comparable to the real arm: report only.
            if not self.sim:
                for i in range(6):
                    if abs(eff[i]) > self.max_effort[i]:
                        reason = (f'{ARM_JOINTS[i]} effort {eff[i]:.2f} Nm > '
                                  f'{self.max_effort[i]:.2f} Nm')
                        break
            if reason is None and self.check_tracking:
                reason = check_tracking(q, self.target, self.segment_start,
                                        self.tracking_margin, self.drift_tol)
        if reason:
            self.abort(reason)

    def _on_status(self, msg):
        with self.lock:
            self.status, self.last_status = msg, time.monotonic()
        if self.streaming and not self.aborted:
            reason = check_status(msg)
            if reason:
                self.abort(reason)

    def _on_cmd_timer(self):
        with self.lock:
            if not self.streaming or self.target is None:
                return
            stale = (not self.aborted and self.last_fb is not None and
                     time.monotonic() - self.last_fb > float(self.safety['feedback_timeout_s']))
        if stale:
            timeout_ms = 1000 * float(self.safety['feedback_timeout_s'])
            self.abort(f'feedback stale (> {timeout_ms:.0f} ms)')
        self._publish_target()

    # ---------------- commands -----------------
    def _publish_target(self):
        """Publish the current target. Returns the command stamp [s] or None."""
        with self.lock:
            if not self.streaming or self.target is None:
                return None
            target, speed = dict(self.target), self.speed_pct
        now = self.node.get_clock().now()
        msg = self.JointState()
        msg.header.stamp = now.to_msg()
        msg.name = list(ARM_JOINTS) + ['gripper']
        msg.position = [float(target[j]) for j in ARM_JOINTS] + [0.0]
        # piper_ctrl_single_node: velocity[6] selects the MotionCtrl_2 speed rate
        msg.velocity = [0.0] * 6 + [float(speed)]
        msg.effort = [0.0] * 7
        self.cmd_pub.publish(msg)
        return now.nanoseconds * 1e-9

    def event(self, kind, **data):
        data.update({'event': kind,
                     't': self.node.get_clock().now().nanoseconds * 1e-9})
        self.event_pub.publish(self.String(data=json.dumps(data)))
        return data

    def abort(self, reason):
        with self.lock:
            if self.aborted:
                return
            self.aborted, self.abort_reason = True, reason
            if self.q is not None:
                self.target = dict(self.q)          # hold where we are
                self.segment_start = dict(self.q)
            self.speed_pct = int(self.safety['abort_speed_pct'])
            self.check_tracking = False
        self.log.error(f'ABORT: {reason} -> holding current position')
        self.event('abort', reason=reason)
        self._publish_target()

    def set_target(self, target, speed_pct, check_tracking=True):
        """Start a new segment.

        Returns the command stamp [s] of the edge, or None if aborted.
        """
        with self.lock:
            if self.aborted:
                return None
            self.segment_start = dict(self.q)
            self.target = dict(target)
            self.speed_pct = int(speed_pct)
            self.check_tracking = check_tracking
            self.streaming = True
        return self._publish_target()   # step edge goes out immediately

    def wait(self, seconds):
        """Sleep while checking for aborts. Returns False if aborted."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.aborted:
                return False
            time.sleep(0.005)
        return not self.aborted

    def settled(self, tol):
        with self.lock:
            q, target = dict(self.q), dict(self.target)
        worst = max(ARM_JOINTS, key=lambda j: abs(q[j] - target[j]))
        err = abs(q[worst] - target[worst])
        return err <= tol, worst, err

    # ---------------- high level -----------------
    def wait_for_feedback(self, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                ok_fb = self.q is not None and time.monotonic() - self.last_fb < 0.2
                ok_st = self.sim or (self.status is not None and
                                     time.monotonic() - self.last_status < 0.5)
            if ok_fb and ok_st:
                return True
            time.sleep(0.05)
        return False

    def move_slow(self, goal, label):
        """Slow, tracked move to `goal` at slow_speed_pct. Returns success."""
        return self.move_to(goal, int(self.test['slow_speed_pct']), label)

    def move_to(self, goal, speed, label):
        """Tracked move to `goal` at `speed` % (watchdog active). Returns success."""
        with self.lock:
            start = dict(self.q)
        dist = max(abs(goal[j] - start[j]) for j in ARM_JOINTS)
        speed = int(min(max(speed, 1), HARD_MAX_SPEED_PCT))
        # generous timeout: assume >= 0.05 rad/s at 10 %
        timeout = 5.0 + dist / (0.05 * speed / 10.0)
        self.log.info(f'{label}: max travel {math.degrees(dist):.1f} deg at {speed}% '
                      f'(timeout {timeout:.0f} s)')
        t_cmd = self.set_target(goal, speed)
        if t_cmd is None:
            return False
        self.event('move', label=label, goal=[goal[j] for j in ARM_JOINTS], speed_pct=speed,
                   t_cmd=t_cmd)
        tol = math.radians(float(self.safety['settle_tolerance_deg']))
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if not self.wait(0.1):
                return False
            ok, _, _ = self.settled(tol)
            if ok:
                return self.wait(0.5)
        _, worst, err = self.settled(tol)
        self.abort(f'{label}: did not reach goal within {timeout:.0f} s '
                   f'({worst} still {math.degrees(err):.2f} deg off)')
        return False


# --------------------------------------------------------------------------
# Operator interaction (console here, ROS/RViz panel in step_server.py)
# --------------------------------------------------------------------------
class ConsoleUI:
    """Operator interaction on the terminal."""

    def __init__(self, assume_yes=False):
        self.assume_yes = assume_yes

    def confirm(self, prompt, allow_auto=True):
        """Safety question; needs a typed "yes"."""
        if self.assume_yes and allow_auto:
            print(f'{prompt} [auto-yes]')
            return True
        try:
            return input(f'{prompt} Type "yes" to continue: ').strip().lower() == 'yes'
        except EOFError:
            return False

    def proceed(self, prompt):
        """Go / no-go before a group."""
        if self.assume_yes:
            return True
        try:
            return input(f'{prompt} [Enter = go, anything else = stop] ').strip() == ''
        except EOFError:
            return False

    def say(self, msg, error=False):
        print(msg, file=sys.stderr if error else sys.stdout)

    def progress(self, **kw):
        pass


def git_rev():
    here = os.path.dirname(os.path.realpath(__file__))
    try:
        rev = subprocess.run(['git', '-C', here, 'rev-parse', 'HEAD'], capture_output=True,
                             text=True, timeout=5).stdout.strip()
        dirty = subprocess.run(['git', '-C', here, 'status', '--porcelain'], capture_output=True,
                               text=True, timeout=5).stdout.strip()
        return rev + ('-dirty' if dirty else '') if rev else 'unknown'
    except Exception:
        return 'unknown'


def sdk_version():
    try:
        from importlib.metadata import version
        return version('piper_sdk')
    except Exception:
        return 'unknown'


def format_schedule(base, rest, groups, test):
    lines = ['Base pose [deg]: ' + ', '.join(f'{math.degrees(base[j]):.1f}' for j in ARM_JOINTS),
             'Rest pose [deg]: ' + ', '.join(f'{math.degrees(rest[j]):.1f}' for j in ARM_JOINTS)]
    for gi, g in enumerate(groups):
        lines.append(f'Group {gi}: {g["joint"]} @ {g["speed_pct"]}%  ({len(g["steps"])} steps)')
        for s in g['steps']:
            sign = '+' if s['direction'] > 0 else '-'
            lines.append(f'   {sign}{math.degrees(s["amplitude"]):5.1f} deg  '
                         f'rep {s["rep"]}  -> {g["joint"]} = '
                         f'{math.degrees(s["out_target"][g["joint"]]):7.2f} deg')
    lines.append(f'Estimated duration: {schedule_duration(test, groups) / 60:.1f} min '
                 f'(+ operator confirmations)')
    return '\n'.join(lines)


def default_out_dir(sim):
    return os.path.expanduser(os.path.join(
        '~/piper_step_data',
        datetime.datetime.now().strftime('%Y%m%d_%H%M%S') + ('_sim' if sim else '')))


def run_sequence(srn, base, rest, groups, opts, ui):
    """Execute one run. Returns an exit code (0 ok, 1 declined, 3 not ready, 4 aborted).

    opts: namespace with sim, record, out_dir, firmware, payload, notes, config.
    ui:   ConsoleUI-like object (confirm, proceed, say, progress).
    """
    test, safety = srn.test, srn.safety
    n_total = sum(len(g['steps']) for g in groups)
    result = {'completed_steps': 0, 'total_steps': n_total, 'aborted': False,
              'abort_reason': None, 'stopped_by_operator': False}
    recorder = None
    code = 0

    def progress(phase, **kw):
        ui.progress(phase=phase, completed=result['completed_steps'], total=n_total, **kw)

    try:
        progress('waiting_feedback')
        ui.say('Waiting for feedback on joint_states_single'
               + ('' if opts.sim else ' and arm_status') + ' ...')
        if not srn.wait_for_feedback():
            ui.say('No (fresh) feedback - is the driver / simulation running?', error=True)
            return 3
        if not opts.sim:
            reason = check_status(srn.status)
            if reason:
                ui.say(f'Arm status not OK: {reason}', error=True)
                return 3

        # -------- enable (real arm) --------
        if not opts.sim:
            progress('enable')
            if not ui.confirm('Arm will be ENABLED (motors hold position). Area clear, '
                              'e-stop in reach?', allow_auto=False):
                return 1
            if not call_enable(srn.node, True):
                ui.say('Enabling failed (enable_srv).', error=True)
                return 3
            ui.say('Arm enabled.')

        # -------- start pose --------
        with srn.lock:
            q = dict(srn.q)
        off = max(abs(q[j] - base[j]) for j in ARM_JOINTS)
        if off > math.radians(float(safety['base_tolerance_deg'])):
            progress('move_base')
            ui.say('Current pose [deg]: '
                   + ', '.join(f'{math.degrees(q[j]):.1f}' for j in ARM_JOINTS))
            if not ui.confirm(f'Arm is {math.degrees(off):.1f} deg away from base pose. Move '
                              f'there SLOWLY ({test["slow_speed_pct"]}%)?'):
                return 1
        # hold current pose first (streaming starts here)
        srn.set_target(q, int(test['slow_speed_pct']))
        progress('move_base')
        if not srn.wait(0.5) or not srn.move_slow(base, 'move to base'):
            raise RuntimeError('abort')

        # -------- recording --------
        os.makedirs(opts.out_dir, exist_ok=True)
        if opts.record:
            bag_dir = os.path.join(opts.out_dir, 'bag')
            recorder = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag_dir]
                                        + RECORD_TOPICS, start_new_session=True,
                                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            ui.say(f'Recording to {bag_dir} ...')
            progress('recording')
            if not srn.wait(3.0):          # let the recorder discover topics
                raise RuntimeError('abort')

        # -------- groups --------
        for gi, g in enumerate(groups):
            joint, speed = g['joint'], g['speed_pct']
            ginfo = {'group': gi, 'n_groups': len(groups), 'joint': joint,
                     'speed_pct': speed, 'n_steps': len(g['steps'])}
            progress('group_wait', step=0, **ginfo)
            if not ui.proceed(f'Group {gi + 1}/{len(groups)}: {joint} at {speed}% '
                              f'({len(g["steps"])} steps).'):
                ui.say('Stopped by operator.')
                result['stopped_by_operator'] = True
                break
            srn.event('group_start', group=gi, joint=joint, speed_pct=speed)
            progress('group_run', step=0, **ginfo)
            if not srn.wait(float(test['pre_wait_s'])):
                break
            for si, s in enumerate(g['steps']):
                for phase, target in (('out', s['out_target']), ('back', s['back_target'])):
                    with srn.lock:
                        q_before = srn.q[joint]
                    t_cmd = srn.set_target(target, speed)
                    if t_cmd is None:
                        break
                    srn.event('step', group=gi, step=si, phase=phase, joint=joint, t_cmd=t_cmd,
                              joint_index=ARM_JOINTS.index(joint), speed_pct=speed,
                              amplitude=s['amplitude'] * s['direction'], rep=s['rep'],
                              q_cmd_from=srn.segment_start[joint], q_cmd_to=target[joint],
                              q_meas_at_cmd=q_before)
                    if not srn.wait(float(test['hold_s'])):
                        break
                    settle_tol = math.radians(float(safety['settle_tolerance_deg']))
                    ok, worst, err = srn.settled(settle_tol)
                    if not ok:
                        srn.abort(f'not settled after {test["hold_s"]} s: {worst} error '
                                  f'{math.degrees(err):.2f} deg')
                        break
                if srn.aborted:
                    break
                result['completed_steps'] += 1
                progress('group_run', step=si + 1, **ginfo)
                ui.say(f'  step {si + 1}/{len(g["steps"])} ok '
                       f'({"+" if s["direction"] > 0 else "-"}'
                       f'{math.degrees(s["amplitude"]):.1f} deg)')
            if srn.aborted:
                break
            srn.event('group_end', group=gi)
            ui.say('  peak |effort| so far [Nm]: '
                   + ', '.join(f'{e:.2f}' for e in srn.peak_effort))

        # -------- rest --------
        if not srn.aborted:
            progress('rest')
            if ui.confirm('Done. Move to rest pose slowly?'):
                srn.move_slow(rest, 'move to rest')

    except KeyboardInterrupt:
        srn.abort('operator Ctrl-C')
    except RuntimeError:
        pass
    finally:
        if srn.aborted:
            progress('aborted', reason=srn.abort_reason)
            if threading.current_thread() is threading.main_thread():
                # keep streaming the hold for a moment, Ctrl-C again is ignored here
                signal.signal(signal.SIGINT, signal.SIG_IGN)
            time.sleep(float(safety['abort_hold_s']))
        srn.event('done', aborted=srn.aborted, reason=srn.abort_reason)
        time.sleep(0.3)
        with srn.lock:
            srn.streaming = False
        if recorder is not None:
            recorder.send_signal(signal.SIGINT)
            try:
                recorder.wait(timeout=10)
            except subprocess.TimeoutExpired:
                recorder.kill()
        result.update(aborted=srn.aborted, abort_reason=srn.abort_reason)
        if os.path.isdir(opts.out_dir):
            write_metadata(opts, srn.test, srn.safety, result, srn.peak_effort)
            ui.say(f'Data in {opts.out_dir}')
    if srn.aborted:
        ui.say(f'ABORTED: {srn.abort_reason}. Arm is holding position'
               + ('.' if opts.sim else ' and still ENABLED.'), error=True)
        code = 4
    progress('aborted' if srn.aborted else 'done', reason=srn.abort_reason,
             out_dir=opts.out_dir if os.path.isdir(opts.out_dir) else '')
    return code


def run_goto(srn, goal, speed_pct, sim, ui):
    """Move to a joint-space goal (dict joint->rad) at speed_pct with the watchdog.

    Returns 0 ok, 1 declined, 3 not ready, 4 aborted. The goal must already be
    validated against the joint limits (validate_arm_command).
    """
    safety = srn.safety
    code = 0
    try:
        ui.progress(phase='waiting_feedback', completed=0, total=1)
        if not srn.wait_for_feedback():
            ui.say('No (fresh) feedback - is the driver / simulation running?', error=True)
            return 3
        if not sim:
            reason = check_status(srn.status)
            if reason:
                ui.say(f'Arm status not OK: {reason}', error=True)
                return 3
        with srn.lock:
            q = dict(srn.q)
        joint = max(ARM_JOINTS, key=lambda j: abs(goal[j] - q[j]))
        travel = math.degrees(abs(goal[joint] - q[joint]))
        ui.say('Goal [deg]: ' + ', '.join(f'{math.degrees(goal[j]):.1f}' for j in ARM_JOINTS)
               + f'  (max travel {travel:.1f} deg on {joint}, {speed_pct}%)')
        if not sim:
            ui.progress(phase='enable', completed=0, total=1, joint=joint)
            if not ui.confirm(f'Arm will be ENABLED and move to the goal pose: max travel '
                              f'{travel:.1f} deg ({joint}) at {speed_pct}%. Area clear, '
                              f'e-stop in reach?', allow_auto=False):
                return 1
            if not call_enable(srn.node, True):
                ui.say('Enabling failed (enable_srv).', error=True)
                return 3
        ui.progress(phase='goto', completed=0, total=1, joint=joint, speed_pct=speed_pct)
        srn.set_target(q, speed_pct)          # hold current pose first
        if srn.wait(0.3) and srn.move_to(goal, speed_pct, 'move to goal'):
            ui.say('Goal reached.')
    except KeyboardInterrupt:
        srn.abort('operator Ctrl-C')
    finally:
        if srn.aborted:
            time.sleep(float(safety['abort_hold_s']))
        with srn.lock:
            srn.streaming = False
    if srn.aborted:
        ui.say(f'ABORTED: {srn.abort_reason}. Arm is holding position.', error=True)
        code = 4
    ui.progress(phase='aborted' if srn.aborted else 'done', completed=0 if srn.aborted else 1,
                total=1, reason=srn.abort_reason)
    return code


def main(argv=None):
    from ament_index_python.packages import get_package_share_directory
    default_cfg = os.path.join(get_package_share_directory('piper'), 'config', 'step_tests.yaml')

    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--config', default=default_cfg)
    ap.add_argument('--dry-run', action='store_true',
                    help='validate and print the schedule, publish nothing')
    ap.add_argument('--sim', action='store_true',
                    help='run against the MuJoCo stand-in (no arm_status / enable service)')
    ap.add_argument('--yes', action='store_true', help='skip confirmations (only with --sim)')
    ap.add_argument('--out', default=None,
                    help='output directory (default ~/piper_step_data/<time>)')
    ap.add_argument('--no-record', action='store_true', help='do not start ros2 bag record')
    ap.add_argument('--firmware', default=None,
                    help='arm firmware version (required on the real arm)')
    ap.add_argument('--payload', default='none', help='payload description for metadata')
    ap.add_argument('--notes', default='', help='free text for metadata')
    args, ros_args = ap.parse_known_args(argv)

    if args.yes and not args.sim:
        ap.error('--yes is only allowed together with --sim')
    if not args.sim and not args.dry_run and not args.firmware:
        ap.error('--firmware is required on the real arm (e.g. --firmware S-V1.6-3)')

    try:
        test, safety = load_config(args.config)
        base, rest, groups = build_schedule(test, safety)
    except (ConfigError, KeyError, ValueError) as e:
        print(f'CONFIG REJECTED: {e}', file=sys.stderr)
        return 2
    print(f'Config: {args.config}\n')
    print(format_schedule(base, rest, groups, test) + '\n')
    if args.dry_run:
        print('Dry run: nothing was published.')
        return 0

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    # We handle Ctrl-C ourselves so the node can still publish the hold command.
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = Node('piper_step_response')
    srn = StepResponseNode(node, test, safety, args.sim)
    if args.sim:
        print('SIM: effort thresholds are not enforced (sim efforts are not comparable).')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    opts = argparse.Namespace(sim=args.sim, record=not args.no_record,
                              out_dir=os.path.expanduser(args.out or default_out_dir(args.sim)),
                              firmware=args.firmware, payload=args.payload, notes=args.notes,
                              config=args.config)
    try:
        code = run_sequence(srn, base, rest, groups, opts, ConsoleUI(args.yes))
    finally:
        srn.close()
        executor.shutdown(timeout_sec=2.0)
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return code


def call_enable(node, enable, timeout=10.0):
    """Call the driver's enable_srv from a non-executor thread. Returns success."""
    from piper_msgs.srv import Enable
    client = node.create_client(Enable, 'enable_srv')
    try:
        if not client.wait_for_service(timeout_sec=3.0):
            return False
        future = client.call_async(Enable.Request(enable_request=bool(enable)))
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.05)
        return (future.done() and future.result() is not None
                and bool(future.result().enable_response))
    finally:
        node.destroy_client(client)


def write_metadata(opts, test, safety, result, peak_effort):
    meta = {
        'created': datetime.datetime.now().isoformat(),
        'sim': opts.sim,
        'firmware': opts.firmware,
        'payload': opts.payload,
        'notes': opts.notes,
        'git_rev': git_rev(),
        'piper_sdk': sdk_version(),
        'config_file': os.path.abspath(opts.config),
        'step_test': test,
        'safety': safety,
        'result': result,
        'peak_abs_effort_nm': [round(e, 3) for e in peak_effort],
    }
    with open(os.path.join(opts.out_dir, 'metadata.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)


if __name__ == '__main__':
    sys.exit(main())
