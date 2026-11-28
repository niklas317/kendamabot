#!/usr/bin/env python3
# -*-coding:utf8-*-
"""Analyse a step-response run recorded by piper_step_response.

    ros2 run piper piper_step_analyze ~/piper_step_data/<run>      # dir with bag/
    ros2 run piper piper_step_analyze <bag_dir> --feedback-topic /joint_states_single

Writes <run>/analysis/steps.csv and one plot per (joint, speed) group.

Per step (edge at the command stamp t_cmd, window until the next edge):
  y0           mean measured position in [t_cmd - 0.2 s, t_cmd]
  step         commanded target - y0
  dead_time    first time |y - y0| exceeds max(2 % |step|, 3 sigma noise, 0.01 deg)
  rise_10_90   time from 10 % to 90 % of the step
  overshoot    peak beyond the target, % of |step|
  settling_2   last time |y - y_final| > 2 % |step|   (y_final = mean of last 20 %)
  ss_error     target - y_final
  peak_vel     max |dq/dt| (finite differences of position) and max |reported velocity|
  peak_effort  max |effort| of the stepped joint
Feedback samples are de-duplicated by header stamp (the driver republishes at
200 Hz whether or not a new CAN frame arrived).
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

from piper.joint_utils import ARM_JOINTS

PRE_WINDOW_S = 0.2


def read_bag(bag_dir, feedback_topic, event_topic='/step_response/events'):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = None
    for storage_id in ('mcap', 'sqlite3'):
        try:
            r = rosbag2_py.SequentialReader()
            r.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=storage_id),
                   rosbag2_py.ConverterOptions('', ''))
            reader = r
            break
        except RuntimeError:
            continue
    if reader is None:
        raise RuntimeError(f'cannot open bag {bag_dir}')

    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for t in (feedback_topic, event_topic):
        if t not in types:
            raise RuntimeError(f'topic {t} not in bag (have: {sorted(types)})')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[feedback_topic, event_topic]))
    fb_type = get_message(types[feedback_topic])
    ev_type = get_message(types[event_topic])

    fb_t, fb_q, fb_v, fb_e = [], [], [], []
    events = []
    last_stamp = None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == event_topic:
            events.append(json.loads(deserialize_message(data, ev_type).data))
            continue
        msg = deserialize_message(data, fb_type)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp == last_stamp:
            continue
        last_stamp = stamp
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in ARM_JOINTS):
            continue
        fb_t.append(stamp)
        fb_q.append([msg.position[idx[j]] for j in ARM_JOINTS])
        fb_v.append([msg.velocity[idx[j]] if idx[j] < len(msg.velocity) else np.nan
                     for j in ARM_JOINTS])
        fb_e.append([msg.effort[idx[j]] if idx[j] < len(msg.effort) else np.nan
                     for j in ARM_JOINTS])
    order = np.argsort(fb_t)
    fb = {'t': np.asarray(fb_t)[order], 'q': np.asarray(fb_q)[order],
          'v': np.asarray(fb_v)[order], 'e': np.asarray(fb_e)[order]}
    return fb, events


def first_crossing(t, mask):
    i = np.argmax(mask)
    return t[i] if mask.any() and mask[i] else np.nan


def analyse_step(t, y, v, e, t_cmd, target, pre_t, pre_y):
    """Compute step metrics for one joint.

    t, y, v, e: samples of the stepped joint after t_cmd (window).
    pre_y: samples in the PRE_WINDOW before t_cmd.
    """
    if len(pre_y) == 0 or len(t) < 5:
        return None
    y0 = float(np.mean(pre_y))
    step = target - y0
    if abs(step) < 1e-6:
        return None
    noise = float(np.std(pre_y)) if len(pre_y) > 2 else 0.0
    sign = math.copysign(1.0, step)
    r = (y - y0) / step                        # normalised response, 0 -> 1
    tr = t - t_cmd
    thr = max(0.02 * abs(step), 3 * noise, math.radians(0.01))
    dead = first_crossing(tr, np.abs(y - y0) > thr)
    t10 = first_crossing(tr, r >= 0.1)
    t90 = first_crossing(tr, r >= 0.9)
    n_tail = max(3, len(y) // 5)
    y_final = float(np.mean(y[-n_tail:]))
    outside = np.nonzero(np.abs(y - y_final) > 0.02 * abs(step))[0]
    if outside.size == 0:
        settle = 0.0
    elif outside[-1] + 1 < len(tr):
        settle = float(tr[outside[-1] + 1])     # first sample after leaving the band for good
    else:
        settle = np.nan                          # never settled within the window
    overshoot = max(0.0, float(np.max(sign * (y - target))) / abs(step) * 100.0)
    dq = np.abs(np.diff(y) / np.diff(t)) if len(t) > 1 else np.array([np.nan])
    return {
        'y0_deg': math.degrees(y0),
        'target_deg': math.degrees(target),
        'step_deg': math.degrees(step),
        'dead_time_s': dead,
        'rise_10_90_s': t90 - t10,
        't90_s': t90,
        'overshoot_pct': overshoot,
        'settling_2pct_s': settle,
        'ss_error_deg': math.degrees(target - y_final),
        'peak_vel_fd_dps': math.degrees(float(np.nanmax(dq))) if dq.size else np.nan,
        'peak_vel_reported': float(np.nanmax(np.abs(v))) if np.isfinite(v).any() else np.nan,
        'peak_effort_nm': float(np.nanmax(np.abs(e))) if np.isfinite(e).any() else np.nan,
        'noise_deg': math.degrees(noise),
        'n_samples': int(len(t)),
        'sample_rate_hz': float((len(t) - 1) / (t[-1] - t[0])) if t[-1] > t[0] else np.nan,
    }


def analyse(fb, events):
    edges = [ev for ev in events if ev.get('event') in ('step', 'move', 'abort', 'done',
                                                        'group_start', 'group_end')]
    edges.sort(key=lambda ev: ev.get('t_cmd', ev['t']))
    rows, traces = [], []
    for k, ev in enumerate(edges):
        if ev['event'] != 'step':
            continue
        t_cmd = ev['t_cmd']
        t_end = edges[k + 1].get('t_cmd', edges[k + 1]['t']) if k + 1 < len(edges) else fb['t'][-1]
        j = ev['joint_index']
        pre = (fb['t'] >= t_cmd - PRE_WINDOW_S) & (fb['t'] < t_cmd)
        win = (fb['t'] >= t_cmd) & (fb['t'] < t_end)
        res = analyse_step(fb['t'][win], fb['q'][win, j], fb['v'][win, j], fb['e'][win, j],
                           t_cmd, ev['q_cmd_to'], fb['t'][pre], fb['q'][pre, j])
        if res is None:
            continue
        row = {'group': ev['group'], 'step': ev['step'], 'phase': ev['phase'],
               'joint': ev['joint'], 'speed_pct': ev['speed_pct'],
               'amplitude_deg': math.degrees(ev['amplitude']), 'rep': ev['rep'], **res}
        rows.append(row)
        traces.append((row, fb['t'][win] - t_cmd, fb['q'][win, j],
                       fb['t'][pre] - t_cmd, fb['q'][pre, j]))
    return rows, traces


def plot_groups(traces, out_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    groups = {}
    for tr in traces:
        groups.setdefault((tr[0]['group'], tr[0]['joint'], tr[0]['speed_pct']), []).append(tr)
    paths = []
    for (g, joint, speed), items in sorted(groups.items()):
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5))
        cmap = plt.get_cmap('viridis')
        amps = sorted({abs(round(r['amplitude_deg'], 3)) for r, *_ in items})
        for row, t, y, pt, py in items:
            c = cmap(amps.index(abs(round(row['amplitude_deg'], 3))) / max(1, len(amps) - 1))
            y0, tgt = math.radians(row['y0_deg']), math.radians(row['target_deg'])
            tt = np.concatenate([pt, t])
            yy = np.concatenate([py, y])
            ax1.plot(tt, np.degrees(yy - y0) * math.copysign(1, tgt - y0), color=c, lw=1)
            ax2.plot(tt, (yy - y0) / (tgt - y0), color=c, lw=1)
        for a in amps:
            ax1.plot([-PRE_WINDOW_S, 0, 0, ax1.get_xlim()[1]], [0, 0, a, a], 'k--', lw=0.6)
        ax2.axhline(1.0, color='k', ls='--', lw=0.6)
        ax2.axhspan(0.98, 1.02, color='0.85', zorder=0)
        ax1.set(xlabel='t - t_cmd [s]', ylabel='|deviation from start| [deg]',
                title=f'{joint} @ {speed}% (group {g})')
        ax2.set(xlabel='t - t_cmd [s]', ylabel='normalised response [-]',
                title='normalised (2 % band shaded)')
        handles = [plt.Line2D([], [], color=cmap(i / max(1, len(amps) - 1)), label=f'{a:g} deg')
                   for i, a in enumerate(amps)]
        ax1.legend(handles=handles, title='amplitude')
        for ax in (ax1, ax2):
            ax.grid(alpha=0.3)
        fig.tight_layout()
        path = os.path.join(out_dir, f'group{g:02d}_{joint}_{speed}pct.png')
        fig.savefig(path, dpi=120)
        plt.close(fig)
        paths.append(path)
    return paths


def summarise(rows):
    groups = {}
    for r in rows:
        key = (r['joint'], r['speed_pct'], abs(round(r['amplitude_deg'], 3)))
        groups.setdefault(key, []).append(r)
    lines = [f'{"joint":7} {"spd%":>4} {"amp":>5} {"n":>3} {"dead[ms]":>9} {"rise[ms]":>9} '
             f'{"OS[%]":>6} {"ts2%[ms]":>9} {"ess[deg]":>9}']
    for (j, s, a), rs in sorted(groups.items()):
        def m(key, scale=1.0):
            vals = np.array([x[key] for x in rs], dtype=float) * scale
            return np.nanmean(vals) if np.isfinite(vals).any() else np.nan
        lines.append(f'{j:7} {s:4d} {a:5.1f} {len(rs):3d} {m("dead_time_s", 1e3):9.1f} '
                     f'{m("rise_10_90_s", 1e3):9.1f} {m("overshoot_pct"):6.1f} '
                     f'{m("settling_2pct_s", 1e3):9.1f} {m("ss_error_deg"):9.3f}')
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Analyse Piper step-response bags')
    ap.add_argument('path', help='run directory (containing bag/) or bag directory')
    ap.add_argument('--feedback-topic', default='/joint_states_single')
    ap.add_argument('--out', default=None, help='output dir (default <run>/analysis)')
    ap.add_argument('--no-plots', action='store_true')
    args = ap.parse_args(argv)

    run_dir = os.path.abspath(os.path.expanduser(args.path))
    bag_dir = os.path.join(run_dir, 'bag')
    if not os.path.isdir(bag_dir):
        bag_dir = run_dir
    out_dir = args.out or os.path.join(run_dir if bag_dir != run_dir else os.path.dirname(run_dir),
                                       'analysis')
    os.makedirs(out_dir, exist_ok=True)

    fb, events = read_bag(bag_dir, args.feedback_topic)
    if len(fb['t']) == 0:
        print('No feedback samples in bag.', file=sys.stderr)
        return 1
    rows, traces = analyse(fb, events)
    aborts = [ev for ev in events if ev.get('event') == 'abort']
    print(f'{len(fb["t"])} unique feedback samples, {len(events)} events, '
          f'{len(rows)} steps analysed')
    for ev in aborts:
        print(f'  ABORT recorded: {ev.get("reason")}')
    if not rows:
        print('No complete steps found.', file=sys.stderr)
        return 1

    csv_path = os.path.join(out_dir, 'steps.csv')
    with open(csv_path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(summarise(rows))
    print(f'\nCSV: {csv_path}')
    if not args.no_plots:
        for p in plot_groups(traces, out_dir):
            print(f'Plot: {p}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
