#!/usr/bin/env python3
"""Score the MID-360 SITL release against explicit nominal and fault criteria."""
import argparse
import json
import re
from pathlib import Path

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from analyze_ego_phase2 import inspect
from analyze_straight_tracking import seconds


# Engineering criteria, independent of the planner's own in-flight checks.
NOMINAL = {
    'p03': {'tracking_rmse_m': 0.080, 'tracking_p95_m': 0.14, 'stable_arrival_s': 15.0, 'ego_completion_s': 21.0},
    'straight': {'tracking_rmse_m': 0.075, 'tracking_p95_m': 0.14, 'stable_arrival_s': 23.0, 'ego_completion_s': 28.0},
    'obstacle': {'tracking_rmse_m': 0.12, 'tracking_p95_m': 0.20, 'stable_arrival_s': 25.0, 'ego_completion_s': 30.0},
    'obstacle_entry': {'tracking_rmse_m': 0.12, 'tracking_p95_m': 0.20, 'stable_arrival_s': 25.0, 'ego_completion_s': 30.0},
}


def derivative_peaks(spline):
    points = np.array([(p.x, p.y, p.z) for p in spline.pos_pts], dtype=float)
    knots = np.asarray(spline.knots, dtype=float)
    degree = spline.order
    if degree != 3 or len(points) < 4 or len(knots) != len(points) + degree + 1:
        raise ValueError('bad active B-spline dimensions')
    if not np.isfinite(points).all() or not np.isfinite(knots).all() or np.any(np.diff(knots) < 0):
        raise ValueError('non-finite or unordered active B-spline')
    peaks = []
    for order in (3, 2, 1):
        spans = knots[order + 1:-1] - knots[1:len(points)]
        if np.any(spans <= 0):
            raise ValueError('degenerate active B-spline derivative')
        points = order * np.diff(points, axis=0) / spans[:, None]
        peaks.append(float(np.linalg.norm(points, axis=1).max()))
        knots = knots[1:-1]
    return peaks


def evidence(trial):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(trial / 'rosbag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    wanted = {'/clock', '/goal_pose', '/drone_0_planning/bspline', '/drone_0_planning/pos_cmd',
              '/drone_0_planning/switch', '/px4ctrl/debug', '/fmu/out/vehicle_local_position_v1'}
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types() if item.name in wanted}
    splines, executed, feedback, clock, goal_rx, debug = {}, set(), [], [], None, []
    while reader.has_next():
        topic, payload, rx = reader.read_next()
        if topic not in types:
            continue
        msg = deserialize_message(payload, types[topic])
        if topic == '/clock':
            clock.append((rx, seconds(msg.clock)))
        elif topic == '/goal_pose':
            goal_rx = rx if goal_rx is None else goal_rx
        elif topic.endswith('/bspline'):
            splines[msg.traj_id] = msg
        elif topic.endswith('/switch') and msg.action == msg.OFFER:
            splines[msg.trajectory.traj_id] = msg.trajectory
        elif topic.endswith('/pos_cmd'):
            executed.add(msg.trajectory_id)
        elif topic == '/fmu/out/vehicle_local_position_v1':
            feedback.append((rx, msg))
        elif topic == '/px4ctrl/debug':
            debug.append((rx, msg))
    if goal_rx is None or len(clock) < 2:
        raise ValueError('missing goal or simulation clock')
    clock_rx = [rx - goal_rx for rx, _ in clock]
    clock_sim = [stamp for _, stamp in clock]
    start = float(np.interp(0, clock_rx, clock_sim))
    frames = [msg for rx, msg in feedback if rx >= goal_rx]
    post_goal = [msg for rx, msg in debug if rx >= goal_rx]
    missing = sorted(executed - splines.keys())
    peaks = [derivative_peaks(splines[key]) for key in executed if key in splines]
    return {
        'goal_sim_sec': start,
        'active_ids': sorted(executed),
        'missing_active_splines': missing,
        'certified_reference_vaj': [float(x) for x in np.max(peaks, axis=0)] if peaks else None,
        'feedback_count': len(frames),
        'post_goal_offboard_valid': bool(frames and all(f.xy_valid and f.z_valid and f.v_xy_valid and f.v_z_valid
                                        and not f.dead_reckoning for f in frames) and
                           post_goal and all(m.offboard and m.armed and m.local_valid and not m.failsafe for m in post_goal)),
        'post_goal_speed_peak_mps': max((float(np.linalg.norm([f.vx, f.vy, f.vz])) for f in frames), default=None),
    }


def collision_replan(log, active_ids):
    # Link the collision-triggered OFFER to its first actual command. Normal
    # horizon refreshes or abandoned offers cannot satisfy this criterion.
    number = r'([0-9.]+)'
    offer = re.compile(r'P2_OFFER .*candidate_id=(\d+) .*plan_finish_ros=' + number)
    triggered = re.compile(r'collision-triggered candidate scheduled ' + number)
    first_output = {int(traj_id): float(first) for traj_id, first in re.findall(
        r'EGO_FIRST_OUTPUT id=(\d+) .*t_first=' + number, log)}
    candidate = None
    for line in log.splitlines():
        match = offer.search(line)
        if match:
            candidate = int(match[1]), float(match[2])
        match = triggered.search(line)
        if match and candidate:
            traj_id, planned_at = candidate
            remaining = float(match[1])
            if traj_id in active_ids and traj_id in first_output:
                margin = remaining - (first_output[traj_id] - planned_at)
                if margin > 0:
                    return {'trajectory_id': traj_id, 'predicted_collision_margin_s': margin}
    return None


def immediate_collision_replan(log, active_ids):
    first = {int(i): float(t) for i, t in re.findall(r'EGO_FIRST_OUTPUT id=(\d+) .*t_first=([0-9.]+)', log)}
    for i, plan, lookahead in re.findall(
            r'EGO_COLLISION_IMMEDIATE id=(\d+) plan_ros=([0-9.]+) lookahead=([0-9.]+)', log):
        traj_id = int(i)
        if traj_id in active_ids and traj_id in first:
            margin = float(lookahead) - (first[traj_id] - float(plan))
            if margin > 0:
                return {'trajectory_id': traj_id, 'predicted_collision_margin_s': margin}
    return None


def post_brake_hold(trial, stop_sim_sec):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(trial / 'rosbag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    wanted = {'/clock', '/fmu/out/vehicle_local_position_v1', '/px4ctrl/debug'}
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types()
             if item.name in wanted}
    clocks, local, debug = [], [], []
    while reader.has_next():
        topic, payload, rx = reader.read_next()
        if topic not in types:
            continue
        msg = deserialize_message(payload, types[topic])
        if topic == '/clock': clocks.append((rx, seconds(msg.clock)))
        elif topic == '/fmu/out/vehicle_local_position_v1': local.append((rx, msg))
        elif topic == '/px4ctrl/debug': debug.append((rx, msg))
    if not clocks: return None
    rx_clock, sim_clock = zip(*clocks)
    frames = [(float(np.interp(rx, rx_clock, sim_clock)), msg) for rx, msg in local]
    frames = [(t, msg) for t, msg in frames if t >= stop_sim_sec and msg.xy_valid and msg.z_valid and
              msg.v_xy_valid and msg.v_z_valid and not msg.dead_reckoning]
    states = [(float(np.interp(rx, rx_clock, sim_clock)), msg) for rx, msg in debug]
    states = [(t, msg) for t, msg in states if t >= stop_sim_sec]
    if len(frames) < 20 or not states: return None
    times = np.array([t for t, _ in frames]); positions = np.array([(m.x, m.y, m.z) for _, m in frames])
    speeds = np.array([np.linalg.norm([m.vx, m.vy, m.vz]) for _, m in frames])
    return {'duration_s': float(times[-1] - times[0]), 'speed_peak_mps': float(speeds.max()),
        'position_drift_m': float(np.linalg.norm(positions - positions[0], axis=1).max()),
        'healthy_offboard': all(m.offboard and m.armed and m.local_valid and not m.failsafe
                                for _, m in states)}


def score(trial, name):
    mode = 'p03' if name.startswith('p03_') else name
    log = (trial / 'bringup.log').read_text(errors='replace')
    config_dump = trial / 'drone_0_ego_planner_node.yaml'
    cfg = yaml.safe_load(config_dump.read_text()) if config_dump.is_file() else None
    limits = re.search(r'limits=\[([0-9.]+) m/s, ([0-9.]+) m/s2, ([0-9.]+) m/s3\]', log)
    effective = [float(v) for v in limits.groups()] if limits else None
    if isinstance(cfg, dict) and cfg:
        params = next(iter(cfg.values()))['ros__parameters']
        configured = [params[f'manager/max_{k}'] for k in ('vel', 'acc', 'jerk')]
        profile_ok = configured == [1.0, 0.8, 2.0] and (effective is None or effective == configured)
        profile_source = 'ROS parameter service'
    elif effective is not None:
        profile_ok = effective == [1.0, 0.8, 2.0]
        profile_source = 'planner execution log (parameter dump unavailable)'
    else:
        banner = re.search(r'v/a/j=([0-9.]+)/([0-9.]+)/([0-9.]+)', log)
        profile_ok = bool(banner and [float(v) for v in banner.groups()] == [1.0, 0.8, 2.0])
        profile_source = 'validated launch configuration banner (no parameter dump or execution log)'
    out = evidence(trial)
    out['profile_source'] = profile_source
    component_logs = [log, *((trial / f'{node}.log').read_text(errors='replace') for node in ('lio', 'sitl'))]
    checks = {'runner': (trial / 'runner_exit.txt').read_text().strip() == '0', 'profile': profile_ok,
              'no_process_crash': all('process has died' not in text and 'Traceback' not in text for text in component_logs)}
    if mode != 'reject_goal':
        out.update(inspect(trial))
        checks.update(active_splines=bool(out['active_ids']) and not out['missing_active_splines'],
                      reference_envelope=bool(out['certified_reference_vaj']) and
                      all(p <= limit + 0.0001 for p, limit in zip(out['certified_reference_vaj'], (1.0, 0.8, 2.0))))
    if mode in NOMINAL:
        terminal = re.search(r'EGO_TERMINAL .*result=settled.* ros_sec=([0-9.]+)', log)
        out['ego_completion_s'] = float(terminal[1]) - out['goal_sim_sec'] if terminal else None
        checks.update(arrived=out.get('result') == 'settled',
                      healthy_offboard=out['post_goal_offboard_valid'],
                      final_error=0 <= out.get('last_healthy_goal_error_m', -1) <= 0.06,
                      actual_speed_headroom=0 < out.get('actual_speed_peak_mps', 0) <= 1.20,
                      actual_acceleration_headroom=0 < out.get('px4_acceleration_peak_mps2', 0) <= 1.25,
                      unsaturated=out.get('tracking_saturation_fraction', 1.0) <= 0.01,
                      post_arrival_hold=out.get('stable_arrival_s') is not None and
                      out['observed_healthy_s'] - out['stable_arrival_s'] >= 3.0)
        for key, threshold in NOMINAL[mode].items():
            checks[key] = out.get(key) is not None and 0 <= out[key] <= threshold
        if mode in ('obstacle', 'obstacle_entry'):
            out['collision_replan'] = collision_replan(log, out['active_ids'])
            out['collision_immediate_replan'] = immediate_collision_replan(log, out['active_ids'])
            checks['obstacle_replan'] = (out['collision_replan'] is not None or
                (mode == 'obstacle_entry' and out['collision_immediate_replan'] is not None))
        if mode == 'switch_reject':
            due_rejected = re.search(r'P2 rejected at switch: .*candidate:0', log)
            recovery = re.search(r'P2_DUE_REJECTED keep_active=1 .*safe_remaining=([0-9.]+) retry_window=([0-9.]+)', log)
            checks['candidate_rejected_by_new_map'] = due_rejected is not None
            checks['old_trajectory_safe_prefix_retained'] = bool(recovery and float(recovery[1]) > float(recovery[2]))
            checks['no_brake_fault'] = 'EGO_BRAKE_FAILED' not in log and 'latched safety fault' not in log
            checks['eventual_goal_settled'] = out.get('result') == 'settled'
            out['rejected_switch_recovery'] = None if not recovery else {
                'safe_remaining_s': float(recovery[1]), 'retry_window_s': float(recovery[2])}

    elif mode == 'switch_reject':
        due_rejected = re.search(r'P2 rejected at switch: .*candidate:0', log)
        recovery = re.search(r'P2_DUE_REJECTED keep_active=1 .*safe_remaining=([0-9.]+) retry_window=([0-9.]+)', log)
        brake = re.search(r'EGO_BRAKE stopped .*position_error=([0-9.]+) speed=([0-9.]+) ros_sec=([0-9.]+)', log)
        safe_hold = re.search(r'EGO_SAFE_HOLD id=\d+ position=\[([^]]+)\] speed=([0-9.]+) ros_sec=([0-9.]+)', log)
        terminal = re.search(r'EGO_TERMINAL .*result=settled error=([0-9.]+) speed=([0-9.]+).*ros_sec=([0-9.]+)', log)
        stop_ros = float(brake[3]) if brake else (float(safe_hold[3]) if safe_hold else None)
        hold = post_brake_hold(trial, stop_ros) if stop_ros is not None else None
        out['rejected_switch_recovery'] = None if not recovery else {
            'safe_remaining_s': float(recovery[1]), 'retry_window_s': float(recovery[2])}
        out['post_brake_hold'] = hold
        out['strict_terminal_confirmation'] = None if not terminal else {
            'error_m': float(terminal[1]), 'speed_mps': float(terminal[2]), 'ros_sec': float(terminal[3])}
        stopped_safely = bool((brake and float(brake[1]) <= 0.15 and float(brake[2]) <= 0.10) or
                               (safe_hold and float(safe_hold[2]) <= 0.15))
        checks.update(candidate_rejected_by_new_map=due_rejected is not None,
            old_trajectory_safe_prefix_retained=bool(recovery and float(recovery[1]) > float(recovery[2])),
            safe_stop_or_goal=stopped_safely or bool(terminal and float(terminal[1]) <= 0.05 and float(terminal[2]) <= 0.20),
            no_verified_path_remains_at_safe_hover=bool(hold and hold['healthy_offboard'] and hold['duration_s'] >= 2.0 and
                hold['speed_peak_mps'] <= 0.15 and hold['position_drift_m'] <= 0.10) or bool(terminal),
            hover_after_stop=(not stopped_safely or bool(hold and hold['healthy_offboard'] and hold['duration_s'] >= 2.0 and
                                  hold['speed_peak_mps'] <= 0.15 and hold['position_drift_m'] <= 0.10)),
            no_brake_fault='EGO_BRAKE_FAILED' not in log and 'latched safety fault' not in log)
    elif mode == 'brake':
        match = re.search(r'EGO_BRAKE stopped elapsed=([0-9.]+) position_error=([0-9.]+) speed=([0-9.]+)', log)
        checks['brake_and_hold'] = (out.get('brake_result') == 'settled' and
                                   out['post_goal_offboard_valid'] and out.get('emergency_actual_stop') is not None and
                                   'latched safety fault' not in log and bool(match) and
                                   float(match[1]) <= 7.5 and float(match[2]) <= 0.15 and float(match[3]) <= 0.10)
    elif mode == 'lio_loss':
        checks['fault_escalated'] = (out.get('brake_result') == 'fault_escalated' and
                                     ('stale odometry or map' in log or 'brake tracking corridor lost' in log))
    elif mode == 'reject_goal':
        checks['goal_refused_while_holding'] = ('Rejecting goal inside an occupied' in log and not out['active_ids'] and
                                                out['post_goal_offboard_valid'] and out['post_goal_speed_peak_mps'] <= 0.15 and
                                                out['feedback_count'] >= 50 and 'latched safety fault' not in log)
    return {'pass': all(checks.values()), 'checks': checks, 'evidence': out}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', type=Path)
    parser.add_argument('cases', nargs='+')
    args = parser.parse_args()
    results = {}
    for name in args.cases:
        try:
            results[name] = score(args.suite / name, name)
        except (OSError, ValueError, KeyError, RuntimeError, StopIteration) as exc:
            results[name] = {'pass': False, 'error': str(exc)}
    print(json.dumps(results, indent=2, allow_nan=False))
    return 0 if all(result['pass'] for result in results.values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
