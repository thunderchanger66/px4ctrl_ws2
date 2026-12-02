#!/usr/bin/env python3
"""Summarize cold-start Phase 2 trials and keep launch/data failures visible."""
import argparse
import json
import math
import re
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from analyze_straight_tracking import analyze, seconds, vector


def percentiles(values):
    if not values:
        return None
    return dict(zip(('p50', 'p95', 'p99', 'max'), map(float, np.percentile(values, [50, 95, 99, 100]))))


def read_signals(directory):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory / 'rosbag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    keys = {'/drone_0_planning/pos_cmd': 'raw', '/px4ctrl/debug': 'debug',
            '/planning/emergency_stop': 'trigger', '/fmu/out/vehicle_local_position_v1': 'actual',
            '/clock': 'clock'}
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types() if item.name in keys}
    signals = {key: [] for key in keys.values()}
    while reader.has_next():
        topic, data, rx = reader.read_next()
        if topic in types:
            signals[keys[topic]].append((rx, deserialize_message(data, types[topic])))
    return signals


def inspect(directory):
    log = (directory / 'bringup.log').read_text(errors='replace')
    offered = len(re.findall(r'P2_OFFER old_id=', log))
    timing = re.findall(r'EGO_SWITCH id=(\d+) t_s=([0-9.]+) t_active=([0-9.]+)', log)
    first = {k: float(f) - float(s) for k, s, f in
             re.findall(r'EGO_FIRST_OUTPUT id=(\d+) t_s=([0-9.]+) t_first=([0-9.]+)', log)}
    measured = re.findall(r'P2_SWITCH_ACTIVE traj_id=\d+ ep_m=([0-9.]+) ev_mps=([0-9.]+)', log)
    attempts = re.findall(r'EGO_PLAN_EVENT .*result=(\w+).*total_steady_ms=([0-9.]+)', log)
    summary = {
        'plans': len(attempts), 'accepted_plans': sum(outcome == 'accepted' for outcome, _ in attempts),
        'planning_steady_ms': percentiles([float(ms) for _, ms in attempts]),
        'offers': offered, 'server_active': len(timing), 'fsm_active': len(measured),
        'server_activation_late_ms': percentiles([(float(a) - float(s)) * 1000 for _, s, a in timing]),
        'first_output_late_ms': percentiles([first[k] * 1000 for k, _, _ in timing if k in first]),
        'activation_state_position_error_m': percentiles([float(p) for p, _ in measured]),
        'activation_state_velocity_error_mps': percentiles([float(v) for _, v in measured]),
        'preparation_ros_ms': percentiles([1000 * float(x) for x in re.findall(r'prepare_ros=([0-9.]+)', log)]),
        'normal_leads_s': re.findall(r'lead_sec=([0-9.]+) continuous=', log),
        'c2': re.findall(r'EGO_C2 .*', log), 'terminal': re.findall(r'EGO_TERMINAL .*', log),
        'brake': re.findall(r'EGO_BRAKE(?:_FAILED)? .*', log),
        'guards': re.findall(r'(?m)^.*(?:SAFE_HOLD|P2_DEADLINE_OR_STALE|latched safety fault).*$' , log),
    }
    if re.search(r'EGO_BRAKE_FAILED', log):
        summary['brake_result'] = ('fault_escalated' if 'latched safety fault: no_safe_planner_brake' in log
                                   else 'fault_unconfirmed')
    elif re.search(r'EGO_BRAKE stopped', log):
        summary['brake_result'] = 'settled'
    elif re.search(r'EGO_BRAKE id=', log):
        summary['brake_result'] = 'not_confirmed'
    if not (directory / 'rosbag' / 'metadata.yaml').exists():
        summary['result'] = 'no_bag'
        return summary
    try:
        summary.update(analyze(directory))
    except (ValueError, RuntimeError) as error:
        summary.update(result='analysis_unavailable', reason=str(error))

    signals = read_signals(directory)
    raw = [(seconds(msg.header.stamp), msg) for _, msg in signals['raw']]
    if raw:
        summary['raw_reference_peak_speed_mps'] = max(math.hypot(*vector(m.velocity)) for _, m in raw)
        summary['raw_reference_peak_acceleration_mps2'] = max(math.hypot(*vector(m.acceleration)) for _, m in raw)
        jerk = [math.dist(vector(a.acceleration), vector(b.acceleration)) / (tb - ta)
                for (ta, a), (tb, b) in zip(raw, raw[1:]) if a.trajectory_id == b.trajectory_id and tb > ta]
        summary['sampled_reference_peak_jerk_mps3'] = max(jerk, default=None)
    tracking = [(seconds(msg.header.stamp), msg) for _, msg in signals['debug'] if msg.state == 'tracking']
    weighted = [(max(0, b - a), msg.saturation_flags) for (a, msg), (b, _) in zip(tracking, tracking[1:])]
    weight = sum(dt for dt, _ in weighted)
    if weight:
        summary['tracking_saturation_fraction'] = sum(dt for dt, flags in weighted if flags) / weight
    trigger_log = re.search(r'\[([0-9]+)\.([0-9]+)\].*External safety event received', log)
    trigger_rx = signals['trigger'][0][0] if signals['trigger'] else None
    if trigger_rx is None and trigger_log:
        trigger_rx = int(trigger_log[1]) * 10**9 + int(trigger_log[2].ljust(9, '0'))
    if trigger_rx is not None and signals['clock']:
        rx0 = trigger_rx
        clock_t = [rx - rx0 for rx, _ in signals['clock']]
        clock_s = [seconds(msg.clock) for _, msg in signals['clock']]
        valid_debug = [rx for rx, m in signals['debug'] if rx >= rx0 and m.offboard and m.local_valid and not m.failsafe]
        last_healthy = max(valid_debug, default=rx0)
        actual = [(rx - rx0, msg) for rx, msg in signals['actual'] if rx0 <= rx <= last_healthy and
                  msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid and not msg.dead_reckoning]
        summary['emergency_trigger_source'] = 'bag' if signals['trigger'] else 'planner receipt log'
        summary['emergency_actual_stop'] = None
        if actual:
            ts = np.interp([t for t, _ in actual], clock_t, clock_s)
            pm = np.array([(m.x, m.y, m.z) for _, m in actual])
            velocity = np.array([math.hypot(m.vx, m.vy, m.vz) for _, m in actual])
            for i, t in enumerate(ts):
                j = np.searchsorted(ts, t + 0.5)
                if j < len(ts) and np.max(velocity[i:j + 1]) <= 0.10:
                    summary['emergency_actual_stop'] = {
                        'seconds_from_trigger': float(t - np.interp(0, clock_t, clock_s)),
                        'displacement_from_trigger_m': float(np.linalg.norm(pm[i] - pm[0])),
                        'path_length_until_stop_m': float(np.linalg.norm(np.diff(pm[:i + 1], axis=0), axis=1).sum()),
                        'peak_distance_from_trigger_m': float(np.linalg.norm(pm[:i + 1] - pm[0], axis=1).max()),
                        'position_sample_at_trigger_offset_s': float(actual[0][0] * 1e-9),
                        'speed_at_trigger_mps': float(velocity[0]),
                    }
                    break
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', type=Path)
    parser.add_argument('--group', nargs='+')
    opts = parser.parse_args()
    groups = opts.group or sorted(p.name for p in opts.suite.iterdir() if p.is_dir())
    results = {}
    for group in groups:
        trial = opts.suite / group
        trials = [trial / 'bringup.log'] if (trial / 'bringup.log').exists() else sorted(trial.glob('*/bringup.log'))
        if trials:
            results[group] = inspect(trials[-1].parent)
    print(json.dumps(results, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
