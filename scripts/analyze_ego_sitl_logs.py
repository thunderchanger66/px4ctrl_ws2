#!/usr/bin/env python3
"""Extract planner acceptance/latency rows from recorded EGO SITL logs."""
import argparse
import csv
import json
import hashlib
import statistics
import re
from pathlib import Path

START = re.compile(r'EGO_PLAN_EVENT plan_id=(\d+) event=start frame=([^ ]+) profile=([^ ]+) start_p=\[([^]]+)\].*local_goal=\[([^]]+)\] distance=([0-9.]+)')
END = re.compile(r'EGO_PLAN_EVENT plan_id=(\d+) traj_id=(\d+).*duration_sec=([0-9.]+).*derivative_control_point_peaks=\[v=([0-9.]+),a=([0-9.]+),j=([0-9.]+)\]')
RESULT = re.compile(r'EGO_PLAN_EVENT plan_id=(\d+) traj_id=(\d+).*result=(accepted|rejected) reason=([^ ]+).*total_steady_ms=([0-9.]+)')
P2ACTIVE = re.compile(r'P2_SWITCH_ACTIVE traj_id=(\d+) ep_m=([0-9.]+) ev_mps=([0-9.]+)')
P2OFFER = re.compile(r'P2_OFFER old_id=(\d+) candidate_id=(\d+).*odom_stamp=([0-9.]+).*planning_ros_sec=([0-9.]+).*planning_steady_ms=([0-9.]+) switch_ros=([0-9.]+)')

def percentile(sorted_values, q):
    if not sorted_values: return None
    position=(len(sorted_values)-1)*q
    low=int(position);high=min(low+1,len(sorted_values)-1)
    return sorted_values[low]+(sorted_values[high]-sorted_values[low])*(position-low)

def parse(root):
    rows=[]; switches=[]; seen_logs=set()
    for log in sorted(root.glob('**/bringup.log')):
        digest=hashlib.sha256(log.read_bytes()).digest()
        if digest in seen_logs: continue
        seen_logs.add(digest)
        case=log.parent.name
        plans={}
        for line in log.read_text(errors='replace').splitlines():
            m=P2ACTIVE.search(line)
            if m:
                tid,ep,ev=m.groups();switches.append({'case':case,'event':'active','trajectory_id':int(tid),'position_error_m':float(ep),'velocity_error_mps':float(ev),'source_log':str(log)})
            m=P2OFFER.search(line)
            if m:
                old,candidate,odom,ros,steady,switch=m.groups();switches.append({'case':case,'event':'offer','old_id':int(old),'candidate_id':int(candidate),'odom_stamp_ros_sec':float(odom),'planning_ros_sec':float(ros),'planning_steady_ms':float(steady),'switch_ros_sec':float(switch),'source_log':str(log)})
            m=START.search(line)
            if m:
                pid, frame, profile, start, goal, dist=m.groups()
                plans.setdefault(pid,{}).update(case=case, profile=profile, frame=frame,
                    start_p=start, goal=goal, distance_m=float(dist), source_log=str(log))
            m=END.search(line)
            if m:
                pid,traj,dur,v,a,j=m.groups()
                plans.setdefault(pid,{}).update(traj_id=int(traj),duration_s=float(dur),
                    peak_speed_mps=float(v),peak_acceleration_mps2=float(a),peak_jerk_mps3=float(j))
            m=RESULT.search(line)
            if m:
                pid,traj,status,reason,ms=m.groups()
                plans.setdefault(pid,{}).update(traj_id=int(traj),planning_result=status,
                    rejection_reason=reason,planning_steady_ms=float(ms))
        rows.extend(plans[k] for k in sorted(plans,key=int))
    return rows,switches

def main():
    ap=argparse.ArgumentParser();ap.add_argument('logs',nargs='+',type=Path);ap.add_argument('--output',required=True,type=Path)
    args=ap.parse_args(); rows=[];switches=[]
    for root in args.logs:
        parsed,events=parse(root);rows.extend(parsed);switches.extend(events)
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'planner_runs.json').write_text(json.dumps(rows,indent=2,ensure_ascii=False)+'\n')
    columns=sorted({k for row in rows for k in row})
    with (args.output/'planner_runs.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=columns);w.writeheader();w.writerows(rows)
    by_profile={}
    for profile in sorted({row.get('profile','unknown') for row in rows}):
        group=[row for row in rows if row.get('profile','unknown')==profile]
        accepted=[row for row in group if row.get('planning_result')=='accepted']
        rejected=[row for row in group if row.get('planning_result')=='rejected']
        values=sorted(row['planning_steady_ms'] for row in group if isinstance(row.get('planning_steady_ms'),(int,float)))
        by_profile[profile]={'attempts':len(group),'accepted':len(accepted),'rejected':len(rejected)}
        if values:
            by_profile[profile].update(p50_ms=statistics.median(values),
                p95_ms=percentile(values,0.95),
                p99_ms=percentile(values,0.99),max_ms=max(values))
    (args.output/'planner_latency_summary.json').write_text(json.dumps(by_profile,indent=2)+'\n')
    (args.output/'p2_switch_events.json').write_text(json.dumps(switches,indent=2,ensure_ascii=False)+'\n')
    with (args.output/'p2_switch_events.csv').open('w',newline='') as f:
        cols=sorted({k for row in switches for k in row})
        if cols:
            w=csv.DictWriter(f,fieldnames=cols);w.writeheader();w.writerows(switches)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        ok=[r for r in rows if r.get('planning_result')=='accepted' and 'planning_steady_ms' in r]
        fig,ax=plt.subplots(figsize=(9,4.8))
        labels=[f"{r['case']}\nplan {r.get('traj_id','?')}" for r in ok]
        vals=[r['planning_steady_ms'] for r in ok]
        ax.bar(range(len(vals)),vals,color=['#5087c7' if r.get('profile')=='legacy_norm' else '#53a675' for r in ok])
        ax.set_xticks(range(len(labels)),labels,rotation=35,ha='right');ax.set_ylabel('Planner wall time (ms)')
        ax.set_title('Observed EGO planning event duration (SITL smoke only)');ax.grid(axis='y',alpha=.25)
        fig.tight_layout();fig.savefig(args.output/'planner_latency.png',dpi=160);plt.close(fig)
    except ImportError:
        pass
    print(f'Wrote {len(rows)} planner event rows to {args.output}')

if __name__=='__main__': main()
