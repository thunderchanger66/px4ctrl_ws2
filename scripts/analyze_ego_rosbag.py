#!/usr/bin/env python3
"""Time-align EGO PX4-NED desired-state and PX4 local-position bag streams."""
import argparse
import json
import math
import re
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_bag(uri):
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(uri),storage_id='mcap'),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
    types={t.name:t.type for t in reader.get_all_topics_and_types()}
    desired=[]; actual=[]; debug=[]; goals=[]; spline_peaks={'speed':0.0,'acceleration':0.0,'jerk':0.0}; spline_ids=set()
    wanted={
      '/controller/desired_state':'desired',
      '/fmu/out/vehicle_local_position_v1':'actual',
      '/px4ctrl/debug':'debug',
      '/inspection/ego_goal':'goal',
      '/goal_pose':'goal',
      '/drone_0_planning/bspline':'spline',
    }
    classes={}
    while reader.has_next():
        topic,data,t_ns=reader.read_next()
        key=wanted.get(topic)
        if not key or topic not in types: continue
        if topic not in classes: classes[topic]=get_message(types[topic])
        msg=deserialize_message(data,classes[topic]); t=t_ns*1e-9
        if key=='desired':
            p=msg.position; v=msg.velocity; a=msg.acceleration
            desired.append((t,np.array([p.x,p.y,p.z],float),np.array([v.x,v.y,v.z],float),np.array([a.x,a.y,a.z],float)))
        elif key=='actual':
            if hasattr(msg,'xy_valid') and not msg.xy_valid: continue
            if hasattr(msg,'z_valid') and not msg.z_valid: continue
            actual.append((t,np.array([msg.x,msg.y,msg.z],float),np.array([msg.vx,msg.vy,msg.vz],float)))
        elif key=='debug':
            debug.append((t,int(msg.saturation_flags)))
        elif key=='goal':
            goals.append(np.array([msg.pose.position.x,msg.pose.position.y,msg.pose.position.z],float))
        elif key=='spline':
            if int(msg.traj_id) in spline_ids: continue
            spline_ids.add(int(msg.traj_id))
            controls=np.array([[pt.x,pt.y,pt.z] for pt in msg.pos_pts],dtype=float)
            knots=np.asarray(msg.knots,dtype=float)
            degree=int(msg.order)
            if len(knots)!=len(controls)+degree+1 or not np.isfinite(controls).all() or not np.isfinite(knots).all(): continue
            for name in ('speed','acceleration','jerk'):
                if len(controls)<=degree: break
                d=[]
                for i in range(len(controls)-1):
                    denom=knots[i+degree+1]-knots[i+1]
                    if denom<=0: d.append(np.zeros(controls.shape[1]))
                    else: d.append(degree*(controls[i+1]-controls[i])/denom)
                controls=np.asarray(d);knots=knots[1:-1];degree-=1
                spline_peaks[name]=max(spline_peaks[name],float(np.max(np.linalg.norm(controls,axis=1))))
    return desired,actual,debug,goals,types,spline_peaks


def weighted_fraction(events):
    if len(events)<2:return None
    total=0.0;sat=0.0
    for (t0,flags),(t1,_) in zip(events,events[1:]):
        dt=max(0.0,t1-t0);total+=dt
        if flags: sat+=dt
    return sat/total if total>0 else None


def metrics(uri, bringup_log=None, goal_lidar=None):
    desired,actual,debug,goals,types,spline_peaks=read_bag(uri)
    desired.sort(key=lambda x:x[0]);actual.sort(key=lambda x:x[0]);debug.sort()
    if len(desired)<2 or len(actual)<2:
        raise RuntimeError(f'insufficient samples desired={len(desired)} actual={len(actual)}')
    td=np.array([x[0] for x in desired]); pd=np.array([x[1] for x in desired]); vd=np.array([x[2] for x in desired]); ad=np.array([x[3] for x in desired])
    ta=np.array([x[0] for x in actual]); pa=np.array([x[1] for x in actual]); va=np.array([x[2] for x in actual])
    t0=max(td[0],ta[0]);t1=min(td[-1],ta[-1]);mask=(ta>=t0)&(ta<=t1)
    ta=ta[mask];pa=pa[mask];va=va[mask]
    if len(ta)<2: raise RuntimeError('desired and actual time windows do not overlap')
    pref=np.column_stack([np.interp(ta,td,pd[:,i]) for i in range(3)])
    aref=np.column_stack([np.interp(ta,td,ad[:,i]) for i in range(3)])
    err=np.linalg.norm(pref-pa,axis=1)
    jerk=np.diff(aref,axis=0)/np.diff(ta)[:,None]
    sat=[x for x in debug if t0<=x[0]<=t1]
    dt=np.diff(ta);valid_speed=np.linalg.norm(va,axis=1)
    goal_error=None; target_ned=None; translation=None
    if goals: target_ned=np.asarray(goals[-1],dtype=float)
    if goal_lidar is not None:
        lidar=np.asarray(goal_lidar,dtype=float)
        # Fixed EGO lidar-Z-up -> PX4 NED axis permutation used by adapter.
        rotation=np.array([[0,1,0],[1,0,0],[0,0,-1]],dtype=float)
        translation=np.zeros(3)
        if bringup_log:
            text=Path(bringup_log).read_text(errors='replace')
            m=re.search(r'lidar_to_ned_translation=\(([-0-9.eE]+),\s*([-0-9.eE]+),\s*([-0-9.eE]+)\)',text)
            if m: translation=np.array([float(x) for x in m.groups()])
        target_ned=rotation@lidar+translation
        goal_error=float(np.linalg.norm(target_ned-pa[-1]))
    elif target_ned is not None:
        # /goal_pose is lidar frame; without adapter origin translation, don't
        # mislabel the raw coordinates as PX4 local NED target error.
        goal_error=None
    return {
      'bag':str(uri),'desired_topic_type':types.get('/controller/desired_state'),
      'actual_topic_type':types.get('/fmu/out/vehicle_local_position_v1'),
      'valid_aligned_samples':int(len(ta)),'aligned_duration_sec':float(ta[-1]-ta[0]),
      'tracking_rmse_3d_m':float(np.sqrt(np.mean(err**2))),
      'tracking_p95_3d_m':float(np.percentile(err,95)),
      'tracking_max_3d_m':float(np.max(err)),
      'final_reference_position_error_m':float(err[-1]),'final_target_position_error_m':goal_error,'final_target_position_ned_m':target_ned.tolist() if target_ned is not None else None,'lidar_to_ned_translation_m':translation.tolist() if translation is not None else None,
      'reference_speed_peak_mps':spline_peaks['speed'],
      'actual_speed_peak_mps':float(np.max(valid_speed)),
      'reference_acceleration_peak_mps2':spline_peaks['acceleration'],
      'reference_jerk_peak_mps3':spline_peaks['jerk'],
      'controller_saturation_time_fraction':weighted_fraction(sat),
      'obstacle_truth_min_distance_m':None,
      'tracking_frame':'px4_local_ned','alignment':'linear interpolation of DesiredState at PX4 local-position rosbag receive timestamps','reference_derivatives':'max exact B-spline derivative control-point norms from raw Bspline messages',
    }


def main():
    ap=argparse.ArgumentParser();ap.add_argument('bag',type=Path);ap.add_argument('--output',type=Path);ap.add_argument('--bringup-log',type=Path);ap.add_argument('--goal-lidar',nargs=3,type=float)
    args=ap.parse_args();result=metrics(args.bag,args.bringup_log,args.goal_lidar)
    text=json.dumps(result,indent=2,ensure_ascii=False)+'\n'
    if args.output:args.output.write_text(text)
    print(text,end='')
if __name__=='__main__':main()
