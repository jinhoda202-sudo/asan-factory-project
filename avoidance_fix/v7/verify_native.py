#!/usr/bin/env python3
"""Read-only post-start verification, no planning parameter changes."""
import os
from pathlib import Path
import time
import rclpy
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType


def main():
    rclpy.init(args=[])
    node=rclpy.create_node('asan_native_all_verification')
    target='/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/get_parameters'
    client=node.create_client(GetParameters,target)
    modules=('static_obstacle_avoidance','dynamic_obstacle_avoidance','avoidance_by_lane_change')
    lane_changes=('lane_change_left','lane_change_right')
    policies=tuple('avoidance.target_filtering.'+m+'.policy' for m in ('avoidance_for_close_vehicle','avoidance_for_ambiguous_vehicle','avoidance_for_parking_violation_vehicle','avoidance_for_adjacent_lane_stop_vehicle'))
    people=('avoidance.target_filtering.target_type.pedestrian','dynamic_avoidance.target_object.pedestrian')
    names=['launch_modules','slots',*[f'{m}.enable_rtc' for m in (*modules,*lane_changes)],*policies,'avoidance.safety_check.enable','avoidance.use_lane_type','avoidance.use_hatched_road_markings','avoidance.use_intersection_areas','avoidance.use_freespace_areas','avoidance.avoidance.longitudinal.nominal_avoidance_speed',*people]
    try:
        if not client.wait_for_service(timeout_sec=120.):
            print('[NATIVE CHECK] planner parameter service not ready',flush=True); return
        req=GetParameters.Request(names=names)
        future=client.call_async(req); rclpy.spin_until_future_complete(node,future,timeout_sec=10.)
        if not future.done() or future.result() is None:
            print('[NATIVE CHECK] parameter response unavailable',flush=True); return
        def decode(v):
            if v.type==ParameterType.PARAMETER_BOOL: return v.bool_value
            if v.type==ParameterType.PARAMETER_STRING: return v.string_value
            if v.type==ParameterType.PARAMETER_DOUBLE: return v.double_value
            if v.type==ParameterType.PARAMETER_STRING_ARRAY: return list(v.string_array_value)
            return None
        values={n:decode(v) for n,v in zip(names,future.result().values)}
        for n,v in values.items(): print(f'[NATIVE CHECK] {n}={v}',flush=True)
        def normalize(s): return ''.join(c for c in s.lower() if c.isalnum())
        plugins=values.get('launch_modules') or []
        slots=values.get('slots') or []
        slot_modules=[]
        if slots:
            req=GetParameters.Request(names=slots)
            f=client.call_async(req); rclpy.spin_until_future_complete(node,f,timeout_sec=10.)
            if f.done() and f.result() is not None:
                for slot,value in zip(slots,f.result().values):
                    entries=decode(value) or []
                    print(f'[NATIVE CHECK] {slot}={entries}',flush=True)
                    slot_modules.extend(entries)
        desired=all(any(normalize(m) in normalize(p) for p in plugins)
                    and slot_modules.count(m)==1 and values.get(f'{m}.enable_rtc') is False
                    for m in modules)
        lanes_ok=all(slot_modules.count(m)==1 and values.get(f'{m}.enable_rtc') is False for m in lane_changes)
        # Some Autoware versions use one plugin class with left/right instances.
        lane_plugin_ok=any('lanechange' in normalize(p) and 'avoidance' not in normalize(p) and 'externalrequest' not in normalize(p) for p in plugins)
        policies_ok=all(values.get(p) in ('auto',None) for p in policies) and values.get(policies[1])=='auto'
        safety=values.get('avoidance.safety_check.enable')
        print(f'[NATIVE CHECK] lane slots/RTC={lanes_ok} lane plugin={lane_plugin_ok} auto policies={policies_ok} safety={safety}',flush=True)
        people_ok=all(values.get(p) is False for p in people)
        print(f'[NATIVE CHECK] people are stopped for, not avoided={people_ok}',flush=True)
        planner_node='behavior_path_planner'
        planner_ns='/planning/scenario_planning/lane_driving/behavior_planning'
        try:
            for topic,types in node.get_subscriber_names_and_types_by_node(planner_node,planner_ns):
                if any(x in topic for x in ('object','map','route','odometry','kinematic')):
                    print(f'[NATIVE CHECK] planner input {topic}: {types}; publishers={node.count_publishers(topic)}',flush=True)
            for topic,types in node.get_topic_names_and_types():
                if ('avoidance' in topic and ('debug' in topic or 'candidate' in topic)) or ('planning_factors' in topic and 'obstacle' in topic):
                    print(f'[NATIVE CHECK] diagnostic topic {topic}: {types}',flush=True)
        except Exception as e: print('[NATIVE CHECK] graph inspection unavailable:',e,flush=True)
        install=os.environ.get('ASAN_STOCK_INSTALL',''); fix=os.environ.get('ASAN_FIX_INSTALL','')
        root=lambda m: fix if m=='static_obstacle_avoidance' else install
        packages={m:f'autoware_behavior_path_{m}_module' for m in modules}
        found={m:set() for m in modules}
        # Require all three libraries in the same process, not unrelated processes.
        complete=False
        for p in Path('/proc').glob('[0-9]*/maps'):
            try:
                paths={line.split(maxsplit=5)[-1] for line in p.read_text().splitlines() if '.so' in line}
                local={m:{path for path in paths if f'/lib{pkg}.so' in path} for m,pkg in packages.items()}
                for m in modules: found[m].update(local[m])
                if install and all(local[m] and all(path.startswith(f'{root(m)}/{packages[m]}/lib/') for path in local[m]) for m in modules): complete=True
            except (OSError,UnicodeError): pass
        for m in modules:
            for path in sorted(found[m]): print('[NATIVE CHECK] loaded:',path,flush=True)
        good=complete and all(found[m] and all(path.startswith(f'{root(m)}/{packages[m]}/lib/') for path in found[m]) for m in modules)
        if desired and good and lanes_ok and lane_plugin_ok and policies_ok and people_ok and safety is True: print('[NATIVE CHECK] PASS: native avoidance modules, lane change, auto policies and safety checks verified',flush=True)
        else: print('[NATIVE CHECK] NOT VERIFIED: check module parameters and library paths above',flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
