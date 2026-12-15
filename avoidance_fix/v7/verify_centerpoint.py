#!/usr/bin/env python3
"""Read-only startup check of actual CenterPoint parameters and debug topics."""
import time
import rclpy
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.msg import ParameterType


def main():
    rclpy.init(args=[])
    n = rclpy.create_node('asan_centerpoint_verification')
    classes = {'CAR': 0.25, 'TRUCK': 0.20, 'BUS': 0.20}
    prefix = 'model_params.detection_score_thresholds.'
    names = [prefix + 'min_confidence_scores.' + c for c in classes]
    names += [prefix + 'distance_bin_upper_limits', 'encoder_engine_path', 'model_params.point_cloud_range']
    try:
        deadline = time.monotonic() + 150
        verified = set()
        while rclpy.ok() and time.monotonic() < deadline:
            services = [s for s, types in n.get_service_names_and_types()
                        if s.endswith('/get_parameters') and 'centerpoint' in s.lower()
                        and not s.startswith('/asan_centerpoint_verification/')
                        and 'rcl_interfaces/srv/GetParameters' in types and s not in verified]
            for name in services:
                client = n.create_client(GetParameters, name)
                try:
                    if not client.wait_for_service(timeout_sec=1.):
                        continue
                    req = GetParameters.Request(names=names)
                    f = client.call_async(req)
                    rclpy.spin_until_future_complete(n, f, timeout_sec=5.)
                    if not f.done() or f.result() is None:
                        continue
                    vals = f.result().values
                    if len(vals) != len(names):  # parameters not declared yet
                        continue
                    good = True
                    for cls, value in zip(classes, vals):
                        scores = list(value.double_array_value) if value.type == ParameterType.PARAMETER_DOUBLE_ARRAY else []
                        ok = bool(scores) and all(0 <= x <= classes[cls]+1e-8 for x in scores)
                        good &= ok
                        print(f'[CENTERPOINT CHECK] {name} {cls}={scores} {"OK" if ok else "NOT VERIFIED"}', flush=True)
                    print('[CENTERPOINT CHECK] bins=', list(vals[3].double_array_value), 'engine=', vals[4].string_value, 'range=',list(vals[5].double_array_value), flush=True)
                    if good:
                        print('[CENTERPOINT CHECK] PASS: requested live parameters verified', flush=True)
                        for topic, types in n.get_topic_names_and_types():
                            if 'centerpoint' in topic.lower() and ('debug' in topic.lower() or 'objects' in topic.lower()):
                                print('[CENTERPOINT CHECK] topic:', topic, types, flush=True)
                        return
                    verified.add(name)
                finally:
                    n.destroy_client(client)
            rclpy.spin_once(n, timeout_sec=0.5)
        print('[CENTERPOINT CHECK] NOT VERIFIED: no matching live CenterPoint parameter response; check selected model and launch path', flush=True)
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__':
    main()
