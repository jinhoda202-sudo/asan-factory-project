#!/usr/bin/env python3
"""Read-only parked integration check. Does not tick, teleport or drive CARLA."""
import json
import math
import time
from pathlib import Path

import carla
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from autoware_vehicle_msgs.msg import SteeringReport, VelocityReport
from geometry_msgs.msg import PoseWithCovarianceStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, PointCloud2, CameraInfo, Image
from tf2_ros import Buffer, TransformListener


class Check(Node):
    def __init__(self):
        super().__init__('box_truck_runtime_check')
        self.counts, self.latest, self.clock_stamps = {}, {}, []
        self.subscriptions_ = []
        specs = [
            ('clock', Clock, '/clock'),
            ('pose', PoseWithCovarianceStamped, '/sensing/gnss/pose_with_covariance'),
            ('velocity', VelocityReport, '/vehicle/status/velocity_status'),
            ('steering', SteeringReport, '/vehicle/status/steering_status'),
            ('imu', Imu, '/sensing/imu/tamagawa/imu_raw'),
            ('lidar', PointCloud2, '/sensing/lidar/top/pointcloud_before_sync'),
            ('camera_info', CameraInfo, '/sensing/camera/CAM_FRONT/camera_info'),
            ('camera_image', Image, '/sensing/camera/CAM_FRONT/image_raw'),
        ]
        for key, type_, topic in specs:
            self.counts[key] = 0
            self.subscriptions_.append(self.create_subscription(
                type_, topic, lambda msg, key=key: self.received(key, msg), qos_profile_sensor_data))
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def received(self, key, message):
        self.counts[key] += 1
        self.latest[key] = message
        if key == 'clock':
            self.clock_stamps.append(message.clock.sec + message.clock.nanosec * 1e-9)


def main():
    profile = json.loads((Path(get_package_share_directory('box_truck_carla_support')) / 'config/profile.json').read_text())
    rclpy.init()
    node = Check()
    report = {'received_messages': node.counts, 'errors': [], 'scope': 'parked sensor/status/TF check only'}
    try:
        print('정지 상태에서 최대 30초 동안 센서·상태·TF를 확인합니다.', flush=True)
        deadline = time.monotonic() + 30.
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            if all(n >= 2 for n in node.counts.values()) and len(node.clock_stamps) >= 20:
                break
        report['received_messages'] = dict(node.counts)
        for key, count in node.counts.items():
            if count == 0:
                report['errors'].append('No messages: ' + key)
        if len(node.clock_stamps) < 2 or node.clock_stamps[-1] <= node.clock_stamps[0]:
            report['errors'].append('Simulation clock is not advancing')
        for key, expected in [('pose','map'), ('imu','tamagawa/imu_link'), ('lidar','velodyne_top'),
                              ('camera_info','CAM_FRONT/camera_optical_link')]:
            message = node.latest.get(key)
            if message and message.header.frame_id != expected:
                report['errors'].append(f'{key} frame: {message.header.frame_id}, expected {expected}')
        cloud = node.latest.get('lidar')
        if cloud and (not cloud.data or cloud.width * cloud.height == 0):
            report['errors'].append('LiDAR point cloud is empty')
        vel = node.latest.get('velocity')
        if vel:
            report['velocity_mps'] = [vel.longitudinal_velocity, vel.lateral_velocity]
            report['yaw_rate_radps'] = vel.heading_rate
            if not all(math.isfinite(v) for v in [*report['velocity_mps'], vel.heading_rate]):
                report['errors'].append('Non-finite vehicle state')
        for frame in ['velodyne_top', 'CAM_FRONT/camera_optical_link', 'tamagawa/imu_link', 'gnss_link']:
            if not node.buffer.can_transform('base_link', frame, rclpy.time.Time()):
                report['errors'].append('Missing TF base_link -> ' + frame)
        client = carla.Client('localhost', 2000)
        client.set_timeout(10.)
        api, server = client.get_client_version(), client.get_server_version()
        report['versions'] = {'api': api, 'server': server}
        if api != '0.9.16' or server not in {'0.9.16', '294096e', '294096e-dirty'}:
            raise RuntimeError('Unverified CARLA version pair')
        world = client.get_world()
        world.wait_for_tick(10.0)
        trucks = list(world.get_actors().filter(profile['vehicle_id']))
        report['truck_count'] = len(trucks)
        if len(trucks) != 1:
            report['errors'].append('Expected exactly one project truck')
        else:
            truck = trucks[0]
            report['wheel_count'] = len(truck.get_physics_control().wheels)
            if report['wheel_count'] != 6:
                report['errors'].append('Expected 6 physical wheels')
            report['attached_sensor_count'] = sum(
                1 for a in world.get_actors().filter('sensor.*')
                if a.parent is not None and a.parent.id == truck.id)
    except Exception as error:
        report['errors'].append(str(error))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    report['result'] = 'PASS_PARKED_CHECK' if not report['errors'] else 'NEEDS_CHECK'
    target = Path.home() / 'truck_autoware_runtime_check.txt'
    text = json.dumps(report, indent=2, ensure_ascii=False)
    target.write_text(text + '\n')
    print(text)
    print('결과 파일:', target)
    print('이 검사는 Autoware 자율주행·제동 성능 검증을 포함하지 않습니다.')
    raise SystemExit(0 if not report['errors'] else 1)


if __name__ == '__main__':
    main()
