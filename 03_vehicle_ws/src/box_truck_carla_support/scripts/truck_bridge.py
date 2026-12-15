#!/usr/bin/env python3
"""Process-local adapter for the user's reported Autoware 1.9 CARLA bridge.

Original bridge files are not changed. Sensor parsing, publishing and stepping
are reused; this adapter supplies truck origin/FLU conversion and control math.
"""
import copy
import hashlib
import json
import math
from pathlib import Path
import random
import signal
import time

import carla
import numpy as np
from ament_index_python.packages import get_package_share_directory
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from autoware_carla_interface import carla_autoware as lifecycle
from autoware_carla_interface import carla_ros as bridge
from autoware_carla_interface.modules import sensor_kit_loader as loader_module
from autoware_carla_interface.modules.carla_data_provider import CarlaDataProvider
from autoware_carla_interface.modules.carla_wrapper import SensorWrapper
from autoware_carla_interface.modules.carla_utils import (
    carla_location_to_ros_point, carla_rotation_to_ros_quaternion,
    ros_pose_to_carla_transform,
)
from truck_math import sensor_in_actor, base_velocity, normalized_steering

SHARE = Path(get_package_share_directory('box_truck_carla_support'))
PROFILE = json.loads((SHARE / 'config/profile.json').read_text())
OFFSET = PROFILE['base_link_actor_offset_m']


def check_bridge_revision():
    root = Path(bridge.__file__).parent
    for name, expected in PROFILE['bridge_hashes'].items():
        content = (root / name).read_text().strip() + '\n'
        actual = hashlib.sha256(content.encode()).hexdigest()
        if actual != expected:
            raise RuntimeError(
                'Installed bridge changed since the supplied report: ' + name
                + '. Regenerate the report before using this adapter.'
            )


class TruckSensorKitLoader(loader_module.SensorKitLoader):
    def _carla_baselink_to_vehicle_center_transform(self, transform):
        # Our copied sensor kit is ROS FLU, rather than the old kit's Y-right YAML.
        return sensor_in_actor(transform, OFFSET)


class VelocityPublisher:
    """Keep original status publication; correct its base-point velocity/units."""
    def __init__(self, original, interface):
        self.original = original
        self.interface = interface

    def __getattr__(self, name):
        return getattr(self.original, name)

    def publish(self, message):
        actor = self.interface.ego_actor
        transform = actor.get_transform()
        linear = actor.get_velocity()
        angular = actor.get_angular_velocity()
        rotation = np.asarray(transform.get_matrix())[:3, :3]
        vx, vy, yaw_rate = base_velocity(
            [linear.x, linear.y, linear.z], [angular.x, angular.y, angular.z],
            rotation, OFFSET,
        )
        message.longitudinal_velocity = vx
        message.lateral_velocity = vy
        message.heading_rate = yaw_rate
        self.original.publish(message)



_original_create_cloud = bridge.create_cloud

def _truck_dense_cloud(header, fields, points):
    valid = (
        np.isfinite(points["x"])
        & np.isfinite(points["y"])
        & np.isfinite(points["z"])
    )
    message = _original_create_cloud(header, fields, points[valid])
    message.is_dense = True
    return message

bridge.create_cloud = _truck_dense_cloud

OriginalInterface = bridge.carla_ros2_interface


def _asan_soft_launch_throttle(bridge, requested, brake):
    """Limit rising throttle only after the truck has stopped."""
    from math import hypot

    truck = bridge.ego_actor
    if truck is None:
        bridge._asan_launch_state = None
        return requested

    try:
        velocity = truck.get_velocity()
        speed = hypot(velocity.x, velocity.y)
        now = truck.get_world().get_snapshot().timestamp.elapsed_seconds
    except RuntimeError:
        bridge._asan_launch_state = None
        return requested

    state = getattr(bridge, "_asan_launch_state", None)
    if state is None or state[0] != truck.id or now < state[1]:
        state = (truck.id, now, 0.0, False)
    _, before, previous, ramping = state

    if brake > 0.001 or requested <= 0.0:
        bridge._asan_launch_state = (truck.id, now, 0.0, False)
        return requested

    if not ramping and speed <= 0.25:
        ramping = True
        previous = 0.0
        before = now

    if ramping:
        dt = min(0.2, max(0.0, now - before))
        throttle = min(requested, previous + 0.16 * dt)
        # Keep smoothing past 6 km/h until the requested throttle is reached.
        ramping = speed < 6.0 / 3.6 or throttle < requested
    else:
        throttle = requested

    bridge._asan_launch_state = (truck.id, now, throttle, ramping)
    return throttle


class TruckInterface(OriginalInterface):
    def _initialize_instance_variables(self):
        super()._initialize_instance_variables()
        self.sensor_loader = TruckSensorKitLoader()
        self._last_command_time = None

    def _initialize_parameters(self):
        super()._initialize_parameters()
        self.ros2_node.declare_parameter('allow_actuation', False)
        self.allow_actuation = bool(self.ros2_node.get_parameter('allow_actuation').value)
        if self.param_values['vehicle_type'] != PROFILE['vehicle_id']:
            raise RuntimeError('This adapter is only for ' + PROFILE['vehicle_id'])

    def _initialize_subscriptions(self):
        super()._initialize_subscriptions()
        self.current_control = carla.VehicleControl(brake=1.0, hand_brake=True)

    def _initialize_status_publishers(self):
        super()._initialize_status_publishers()
        self.pub_vel_state = VelocityPublisher(self.pub_vel_state, self)

    def pose(self):
        if self.checkFrequency('gnss'):
            return
        config = self.sensor_registry.get_sensor('gnss')
        if not config or not config.publisher:
            return
        with self._state_lock:
            if self.ego_actor is None:
                return
            transform = self.ego_actor.get_transform()
        base_world = transform.transform(carla.Location(*OFFSET))
        message = PoseWithCovarianceStamped()
        message.header = self.get_msg_header(frame_id='map')
        message.pose.pose.position = carla_location_to_ros_point(base_world)
        message.pose.pose.orientation = carla_rotation_to_ros_quaternion(transform.rotation)
        message.pose.covariance = self._create_gnss_covariance_matrix()
        config.publisher.publish(message)
        self.sensor_registry.update_sensor_timestamp(config.sensor_id, self.timestamp)

    def initialpose_callback(self, data):
        pose = copy.deepcopy(data.pose.pose)
        base = ros_pose_to_carla_transform(pose)
        location = base.transform(carla.Location(*[-v for v in OFFSET]))
        location.z += 0.5  # Temporary lift; gravity settles the actor to the road.
        with self._state_lock:
            if self.ego_actor is None:
                return
            self.current_control = carla.VehicleControl(brake=1.0, hand_brake=True)
            self._last_command_time = None
            self.prev_timestamp = None
            self.prev_steer_output = 0.0
            self.ego_actor.set_transform(carla.Transform(location, base.rotation))

    def control_callback(self, message):
        if getattr(self, "_asan_h_active", False) or not self.allow_actuation:
            return
        command = message.actuation
        if not all(math.isfinite(float(v)) for v in
                   (command.accel_cmd, command.brake_cmd, command.steer_cmd)):
            self.logger.error('Non-finite actuation command: applying brake')
            with self._state_lock:
                self.current_control = carla.VehicleControl(brake=1.0)
            return
        with self._state_lock:
            if self.ego_actor is None or self.physics_control is None:
                return
            speed_kph = self.ego_actor.get_velocity().length() * 3.6
            curve = [(p.x, p.y) for p in self.physics_control.steering_curve]
            steering = normalized_steering(
                float(command.steer_cmd), speed_kph, curve,
                PROFILE['physical_max_steer_rad'], PROFILE['steering_limit_rad'],
            )
            out = carla.VehicleControl(
                throttle=_asan_soft_launch_throttle(self, float(np.clip(command.accel_cmd, 0.0, 0.4)), float(command.brake_cmd)),
                brake=float(np.clip(command.brake_cmd, 0.0, 1.0)),
                steer=self.first_order_steering(steering),
                hand_brake=False, reverse=False,
            )
            if out.brake > 0.05:
                out.throttle = 0.0
            self.current_control = out
            self._last_command_time = time.monotonic()

    def _asan_h_manual_control(self):
        import json
        from pathlib import Path

        path = Path.home() / ".cache/asan_h_manual/control.json"
        stop = carla.VehicleControl(brake=1.0, hand_brake=True)
        try:
            payload = path.read_text()
        except FileNotFoundError:
            if getattr(self, "_asan_h_active", False):
                with self._state_lock:
                    self.current_control = stop
                    self._last_command_time = None
                    self._asan_h_active = False
            return None
        except OSError:
            self._asan_h_active = True
            return stop

        self._asan_h_active = True
        try:
            stamp, throttle, brake, steer = map(float, json.loads(payload))
            if (0 <= time.monotonic() - stamp <= 0.5
                    and 0 <= throttle <= 0.35 and 0 <= brake <= 1
                    and -0.6 <= steer <= 0.6):
                return carla.VehicleControl(
                    throttle=throttle if brake == 0 else 0.0,
                    brake=brake, steer=steer,
                )
        except (TypeError, ValueError, OverflowError):
            pass
        return stop

    def run_step(self, input_data, timestamp):
        manual = self._asan_h_manual_control()
        if manual is not None:
            with self._state_lock:
                self.current_control = manual
        result = super().run_step(input_data, timestamp)
        if manual is not None:
            return manual
        if self._last_command_time is None or time.monotonic() - self._last_command_time > 2.0:
            with self._state_lock:
                self.current_control = carla.VehicleControl(brake=1.0, hand_brake=True)
                result = self.current_control
        return result


class TruckInitializer(lifecycle.InitializeInterface):
    def __init__(self):
        self._owns_ego = False
        self._original_settings = None
        super().__init__()

    def load_world(self):
        client = carla.Client(self.local_host, self.port)
        client.set_timeout(float(self.timeout))
        api, server = client.get_client_version(), client.get_server_version()
        if api != '0.9.16' or server not in {'0.9.16', '294096e', '294096e-dirty'}:
            raise RuntimeError(f'Unverified CARLA versions: client={api}, server={server}')
        world = client.get_world()
        if world.get_map().name.split('/')[-1] != self.carla_map:
            raise RuntimeError('Start the requested CARLA map first: ' + self.carla_map)
        self.world = world
        self._original_settings = world.get_settings()
        existing = list(world.get_actors().filter(PROFILE['vehicle_id']))
        if len(existing) > 1:
            raise RuntimeError('More than one project truck exists. Keep only one before launch.')
        matches = list(world.get_blueprint_library().filter(PROFILE['vehicle_id']))
        if not matches:
            raise RuntimeError('Custom truck blueprint not registered in this CARLA server.')
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = float(self.fixed_delta_seconds)
        world.apply_settings(settings)
        CarlaDataProvider.set_world(world)
        CarlaDataProvider.set_client(client)

        if existing:
            self.ego_actor = existing[0]
        else:
            bp = matches[0]
            if bp.has_attribute('role_name'):
                bp.set_attribute('role_name', self.agent_role_name)
            spawn, randomize = self._parse_spawn_point()
            points = world.get_map().get_spawn_points() if randomize else [spawn]
            points = list(points)
            if randomize:
                random.Random(0).shuffle(points)
            for point in points:
                point = carla.Transform(
                    carla.Location(point.location.x, point.location.y, point.location.z),
                    carla.Rotation(pitch=point.rotation.pitch, yaw=point.rotation.yaw,
                                   roll=point.rotation.roll),
                )
                point.location.z += 0.5
                self.ego_actor = world.try_spawn_actor(bp, point)
                if self.ego_actor is not None:
                    self._owns_ego = True
                    break
        if self.ego_actor is None:
            raise RuntimeError('No free spawn point for the truck')
        self.ego_actor.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
        world.tick()
        physics = self.ego_actor.get_physics_control()
        if len(physics.wheels) != 6:
            raise RuntimeError('Expected 6 physical wheels; check VehicleFactory Class')
        box = self.ego_actor.bounding_box
        size = np.array([box.extent.x, box.extent.y, box.extent.z]) * 2.0
        if np.max(np.abs(size - np.array(PROFILE['bbox_size_m']))) > 0.05:
            raise RuntimeError('Truck dimensions changed; regenerate sensor/vehicle profiles')
        inverse = self.ego_actor.get_transform().get_inverse_matrix()
        for actual, expected in zip(physics.wheels, PROFILE['expected_wheels']):
            if abs(actual.radius / 100.0 - expected['radius_m']) > 0.005:
                raise RuntimeError('Wheel radius changed; regenerate the geometry profile')
            if abs(actual.max_steer_angle - expected['max_steer_deg']) > 0.1:
                raise RuntimeError('Wheel steering limits changed; regenerate the profile')
            position = np.array([actual.position.x, actual.position.y, actual.position.z, 100.0]) / 100.0
            local = np.asarray(inverse) @ position
            if np.linalg.norm(local[:2] - np.array(expected['actor_local_xyz_m'][:2])) > 0.08:
                raise RuntimeError('Wheel layout changed; regenerate the geometry profile')
        CarlaDataProvider.register_actor(self.ego_actor, self.ego_actor.get_transform())
        self.interface.ego_actor = self.ego_actor
        self.interface.physics_control = physics
        self.sensor_wrapper = SensorWrapper(self.interface)
        self.sensor_wrapper.setup_sensors(self.ego_actor, False)
        self.interface.logger.info(
            f'Truck connected: actor={self.ego_actor.id}, wheels=6, '
            f'virtual wheelbase={PROFILE["wheel_base_m"]:.3f}m'
        )

    def _cleanup_ego_actor(self):
        if self.ego_actor is None:
            return
        try:
            if self.ego_actor.is_alive:
                self.ego_actor.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
                if self._owns_ego:
                    self.ego_actor.destroy()
        finally:
            self.ego_actor = None


def main():
    check_bridge_revision()
    lifecycle.carla_ros2_interface = TruckInterface
    runner = None
    try:
        runner = TruckInitializer()
        runner.load_world()

        def request_stop(signum, frame):
            if hasattr(runner, 'bridge_loop'):
                runner.bridge_loop.running = False
            else:
                raise KeyboardInterrupt

        signal.signal(signal.SIGINT, request_stop)
        signal.signal(signal.SIGTERM, request_stop)
        runner.run_bridge()
    except KeyboardInterrupt:
        pass
    finally:
        if runner is not None:
            try:
                runner._cleanup()
            finally:
                if runner.world is not None and runner._original_settings is not None:
                    runner.world.apply_settings(runner._original_settings)
        elif rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
