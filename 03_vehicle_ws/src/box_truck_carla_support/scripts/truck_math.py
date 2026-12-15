"""Frame/control math for this measured CARLA truck (ROS FLU, CARLA FRU)."""
import math
import numpy as np


def sensor_in_actor(pose, offset):
    return {
        'x': float(pose['x']) + offset[0],
        'y': -float(pose['y']) + offset[1],
        'z': float(pose['z']) + offset[2],
        'roll': math.degrees(float(pose['roll'])),
        'pitch': -math.degrees(float(pose['pitch'])),
        'yaw': -math.degrees(float(pose['yaw'])),
    }


def base_velocity(linear_world, angular_world_degrees, rotation, offset):
    rotation = np.asarray(rotation, dtype=float)
    angular_world = np.radians(np.asarray(angular_world_degrees, dtype=float))
    point_world = rotation @ np.asarray(offset, dtype=float)
    v_world = np.asarray(linear_world, dtype=float) + np.cross(angular_world, point_world)
    v_local = rotation.T @ v_world
    omega_local = rotation.T @ angular_world
    return float(v_local[0]), float(-v_local[1]), float(-omega_local[2])


def normalized_steering(angle_rad, speed_kph, curve, physical_limit_rad, operating_limit_rad):
    if not math.isfinite(angle_rad):
        raise ValueError('Non-finite steering command')
    angle = float(np.clip(angle_rad, -operating_limit_rad, operating_limit_rad))
    points = sorted((float(p[0]), float(p[1])) for p in curve)
    ratio = float(np.interp(abs(speed_kph), *zip(*points))) if points else 1.0
    available = physical_limit_rad * max(ratio, 0.01)
    return float(np.clip(-angle / available, -1.0, 1.0))
