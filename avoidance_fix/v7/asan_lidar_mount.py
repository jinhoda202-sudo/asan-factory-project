"""Simulation-only private calibration; same package lookup for CARLA and robot TF."""
import math
import os
import shutil
from pathlib import Path
import yaml

KIT = 'box_truck_sensor_kit_description'
LINK = 'velodyne_top_base_link'

def private_mount(prefix):
    from ament_index_python.packages import get_package_share_directory
    source = Path(get_package_share_directory(KIT))
    dest = Path(prefix) / 'share' / KIT
    shutil.copytree(source, dest, symlinks=False)
    calibration = dest / 'config/sensor_kit_calibration.yaml'
    data = yaml.safe_load(calibration.read_text())
    pose = data['sensor_kit_base_link'][LINK]
    old = float(pose['z'])
    lift = float(os.environ.get('ASAN_LIDAR_LIFT_M', '0.30'))
    if not math.isfinite(old) or not 0 <= lift <= 0.5:
        raise ValueError('[LiDAR mount] invalid height/lift')
    pose['z'] = old + lift
    calibration.write_text(yaml.safe_dump(data, sort_keys=False))
    marker = Path(prefix) / 'share/ament_index/resource_index/packages' / KIT
    marker.parent.mkdir(parents=True, exist_ok=True)
    marker.touch()
    print(f'[LIDAR MOUNT] {LINK} z={old:.3f} -> {pose["z"]:.3f} m; private kit={dest}', flush=True)
    return pose['z']
