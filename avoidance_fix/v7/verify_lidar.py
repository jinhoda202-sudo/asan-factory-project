#!/usr/bin/env python3
"""Read-only CARLA sensor/TF and delivered point cloud checks."""
import json
import math
import os
import time
from pathlib import Path
import carla
import rclpy
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException
from sensor_msgs.msg import PointCloud2
from ament_index_python.packages import get_package_share_directory
import yaml

def main():
    rclpy.init(args=[])
    n=rclpy.create_node('asan_lidar_verification')
    b=Buffer(); listener=TransformListener(b,n)
    kit=Path(get_package_share_directory('box_truck_sensor_kit_description'))
    cal=yaml.safe_load((kit/'config/sensor_kit_calibration.yaml').read_text())
    z=float(cal['sensor_kit_base_link']['velodyne_top_base_link']['z'])
    base=yaml.safe_load((kit/'config/sensors_calibration.yaml').read_text())['base_link']['sensor_kit_base_link']
    # The recorded custom kit base is unrotated; refuse to assert a match otherwise.
    if any(abs(float(base[k]))>1e-5 for k in ('roll','pitch','yaw')):
        raise RuntimeError('unexpected kit base rotation')
    target=z+float(base['z'])
    support=Path(get_package_share_directory('box_truck_carla_support'))
    offset=json.loads((support/'config/profile.json').read_text())['base_link_actor_offset_m']
    expected_range=float(os.environ.get('ASAN_LIDAR_RANGE_M','150'))
    stats={'raw':[], 'filtered':[]}; subs=[]
    for key,t in [('raw','/sensing/lidar/top/pointcloud_before_sync'),('filtered','/sensing/lidar/concatenated/pointcloud')]:
        subs.append(n.create_subscription(PointCloud2,t,lambda m,k=key: stats[k].append((m.header.stamp.sec+m.header.stamp.nanosec/1e9,m.width*m.height)),qos_profile_sensor_data))
    client=carla.Client('127.0.0.1',2000);client.set_timeout(5.0)   # CARLA answers slowly while Autoware is starting
    deadline=time.monotonic()+330
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(n,timeout_sec=0.2)
            if min(map(len,stats.values()))<10:continue
            try:
                tf=b.lookup_transform('base_link','velodyne_top_base_link',Time())
                world=client.get_world()
                sensors=[a for a in world.get_actors().filter('sensor.lidar.ray_cast') if a.parent and a.parent.type_id=='vehicle.project.boxtruck']
                if len(sensors)!=1:continue
                sensor=sensors[0]; snap=world.get_snapshot(); parent=snap.find(sensor.parent.id); state=snap.find(sensor.id)
                if parent is None or state is None:continue
                inv=parent.get_transform().get_inverse_matrix(); p=state.get_transform().location
                actor_z=sum(inv[2][i]*v for i,v in enumerate((p.x,p.y,p.z,1.0)))
                tf_z=tf.transform.translation.z; attrs=sensor.attributes
                r=float(attrs.get('range','nan'))
                # CARLA API may report attributes as strings; compare only actual values.
                ok=abs(tf_z-target)<0.03 and abs(actor_z-offset[2]-target)<0.05 and abs(r-expected_range)<0.1
                print(f'[LIDAR CHECK] TF z={tf_z:.3f}m CARLA z(base)={actor_z-offset[2]:.3f}m expected={target:.3f}m range={r:g}m rays={attrs.get("points_per_second")} channels={attrs.get("channels")} result={"PASS" if ok else "NOT VERIFIED"}',flush=True)
                for key,rows in stats.items():
                    seq=rows[-10:]; dt=seq[-1][0]-seq[0][0]; hz=(len(seq)-1)/dt if dt>0 else 0
                    print(f'[LIDAR CHECK] {key}: {hz:.1f} Hz (sim time), mean points={sum(v for _,v in seq)/len(seq):.0f}',flush=True)
                return
            except (TransformException,RuntimeError,AttributeError,ValueError):continue
        print('[LIDAR CHECK] NOT VERIFIED: sensor/TF/cloud unavailable',flush=True)
    finally:
        n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
