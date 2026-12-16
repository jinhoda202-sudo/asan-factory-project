#!/usr/bin/env python3
"""Start Asan CARLA with native RViz and LiDAR obstacle perception."""
import argparse
import importlib.util
import inspect
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

MODE_TOPIC = "/api/operation_mode/state"
OBJECTS_TOPIC = "/perception/object_recognition/objects"
LIDAR_OBJECTS = "/simulation/asan_hybrid/lidar/objects"
LIDAR_CLUSTERS = "/perception/object_recognition/detection/clustering/objects"
# The planner only receives what the LiDAR pipeline recognised. No CARLA actor
# position, size or class is read for obstacles anywhere in this program.

def running_script(filename):
    for file in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            args = file.read_bytes().split(b"\x00")
        except OSError:
            continue
        if args and b"python" in os.path.basename(args[0]) and any(
            os.path.basename(arg) == os.fsencode(filename) for arg in args[1:]
        ):
            return True
    return False


def set_camera(carla, spectator, truck):
    pose = truck.get_transform()
    forward = pose.get_forward_vector()
    spectator.set_transform(carla.Transform(
        carla.Location(x=pose.location.x-12.0*forward.x,
                       y=pose.location.y-12.0*forward.y,
                       z=pose.location.z+5.0),
        carla.Rotation(pitch=-18.0, yaw=pose.rotation.yaw),
    ))


def get_world(carla):
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(2.0)
    world = client.get_world()
    if world.get_map().name.rsplit("/", 1)[-1] != "AsanFactory02":
        raise RuntimeError("CARLA에서 AsanFactory02 맵을 연 뒤 다시 실행해 줘.")
    return world


def camera_worker():
    import carla

    world = get_world(carla)
    spectator = world.get_spectator()
    truck = None
    while True:
        if truck is None or not truck.is_alive:
            trucks = list(world.get_actors().filter("vehicle.project.boxtruck"))
            if len(trucks) != 1:
                time.sleep(0.25)
                continue
            truck, = trucks
            print(f"[카메라] 박스트럭 {truck.id}번 후방 추적 시작", flush=True)
        set_camera(carla, spectator, truck)
        time.sleep(0.05)


def wait_for_mode(timeout, reject_existing):
    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions

    context = Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    monitor = rclpy.create_node("asan_integrated_startup", context=context)
    try:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if monitor.count_publishers(MODE_TOPIC):
                if reject_existing:
                    raise RuntimeError("기존 Autoware를 Ctrl+C로 종료하고 다시 실행해 줘.")
                return
            time.sleep(0.1)
        if not reject_existing:
            raise RuntimeError("Autoware 상태 토픽을 기다리다 시간 초과했어.")
    finally:
        monitor.destroy_node()
        rclpy.shutdown(context=context)


def prepare_native_perception(aw, folder, sim, native_range):
    """Keep native LiDAR prediction and isolate its output; omit independent dummy prediction."""
    import re
    from pathlib import Path
    from xml.etree import ElementTree as ET
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

    def package(name):
        return Path(get_package_share_directory(name))

    def xml(path):
        return ET.fromstring(path.read_text().replace("$(dirname)", str(path.parent)))

    def write(root, path):
        ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
        return str(path)

    def find_include(tree, names):
        found = [node for node in tree.iter("include")
                 if Path(node.get("file", "")).name in names]
        if len(found) != 1:
            raise RuntimeError(f"[기본 더미] launch include를 하나로 확인하지 못했어: {names}")
        return found[0]

    def included_file(node):
        value = node.get("file")
        value = re.sub(r"\$\(find-pkg-share\s+([\w]+)\)",
                       lambda match: str(package(match[1])), value)
        return Path(value)

    def object_groups(tree):
        groups = []
        for parent in tree.iter():
            for group in parent.findall("group"):
                ns = group.find("push-ros-namespace")
                if ns is not None and ns.get("namespace") == "object_recognition":
                    groups.append((parent, group))
        return groups

    def declared(tree):
        return {node.get("name") for node in tree.findall("arg")}

    def include(parent, path, arguments):
        node = ET.SubElement(parent, "include", file=str(path))
        for name, value in arguments.items():
            ET.SubElement(node, "arg", name=name, value=value)

    e2e_root = xml(sim)
    main_include = find_include(e2e_root, {"autoware.launch.xml"})
    main_root = xml(included_file(main_include))
    perception_include = find_include(
        main_root, {"component_perception.launch.xml", "tier4_perception_component.launch.xml"}
    )
    component = xml(included_file(perception_include))
    perception = component
    wrapped_include = None
    if not object_groups(component):
        wrapped_include = find_include(component, {"perception.launch.xml"})
        perception = xml(included_file(wrapped_include))

    groups = object_groups(perception)
    if not groups or len({id(parent) for parent, _ in groups}) != 1:
        raise RuntimeError("[기본 더미] LiDAR 객체 인식 그룹을 구분하지 못했어.")
    canonical = "/perception/object_recognition/objects"
    lidar_objects = "/simulation/asan_hybrid/lidar/objects"
    private_launches = {}

    def redirect_lidar_output(branch):
        changes = 0
        for entry in branch.iter():
            for attr in ("value", "default", "to"):
                if entry.get(attr) == canonical:
                    entry.set(attr, lidar_objects)
                    changes += 1
        for entry in branch.iter("include"):
            name = Path(entry.get("file", "")).name
            if not (name.startswith("object_recognition") or name in (
                "prediction.launch.xml",
            )):
                continue
            file = included_file(entry)
            if file not in private_launches:
                child = xml(file)
                child_changes = redirect_lidar_output(child)
                output = file
                if child_changes:
                    output = write(child, folder / f"asan_lidar_{len(private_launches)}_{file.name}")
                private_launches[file] = (str(output), child_changes)
            destination, count = private_launches[file]
            if count:
                entry.set("file", destination)
            changes += count
        return changes

    if not all(redirect_lidar_output(group) for _, group in groups):
        raise RuntimeError("[통합 인식] 실센서 객체 출력의 분리 위치를 확인하지 못했어.")

    if wrapped_include is not None:
        wrapped_include.set("file", write(perception, folder / "asan_perception.launch.xml"))
    perception_include.set("file", write(component, folder / "asan_perception_component.launch.xml"))
    main_include.set("file", write(main_root, folder / "asan_autoware.launch.xml"))
    write(e2e_root, sim)
    print("[ASAN_SYNC] LiDAR 분리 완료 · 별도 더미 추적/예측 미실행", flush=True)


def patch_launch(text, commands, native_range):
    setup = "    def setup(context):"
    action_anchor = '        watchdog_cmd = [sys.executable, str(Path(__file__).resolve()), "--watchdog"]'
    if text.count(setup) != 1 or text.count(action_anchor) != 1:
        raise ValueError("현재 아산 런처에서 기능 등록 위치를 확인하지 못했어.")
    actions = "".join(
        f"        actions.append(ExecuteProcess(cmd={command!r}, name={name!r}, output='screen'))\n"
        for name, command in commands
    )
    text = text.replace(action_anchor, actions + action_anchor, 1)
    if native_range is not None:
        # Keep the helper in the generated launch file. The dummy executable
        # and motion behavior are supplied by the installed Autoware package.
        text = text.replace("def generate_launch_description():",
                            inspect.getsource(prepare_native_perception) +
                            "\n\ndef generate_launch_description():", 1)
        prepare = '                     "diagnostic_graph_aggregator_graph_path", graph)'
        if text.count(prepare) != 1:
            raise ValueError("Autoware 시뮬레이터 설정 위치를 확인하지 못했어.")
        text = text.replace(
            prepare, prepare + f"\n        prepare_native_perception(aw, folder, sim, {native_range!r})", 1
        )
    return text


def patch_lidar_density(text, points_per_second):
    original = "        count = max(original_density, min(1_300_000, round(original_density * 1.35)))"
    if text.count(original) != 1:
        raise ValueError("기존 LiDAR 튜닝 런처에서 점밀도 설정 위치를 확인하지 못했어.")
    value = "original_density" if points_per_second is None else str(points_per_second)
    return text.replace(original, f"        count = {value}", 1)


def lidar_only_worker():
    """LiDAR objects -> steady standing vehicles -> planner. No CARLA connection at all."""
    from copy import deepcopy
    import uuid
    import rclpy
    from autoware_perception_msgs.msg import DetectedObjects, ObjectClassification, PredictedObject, PredictedObjects, PredictedPath
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    import numpy as np
    from autoware_planning_msgs.msg import Trajectory
    from geometry_msgs.msg import Pose
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from asan_lidar_people import PeopleFinder
    from asan_lidar_stabilizer import Seen, Stabilizer

    def heading(q):
        return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    class LidarOnly(Node):
        def __init__(self):
            super().__init__('asan_hybrid_perception',parameter_overrides=[Parameter('use_sim_time',value=True)])
            self.received=0; self.raw=self.sent=self.held=0; self.last=0.0
            self.ego=None; self.clusters=[]; self.stabilizer=Stabilizer()
            self.output=self.create_publisher(PredictedObjects,OBJECTS_TOPIC,10)
            self.create_subscription(PredictedObjects,LIDAR_OBJECTS,self.forward,qos_profile_sensor_data)
            self.create_subscription(DetectedObjects,LIDAR_CLUSTERS,self.on_clusters,qos_profile_sensor_data)
            self.create_subscription(Odometry,'/localization/kinematic_state',self.on_ego,qos_profile_sensor_data)
            self.people=PeopleFinder(); self.walkers=[]; self.walkers_at=0.0; self.path=None; self.poses=[]; self.vehicles=[]; self.walked=set()
            if os.environ.get('ASAN_LIDAR_PEOPLE')=='1':     # off by default: replayed on recordings only, not driven yet
                self.create_subscription(PointCloud2,'/perception/obstacle_segmentation/pointcloud',self.on_points,
                                         QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
                self.create_subscription(Trajectory,'/planning/trajectory',self.on_path,1)
            self.create_timer(5.0,self.report)
        def on_ego(self,msg):
            p=msg.pose.pose; self.ego=(p.position.x,p.position.y,heading(p.orientation))
            self.poses=self.poses[-199:]+[(msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,*self.ego,p.position.z)]
        def on_path(self,msg):
            if len(msg.points)>1: self.path=np.array([(q.pose.position.x,q.pose.position.y) for q in msg.points[::4]],dtype=float)
        def on_points(self,msg):
            if not self.poses or self.path is None or len(self.path)<2: return
            now=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            _,x,y,yaw,z=min(self.poses,key=lambda e:abs(e[0]-now))       # where the truck was when the points were taken
            a=point_cloud2.read_points(msg,field_names=('x','y','z'),skip_nans=True)
            px,py,pz=(np.asarray(a[k],dtype=float) for k in 'xyz')
            if msg.header.frame_id=='map': points=np.stack([px,py,pz-z],1)
            else:
                c,s=math.cos(yaw),math.sin(yaw); points=np.stack([x+px*c-py*s,y+px*s+py*c,pz],1)
            found=self.people.step(now,points,(x,y,yaw),self.path,self.vehicles)
            self.walkers=[(w.id,*w.at(now),w.vx,w.vy,z) for w in found]; self.walkers_at=now
            for w in found:
                if w.id in self.walked: continue
                self.walked.add(w.id); d=math.hypot(w.at(now)[0]-x,w.at(now)[1]-y)
                self.get_logger().info(f'[ASAN_PEOPLE] walking person seen by LiDAR, {d:.0f} m away, {math.hypot(w.vx,w.vy):.1f} m/s')
        def walker(self,w,now):
            """A person found by movement, as the planner expects it: heading = walking direction."""
            i,x,y,vx,vy,z=w; v=math.hypot(vx,vy); yaw=math.atan2(vy,vx); dt=min(max(now-self.walkers_at,0.0),0.5)
            o=PredictedObject(); o.object_id.uuid=list(uuid.uuid5(uuid.NAMESPACE_OID,f'asan-person-{i}').bytes); o.existence_probability=0.9
            label=ObjectClassification(); label.label=ObjectClassification.PEDESTRIAN; label.probability=1.0; o.classification=[label]
            o.shape.type=o.shape.BOUNDING_BOX; o.shape.dimensions.x=o.shape.dimensions.y=0.6; o.shape.dimensions.z=1.7
            def pose(t):
                q=Pose(); q.position.x,q.position.y,q.position.z=x+vx*t,y+vy*t,z+0.85
                q.orientation.z,q.orientation.w=math.sin(yaw/2),math.cos(yaw/2); return q
            k=o.kinematics; k.initial_pose_with_covariance.pose=pose(dt); k.initial_twist_with_covariance.twist.linear.x=v
            path=PredictedPath(); path.confidence=1.0; path.time_step.nanosec=500000000
            path.path=[pose(dt+0.5*j) for j in range(21)]; k.predicted_paths=[path]
            return o
        def on_clusters(self,msg):
            if self.ego is None: return
            x,y,yaw=self.ego if msg.header.frame_id!='map' else (0.0,0.0,0.0)
            c,s=math.cos(yaw),math.sin(yaw); out=[]
            for o in msg.objects:
                q=o.kinematics.pose_with_covariance.pose.position
                out.append((x+q.x*c-q.y*s,y+q.x*s+q.y*c))
            self.clusters=out
        def seen(self,o,now):
            k=o.kinematics; p=k.initial_pose_with_covariance.pose; v=k.initial_twist_with_covariance.twist.linear
            d=o.shape.dimensions; c=max(o.classification,key=lambda z:z.probability).label if o.classification else 0
            if o.shape.type!=o.shape.BOUNDING_BOX: c=0      # only real boxes are smoothed
            return Seen(now,p.position.x,p.position.y,heading(p.orientation),d.x,d.y,d.z,p.position.z,c,math.hypot(v.x,v.y),o.existence_probability,o)
        def standing(self,track,e):
            o=deepcopy(track.source); k=o.kinematics; p=k.initial_pose_with_covariance.pose
            if getattr(track,'sent_identity',None)!=track.identity:
                track.sent_identity=track.identity; track.object_id=deepcopy(o.object_id)
                track.object_id.uuid=list(uuid.uuid4().bytes)
            o.object_id=track.object_id; o.existence_probability=float(max(e.p,0.5))
            label=ObjectClassification(); label.label=e.label; label.probability=1.0; o.classification=[label]
            p.position.x,p.position.y,p.position.z=e.x,e.y,e.z
            p.orientation.x=p.orientation.y=0.0; p.orientation.z,p.orientation.w=math.sin(e.yaw/2),math.cos(e.yaw/2)
            o.shape.dimensions.x,o.shape.dimensions.y,o.shape.dimensions.z=e.l,e.w,e.h
            for vec in (k.initial_twist_with_covariance.twist,k.initial_acceleration_with_covariance.accel):
                vec.linear.x=vec.linear.y=vec.linear.z=0.0; vec.angular.x=vec.angular.y=vec.angular.z=0.0
            path=PredictedPath(); path.confidence=1.0; path.time_step.nanosec=500000000
            path.path=[deepcopy(p) for _ in range(21)]; k.predicted_paths=[path]
            return o
        def forward(self,msg):
            self.received+=1; self.last=time.monotonic(); self.raw=len(msg.objects)
            if msg.header.frame_id!='map': self.output.publish(msg); return
            now=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
            through,kept=self.stabilizer.step(now,[self.seen(o,now) for o in msg.objects],self.clusters,self.ego)
            out=PredictedObjects(); out.header=msg.header
            out.objects=[d.source for d in through]+[self.standing(t,e) for t,e in kept]
            self.vehicles=[(e.x,e.y,e.yaw,e.l,e.w) for _,e in kept]
            if now-self.walkers_at<0.8:
                for w in self.walkers:          # replaces the stock box of the same person, if there is one
                    out.objects=[o for o in out.objects if not (max(o.classification,key=lambda z:z.probability).label if o.classification else 0) in (0,7)
                                 or math.hypot(o.kinematics.initial_pose_with_covariance.pose.position.x-w[1],o.kinematics.initial_pose_with_covariance.pose.position.y-w[2])>1.2]
                    out.objects.append(self.walker(w,now))
            self.held=sum(now-t.last>0.05 for t,_ in kept); self.sent=len(out.objects); self.output.publish(out)
        def report(self):
            if self.count_publishers(OBJECTS_TOPIC)>1:
                self.get_logger().error('[ASAN_SYNC] final topic has another publisher; stop duplicate output')
            if time.monotonic()-self.last>2.0:
                self.get_logger().warning('[ASAN_SYNC] LiDAR only | no LiDAR objects message for over 2 s')
            else:
                self.get_logger().info(f'[ASAN_SYNC] LiDAR only | CARLA dummy=off LiDAR={self.raw} final={self.sent} bridged={self.held} walking={len(self.walkers)} messages={self.received}')

    rclpy.init(args=[]);node=LidarOnly()
    try:rclpy.spin(node)
    except ExternalShutdownException:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


def start_autoware(args):
    import carla

    downloads = Path(subprocess.check_output(["xdg-user-dir", "DOWNLOAD"], text=True).strip())
    booster = Path.home() / "box_truck_autoware_ws/auto_boost_boxtruck.py"
    for file in (booster,):
        if not file.is_file():
            raise FileNotFoundError(file)
    carla_bridge = Path(__file__).resolve().parent / "asan_rviz_dummy_bridge_dynamic.py"
    if not carla_bridge.is_file():
        raise FileNotFoundError(f"통합 더미 브리지 파일을 찾지 못했어. {carla_bridge}")
    if running_script(carla_bridge.name) or running_script("asan_rviz_dummy_bridge.py"):
        raise RuntimeError("따로 켜둔 RViz 더미 브리지를 Ctrl+C로 종료하고 다시 실행해 줘.")
    get_world(carla)
    wait_for_mode(2.0, reject_existing=True)

    worker = [sys.executable, "-u", str(Path(__file__).resolve()), "--_ros-sourced", "--_worker"]
    commands = (
        ("asan_boxtruck_booster", [*worker, "booster", "--start-timeout", str(args.start_timeout)]),
        ("asan_boxtruck_camera", [*worker, "camera"]),
        ("asan_rviz_carla_dummy_bridge", [sys.executable, "-u", str(carla_bridge)]),
        ("asan_hybrid_perception", [*worker, "fusion",
           "--near-lidar-m", str(args.near_lidar_m), "--native-range-m", str(args.native_range_m)]),
    )
    from asan_native_all_avoidance import launch_native
    return launch_native(commands, args.native_range_m, args.lidar_points_per_second,
                         patch_launch, patch_lidar_density)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--near-lidar-m", type=float, default=30.0)
    parser.add_argument("--native-range-m", type=float, default=250.0)
    # LiDAR only needs a realistic 64-channel density (2048 columns x 20 Hz);
    # at 650k a car 45 m ahead got 4 points and a person 25 m ahead got 4.
    parser.add_argument("--lidar-points-per-second", type=int,
                        default=int(os.environ.get("ASAN_LIDAR_POINTS", "2600000")),
                        choices=(300000, 405000, 500000, 650000, 1300000, 2000000, 2600000),
                        help="Override the sensor's original LiDAR density for comparison.")
    parser.add_argument("--start-timeout", type=float, default=600.0,
                        help="Seconds the booster waits for the Autoware state topic.")
    parser.add_argument("--_ros-sourced", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--_worker", choices=("booster", "camera", "fusion"), help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not 0 < args.near_lidar_m < args.native_range_m <= 300:
        raise ValueError("LiDAR 우선 거리는 0m보다 크고 기본 더미 범위보다 작아야 해. 최대 범위는 300m야.")
    if not math.isfinite(args.start_timeout) or args.start_timeout <= 0.0:
        raise ValueError("시작 대기 시간은 0보다 큰 숫자여야 해.")
    if not args._ros_sourced:
        script = str(Path(__file__).resolve())
        shell = ('source /opt/ros/humble/setup.bash && '
                 'source "$HOME/autoware/install/local_setup.bash" && '
                 'source "$HOME/box_truck_autoware_ws/install/local_setup.bash" && '
                 'exec "$@"')
        os.execv("/bin/bash", ["bash", "-c", shell, "asan_autoware",
                              sys.executable, "-u", script, "--_ros-sourced", *sys.argv[1:]])
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    if args._worker == "camera":
        camera_worker()
    elif args._worker == "fusion":
        lidar_only_worker()
    elif args._worker == "booster":
        wait_for_mode(args.start_timeout, reject_existing=False)
        booster = str(Path.home() / "box_truck_autoware_ws/auto_boost_boxtruck.py")
        os.execv(sys.executable, [sys.executable, "-u", booster])
    else:
        return start_autoware(args)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (ImportError, OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        sys.exit(f"[아산 실행 중단] {error}")
