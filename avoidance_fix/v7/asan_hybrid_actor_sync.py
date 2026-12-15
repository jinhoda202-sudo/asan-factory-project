#!/usr/bin/env python3
"""Start Asan CARLA with native RViz and LiDAR obstacle perception."""
import argparse
from copy import deepcopy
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
NATIVE_OBJECTS = "/simulation/asan_hybrid/native/objects"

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


def object_position(obj):
    return obj.kinematics.initial_pose_with_covariance.pose.position


def distance(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)


def label(obj):
    return max(obj.classification, key=lambda value: value.probability).label if obj.classification else 0


# Only RViz-spawned CARLA actors use simulator ground truth; ordinary traffic
# and all unmatched real LiDAR objects are left untouched.
def heading(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def _contained_duplicate(lidar, actor):
    # Require compatible classes and the entire reported footprint to be
    # inside the same actor's measured bounding box (small sensor tolerance).
    ll, al = label(lidar), label(actor)
    if ll and ll != al and not (ll in (1,2,3,4) and al in (1,2,3,4)):
        return False
    if lidar.shape.type != lidar.shape.BOUNDING_BOX:
        return False
    lp = lidar.kinematics.initial_pose_with_covariance.pose
    ap = actor.kinematics.initial_pose_with_covariance.pose
    ld, ad = lidar.shape.dimensions, actor.shape.dimensions
    if min(ld.x,ld.y,ad.x,ad.y) <= 0:
        return False
    if abs(lp.position.z-ap.position.z) > max(1.0, ad.z):
        return False
    ly, ay = heading(lp.orientation), heading(ap.orientation)
    for u in (-ld.x/2,ld.x/2):
        for v in (-ld.y/2,ld.y/2):
            x=lp.position.x+u*math.cos(ly)-v*math.sin(ly)-ap.position.x
            y=lp.position.y+u*math.sin(ly)+v*math.cos(ly)-ap.position.y
            if abs(x*math.cos(ay)+y*math.sin(ay)) > ad.x/2+0.35:
                return False
            if abs(-x*math.sin(ay)+y*math.cos(ay)) > ad.y/2+0.35:
                return False
    return True


def duplicate_of(lidar, actor):
    if _contained_duplicate(lidar, actor):
        return True
    # Simulator-only: CenterPoint can shift/resize the same large vehicle box.
    # Use a strict overlap gate; never remove pedestrians, unknowns, or nearby
    # separate obstacles on the basis of this relaxed test.
    if label(lidar) not in (1,2,3,4) or label(actor) not in (1,2,3,4):
        return False
    if lidar.shape.type != lidar.shape.BOUNDING_BOX or actor.shape.type != actor.shape.BOUNDING_BOX:
        return False
    lp=lidar.kinematics.initial_pose_with_covariance.pose
    ap=actor.kinematics.initial_pose_with_covariance.pose
    ld,ad=lidar.shape.dimensions,actor.shape.dimensions
    if not all(math.isfinite(v) and v>0 for v in (ld.x,ld.y,ld.z,ad.x,ad.y,ad.z)):
        return False
    if abs(lp.position.z-ap.position.z)>1.0:
        return False
    ay=heading(ap.orientation); ly=heading(lp.orientation)
    dx=lp.position.x-ap.position.x; dy=lp.position.y-ap.position.y
    if abs(dx*math.cos(ay)+dy*math.sin(ay))>1.0 or abs(-dx*math.sin(ay)+dy*math.cos(ay))>0.5:
        return False
    if abs(math.sin(ly-ay))>0.35:
        return False
    try:
        from shapely.geometry import Polygon
        def poly(p,d,yaw):
            return Polygon([(p.position.x+u*math.cos(yaw)-v*math.sin(yaw),
                             p.position.y+u*math.sin(yaw)+v*math.cos(yaw))
                            for u,v in ((-d.x/2,-d.y/2),(d.x/2,-d.y/2),(d.x/2,d.y/2),(-d.x/2,d.y/2))])
        a,b=poly(lp,ld,ly),poly(ap,ad,ay)
        return a.intersection(b).area / a.union(b).area >= 0.65
    except (ImportError, ValueError, ArithmeticError):
        return False


def fuse_actor_objects(lidar, actors):
    # One stable object per CARLA actor. Ambiguous LiDAR observations remain
    # present rather than suppressing a potentially separate obstacle.
    result = []
    for obj in lidar:
        matches = [a for a in actors if duplicate_of(obj,a)]
        if len(matches) != 1:
            result.append(obj)
    result.extend(actors)
    return result


def fusion_worker(near, limit):
    import carla
    import uuid
    import rclpy
    from autoware_perception_msgs.msg import PredictedObjects, PredictedObject, ObjectClassification, PredictedPath, Shape
    from geometry_msgs.msg import Pose
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from asan_fusion_clock import FusionClock

    def stamp(msg):
        return msg.header.stamp.sec+msg.header.stamp.nanosec/1e9

    def actor_object(actor, snapshot, age):
        state=snapshot.find(actor.id)
        if state is None:
            raise RuntimeError(f'actor snapshot missing: {actor.id}')
        tf=state.get_transform(); box=actor.bounding_box
        verts=box.get_world_vertices(tf)
        if len(verts)!=8:
            raise RuntimeError('CARLA bounding box unavailable')
        v=state.get_velocity()
        x=sum(p.x for p in verts)/8-v.x*age
        y=-sum(p.y for p in verts)/8+v.y*age
        z=sum(p.z for p in verts)/8-v.z*age
        yaw=-math.radians(tf.rotation.yaw+box.rotation.yaw)
        obj=PredictedObject()
        obj.object_id.uuid=list(uuid.uuid5(uuid.NAMESPACE_URL, f'asan-rviz-actor:{actor.id}:{actor.type_id}').bytes)
        obj.existence_probability=1.0
        cl=ObjectClassification(); model=actor.type_id.lower()
        cl.label=(cl.PEDESTRIAN if model.startswith('walker.') else cl.BUS if 'bus' in model or 'fusorosa' in model or model == 'vehicle.carlamotors.carlacola' else cl.TRUCK if 'truck' in model or 'hgv' in model else cl.CAR)
        cl.probability=1.0; obj.classification=[cl]
        kin=obj.kinematics
        pose=kin.initial_pose_with_covariance.pose
        pose.position.x=x;pose.position.y=y;pose.position.z=z
        pose.orientation.z=math.sin(yaw/2);pose.orientation.w=math.cos(yaw/2)
        # Autoware twist is in the object's body frame; CARLA uses left-handed Y.
        twist=kin.initial_twist_with_covariance.twist
        vx,vy=v.x,-v.y
        if model.startswith("vehicle.") and math.hypot(vx,vy)<0.05:
            vx=vy=0.0
        twist.linear.x=vx*math.cos(yaw)+vy*math.sin(yaw)
        twist.linear.y=-vx*math.sin(yaw)+vy*math.cos(yaw)
        twist.linear.z=v.z
        twist.angular.z=-math.radians(state.get_angular_velocity().z)
        acc=state.get_acceleration(); ax,ay=acc.x,-acc.y
        kin.initial_acceleration_with_covariance.accel.linear.x=ax*math.cos(yaw)+ay*math.sin(yaw)
        kin.initial_acceleration_with_covariance.accel.linear.y=-ax*math.sin(yaw)+ay*math.cos(yaw)
        obj.shape.type=Shape.BOUNDING_BOX
        obj.shape.dimensions.x=2*box.extent.x;obj.shape.dimensions.y=2*box.extent.y;obj.shape.dimensions.z=2*box.extent.z
        if min(obj.shape.dimensions.x,obj.shape.dimensions.y,obj.shape.dimensions.z)<=0:
            raise RuntimeError('invalid CARLA dimensions')
        path=PredictedPath();path.confidence=1.0;path.time_step.nanosec=500000000
        # Stationary actors stay stationary. Moving actors retain measured motion.
        # Constant velocity is only a simple simulator prediction; native planner
        # safety and unmatched LiDAR predictions remain enabled.
        for i in range(21):
            t=i*0.5; p=deepcopy(pose)
            p.position.x+=vx*t;p.position.y+=vy*t;p.position.z+=v.z*t
            path.path.append(p)
        kin.predicted_paths=[path]
        return obj

    class Fusion(Node):
        def __init__(self):
            super().__init__('asan_hybrid_perception',parameter_overrides=[Parameter('use_sim_time',value=True)])
            self.samples={}; self.last_status=None; self.last_log=0.0; self.world=None
            self.last_unmatched=[]; self.last_lidar_stamp=None
            self.alignment=FusionClock(); self.clock_sample=None; self.clock_wall=0.0
            self.create_subscription(Clock, "/clock", self.on_clock_sample, qos_profile_sensor_data)
            from map_audit import load_map
            self.roads=load_map(Path(__file__).with_name("asan_corner_6577_integrated.osm"))[0]
            self.last_map_log=0.0
            self.client=carla.Client('127.0.0.1',2000); self.client.set_timeout(0.7)
            self.output=self.create_publisher(PredictedObjects,OBJECTS_TOPIC,10)
            self.sub_lidar=self.create_subscription(PredictedObjects,LIDAR_OBJECTS,lambda m:self.samples.update(lidar=m),qos_profile_sensor_data)
            self.sub_ego=self.create_subscription(Odometry,'/localization/kinematic_state',lambda m:self.samples.update(ego=m),qos_profile_sensor_data)
            self.create_timer(0.1,self.update)
        def on_clock_sample(self,msg):
            self.clock_sample=msg.clock.sec+msg.clock.nanosec/1e9
            self.clock_wall=time.monotonic()
        def status(self,text):
            wall=time.monotonic()
            if text!=self.last_status or wall-self.last_log>=5.0:
                self.get_logger().info(text); self.last_status=text; self.last_log=wall
        def update(self):
            if self.count_publishers(OBJECTS_TOPIC)>1:
                self.status('[ASAN_SYNC] ERROR final topic has another publisher; stop duplicate output');return
            now=self.get_clock().now().nanoseconds/1e9
            if now<=0.0:return
            real=self.samples.get('lidar'); odom=self.samples.get('ego')
            fresh=real is not None and real.header.frame_id=='map' and -0.1<=now-stamp(real)<=0.8
            ego_fresh=odom is not None and odom.header.frame_id=='map' and -0.1<=now-stamp(odom)<=0.8
            if not ego_fresh:
                if fresh:self.output.publish(real)
                self.status('[ASAN_SYNC] odometry map/time not ready; no actor injection');return
            try:
                if self.world is None:
                    self.world=self.client.get_world()
                    if self.world.get_map().name.rsplit('/',1)[-1]!='AsanFactory02':raise RuntimeError('unexpected map')
                snapshot=self.world.get_snapshot()
                vehicles=list(self.world.get_actors().filter('vehicle.project.boxtruck'))
                if len(vehicles)!=1:raise RuntimeError(f'ego boxtruck count={len(vehicles)}')
                ego_state=snapshot.find(vehicles[0].id)
                if ego_state is None:raise RuntimeError('ego snapshot missing')
                ego_location=ego_state.get_transform().location
                ego_pos=odom.pose.pose.position
                # Confirm CARLA and ROS use the same local XY before injecting simulator objects.
                ego_v=ego_state.get_velocity(); odom_v=odom.twist.twist.linear
                stationary=math.hypot(ego_v.x,ego_v.y)<=.1 and math.hypot(odom_v.x,odom_v.y)<=.1
                raw_error=math.hypot(ego_location.x-ego_pos.x,-ego_location.y-ego_pos.y)
                if self.clock_sample is None or not self.alignment.observe(snapshot,self.clock_sample,self.clock_wall,time.monotonic(),stationary,raw_error<=5.0):
                    if fresh:self.output.publish(real)
                    self.status('[ASAN_SYNC] calibrating CARLA/ROS clock while stopped; no actor injection');return
                # Compare ego at the odometry stamp; build actors at the LiDAR stamp.
                aligned_ego=self.alignment.at(stamp(odom)).find(vehicles[0].id)
                if aligned_ego is None:raise RuntimeError('ego snapshot missing at odometry stamp')
                aligned_location=aligned_ego.get_transform().location
                spatial_error=math.hypot(aligned_location.x-ego_pos.x,-aligned_location.y-ego_pos.y)
                if spatial_error>5.0:
                    raise RuntimeError(f'CARLA/map coordinate mismatch ({spatial_error:.2f}m >5m, time-aligned)')
                # Fresh LiDAR: align simulated objects to the sensor timestamp.
                # Missing/stale LiDAR: still provide current RViz actors; retain the last
                # unmatched sensor obstacles rather than clearing them on a dropout.
                ref=stamp(real) if fresh else now
                ref_snapshot=self.alignment.at(ref)
                actors=[]
                for actor in self.world.get_actors():
                    if actor.attributes.get('role_name')!='asan_rviz_dummy':continue
                    if not actor.type_id.startswith(('vehicle.','walker.')):continue
                    # A just-created actor cannot exist at an earlier sensor stamp.
                    if ref_snapshot.find(actor.id) is None:continue
                    obj=actor_object(actor,ref_snapshot,0.0)
                    if distance(object_position(obj),ego_pos)<=limit:actors.append(obj)
                if fresh:
                    # Keep observations not unambiguously attributable to one current actor.
                    merged=fuse_actor_objects(real.objects,actors)
                    self.last_unmatched=merged[:-len(actors)] if actors else merged
                    self.last_lidar_stamp=stamp(real)
                    output=PredictedObjects(); output.header=real.header; output.objects=merged
                    mode=f'LiDAR+CARLA duplicate_removed={len(real.objects)+len(actors)-len(merged)}'; lidar_count=len(real.objects)
                else:
                    output=PredictedObjects(); output.header.frame_id='map'; output.header.stamp=self.get_clock().now().to_msg()
                    # Simulation-only actor fallback. Old sensor objects are retained as
                    # conservative stationary occupancy, not presented as new detections.
                    retained=[]
                    for old in self.last_unmatched:
                        obj=deepcopy(old); kin=obj.kinematics
                        twist=kin.initial_twist_with_covariance.twist
                        twist.linear.x=twist.linear.y=twist.linear.z=0.0
                        twist.angular.x=twist.angular.y=twist.angular.z=0.0
                        acc=kin.initial_acceleration_with_covariance.accel
                        acc.linear.x=acc.linear.y=acc.linear.z=0.0
                        acc.angular.x=acc.angular.y=acc.angular.z=0.0
                        path=PredictedPath(); path.confidence=1.0; path.time_step.nanosec=500000000
                        path.path=[deepcopy(kin.initial_pose_with_covariance.pose) for _ in range(21)]
                        kin.predicted_paths=[path]; retained.append(obj)
                    output.objects=fuse_actor_objects(retained,actors)
                    mode='SIM fallback: LiDAR missing/stale; retained last unmatched'; lidar_count=len(retained)
                self.output.publish(output)
                subs=self.get_subscriptions_info_by_topic(OBJECTS_TOPIC)
                planner=any('behavior_path_planner' in info.node_name for info in subs)
                self.status(f'[ASAN_SYNC] {mode} | clock_aligned=True offset={self.alignment.offset:.2f}s | CARLA dummy={len(actors)} LiDAR={lidar_count} final={len(output.objects)} planner_sub={planner}')
                if time.monotonic()-self.last_map_log>=10.0:
                    from map_audit import nearest_road
                    gap,lane,hats=nearest_road(self.roads,ego_pos.x,ego_pos.y)
                    self.get_logger().info(f'[ASAN_MAP_CHECK] nearest_road={lane} gap={gap:.2f}m hatched={hats} (geometric hint, not routing graph)')
                    for obj in actors:
                        p=object_position(obj); d,l,h=nearest_road(self.roads,p.x,p.y)
                        self.get_logger().info(f'[ASAN_MAP_CHECK] dummy lane={l} gap={d:.2f}m hatched={h} distance={distance(p,ego_pos):.1f}m')
                    self.last_map_log=time.monotonic()
            except (RuntimeError,AttributeError,ValueError,TypeError) as e:
                self.world=None
                if fresh:self.output.publish(real)
                self.status(f'[ASAN_SYNC] actor fallback unavailable: {e}')
    rclpy.init(args=[]);node=Fusion()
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
    parser.add_argument("--lidar-points-per-second", type=int, default=650000, choices=(300000, 405000, 500000, 650000),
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
        fusion_worker(args.near_lidar_m, args.native_range_m)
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
