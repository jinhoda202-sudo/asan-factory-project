#!/usr/bin/env python3
"""Spawn physical CARLA dummy actors with RViz requested forward speed."""

import math
import time

CARLA_HOST, CARLA_PORT = "127.0.0.1", 2000
TRUCK_MODEL = "vehicle.project.boxtruck"


def require_world_map(world):
    if world.get_map().name.rsplit("/", 1)[-1] != "AsanFactory02":
        raise RuntimeError("CARLA AsanFactory02 맵을 먼저 열어 줘.")


def clamp(value, low, high):
    return max(low, min(high, value))


def requested_speed(msg):
    # RViz Tool Properties velocity is m/s, in the object's forward axis.
    state = msg.initial_state
    field = getattr(state, "twist_covariance", None)
    if field is None:
        field = getattr(state, "twist_with_covariance", None)
    if field is None:
        raise ValueError("Dummy 속도 필드(twist_covariance)를 찾지 못했어.")
    speed = float(field.twist.linear.x)
    if not math.isfinite(speed) or not 0.0 <= speed <= 33.3:
        raise ValueError("전진 더미 속도는 0~33.3 m/s로 입력해 줘.")
    return speed



TOPIC = "/simulation/dummy_perception_publisher/object_info"
TYPES = {
    "autoware_simulation_msgs/msg/SimulatedObject",
    "tier4_simulation_msgs/msg/DummyObject",
}
ROLE = "asan_rviz_dummy"
MODELS = {
    "car": ("vehicle.tesla.model3", "vehicle.audi.a2"),
    "bus": ("vehicle.carlamotors.carlacola",),
    "pedestrian": ("walker.pedestrian.*",),
}


def planar_distance(first, second):
    return math.hypot(first.x - second.x, first.y - second.y)


class DummyBridge:
    def __init__(self, node, world, carla):
        self.node = node
        self.log = node.get_logger()
        self.world = world
        self.carla = carla
        require_world_map(world)
        self.road = world.get_map()
        self.library = world.get_blueprint_library()
        self.actors = {}
        self.motion = {}
        self.timer = node.create_timer(0.1, self.advance)
        self.log.info("[ASAN_DUMMY] Velocity m/s: 0=정차, 양수=실제 전진 주행")

    def remove(self, key):
        actor = self.actors[key]
        if actor.is_alive and not actor.destroy() and actor.is_alive:
            raise RuntimeError(f"CARLA 액터 {actor.id}를 제거하지 못했어.")
        del self.actors[key]
        self.motion.pop(key, None)

    def clear(self):
        for key in list(self.actors):
            try:
                self.remove(key)
            except RuntimeError as error:
                self.log.warning(str(error))

    def command(self, key, actor, target, yaw, pose_key):
        self.motion[key] = dict(target=target, yaw=yaw, pose=pose_key,
                                integral=0.0, stamp=None, report=-1e9)
        if target <= 0.001:
            actor.apply_control(self.carla.VehicleControl(brake=1.0, hand_brake=True))
        else:
            # Release the stationary dummy's hand brake; no forced velocity or teleport.
            actor.apply_control(self.carla.VehicleControl(throttle=0.25, brake=0.0, hand_brake=False))
        self.log.info(f"[ASAN_DUMMY] ID={actor.id} 목표={target:.2f} m/s ({target*3.6:.1f} km/h)")

    def advance(self):
        try:
            snapshot = self.world.get_snapshot()
            now = snapshot.timestamp.elapsed_seconds
        except RuntimeError as error:
            self.log.warning(f"[ASAN_DUMMY] snapshot 실패: {error}")
            return
        for key, m in list(self.motion.items()):
            actor = self.actors.get(key)
            if actor is None or not actor.is_alive:
                self.motion.pop(key, None)
                self.actors.pop(key, None)
                continue
            try:
                if m['target'] <= 0.001:
                    # Already commanded full brake; do not continuously change static poses.
                    continue
                state = snapshot.find(actor.id)
                if state is None:
                    continue
                last = m['stamp']
                if last is not None and now <= last:
                    continue
                dt = 0.1 if last is None else min(now-last, 0.3)
                m['stamp'] = now
                velocity = state.get_velocity()
                tf = state.get_transform()
                yaw = tf.rotation.yaw
                fwd = tf.get_forward_vector()
                speed = velocity.x*fwd.x + velocity.y*fwd.y + velocity.z*fwd.z
                error = m['target'] - speed
                # Closed-loop throttle/brake in simulator time; do not override physics.
                m['integral'] = clamp(m['integral'] + error*dt, -1.5, 3.0)
                demand = 0.12 + 0.24*error + 0.13*m['integral']
                throttle = clamp(demand, 0.0, 0.8)
                brake = clamp(-demand, 0.0, 1.0)
                heading_error = (m['yaw']-yaw+180.0)%360.0-180.0
                steer = clamp(heading_error*0.018, -0.25, 0.25)
                actor.apply_control(self.carla.VehicleControl(
                    throttle=throttle, brake=brake, steer=steer,
                    hand_brake=False, reverse=False))
                if now-m['report'] >= 2.0:
                    m['report'] = now
                    self.log.info(f"[ASAN_DUMMY] ID={actor.id} 목표={m['target']*3.6:.1f} km/h 실제={math.hypot(velocity.x,velocity.y)*3.6:.1f} km/h")
            except (AttributeError, RuntimeError, ValueError) as error:
                self.log.warning(f"[ASAN_DUMMY] ID={actor.id} 구동 실패: {error}")
                try:
                    actor.apply_control(self.carla.VehicleControl(brake=1.0, hand_brake=True))
                except RuntimeError:
                    pass
                m['target'] = 0.0

    def on_message(self, msg):
        try:
            self.update(msg)
        except (AttributeError, ValueError, RuntimeError) as error:
            self.log.warning(f"Dummy 요청 처리 실패: {error}")

    def update(self, msg):
        delete_all = getattr(msg, "DELETE_ALL", getattr(msg, "DELETEALL", 3))
        if msg.action == delete_all:
            self.clear()
            self.log.info(f"Dummy 삭제 처리. 남은 액터: {len(self.actors)}")
            return

        key = bytes(msg.id.uuid)
        if msg.action == msg.DELETE:
            if key in self.actors:
                self.remove(key)
            return
        if msg.action not in (msg.ADD, msg.MODIFY):
            return
        if msg.header.frame_id.lstrip("/") != "map":
            raise ValueError("RViz의 Fixed Frame을 map으로 설정해 줘.")

        pose = msg.initial_state.pose_covariance.pose
        p, q = pose.position, pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            raise ValueError("RViz 위치나 방향 값이 올바르지 않아.")
        yaw = math.degrees(math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z)))
        location = self.carla.Location(x=p.x, y=-p.y, z=p.z)
        waypoint = self.road.get_waypoint(location, project_to_road=True,
                                          lane_type=self.carla.LaneType.Driving)
        if waypoint is None or planar_distance(location, waypoint.transform.location) > 6.0:
            raise ValueError("CARLA 도로 위나 가까운 곳에 찍어 줘.")
        location.z = waypoint.transform.location.z + 0.4
        transform = self.carla.Transform(location, self.carla.Rotation(yaw=-yaw))

        label = msg.classification
        kind = ("pedestrian" if label.label == label.PEDESTRIAN else
                "bus" if label.label == label.BUS else "car")
        target = requested_speed(msg) if kind != "pedestrian" else 0.0
        pose_key = (float(p.x), float(p.y), float(p.z), float(yaw))
        actor = self.actors.get(key)
        if actor is not None and actor.is_alive and key in self.motion:
            previous = self.motion[key]['pose']
            same_pose = (math.dist(pose_key[:3], previous[:3]) < 0.05 and
                         abs((pose_key[3]-previous[3]+180)%360-180) < 1.0)
            if same_pose:
                self.command(key, actor, target, self.motion[key]['yaw'], pose_key)
                return

        for truck in self.world.get_actors().filter(TRUCK_MODEL):
            radius = math.hypot(truck.bounding_box.extent.x, truck.bounding_box.extent.y)
            if planar_distance(location, truck.get_location()) < radius + 3.0:
                raise ValueError("트럭에서 조금 더 떨어진 곳에 찍어 줘.")

        actor = self.actors.get(key)
        if actor is not None and actor.is_alive:
            # Explicit pose modification, not the periodic motion controller.
            actor.set_transform(transform)
            if actor.type_id.startswith("vehicle."):
                self.command(key, actor, target, -yaw, pose_key)
            return
        blueprint = next((bp for pattern in MODELS[kind]
                          for bp in self.library.filter(pattern)), None)
        if blueprint is None:
            raise ValueError(f"현재 CARLA 패키지에 {kind} 모델이 없어.")
        if blueprint.has_attribute("role_name"):
            blueprint.set_attribute("role_name", ROLE)
        actor = self.world.try_spawn_actor(blueprint, transform)
        if actor is None:
            raise ValueError("그 자리에 생성할 수 없어. 도로의 빈 곳에 다시 찍어 줘.")
        self.actors[key] = actor
        if kind != "pedestrian":
            self.command(key, actor, target, -yaw, pose_key)
        self.log.info(f"CARLA Dummy 생성: {actor.type_id} (ID {actor.id})")


def main():
    import carla
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message

    client = carla.Client(CARLA_HOST, CARLA_PORT)
    client.set_timeout(5.0)
    world = client.get_world()
    rclpy.init()
    node = rclpy.create_node("asan_rviz_dummy_bridge")
    try:
        bridge = DummyBridge(node, world, carla)
        node.get_logger().info(f"RViz Dummy 도구 연결 대기: {TOPIC}")
        try:
            deadline = time.monotonic() + 20
            while rclpy.ok():
                offered = {entry.topic_type for entry in node.get_publishers_info_by_topic(TOPIC)}
                supported = offered & TYPES
                if len(supported) == 1:
                    name = supported.pop()
                    message_type = get_message(name)
                    node.create_subscription(
                        message_type, TOPIC, bridge.on_message,
                        QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
                    )
                    node.get_logger().info("연결 완료. RViz에서 Dummy를 선택해 도로 위에 클릭하고 드래그해 줘.")
                    rclpy.spin(node)
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"RViz Dummy 토픽 연결 실패. 감지된 메시지 타입: {sorted(offered)}. "
                                       "RViz를 열고 Tool Properties에서 Dummy 도구의 Topic을 확인해 줘.")
                rclpy.spin_once(node, timeout_sec=0.25)
        finally:
            bridge.clear()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (ImportError, RuntimeError, ValueError, AttributeError) as error:
        raise SystemExit(str(error)) from None
