#!/usr/bin/env bash
set -e

usage="사용법: bash asan_start_left_turn_fix.sh [--start-carla | --diagnose | --record-depot | --hide-white-signals]"
case "${1:-}" in
  "") ;;
  --start-carla|--diagnose|--record-depot|--hide-white-signals) ;;
  -h|--help)
    echo "$usage"
    exit 0
    ;;
  *)
    echo "$usage" >&2
    exit 2
    ;;
esac
if (( $# > 1 )); then
  echo "$usage" >&2
  exit 2
fi

hide_white_signals() (
  exec python3 -u - "$@" <<'ASAN_WHITE_SIGNALS'
#!/usr/bin/env python3
"""Hide or show the 26 decorative signal assemblies in AsanFactory02."""

import argparse
import re
import sys
import time

import carla


ASSEMBLIES = (
    'Cylinder207 NODE_AddStaticMeshComponent-1195 NODE_AddStaticMeshComponent-2193 NODE_AddStaticMeshComponent-2_0199 NODE_AddStaticMeshComponent-2_1197 SM_TLights_Top1201 SM_TLights_Top203 SM_TLights_Top2205',  # ASAN_8_TL_J14_1
    'Cylinder223 NODE_AddStaticMeshComponent-1211 NODE_AddStaticMeshComponent-2209 NODE_AddStaticMeshComponent-2_0215 NODE_AddStaticMeshComponent-2_1213 SM_TLights_Top1217 SM_TLights_Top219 SM_TLights_Top2221',  # ASAN_8_TL_J14_2
    'Cylinder239 NODE_AddStaticMeshComponent-1227 NODE_AddStaticMeshComponent-2225 NODE_AddStaticMeshComponent-2_0231 NODE_AddStaticMeshComponent-2_1229 SM_TLights_Top1233 SM_TLights_Top2237 SM_TLights_Top235',  # ASAN_8_TL_J14_3
    'Cylinder255 NODE_AddStaticMeshComponent-1243 NODE_AddStaticMeshComponent-2241 NODE_AddStaticMeshComponent-2_0247 NODE_AddStaticMeshComponent-2_1245 SM_TLights_Top1249 SM_TLights_Top2253 SM_TLights_Top251',  # ASAN_8_TL_J16_1
    'Cylinder271 NODE_AddStaticMeshComponent-1259 NODE_AddStaticMeshComponent-2257 NODE_AddStaticMeshComponent-2_0263 NODE_AddStaticMeshComponent-2_1261 SM_TLights_Top1265 SM_TLights_Top2269 SM_TLights_Top267',  # ASAN_8_TL_J16_2
    'Cylinder287 NODE_AddStaticMeshComponent-1275 NODE_AddStaticMeshComponent-2273 NODE_AddStaticMeshComponent-2_0279 NODE_AddStaticMeshComponent-2_1277 SM_TLights_Top1281 SM_TLights_Top2285 SM_TLights_Top283',  # ASAN_8_TL_J16_3
    'Cylinder303 NODE_AddStaticMeshComponent-1291 NODE_AddStaticMeshComponent-2289 NODE_AddStaticMeshComponent-2_0295 NODE_AddStaticMeshComponent-2_1293 SM_TLights_Top1297 SM_TLights_Top2301 SM_TLights_Top299',  # ASAN_8_TL_J16_4
    'Cylinder15 NODE_AddStaticMeshComponent-13 NODE_AddStaticMeshComponent-21 NODE_AddStaticMeshComponent-2_07 NODE_AddStaticMeshComponent-2_15 SM_TLights_Top11 SM_TLights_Top19 SM_TLights_Top213',  # ASAN_8_TL_J1_2
    'Cylinder31 NODE_AddStaticMeshComponent-119 NODE_AddStaticMeshComponent-217 NODE_AddStaticMeshComponent-2_023 NODE_AddStaticMeshComponent-2_121 SM_TLights_Top125 SM_TLights_Top229 SM_TLights_Top27',  # ASAN_8_TL_J1_3
    'Cylinder NODE_AddStaticMeshComponent-1 NODE_AddStaticMeshComponent-2 NODE_AddStaticMeshComponent-2_0 NODE_AddStaticMeshComponent-2_1 SM_TLights_Top SM_TLights_Top1 SM_TLights_Top2',  # ASAN_8_TL_J1_5
    'Cylinder319 NODE_AddStaticMeshComponent-1307 NODE_AddStaticMeshComponent-2305 NODE_AddStaticMeshComponent-2_0311 NODE_AddStaticMeshComponent-2_1309 SM_TLights_Top1313 SM_TLights_Top2317 SM_TLights_Top315',  # ASAN_8_TL_J20_1
    'Cylinder335 NODE_AddStaticMeshComponent-1323 NODE_AddStaticMeshComponent-2321 NODE_AddStaticMeshComponent-2_0327 NODE_AddStaticMeshComponent-2_1325 SM_TLights_Top1329 SM_TLights_Top2333 SM_TLights_Top331',  # ASAN_8_TL_J20_2
    'Cylinder351 NODE_AddStaticMeshComponent-1339 NODE_AddStaticMeshComponent-2337 NODE_AddStaticMeshComponent-2_0343 NODE_AddStaticMeshComponent-2_1341 SM_TLights_Top1345 SM_TLights_Top2349 SM_TLights_Top347',  # ASAN_8_TL_J20_3
    'Cylinder47 NODE_AddStaticMeshComponent-135 NODE_AddStaticMeshComponent-233 NODE_AddStaticMeshComponent-2_039 NODE_AddStaticMeshComponent-2_137 SM_TLights_Top141 SM_TLights_Top245 SM_TLights_Top43',  # ASAN_8_TL_J2_1
    'Cylinder63 NODE_AddStaticMeshComponent-151 NODE_AddStaticMeshComponent-249 NODE_AddStaticMeshComponent-2_055 NODE_AddStaticMeshComponent-2_153 SM_TLights_Top157 SM_TLights_Top261 SM_TLights_Top59',  # ASAN_8_TL_J2_2
    'Cylinder79 NODE_AddStaticMeshComponent-167 NODE_AddStaticMeshComponent-265 NODE_AddStaticMeshComponent-2_071 NODE_AddStaticMeshComponent-2_169 SM_TLights_Top173 SM_TLights_Top277 SM_TLights_Top75',  # ASAN_8_TL_J2_3
    'Cylinder367 NODE_AddStaticMeshComponent-1355 NODE_AddStaticMeshComponent-2353 NODE_AddStaticMeshComponent-2_0359 NODE_AddStaticMeshComponent-2_1357 SM_TLights_Top1361 SM_TLights_Top2365 SM_TLights_Top363',  # ASAN_8_TL_J33_1
    'Cylinder383 NODE_AddStaticMeshComponent-1371 NODE_AddStaticMeshComponent-2369 NODE_AddStaticMeshComponent-2_0375 NODE_AddStaticMeshComponent-2_1373 SM_TLights_Top1377 SM_TLights_Top2381 SM_TLights_Top379',  # ASAN_8_TL_J33_2
    'Cylinder399 NODE_AddStaticMeshComponent-1387 NODE_AddStaticMeshComponent-2385 NODE_AddStaticMeshComponent-2_0391 NODE_AddStaticMeshComponent-2_1389 SM_TLights_Top1393 SM_TLights_Top2397 SM_TLights_Top395',  # ASAN_8_TL_J33_3
    'Cylinder95 NODE_AddStaticMeshComponent-183 NODE_AddStaticMeshComponent-281 NODE_AddStaticMeshComponent-2_087 NODE_AddStaticMeshComponent-2_185 SM_TLights_Top189 SM_TLights_Top293 SM_TLights_Top91',  # ASAN_8_TL_J3_1
    'Cylinder111 NODE_AddStaticMeshComponent-199 NODE_AddStaticMeshComponent-297 NODE_AddStaticMeshComponent-2_0103 NODE_AddStaticMeshComponent-2_1101 SM_TLights_Top107 SM_TLights_Top1105 SM_TLights_Top2109',  # ASAN_8_TL_J3_2
    'Cylinder127 NODE_AddStaticMeshComponent-1115 NODE_AddStaticMeshComponent-2113 NODE_AddStaticMeshComponent-2_0119 NODE_AddStaticMeshComponent-2_1117 SM_TLights_Top1121 SM_TLights_Top123 SM_TLights_Top2125',  # ASAN_8_TL_J3_3
    'Cylinder143 NODE_AddStaticMeshComponent-1131 NODE_AddStaticMeshComponent-2129 NODE_AddStaticMeshComponent-2_0135 NODE_AddStaticMeshComponent-2_1133 SM_TLights_Top1137 SM_TLights_Top139 SM_TLights_Top2141',  # ASAN_8_TL_J3_4
    'Cylinder159 NODE_AddStaticMeshComponent-1147 NODE_AddStaticMeshComponent-2145 NODE_AddStaticMeshComponent-2_0151 NODE_AddStaticMeshComponent-2_1149 SM_TLights_Top1153 SM_TLights_Top155 SM_TLights_Top2157',  # ASAN_8_TL_J4_1
    'Cylinder175 NODE_AddStaticMeshComponent-1163 NODE_AddStaticMeshComponent-2161 NODE_AddStaticMeshComponent-2_0167 NODE_AddStaticMeshComponent-2_1165 SM_TLights_Top1169 SM_TLights_Top171 SM_TLights_Top2173',  # ASAN_8_TL_J4_2
    'Cylinder191 NODE_AddStaticMeshComponent-1179 NODE_AddStaticMeshComponent-2177 NODE_AddStaticMeshComponent-2_0183 NODE_AddStaticMeshComponent-2_1181 SM_TLights_Top1185 SM_TLights_Top187 SM_TLights_Top2189',  # ASAN_8_TL_J4_3
)


def apply_visibility(client):
    world = client.get_world()
    map_name = world.get_map().name
    if map_name.rsplit("/", 1)[-1] != "AsanFactory02":
        raise RuntimeError(f"AsanFactory02 맵을 먼저 열어줘. 현재 맵: {map_name}")

    groups = [set(row.split()) for row in ASSEMBLIES]
    targets = set().union(*groups)
    matches = set()
    mesh_ids = set()
    for obj in world.get_environment_objects(carla.CityObjectLabel.Any):
        name = re.sub(r"_SM_\d+$", "", obj.name.rsplit(".", 1)[-1])
        if name not in targets:
            continue
        matches.add(name)
        mesh_ids.add(obj.id)

    if not mesh_ids:
        raise RuntimeError("현재 맵에서 흰색 장식 신호등 이름이 하나도 일치하지 않아.")
    world.enable_environment_objects(mesh_ids, False)
    complete = sum(group <= matches for group in groups)
    print(f"[신호등] 흰색 장식 신호등 {complete}/{len(groups)}세트, 메시 {len(mesh_ids)}개 숨김")
    missing = targets - matches
    if missing:
        examples = ", ".join(sorted(missing)[:5])
        print(f"[신호등] 미확인 장식 이름 {len(missing)}개 | {examples}", file=sys.stderr)
    return not missing


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wait", type=float, default=0.0)
    args = parser.parse_args()
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(3.0 if args.wait else 30.0)
    deadline = time.monotonic() + args.wait
    while True:
        try:
            if not apply_visibility(client):
                raise SystemExit(1)
            return
        except RuntimeError as error:
            if time.monotonic() >= deadline:
                raise SystemExit(f"[신호등] {error}") from None
            time.sleep(1.0)


if __name__ == "__main__":
    main()
ASAN_WHITE_SIGNALS
)

if [[ "${1:-}" == --hide-white-signals ]]; then
  hide_white_signals
  exit
fi

if [[ "${1:-}" == --start-carla ]]; then
  cd -- "$HOME/carla_truck_src/Dist/CARLA_Development_294096e-dirty_boxtruck/LinuxNoEditor"
  if [[ ! -x ./CarlaUE4.sh ]]; then
    echo "CARLA 실행 파일을 찾지 못했어: $PWD/CarlaUE4.sh" >&2
    exit 1
  fi
  if ( : > /dev/tcp/127.0.0.1/2000 ) 2>/dev/null; then
    hide_white_signals
    exit
  fi
  printf '%s\n' '[신호등] 아산 맵이 준비되면 흰색 장식 신호등을 숨겨.'
  hide_white_signals --wait 90 &
  hide_pid=$!
  trap 'kill "$hide_pid" 2>/dev/null || true; wait "$hide_pid" 2>/dev/null || true' EXIT
  ./CarlaUE4.sh /Game/AsanFactory02/Maps/AsanFactory02 \
    -quality-level=Epic -ResX=640 -ResY=360 -windowed -nosound
  exit
fi

map_name="AsanFactory02"
runtime_dir="$(mktemp -d -- "${TMPDIR:-/tmp}/asan_start.XXXXXXXX")"
dispatch="$runtime_dir/asan_dispatch_ag.sh"
launch_file="$runtime_dir/asan_carla_gnss.launch.py"
signal_pid=""
crop_pid=""
ogm_pid=""
ready_pid=""

cleanup() {
  local pid
  for pid in "$signal_pid" "$crop_pid" "$ogm_pid" "$ready_pid"; do
    [[ -n "$pid" ]] || continue
    kill "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
  rm -rf -- "$runtime_dir"
}
trap cleanup EXIT

cat > "$dispatch" <<'ASAN_BUNDLED_DISPATCH'
#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/local_setup.bash"
source "$HOME/box_truck_autoware_ws/install/local_setup.bash"

python3 -u - "$0" "$@" <<'PY'
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import select
import sys
import tempfile
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute, SetRoutePoints
from nav_msgs.msg import Odometry


# Autoware map frame, position (m) and quaternion (x, y, z, w).
STATIONS = {}
LABELS = {"DEPOT": "집결지", **{key: f"공장 {key}" for key in "ABCDEFG"}}
CONFIG_ROOT = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
CONFIG_DIR = CONFIG_ROOT / "asan_dispatch"
POSITIONS_FILE = CONFIG_DIR / "ag_locations.json"
SCRIPT_DIR = Path(sys.argv.pop(1)).resolve().parent
DEPARTURE_RADIUS = 3.0
ARRIVAL_RADIUS = 1.0
STOP_SPEED = 0.1
LEG_TIMEOUT = 900
NEW_MAP = "AsanFactory02"
TRUCK_MODEL = "vehicle.project.boxtruck"


def load_positions():
    try:
        with POSITIONS_FILE.open(encoding="utf-8") as stream:
            positions = json.load(stream)
    except FileNotFoundError:
        return {}
    if not isinstance(positions, dict):
        raise ValueError("좌표 파일의 형식이 올바르지 않아.")
    for key, pose in positions.items():
        if (key not in LABELS or not isinstance(pose, list) or len(pose) != 7
                or not all(type(value) in (int, float) and math.isfinite(value) for value in pose)
                or not math.isclose(math.hypot(*pose[3:]), 1.0, abs_tol=1e-3)):
            raise ValueError(f"좌표 파일의 {key} 항목을 확인해 줘.")
    return positions


def save_position(positions, key, pose):
    updated = {**positions, key: list(pose)}
    with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=CONFIG_DIR, delete=False
    ) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(updated, stream, indent=2, allow_nan=False)
            stream.write("\n")
            stream.close()
            temporary.replace(POSITIONS_FILE)
        finally:
            temporary.unlink(missing_ok=True)


def show_stations():
    for key, label in LABELS.items():
        if key in STATIONS:
            _, (x, y, _), _ = STATIONS[key]
            print(f"  {key:<5} {label}  x={x:.3f} m, y={y:.3f} m")
        else:
            print(f"  {key:<5} {label}  미등록")


def connect_carla(map_name):
    try:
        import carla
    except ImportError as error:
        raise RuntimeError("현재 Python에서 CARLA 모듈을 불러올 수 없어.") from error
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(15.0)
    world = client.get_world()
    actual_map = world.get_map().name
    if actual_map.rsplit("/", 1)[-1] != map_name:
        raise RuntimeError(f"CARLA에서 {map_name} 맵을 먼저 열어 줘. 현재 맵: {actual_map}")
    return carla, client, world


def show_carla_setup(world, positions):
    print(f"[CARLA 맵] {world.get_map().name}")
    print(f"[박스트럭] {TRUCK_MODEL} 등록: {bool(world.get_blueprint_library().filter(TRUCK_MODEL))}")
    for truck in world.get_actors().filter(TRUCK_MODEL):
        print(f"[기존 트럭] ID {truck.id} | {truck.get_transform()}")
    depot = positions.get("DEPOT")
    if depot is None:
        print(f"[집결지] 미등록 | {POSITIONS_FILE}")
    else:
        print(f"[집결지] CARLA x={depot[0]:.3f}, y={-depot[1]:.3f}, z={depot[2]:.3f}")


def record_carla_depot(world, positions):
    trucks = list(world.get_actors().filter(TRUCK_MODEL))
    if len(trucks) > 1:
        raise RuntimeError("집결지 등록에는 박스트럭 한 대만 남겨 줘.")
    if trucks:
        if trucks[0].get_velocity().length() > STOP_SPEED:
            raise RuntimeError("먼저 박스트럭을 집결지에 정차시켜 줘.")
        transform = trucks[0].get_transform()
        source = "정차한 박스트럭"
    else:
        location = world.get_spectator().get_location()
        waypoint = world.get_map().get_waypoint(location, project_to_road=True)
        if waypoint is None or math.hypot(waypoint.transform.location.x - location.x,
                                          waypoint.transform.location.y - location.y) > 8.0:
            raise RuntimeError("CARLA 자유 카메라를 집결지의 주행 차로 바로 위에 놓고 다시 실행해 줘.")
        transform = waypoint.transform
        source = "카메라 아래 차로"
    point = transform.location
    yaw = -math.radians(transform.rotation.yaw)
    pose = (point.x, -point.y, point.z, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    if not all(math.isfinite(value) for value in pose):
        raise RuntimeError("집결지 좌표가 올바르지 않아.")
    save_position(positions, "DEPOT", pose)
    print(f"[집결지 등록] {source} | {transform} | {POSITIONS_FILE}")


def spawn_at_depot(carla, world, pose):
    x, y, z, qx, qy, qz, qw = pose
    map_yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    # Autoware map coordinates use the opposite Y and yaw signs to CARLA.
    yaw = -math.degrees(map_yaw)
    transform = carla.Transform(
        carla.Location(x=x, y=-y, z=z + 0.25), carla.Rotation(yaw=yaw)
    )
    actors = world.get_actors()
    trucks = list(actors.filter(TRUCK_MODEL))
    if len(trucks) > 1:
        raise RuntimeError("박스트럭이 여러 대 있어. 한 대만 남긴 뒤 다시 호출해 줘.")
    if trucks:
        truck = trucks[0]
        current = truck.get_transform()
        yaw_error = abs((current.rotation.yaw - yaw + 180) % 360 - 180)
        if (current.location.distance(transform.location) <= 0.75 and yaw_error <= 10
                and truck.get_velocity().length() <= STOP_SPEED):
            print(f"[집결지] 박스트럭 ID {truck.id}가 이미 정차해 있어.")
            return
        raise RuntimeError(f"박스트럭 ID {truck.id}가 집결지에 정차해 있지 않아. 현재 위치: {current.location}")

    blueprints = world.get_blueprint_library().filter(TRUCK_MODEL)
    if not blueprints:
        raise RuntimeError("박스트럭 모델이 등록된 CARLA 실행본을 열어 줘.")
    blueprint = blueprints[0]
    if blueprint.has_attribute("role_name"):
        blueprint.set_attribute("role_name", "hero")
    for height in (0.25, 0.6):
        transform.location.z = z + height
        truck = world.try_spawn_actor(blueprint, transform)
        if truck is not None:
            break
    if truck is None:
        raise RuntimeError(f"집결지에 차량을 생성하지 못했어. CARLA x={x:.3f}, y={-y:.3f}, z={z:.3f}의 바닥과 장애물을 확인해 줘.")
    print(f"[집결지 소환 완료] 박스트럭 ID {truck.id} | CARLA x={x:.3f}, y={-y:.3f}, yaw={yaw:.1f}°")


class TripSpeed:
    def __init__(self):
        self.start_ns = None
        self.peak = 0.0
        self.samples = {}

    def update(self, message):
        stamp = message.header.stamp
        now_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        velocity = message.twist.twist.linear
        speed = math.hypot(velocity.x, velocity.y)
        if not math.isfinite(speed):
            return
        if self.start_ns is None:
            if speed <= STOP_SPEED:
                return
            self.start_ns = now_ns
        elapsed = (now_ns - self.start_ns) / 1_000_000_000
        if elapsed < 0:
            return
        speed_kph = speed * 3.6
        self.peak = max(self.peak, speed_kph)
        for second in (3, 5):
            if second <= elapsed <= second + 0.3:
                self.samples.setdefault(second, speed_kph)

    def report(self):
        if self.start_ns is None:
            print("[속도] 출발 측정값 없음")
            return
        samples = [f"{second}초 {self.samples[second]:.2f} km/h"
                   if second in self.samples else f"{second}초 미측정" for second in (3, 5)]
        print(f"[속도] {' | '.join(samples)} | 구간 최고 {self.peak:.2f} km/h")


class Dispatch:
    def __init__(self, node):
        self.node = node
        self.mode = None
        self.route = None
        self.odom = None
        self.odom_time = -math.inf
        self.drive_requested = False
        self.trip_speed = None

        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OperationModeState, "/api/operation_mode/state",
                                 self.on_mode, state_qos)
        node.create_subscription(RouteState, "/api/routing/state", self.on_route, state_qos)
        node.create_subscription(Odometry, "/localization/kinematic_state",
                                 self.on_odom, qos_profile_sensor_data)

        self.set_route = node.create_client(SetRoutePoints, "/api/routing/set_route_points")
        self.clear_route = node.create_client(ClearRoute, "/api/routing/clear_route")
        self.auto = node.create_client(ChangeOperationMode, "/api/operation_mode/change_to_autonomous")
        self.stop = node.create_client(ChangeOperationMode, "/api/operation_mode/change_to_stop")

    def on_mode(self, message):
        self.mode = message

    def on_route(self, message):
        self.route = message.state

    def on_odom(self, message):
        self.odom = message
        self.odom_time = time.monotonic()
        if self.trip_speed is not None:
            self.trip_speed.update(message)

    def wait(self, condition, seconds, description):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.2)
            if condition():
                return
        raise TimeoutError(f"{description} 시간 초과 ({seconds}초)")

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"서비스 연결 실패: {client.srv_name}")
        future = client.call_async(request)
        self.wait(future.done, 12, client.srv_name)
        status = future.result().status
        if not status.success:
            raise RuntimeError(f"{client.srv_name}: code={status.code}, {status.message}")

    def position_status(self, station):
        if self.odom is None or time.monotonic() - self.odom_time > 2.0:
            return math.inf, math.inf
        if self.odom.header.frame_id != "map":
            raise RuntimeError(f"위치 프레임이 map이 아니야: {self.odom.header.frame_id}")
        x, y, _ = STATIONS[station][1]
        position = self.odom.pose.pose.position
        velocity = self.odom.twist.twist.linear
        return math.hypot(position.x - x, position.y - y), math.hypot(velocity.x, velocity.y)

    def wait_for_pose_and_mode(self, require_route=False):
        self.odom = None
        try:
            self.wait(lambda: self.odom is not None and self.mode is not None
                      and (not require_route or self.route is not None),
                      10, "Autoware 상태 수신")
        except TimeoutError as exc:
            missing = []
            if self.odom is None:
                missing.append("/localization/kinematic_state")
            if self.mode is None:
                missing.append("/api/operation_mode/state")
            if require_route and self.route is None:
                missing.append("/api/routing/state")
            raise RuntimeError(f"{exc} | 미수신: {', '.join(missing)}") from exc

    def require_station(self, station):
        self.wait_for_pose_and_mode(require_route=True)
        distance, speed = self.position_status(station)
        if distance > DEPARTURE_RADIUS or speed > STOP_SPEED or not math.isfinite(distance + speed):
            raise RuntimeError(
                f"{STATIONS[station][0]} 정차 확인 실패: 거리 {distance:.2f}m, 속도 {speed:.2f}m/s"
            )
        if self.mode.mode != OperationModeState.STOP or self.mode.is_in_transition:
            raise RuntimeError("출발 전에 RViz에서 Stop으로 전환해 줘.")
        if not self.mode.is_autoware_control_enabled:
            raise RuntimeError("RViz의 Autoware Control을 켜 줘.")

    def capture_pose(self):
        self.wait_for_pose_and_mode()
        if self.mode.mode != OperationModeState.STOP or self.mode.is_in_transition:
            raise RuntimeError("좌표를 저장하기 전에 RViz를 Stop으로 전환해 줘.")
        if self.odom.header.frame_id != "map":
            raise RuntimeError(f"위치 프레임이 map이 아니야: {self.odom.header.frame_id}")
        velocity = self.odom.twist.twist.linear
        speed = math.hypot(velocity.x, velocity.y)
        if not math.isfinite(speed) or speed > STOP_SPEED:
            raise RuntimeError(f"트럭을 완전히 정차시켜 줘. 현재 속도 {speed:.2f} m/s")
        pose = self.odom.pose.pose
        position = (pose.position.x, pose.position.y, pose.position.z)
        orientation = (pose.orientation.x, pose.orientation.y,
                       pose.orientation.z, pose.orientation.w)
        norm = math.hypot(*orientation)
        if not all(math.isfinite(value) for value in position) or not math.isclose(
            norm, 1.0, abs_tol=1e-3
        ):
            raise RuntimeError("Autoware 위치 또는 방향 값이 올바르지 않아.")
        return (*position, *(value / norm for value in orientation))

    def remove_previous_route(self):
        if self.route == RouteState.UNSET:
            return
        if self.route not in (RouteState.SET, RouteState.ARRIVED):
            raise RuntimeError(f"이전 경로 상태를 확인해 줘: {self.route}")
        self.call(self.clear_route, ClearRoute.Request())
        self.wait(lambda: self.route == RouteState.UNSET, 8, "이전 경로 해제 확인")

    def travel(self, source, destination):
        self.require_station(source)
        self.remove_previous_route()

        label, (x, y, z), (qx, qy, qz, qw) = STATIONS[destination]
        request = SetRoutePoints.Request()
        request.header.frame_id = "map"
        request.option.allow_goal_modification = False
        request.goal.position.x, request.goal.position.y, request.goal.position.z = x, y, z
        orientation = request.goal.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = qx, qy, qz, qw

        print(f"[경로 요청] {STATIONS[source][0]} → {label}")
        self.call(self.set_route, request)
        self.wait(lambda: self.route == RouteState.SET, 15, "경로 설정 확인")
        print("[경로 설정 완료] AUTO 전환 대기 중")
        self.wait(lambda: self.mode.mode == OperationModeState.STOP
                  and self.mode.is_autoware_control_enabled
                  and self.mode.is_autonomous_mode_available
                  and not self.mode.is_in_transition, 30, "AUTO 전환 준비")

        self.trip_speed = TripSpeed()
        self.drive_requested = True
        self.call(self.auto, ChangeOperationMode.Request())
        self.wait(lambda: self.mode.mode == OperationModeState.AUTONOMOUS
                  and not self.mode.is_in_transition
                  or self.route == RouteState.ARRIVED, 15, "AUTO 전환 확인")
        print(f"[주행 중] 목적지: {label}")

        next_report = time.monotonic() + 15

        def arrived_and_stopped():
            nonlocal next_report
            distance, speed = self.position_status(destination)
            if self.route == RouteState.ARRIVED and distance <= ARRIVAL_RADIUS and speed <= STOP_SPEED:
                return True
            if self.route == RouteState.UNSET:
                raise RuntimeError("주행 중 경로가 해제됐어.")
            if (self.route != RouteState.ARRIVED
                    and self.mode.mode != OperationModeState.AUTONOMOUS):
                raise RuntimeError("도착 확인 전에 AUTO 모드가 해제됐어.")
            if time.monotonic() >= next_report:
                print(f"[도착 대기] {label}까지 {distance:.1f}m, 속도 {speed:.2f}m/s, 경로 상태 {self.route}")
                next_report = time.monotonic() + 15
            return False

        self.wait(arrived_and_stopped, LEG_TIMEOUT, f"{label} 도착·정차 확인")
        self.ensure_stop()
        self.drive_requested = False
        print(f"[도착·정차] {label}")
        self.trip_speed.report()
        self.trip_speed = None

    def ensure_stop(self):
        if self.mode is None or self.mode.mode != OperationModeState.STOP or self.mode.is_in_transition:
            self.call(self.stop, ChangeOperationMode.Request())
        self.wait(lambda: self.mode is not None and self.mode.mode == OperationModeState.STOP
                  and not self.mode.is_in_transition, 10, "STOP 전환 확인")


def open_payload_session():
    sys.path.insert(0, str(SCRIPT_DIR))
    try:
        from asan_boxtruck_payload import PayloadSession, find_truck
        import carla
    except ImportError as error:
        raise RuntimeError(
            "배차 스크립트와 asan_boxtruck_payload.py를 같은 폴더에 두고 "
            f"CARLA Python 환경을 확인해 줘. ({error})"
        ) from error
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    world = client.get_world()
    truck = find_truck(world, wait_seconds=5)
    session = PayloadSession(carla, world, truck, 1.0)
    print(f"[공차 기준] CARLA 박스트럭 {truck.id} | {session.empty_mass:.1f} kg")
    return session


def run_commands(dispatch, terminal, current, payload):
    from asan_boxtruck_payload import DEFAULT_CARGO_OFFSET_M, finite_number

    print("명령: call A~G / call DEPOT / load 무게(kg) / unload / status / quit")
    while rclpy.ok():
        print(f"[{STATIONS[current][0]}] > ", end="", flush=True)
        while rclpy.ok() and not select.select([terminal], [], [], 0.2)[0]:
            rclpy.spin_once(dispatch.node, timeout_sec=0.0)
        if not rclpy.ok():
            return
        line = terminal.readline()
        if not line:
            return
        fields = line.split()
        if not fields:
            continue
        action, *values = fields
        action = action.lower()
        if action in ("quit", "q") and not values:
            return
        if action == "call" and len(values) == 1:
            destination = values[0].upper()
            if destination == "0":
                destination = "DEPOT"
            if destination not in LABELS:
                print("목적지는 DEPOT 또는 A~G를 입력해 줘.")
            elif destination not in STATIONS:
                print(f"{LABELS[destination]} 미등록. --record {destination}로 저장해 줘.")
            elif destination == current:
                print("이미 이 지점에 있어.")
            else:
                print(f"[측정 구간] {current} → {destination}")
                payload.status()
                dispatch.travel(current, destination)
                current = destination
            continue
        try:
            if action == "load" and len(values) == 1:
                weight = finite_number(values[0])
                if weight <= 0:
                    raise ValueError("적재 무게는 0보다 커야 해. 공차 복원은 unload를 입력해 줘.")
                dispatch.require_station(current)
                payload.set_load(weight, DEFAULT_CARGO_OFFSET_M)
            elif action == "unload" and not values:
                dispatch.require_station(current)
                payload.set_load(0)
            elif action == "status" and not values:
                payload.status()
            else:
                print("사용법: call A / call DEPOT / load 350 / unload / status / quit")
        except (ValueError, RuntimeError, OverflowError) as error:
            print(f"[확인 필요] {error}", file=sys.stderr)


def record_factories(dispatch, positions, terminal, first):
    for key in "ABCDEFG"["ABCDEFG".index(first):]:
        while True:
            print(f"[공장 {key}] 주차 위치에서 정차하고 RViz를 Stop으로 전환한 뒤 Enter (Q 종료) > ",
                  end="", flush=True)
            line = terminal.readline()
            if not line or line.strip().lower() == "q":
                return
            if line.strip():
                continue
            try:
                pose = dispatch.capture_pose()
            except (RuntimeError, TimeoutError) as error:
                print(f"[공장 {key} 재시도] {error}")
                continue
            save_position(positions, key, pose)
            positions[key] = list(pose)
            print(f"[저장 완료] 공장 {key} | x={pose[0]:.3f}, y={pose[1]:.3f}, z={pose[2]:.3f}")
            break
    print(f"[좌표 저장 완료] {POSITIONS_FILE}")


def run_dispatch(args, positions):
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("asan_dispatch_7factories")
    dispatch = Dispatch(node)
    payload = None
    try:
        if args.record_sequence:
            with open("/dev/tty", encoding="utf-8") as terminal:
                record_factories(dispatch, positions, terminal, args.record_sequence)
            return 0
        if args.record:
            pose = dispatch.capture_pose()
            save_position(positions, args.record, pose)
            print(f"[저장 완료] {LABELS[args.record]} | x={pose[0]:.3f}, y={pose[1]:.3f}, z={pose[2]:.3f}")
            print(f"좌표 파일: {POSITIONS_FILE}")
            return 0

        dispatch.wait_for_pose_and_mode(require_route=True)
        current = min(STATIONS, key=lambda station: dispatch.position_status(station)[0])
        dispatch.require_station(current)
        payload = open_payload_session()
        with open("/dev/tty", encoding="utf-8") as terminal:
            run_commands(dispatch, terminal, current, payload)
        return 0
    except (KeyboardInterrupt, Exception) as error:
        print(f"\n[운송 중단] {error or '사용자가 중단했어.'}", file=sys.stderr)
        if dispatch.drive_requested and rclpy.ok():
            try:
                dispatch.ensure_stop()
                print("[STOP 확인] 차량 상태는 RViz에서도 확인해 줘.")
            except (KeyboardInterrupt, Exception) as stop_error:
                print(f"[STOP 확인 실패] RViz에서 Stop을 눌러줘. {stop_error}", file=sys.stderr)
        return 1
    finally:
        if payload is not None and not payload.matches(
            payload.last, (payload.empty_mass, payload.empty_center)
        ):
            print("[종료] 적재 물리값이 남아 있어. 다음 실행 전 새 공차 트럭을 띄워 줘.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    global POSITIONS_FILE
    parser = argparse.ArgumentParser(description="아산 박스트럭 집결지·A~G 호출 및 상·하차")
    parser.add_argument("--map", choices=(NEW_MAP,),
                        help="새 아산 맵의 집결지·공장 좌표 사용")
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--record", type=str.upper, choices=LABELS,
                         help="정차한 트럭의 위치와 방향을 집결지 또는 공장 좌표로 저장")
    actions.add_argument("--record-sequence", nargs="?", const="A", type=str.upper, choices=tuple("ABCDEFG"),
                         help="A~G 순서로 좌표를 저장. 중간부터 할 때는 시작 공장 지정")
    actions.add_argument("--list", action="store_true", help="등록한 목적지 표시")
    actions.add_argument("--spawn", action="store_true", help="저장된 집결지에 박스트럭 생성")
    actions.add_argument("--diagnose", action="store_true", help="CARLA 맵·트럭·집결지 확인")
    actions.add_argument("--record-carla-depot", action="store_true", help="CARLA에서 집결지 저장")
    args = parser.parse_args()
    if (args.spawn or args.diagnose or args.record_carla_depot) and not args.map:
        parser.error(f"CARLA 집결지 옵션은 --map {NEW_MAP}와 함께 사용해 줘.")
    if args.map:
        POSITIONS_FILE = CONFIG_DIR / f"ag_locations_{args.map}.json"

    def register_saved_stations(positions):
        for key, pose in positions.items():
            STATIONS[key] = (LABELS[key], tuple(pose[:3]), tuple(pose[3:]))

    try:
        if args.list:
            register_saved_stations(load_positions())
            show_stations()
            return 0

        CONFIG_DIR.mkdir(parents=True, exist_ok=True)
        with (CONFIG_DIR / "dispatch.lock").open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError("다른 배차 또는 좌표 저장 프로그램이 실행 중이야.") from None
            positions = load_positions()
            register_saved_stations(positions)
            if not args.map and not (args.record or args.record_sequence) and "DEPOT" not in STATIONS:
                raise RuntimeError("집결지 미등록. 집결지에서 --record DEPOT를 먼저 실행해 줘.")
            if args.map:
                carla, client, world = connect_carla(args.map)
                if args.diagnose:
                    show_carla_setup(world, positions)
                    return 0
                if args.record_carla_depot:
                    record_carla_depot(world, positions)
                    return 0
                if args.spawn:
                    show_carla_setup(world, positions)
                    if not world.get_blueprint_library().filter(TRUCK_MODEL):
                        raise RuntimeError("박스트럭 모델이 등록된 CARLA 실행본으로 새 아산 맵을 열어 줘.")
                    if "DEPOT" not in positions:
                        raise RuntimeError("집결지 미등록. start 파일을 --record-depot으로 먼저 실행해 줘.")
                    spawn_at_depot(carla, world, positions["DEPOT"])
                    return 0
                if not (args.record or args.record_sequence) and "DEPOT" not in STATIONS:
                    raise RuntimeError("집결지 미등록. 집결지에서 --record DEPOT를 먼저 실행해 줘.")
            return run_dispatch(args, positions)
    except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as error:
        print(f"[중단] {error or '사용자가 중단했어.'}", file=sys.stderr)
        return 1


sys.exit(main())
PY
ASAN_BUNDLED_DISPATCH

cat > "$launch_file" <<'ASAN_BUNDLED_LAUNCH'
"""Run the Asan box truck with CARLA pose as the localization source."""

import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import yaml

MAP_NAME = "AsanFactory02_Industrial"
SUPPORTED_MAP_NAMES = {MAP_NAME, "AsanFactory02"}
POSE = "/sensing/gnss/pose_with_covariance"
TWIST = "/sensing/vehicle_velocity_converter/twist_with_covariance"
ODOM = "/localization/kinematic_state"
ACCEL = "/localization/acceleration"
DIAG_NODE = "/carla_pose_guard"
DIAG_NAME = "pose_streams"
POSE_UNIT = "/autoware/localization/carla_pose_streams"
NDT_NAMESPACE = "/ndt_check"
NDT_TRIGGER = NDT_NAMESPACE + "/trigger_node"


def prepare_graph(source, destination):
    graph = yaml.safe_load(source.read_text().replace("$(dirname)", str(source.parent)))
    units = graph["units"]
    by_path = {unit["path"]: unit for unit in units if "path" in unit}
    root = "/autoware/localization"
    state = root + "/state"
    ndt = root + "/scan_matching_status"
    if root not in by_path or state not in by_path or ndt not in by_path:
        raise RuntimeError(f"Unsupported CARLA localization diagnostic layout: {source}")
    by_path[root]["list"] = [
        {"type": "link", "link": state},
        {"type": "link", "link": POSE_UNIT},
    ]
    old = {ndt, root + "/accuracy", root + "/sensor_fusion_status"}
    graph["units"] = [unit for unit in units if unit.get("path") not in old]
    graph["units"].append({
        "path": POSE_UNIT, "type": "diag", "node": DIAG_NODE,
        "name": DIAG_NAME, "timeout": 3.0,
    })
    destination.write_text(yaml.safe_dump(graph, sort_keys=False))


def override_xml(source, destination, argument, value):
    tree = ET.ElementTree(ET.fromstring(
        source.read_text().replace("$(dirname)", str(source.parent))
    ))
    args = [arg for arg in tree.iter("arg") if arg.get("name") == argument]
    if len(args) != 1:
        raise RuntimeError(f"Expected one {argument} argument in {source}")
    key = "value" if "value" in args[0].attrib else "default"
    args[0].set(key, str(value))
    tree.write(destination, encoding="utf-8", xml_declaration=True)


def generate_launch_description():
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import (
        DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
        OpaqueFunction, RegisterEventHandler,
    )
    from launch.event_handlers import OnShutdown
    from launch.launch_description_sources import AnyLaunchDescriptionSource
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    aw = Path(get_package_share_directory("autoware_launch"))
    truck = Path(get_package_share_directory("box_truck_carla_support"))
    accel = Path(get_package_share_directory("autoware_twist2accel"))

    def include(path, **arguments):
        return GroupAction([IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(path)),
            launch_arguments=arguments.items(),
        )])

    def setup(context):
        map_path = Path(LaunchConfiguration("map_path").perform(context)).expanduser()
        ndt_enabled = LaunchConfiguration("ndt_check").perform(context) == "true"
        if map_path.name not in SUPPORTED_MAP_NAMES or not (map_path / "lanelet2_map.osm").is_file():
            raise RuntimeError(f"Expected an Asan map directory: {map_path}")
        temp = TemporaryDirectory(prefix="asan_carla_gnss_")
        folder = Path(temp.name)
        graph = folder / "autoware-carla-gnss.yaml"
        prepare_graph(aw / "config/system/diagnostics/autoware-carla.yaml", graph)

        mapping = yaml.safe_load((truck / "config/sensor_mapping.yaml").read_text())
        gnss = mapping["sensor_mappings"]["gnss_link"]["ros_config"]
        if gnss["topic"] != POSE or gnss["frame_id"] != "map":
            raise RuntimeError("Unexpected truck GNSS topic or frame")
        gnss["frequency_hz"] = 10
        mapping_file = folder / "sensor_mapping.yaml"
        mapping_file.write_text(yaml.safe_dump(mapping, sort_keys=False))

        bridge = folder / "truck_bridge.launch.xml"
        override_xml(truck / "launch/truck_bridge.launch.xml", bridge,
                     "sensor_mapping_file", mapping_file)
        sim = folder / "e2e_simulator.launch.xml"
        override_xml(aw / "launch/e2e_simulator.launch.xml", sim,
                     "diagnostic_graph_aggregator_graph_path", graph)

        actions = [
            RegisterEventHandler(OnShutdown(
                on_shutdown=[OpaqueFunction(function=lambda context: temp.cleanup())]
            )),
            include(bridge, map_path=str(map_path), allow_actuation="true",
                    use_light_weight_sensor_mapping="false", use_e2e_planning="false"),
            include(sim, map_path=str(map_path), data_path=LaunchConfiguration("data_path"),
                    rviz="true", rviz_config=str(aw / "rviz/autoware.rviz"),
                    vehicle_model="box_truck", sensor_model="box_truck_sensor_kit",
                    simulator_type="carla", launch_simulator_interface="false",
                    launch_vehicle_interface="false", localization="false"),
            Node(package="autoware_carla_interface", executable="carla_state_publisher",
                 name="carla_state_publisher", output="screen",
                 parameters=[{"use_sim_time": True, "frame_id": "map",
                              "child_frame_id": "base_link", "publish_tf": True,
                              "max_time_diff_sec": 0.3}],
                 remappings=[("~/input/pose_with_covariance", POSE),
                             ("~/input/twist_with_covariance", TWIST),
                             ("~/output/odometry", ODOM)]),
            Node(package="autoware_twist2accel", executable="autoware_twist2accel_node",
                 name="twist2accel", output="screen",
                 parameters=[str(accel / "config/twist2accel.param.yaml"),
                             {"use_sim_time": True, "use_odom": False,
                              "accel_lowpass_gain": 0.5}],
                 remappings=[("input/twist", TWIST), ("output/accel", ACCEL)]),
        ]
        watchdog_cmd = [sys.executable, str(Path(__file__).resolve()), "--watchdog"]
        if ndt_enabled:
            ndt = Path(get_package_share_directory("autoware_ndt_scan_matcher"))
            actions.append(Node(
                package="autoware_ndt_scan_matcher", executable="autoware_ndt_scan_matcher_node",
                namespace=NDT_NAMESPACE, output="screen",
                parameters=[str(ndt / "config/ndt_scan_matcher.param.yaml"),
                            {"use_sim_time": True, "frame.ndt_base_frame": "ndt_check_base_link"}],
                remappings=[("points_raw", "/sensing/lidar/concatenated/pointcloud"),
                            ("ekf_pose_with_covariance", POSE),
                            ("pcd_loader_service", "/map/get_differential_pointcloud_map"),
                            ("trigger_node_srv", NDT_TRIGGER)],
            ))
            watchdog_cmd.append("--activate-ndt")
        actions.append(ExecuteProcess(
            cmd=[*watchdog_cmd, "--ros-args", "-p", "use_sim_time:=true"],
            output="screen",
        ))
        return actions

    home = Path.home()
    return LaunchDescription([
        DeclareLaunchArgument("map_path", default_value=str(
            home / "asan_mapping/lidar_test" / MAP_NAME)),
        DeclareLaunchArgument("data_path", default_value=str(home / "autoware_data/ml_models")),
        DeclareLaunchArgument("ndt_check", default_value="false", choices=["true", "false"],
                              description="Run and activate the isolated NDT comparison node"),
        OpaqueFunction(function=setup),
    ])


def watchdog(activate_ndt, ros_args):
    from math import isfinite
    from time import monotonic

    import rclpy
    from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    from geometry_msgs.msg import AccelWithCovarianceStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_srvs.srv import SetBool
    from tf2_msgs.msg import TFMessage

    rclpy.init(args=[sys.argv[0], *ros_args])
    node = rclpy.create_node(DIAG_NODE.lstrip("/"))
    diag_pub = node.create_publisher(DiagnosticArray, "/diagnostics", 10)
    init_pub = node.create_publisher(
        LocalizationInitializationState, "/localization/initialization_state",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    samples = {}
    ndt_client = node.create_client(SetBool, NDT_TRIGGER) if activate_ndt else None
    ndt_request = None
    ndt_retry_at = 0.0

    def record(name, stamp, valid):
        time_key = (stamp.sec, stamp.nanosec)
        previous = samples.get(name)
        if not valid or time_key == (0, 0):
            samples.pop(name, None)
        elif previous is None or previous[0] != time_key:
            samples[name] = (time_key, monotonic())

    def valid_pose(point, q):
        values = (point.x, point.y, point.z, q.x, q.y, q.z, q.w)
        return all(map(isfinite, values)) and 0.95 < sum(v*v for v in values[3:]) < 1.05

    def on_pose(msg):
        p = msg.pose.pose
        record("CARLA pose", msg.header.stamp,
               msg.header.frame_id == "map" and valid_pose(p.position, p.orientation))

    def on_odom(msg):
        p = msg.pose.pose
        record("odometry", msg.header.stamp, msg.header.frame_id == "map"
               and msg.child_frame_id == "base_link" and valid_pose(p.position, p.orientation)
               and isfinite(msg.twist.twist.linear.x))

    def on_tf(msg):
        for transform in msg.transforms:
            if transform.header.frame_id == "map" and transform.child_frame_id == "base_link":
                tf = transform.transform
                record("map -> base_link", transform.header.stamp,
                       valid_pose(tf.translation, tf.rotation))

    def on_accel(msg):
        record("acceleration", msg.header.stamp, isfinite(msg.accel.accel.linear.x))

    def report():
        nonlocal ndt_client, ndt_request, ndt_retry_at
        now = monotonic()
        missing = [name for name in ("CARLA pose", "odometry", "map -> base_link", "acceleration")
                   if name not in samples or now - samples[name][1] > 2.0]
        stamp = node.get_clock().now().to_msg()
        state = LocalizationInitializationState()
        state.stamp = stamp
        state.state = state.UNINITIALIZED if missing else state.INITIALIZED
        init_pub.publish(state)

        status = DiagnosticStatus()
        status.name = f"{DIAG_NODE}: {DIAG_NAME}"
        status.hardware_id = "CARLA"
        status.level = DiagnosticStatus.ERROR if missing else DiagnosticStatus.OK
        status.message = "Missing/stale: " + ", ".join(missing) if missing else "Fresh CARLA pose"
        report_msg = DiagnosticArray()
        report_msg.header.stamp = stamp
        report_msg.status = [status]
        diag_pub.publish(report_msg)

        if ndt_client is None:
            return
        if ndt_request is not None:
            if ndt_request.done():
                try:
                    response = ndt_request.result()
                    if response.success:
                        node.get_logger().info("NDT comparison activated: /ndt_check")
                        ndt_client = None
                    else:
                        node.get_logger().warning(f"NDT activation rejected: {response.message}")
                except Exception as exc:
                    node.get_logger().warning(f"NDT activation failed: {exc}")
                ndt_request = None
            elif now >= ndt_retry_at:
                ndt_client.remove_pending_request(ndt_request)
                ndt_request = None
                node.get_logger().warning("NDT activation timed out. Retrying.")
        elif not missing and now >= ndt_retry_at and ndt_client.service_is_ready():
            ndt_request = ndt_client.call_async(SetBool.Request(data=True))
            ndt_retry_at = now + 5.0

    for msg_type, topic, callback in (
        (PoseWithCovarianceStamped, POSE, on_pose), (Odometry, ODOM, on_odom),
        (TFMessage, "/tf", on_tf), (AccelWithCovarianceStamped, ACCEL, on_accel),
    ):
        node.create_subscription(msg_type, topic, callback, qos_profile_sensor_data)
    node.create_timer(0.25, report, clock=Clock(clock_type=ClockType.STEADY_TIME))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__" and sys.argv[1:2] == ["--watchdog"]:
    args = sys.argv[2:]
    activate_ndt = args[:1] == ["--activate-ndt"]
    watchdog(activate_ndt, args[1:] if activate_ndt else args)
ASAN_BUNDLED_LAUNCH

if [[ "${1:-}" == --record-depot ]]; then
  bash "$dispatch" --map "$map_name" --record-carla-depot
  exit
fi
if [[ "${1:-}" == --diagnose ]]; then
  bash "$dispatch" --map "$map_name" --diagnose
  exit
fi

downloads="$(xdg-user-dir DOWNLOAD)"
map_dir="$HOME/autoware_data/maps/$map_name"
for filename in lanelet2_map.osm pointcloud_map_0p6m.pcd map_projector_info.yaml; do
  if [[ ! -s "$downloads/$filename" ]]; then
    echo "다운로드 폴더에 새 지도 파일이 필요해: $downloads/$filename" >&2
    exit 1
  fi
done

source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/local_setup.bash"
source "$HOME/box_truck_autoware_ws/install/local_setup.bash"

mkdir -p -- "$map_dir"
exec 9>"$map_dir/.startup.lock"
if ! flock -n 9; then
  echo "새 아산 맵 실행 스크립트가 이미 실행 중이야." >&2
  exit 1
fi

if ! python3 - "$downloads/lanelet2_map.osm" "$runtime_dir/right_corner.osm" <<'ASAN_CORNER_MAP'
import os
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile
from xml.etree import ElementTree as ET

source, destination = map(Path, sys.argv[1:])
expected_refs = ('635', '3513', '3514', '3515', '3516', '3517', '3518', '3519', '3520', '3521', '3522', '607')
# Known input variants of the ten interior points.
corner_coordinates = {
    '3513': (
        ('36.9062489219', '127.0692665312', '631.6913', '265.6355'),
        ('36.9062488595', '127.0692664946', '631.6880', '265.6286'),
        ('36.9062478397', '127.0692662800', '631.6689', '265.5154'),
    ),
    '3514': (
        ('36.9062490910', '127.0692657232', '631.6192', '265.6543'),
        ('36.9062486225', '127.0692670825', '631.7404', '265.6023'),
        ('36.9062463589', '127.0692661513', '631.6574', '265.3511'),
    ),
    '3515': (
        ('36.9062499335', '127.0692635577', '631.4263', '265.7478'),
        ('36.9062483026', '127.0692674562', '631.7737', '265.5668'),
        ('36.9062448920', '127.0692658556', '631.6311', '265.1883'),
    ),
    '3516': (
        ('36.9062513071', '127.0692614109', '631.2349', '265.9002'),
        ('36.9062478277', '127.0692677075', '631.7961', '265.5141'),
        ('36.9062434322', '127.0692655092', '631.6002', '265.0263'),
    ),
    '3517': (
        ('36.9062522822', '127.0692603642', '631.1416', '266.0084'),
        ('36.9062469905', '127.0692677893', '631.8034', '265.4212'),
        ('36.9062419740', '127.0692651529', '631.5685', '264.8645'),
    ),
    '3518': (
        ('36.9062520709', '127.0692604705', '631.1511', '265.9849'),
        ('36.9062454146', '127.0692674559', '631.7737', '265.2463'),
        ('36.9062405138', '127.0692648088', '631.5378', '264.7024'),
    ),
    '3519': (
        ('36.9062504913', '127.0692612208', '631.2180', '265.8097'),
        ('36.9062429312', '127.0692665154', '631.6899', '264.9707'),
        ('36.9062390495', '127.0692644933', '631.5097', '264.5399'),
    ),
    '3520': (
        ('36.9062477224', '127.0692621386', '631.2998', '265.5024'),
        ('36.9062401000', '127.0692653683', '631.5877', '264.6565'),
        ('36.9062375797', '127.0692642209', '631.4855', '264.3768'),
    ),
    '3521': (
        ('36.9062440197', '127.0692629112', '631.3687', '265.0915'),
        ('36.9062375725', '127.0692645097', '631.5112', '264.3760'),
        ('36.9062361037', '127.0692640068', '631.4664', '264.2130'),
    ),
    '3522': (
        ('36.9062396641', '127.0692634892', '631.4202', '264.6081'),
        ('36.9062352549', '127.0692639877', '631.4647', '264.1188'),
        ('36.9062346219', '127.0692638686', '631.4541', '264.0486'),
    ),
}
# RViz map point (631.3002, 265.0977) selects the inside of turn 3525.
# The previous widened edge folded back from its shared entry point.
widened_coordinates = {
    '635': ('36.9062489827', '127.0692654297', '631.5931', '265.6423'),
    '3513': ('36.9062489533', '127.0692654522', '631.5951', '265.6390'),
    '3514': ('36.9062489533', '127.0692643963', '631.5010', '265.6390'),
    '3515': ('36.9062490167', '127.0692594256', '631.0580', '265.6460'),
    '3516': ('36.9062489990', '127.0692540284', '630.5770', '265.6440'),
    '3517': ('36.9062487829', '127.0692508080', '630.2900', '265.6200'),
    '3518': ('36.9062471610', '127.0692505835', '630.2700', '265.4400'),
    '3519': ('36.9062439169', '127.0692516940', '630.3690', '265.0800'),
    '3520': ('36.9062412135', '127.0692536798', '630.5460', '264.7800'),
    '3521': ('36.9062385101', '127.0692563680', '630.7856', '264.4800'),
    '3522': ('36.9062358066', '127.0692599629', '631.1060', '264.1800'),
}
# Move the shared right-hand entry along the existing approach boundary,
# then join it to the widened edge without doubling back.
joined_coordinates = {
    **widened_coordinates,
    '635': ('36.9062491895', '127.0692497982', '630.2000', '265.6651'),
    '3513': ('36.9062490781', '127.0692499787', '630.2161', '265.6527'),
    '3514': ('36.9062487914', '127.0692501315', '630.2297', '265.6209'),
    '3515': ('36.9062483929', '127.0692502624', '630.2414', '265.5767'),
    '3516': ('36.9062479460', '127.0692503774', '630.2516', '265.5271'),
    '3517': ('36.9062475142', '127.0692504825', '630.2610', '265.4792'),
}

data = source.read_bytes()
root = ET.fromstring(data)
way = root.find("way[@id='3524']")
lanelet = root.find("relation[@id='3525']")
approach = root.find("way[@id='637']")
approach_lanelet = root.find("relation[@id='638']")
if (way is None or tuple(nd.get("ref") for nd in way.findall("nd")) != expected_refs
        or lanelet is None
        or lanelet.find("member[@type='way'][@ref='3524'][@role='right']") is None
        or approach is None
        or tuple(nd.get("ref") for nd in approach.findall("nd")[-2:]) != ('634', '635')
        or approach_lanelet is None
        or approach_lanelet.find("member[@type='way'][@ref='637'][@role='right']") is None):
    raise SystemExit("[지도] 이 OSM에서 우회전 경계 3524를 확인하지 못했어. 다운로드 폴더의 아산 지도를 확인해 줘.")
way_owners = {"3524": lanelet, "637": approach_lanelet}
if any(way_owners.get(member.get("ref"), relation) is not relation
       for relation in root.findall("relation") for member in relation.findall("member[@type='way']")) or any(
           (ref in corner_coordinates and other is not way)
           or (ref == '635' and other not in (way, approach))
           for other in root.findall("way") for ref in (nd.get("ref") for nd in other.findall("nd"))):
    raise SystemExit("[지도] 우회전 3525의 안쪽 경계가 다른 곳과 공유돼 있어. 확폭을 건너뛰어.")

edited = 0
for node_id, joined in joined_coordinates.items():
    node = root.find(f"node[@id='{node_id}']")
    if node is None:
        raise SystemExit(f"[지도] 우회전 경계 점 {node_id}가 없어.")
    x, y = (node.find(f"tag[@k='local_{axis}']") for axis in ("x", "y"))
    if x is None or y is None:
        raise SystemExit(f"[지도] 우회전 경계 점 {node_id}의 로컬 좌표가 없어.")
    actual = tuple(float(value) for value in (node.get("lat"), node.get("lon"), x.get("v"), y.get("v")))
    if actual == tuple(map(float, joined)):
        continue
    known_variants = (*corner_coordinates.get(node_id, ()), widened_coordinates[node_id])
    if actual not in tuple(tuple(map(float, variant)) for variant in known_variants):
        raise SystemExit(f"[지도] 우회전 경계 점 {node_id}가 다른 버전의 좌표야. 자동 수정하지 않았어.")
    lat, lon, local_x, local_y = joined
    node.set("lat", lat)
    node.set("lon", lon)
    x.set("v", local_x)
    y.set("v", local_y)
    edited += 1

if edited:
    data = ET.tostring(root, encoding="utf-8", xml_declaration=True)

with NamedTemporaryFile(dir=destination.parent, delete=False) as stream:
    temporary = Path(stream.name)
    try:
        stream.write(data)
        stream.close()
        temporary.chmod(0o644)
        os.replace(temporary, destination)
    finally:
        temporary.unlink(missing_ok=True)

print(f"[지도] 우회전 3525 안쪽 확폭 완료 · 경계 돌출부 제거 완료 ({edited}개 경계점 적용)")
ASAN_CORNER_MAP
then
  echo "[지도] 우회전 3525 보정을 적용하지 못해 다운로드 폴더의 경계를 사용해." >&2
fi

python3 - "$downloads/lanelet2_map.osm" "$runtime_dir/right_corner.osm" "$map_dir/lanelet2_map.osm" <<'ASAN_LEFT_TURN_MAP'
from hashlib import sha256
from math import ceil, comb, dist
import sys
from pathlib import Path
from tempfile import NamedTemporaryFile
from xml.etree import ElementTree as ET

# Bezier paths fitted inside the existing Asan lane boundaries.
APPROACH = (
    (637.542800, 246.090700), (637.743608, 249.674786),
    (637.944415, 253.258873), (639.254757, 256.784663),
    (639.220931, 260.374211), (639.187105, 263.963759),
)
LEFT_TURN = (
    APPROACH[-1], (639.168364, 265.952497), (639.161463, 266.684802),
    (638.830295, 270.044394), (636.413038, 271.250295), (634.985932, 272.517312),
    (632.450576, 272.556921), (631.696600, 272.568700),
)
# Checked against the A–G map. Each fingerprint covers ordered border refs and XY.
LANES = (
    ("625", ("623", "624"), "df86503e4816df943893be60cbfca0b2eacb9a63dc851cd561a91bd49b83545a", APPROACH),
    ("3502", ("3500", "3501"), "e22e7f97d11d447da4a8dbde270a4575fef89dcf04cfd72dcafc47af090a35ec", LEFT_TURN),
)


def bezier(points, t):
    n = len(points) - 1
    weights = [comb(n, i) * t**i * (1-t)**(n-i) for i in range(n+1)]
    return tuple(sum(a * p[k] for a, p in zip(weights, points)) for k in (0, 1))


def sample(points):
    length = sum(dist(a, b) for a, b in zip(points, points[1:]))
    count = ceil(2 * length / 0.35)
    return [bezier(points, i / count) for i in range(count + 1)]


def tag_value(node, key):
    tag = node.find(f"tag[@k='{key}']")
    return None if tag is None else tag.get("v")


def fingerprint(nodes, ways, ids):
    values = []
    for way_id in ids:
        for nd in ways[way_id].findall("nd"):
            ref = nd.get("ref")
            node = nodes[ref]
            values.append((ref, float(tag_value(node, "local_x")), float(tag_value(node, "local_y"))))
    return sha256(repr(values).encode()).hexdigest()


def fit_projection(nodes):
    # The Local projector uses local_x/local_y. Keep lat/lon consistent with
    # the neighboring original points for map editors and viewers.
    origin = nodes["618"]
    x0, y0 = [float(tag_value(origin, "local_" + key)) for key in "xy"]
    a, b = nodes["622"], nodes["617"]
    dx1, dy1 = [float(tag_value(a, "local_" + key)) - v for key, v in zip("xy", (x0, y0))]
    dx2, dy2 = [float(tag_value(b, "local_" + key)) - v for key, v in zip("xy", (x0, y0))]
    det = dx1*dy2 - dx2*dy1

    def coefficients(key):
        z0 = float(origin.get(key))
        dz1, dz2 = float(a.get(key)) - z0, float(b.get(key)) - z0
        return z0, (dz1*dy2 - dz2*dy1)/det, (dx1*dz2 - dx2*dz1)/det

    lat, lon = coefficients("lat"), coefficients("lon")
    return lambda x, y: [v + m * (x - x0) + n * (y - y0) for v, m, n in (lat, lon)]


def patch_left(root):
    nodes, ways, relations = [{el.get("id"): el for el in root.findall(kind)}
                                for kind in ("node", "way", "relation")]
    for lane_id, ids, expected, _ in LANES:
        lane = relations[lane_id]
        refs = tuple(lane.find(f"member[@type='way'][@role='{side}']").get("ref")
                     for side in ("left", "right"))
        if refs != ids or fingerprint(nodes, ways, ids) != expected:
            raise ValueError(f"차로 {lane_id} 경계가 확인한 아산 지도와 달라")
        if lane.find("member[@role='centerline']") is not None:
            raise ValueError(f"차로 {lane_id}에 이미 지정된 중심선이 있어")
        if lane.find("tag[@k='speed_limit']") is None:
            raise ValueError(f"차로 {lane_id}의 제한속도 태그를 찾지 못했어")
    if tag_value(relations["3502"], "turn_direction") != "left":
        raise ValueError("차로 3502가 좌회전 차로로 지정되어 있지 않아")

    project = fit_projection(nodes)
    largest_id = max(int(element.get("id")) for element in root if element.get("id") is not None)
    initial_way = next(i for i, el in enumerate(root) if el.tag == "way")
    new_nodes, new_ways = [], []

    def allocate(tag, **attributes):
        nonlocal largest_id
        largest_id += 1
        return ET.Element(tag, {"id": str(largest_id), "visible": "true", "version": "1", **attributes})

    previous_ref = None
    for lane_id, _, _, controls in LANES:
        lane = relations[lane_id]
        line = allocate("way")
        for i, (x, y) in enumerate(sample(controls)):
            if i == 0 and previous_ref is not None:
                ref = previous_ref
            else:
                lat, lon = project(x, y)
                node = allocate("node", lat=f"{lat:.11f}", lon=f"{lon:.11f}")
                for key, value in (("ele", "0.0"), ("local_x", f"{x:.6f}"), ("local_y", f"{y:.6f}")):
                    ET.SubElement(node, "tag", k=key, v=value)
                new_nodes.append(node)
                ref = node.get("id")
            ET.SubElement(line, "nd", ref=ref)
        previous_ref = ref
        new_ways.append(line)
        lane.insert(len(lane.findall("member")), ET.Element(
            "member", type="way", ref=line.get("id"), role="centerline"
        ))
        lane.find("tag[@k='speed_limit']").set("v", "8")
    root[initial_way:initial_way] = new_nodes
    initial_relation = next(i for i, el in enumerate(root) if el.tag == "relation")
    root[initial_relation:initial_relation] = new_ways


def main():
    source, right_fixed, destination = map(Path, sys.argv[1:])
    data = right_fixed.read_bytes() if right_fixed.is_file() else source.read_bytes()
    root = ET.fromstring(data)
    if root.tag != "osm" or not root.findall("relation"):
        raise ValueError(f"Lanelet2 지도 형식을 확인해 줘. {source}")
    try:
        patch_left(root)
    except (ValueError, KeyError, AttributeError) as error:
        print(f"[지도] 좌회전 보정 생략. {error}. 현재 지도로 시작해.", file=sys.stderr)
    else:
        data = ET.tostring(root, encoding="utf-8", xml_declaration=True)
        print("[지도] 좌회전 3502와 진입 차로 625 보정 적용 (8 km/h)")
    with NamedTemporaryFile(dir=destination.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(data)
            stream.close()
            temporary.chmod(0o644)
            temporary.replace(destination)
        finally:
            temporary.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
ASAN_LEFT_TURN_MAP
install -m 644 -- "$downloads/map_projector_info.yaml" "$map_dir/"
install -m 644 -- "$downloads/pointcloud_map_0p6m.pcd" "$map_dir/pointcloud_map.pcd"

python3 - "$map_dir/map_projector_info.yaml" <<'PY'
import sys
import yaml

with open(sys.argv[1], encoding="utf-8") as stream:
    config = yaml.safe_load(stream)
if not isinstance(config, dict) or config.get("projector_type") != "Local":
    raise SystemExit("집결지 좌표 변환에는 새 아산 맵의 Local 좌표계 설정이 필요해.")
PY

bash "$dispatch" --map "$map_name" --spawn

if ! hide_white_signals; then
  echo "[신호등] 흰색 장식 신호등을 숨기지 못했어. 위 오류를 확인해 줘." >&2
fi

boost_pattern='[p]ython3[[:space:]].*[/]auto_boost_boxtruck[.]py([[:space:]]|$)'
if pkill -TERM -f "$boost_pattern"; then
  echo "기존 박스트럭 부스터 프로세스 종료"
fi

python3 -u - "$map_dir/lanelet2_map.osm" "$map_name" <<'PY' &
from math import hypot
import sys
import xml.etree.ElementTree as ET

import carla
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from autoware_perception_msgs.msg import (
    TrafficLightElement, TrafficLightGroup, TrafficLightGroupArray,
)

root = ET.parse(sys.argv[1]).getroot()
points = {}
for point in root.findall("node"):
    tags = {tag.get("k"): tag.get("v") for tag in point.findall("tag")}
    if "local_x" in tags and "local_y" in tags:
        points[point.get("id")] = (float(tags["local_x"]), float(tags["local_y"]))

ways = {
    way.get("id"): [nd.get("ref") for nd in way.findall("nd")]
    for way in root.findall("way")
}
client = carla.Client("127.0.0.1", 2000)
client.set_timeout(10.0)
world = client.get_world()
map_name = world.get_map().name
if map_name.rsplit("/", 1)[-1] != sys.argv[2]:
    raise SystemExit(f"[신호등] 실행 중인 CARLA 맵을 확인해 줘. 현재 맵: {map_name}")

lights = {
    actor.id: actor for actor in world.get_actors()
    if isinstance(actor, carla.TrafficLight)
}
if not lights:
    raise SystemExit("[신호등] CARLA에서 신호등 액터를 찾지 못했어.")

positions = {}
for actor_id, light in lights.items():
    try:
        boxes = light.get_light_boxes()
    except RuntimeError:
        boxes = []
    locations = [box.location for box in boxes] or [light.get_location()]
    positions[actor_id] = [(p.x, -p.y) for p in locations]


def match_head(way_id):
    xy = [points[ref] for ref in ways.get(way_id, ()) if ref in points]
    if not xy:
        return None

    x = sum(p[0] for p in xy) / len(xy)
    y = sum(p[1] for p in xy) / len(xy)
    candidates = sorted(
        (min(hypot(x - px, y - py) for px, py in locations), actor_id)
        for actor_id, locations in positions.items()
    )
    distance, actor_id = candidates[0]
    if distance > 5.0:
        return None
    if len(candidates) > 1 and candidates[1][0] - distance < 1.0:
        return None
    return actor_id


groups = {}
for relation in root.findall("relation"):
    tags = {tag.get("k"): tag.get("v") for tag in relation.findall("tag")}
    if tags.get("subtype") != "traffic_light":
        continue
    group_id = int(relation.get("id"))
    if group_id == 7757 and relation.find("member[@ref='7756'][@role='ref_line']") is not None:
        # The Lanelet2 stop line matches OpenDRIVE road 420, lane -1.
        # Its signal head is offset from the Lanelet2 head geometry.
        signal_id = "M1_6"
        try:
            signal = world.get_traffic_light_from_opendrive_id(signal_id)
        except RuntimeError:
            signal = None
        if signal is not None and signal.id in lights:
            groups[group_id] = {signal.id}
            print(f"[신호등] 그룹 {group_id} ↔ CARLA {signal_id} 직접 연결 (액터 {signal.id})")
        else:
            groups[group_id] = {None}
            print(f"[신호등] 그룹 {group_id}의 CARLA 신호 {signal_id}를 찾지 못했어.", file=sys.stderr)
        continue
    groups[group_id] = {
        match_head(member.get("ref"))
        for member in relation.findall("member")
        if member.get("role") == "refers" and member.get("type") == "way"
    } or {None}

if not groups:
    raise SystemExit("[신호등] Lanelet2 지도에서 신호등 그룹을 찾지 못했어.")

matched = sum(None not in ids for ids in groups.values())
print(f"[신호등] CARLA {len(lights)}개 | 지도 그룹 연결 {matched}/{len(groups)}개")
if matched < len(groups):
    print("[신호등] 미연결 그룹:",
          ", ".join(str(group) for group, ids in sorted(groups.items()) if None in ids))

rclpy.init()
node = rclpy.create_node("asan_carla_signal_bridge")
publisher = node.create_publisher(
    TrafficLightGroupArray,
    "/perception/traffic_light_recognition/external/traffic_signals",
    10,
)
red = carla.TrafficLightState.Red
yellow = carla.TrafficLightState.Yellow
green = carla.TrafficLightState.Green
last_stamp = None


def publish_signals(clock):
    global last_stamp
    stamp = clock.clock
    now = stamp.sec * 1_000_000_000 + stamp.nanosec
    if last_stamp is not None and 0 <= now - last_stamp < 100_000_000:
        return
    if last_stamp is None:
        print("[신호등] /clock 수신, CARLA 신호 전달 시작")
    last_stamp = now

    states = {
        actor_id: light.get_state() if light.is_alive else None
        for actor_id, light in lights.items()
    }
    output = TrafficLightGroupArray()
    output.stamp = stamp
    for group_id, actor_ids in sorted(groups.items()):
        colors = {states.get(actor_id) for actor_id in actor_ids}
        element = TrafficLightElement()
        element.color = TrafficLightElement.UNKNOWN
        if red in colors:
            element.color = TrafficLightElement.RED
        elif yellow in colors:
            element.color = TrafficLightElement.AMBER
        elif colors == {green}:
            element.color = TrafficLightElement.GREEN

        known = element.color != TrafficLightElement.UNKNOWN
        element.shape = TrafficLightElement.CIRCLE if known else TrafficLightElement.UNKNOWN
        element.status = TrafficLightElement.SOLID_ON if known else TrafficLightElement.UNKNOWN
        element.confidence = 1.0 if known else 0.0
        group = TrafficLightGroup()
        group.traffic_light_group_id = group_id
        group.elements = [element]
        output.traffic_light_groups.append(group)
    publisher.publish(output)


subscription = node.create_subscription(
    Clock, "/clock", publish_signals, qos_profile_sensor_data
)
print("[신호등] 시뮬레이션 시계 대기 중")
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
PY
signal_pid=$!

python3 -u - <<'ASAN_SELF_CROP' &
import sys

import rclpy
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.parameter import Parameter

filter_node = "/sensing/lidar/crop_box_filter_self"
bounds = {
    "min_x": -1.6793996860766214,
    "max_x": 5.651170058033486,
    "min_y": -1.1631652116775513,
    "max_y": 1.1631652116775513,
    "min_z": 0.0,
    "max_z": 3.05,
    "negative": True,
}


def call(node, client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
    if not future.done():
        future.cancel()
        raise RuntimeError("파라미터 서비스 응답 시간 초과")
    return future.result()


def apply(node):
    setter = node.create_client(SetParametersAtomically, filter_node + "/set_parameters_atomically")
    getter = node.create_client(GetParameters, filter_node + "/get_parameters")
    print("[LiDAR] 차체 제거 필터가 뜨기를 기다리는 중")
    if not setter.wait_for_service(timeout_sec=90.0) or not getter.wait_for_service(timeout_sec=8.0):
        raise RuntimeError(f"{filter_node} 서비스에 연결하지 못했어.")

    frames = GetParameters.Request(names=["input_frame", "output_frame"])
    frame_values = call(node, getter, frames).values
    if [value.string_value for value in frame_values] != ["base_link", "base_link"]:
        raise RuntimeError("차체 제거 필터의 좌표계가 base_link가 아니야.")

    params = [Parameter(name, value=value).to_parameter_msg() for name, value in bounds.items()]
    response = call(node, setter, SetParametersAtomically.Request(parameters=params))
    if not response.result.successful:
        raise RuntimeError(response.result.reason or "필터가 설정을 거부했어.")

    actual = call(node, getter, GetParameters.Request(names=list(bounds))).values
    if list(actual) != [param.value for param in params]:
        raise RuntimeError("필터가 돌려준 경계값이 요청한 값과 달라.")
    print("[LiDAR] 박스트럭 차체 제거 범위 적용 완료 (max_z=3.05 m)")


rclpy.init()
node = rclpy.create_node("asan_boxtruck_self_crop_startup")
try:
    apply(node)
except RuntimeError as error:
    print(f"[LiDAR] 차체 제거 범위 적용 실패: {error}", file=sys.stderr)
    raise SystemExit(1) from None
finally:
    node.destroy_node()
    rclpy.try_shutdown()
ASAN_SELF_CROP
crop_pid=$!

# Let the standard stack start first. Bring up the fallback only if its output has no publisher.
python3 -u - <<'ASAN_OCCUPANCY_GRID' &
from pathlib import Path
import re
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from ament_index_python.resources import get_resource
from launch import LaunchDescription, LaunchService
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener


RAW = "/sensing/lidar/concatenated/pointcloud"
OBSTACLES = "/perception/obstacle_segmentation/single_frame/pointcloud"
GRID = "/perception/occupancy_grid_map/map"
NAMESPACE = "/perception/occupancy_grid_map"
GRID_PACKAGES = ("autoware_probabilistic_occupancy_grid_map", "probabilistic_occupancy_grid_map")


def package_dirs(*names):
    for name in names:
        try:
            yield Path(get_package_share_directory(name))
        except PackageNotFoundError:
            continue


def find_component():
    for package in GRID_PACKAGES:
        try:
            resource, _ = get_resource("rclcpp_components", package)
        except LookupError:
            continue
        for record in resource.splitlines():
            plugin, separator, _ = record.partition(";")
            class_name = re.sub(r"[^a-z0-9]", "", plugin.rsplit("::", 1)[-1].lower())
            if separator and class_name in (
                "pointcloudbasedoccupancygridmap", "pointcloudbasedoccupancygridmapnode"
            ):
                return package, plugin.strip()
    raise RuntimeError("설치된 점유격자 패키지에서 PointcloudBasedOccupancyGridMap 컴포넌트를 찾지 못했어.")


def read_parameters(param_file):
    def parameter_blocks(node):
        if isinstance(node, dict):
            for name, value in node.items():
                if name == "ros__parameters" and isinstance(value, dict):
                    yield value
                else:
                    yield from parameter_blocks(value)

    blocks = list(parameter_blocks(yaml.safe_load(param_file.read_text())))
    if len(blocks) != 1 or not blocks[0]:
        raise RuntimeError(f"점유격자 파라미터 파일 구조를 확인해 줘. {param_file}")
    return blocks[0]


def standard_parameters(package):
    config_dirs = [base / "config/perception/occupancy_grid_map"
                   for base in package_dirs("autoware_launch")]
    config_dirs.extend(base / "config/occupancy_grid_map"
                       for base in package_dirs("autoware_perception_config"))
    config_dirs.extend(base / "config" for base in package_dirs(package))

    def find_config(*names):
        return next((directory / name for directory in config_dirs for name in names
                     if (directory / name).is_file()), None)

    pointcloud_file = find_config("pointcloud_based_occupancy_grid_map.param.yaml",
                                  "pointcloud_based_occupancy_grid_map_node.param.yaml")
    if pointcloud_file is None:
        raise RuntimeError("점유격자 점군 파라미터 파일을 찾지 못했어. 확인 경로: "
                           + ", ".join(map(str, config_dirs)))
    grid_file = find_config("grid_map.param.yaml")
    updater_file = find_config("binary_bayes_filter_updater.param.yaml")
    config_files = [path for path in (grid_file, pointcloud_file, updater_file)
                    if path is not None]

    # Match the standard Binary Bayes updater when its separate YAML is absent.
    defaults = {
        "updater_type": "binary_bayes_filter",
        "v_ratio": 10.0,
        "probability_matrix": {
            "occupied_to_occupied": 0.95,
            "occupied_to_free": 0.05,
            "free_to_occupied": 0.2,
            "free_to_free": 0.8,
        },
    }
    return config_files, [defaults, *(read_parameters(path) for path in config_files)]


def lidar_frame():
    source = Path(get_package_share_directory("box_truck_carla_support")) / "config/sensor_mapping.yaml"
    mapping = yaml.safe_load(source.read_text())
    frames = {sensor.get("ros_config", {}).get("frame_id") or name
              for name, sensor in mapping["sensor_mappings"].items()
              if sensor.get("carla_type", "").startswith("sensor.lidar.")}
    if len(frames) != 1:
        raise RuntimeError(f"박스트럭 LiDAR TF 프레임을 한 개로 결정하지 못했어. {sorted(frames)}")
    return frames.pop()


def needs_grid(scan_origin):
    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node("asan_ogm_input_check", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        received = set()

        def receive(message, topic):
            xyz = {"x", "y", "z"} <= {field.name for field in message.fields}
            if xyz and message.point_step > 0 and (topic != RAW or message.width * message.height > 0):
                received.add(topic)

        subscriptions = [node.create_subscription(
            PointCloud2, topic, lambda msg, topic=topic: receive(msg, topic), qos_profile_sensor_data
        ) for topic in (RAW, OBSTACLES)]
        start = time.monotonic()
        deadline = start + 75
        print("[점유격자] 원본 LiDAR, 장애물 점군, TF 확인 중")
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.2)
            if node.count_publishers(GRID):
                print(f"[점유격자] {GRID}의 발행자가 이미 있어.")
                return False
            if (time.monotonic() - start >= 20 and len(received) == 2
                    and buffer.can_transform("map", scan_origin, Time())):
                return True
        missing = [topic for topic in (RAW, OBSTACLES) if topic not in received]
        if not buffer.can_transform("map", scan_origin, Time()):
            missing.append(f"TF {scan_origin} -> map")
        raise RuntimeError("유효한 입력을 확인하지 못했어: " + ", ".join(missing))
    finally:
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()


def main():
    scan_origin = lidar_frame()
    if not needs_grid(scan_origin):
        return 0

    print("[점유격자] 기본 발행자가 없어 점군 기반 점유격자 노드를 시작해.")
    package, plugin = find_component()
    config_files, parameter_layers = standard_parameters(package)
    settings = {"use_sim_time": True, "map_frame": "map",
                "scan_origin_frame": scan_origin, "scan_origin": scan_origin}
    node = ComposableNode(
        package=package, plugin=plugin, name="occupancy_grid_map_node", namespace=NAMESPACE,
        parameters=[*parameter_layers, settings],
        remappings=[("~/input/raw_pointcloud", RAW),
                    ("~/input/obstacle_pointcloud", OBSTACLES),
                    ("~/output/occupancy_grid_map", GRID)],
    )
    container = ComposableNodeContainer(
        name="asan_occupancy_grid_container", namespace=NAMESPACE,
        package="rclcpp_components", executable="component_container",
        composable_node_descriptions=[node], output="screen",
    )
    launch = LaunchService()
    launch.include_launch_description(LaunchDescription([container]))
    print(f"[점유격자] {plugin}")
    for param_file in config_files:
        print(f"[점유격자] 설정 {param_file}")
    print(f"[점유격자] 발행 토픽 {GRID} | LiDAR TF {scan_origin}")
    return launch.run()


try:
    sys.exit(main())
except (OSError, RuntimeError, KeyError, PackageNotFoundError, yaml.YAMLError) as error:
    sys.exit(f"[점유격자] {error}")
ASAN_OCCUPANCY_GRID
ogm_pid=$!

(
  if header="$(timeout 95s ros2 topic echo --no-daemon --once --qos-reliability best_effort \
      --field header /perception/occupancy_grid_map/map nav_msgs/msg/OccupancyGrid)" &&
      grep -Eq '^frame_id: map$' <<< "$header"; then
    echo "[점유격자] 수신 확인 (map)"
  else
    echo "[점유격자] map 메시지를 확인하지 못했어. 위 점유격자 로그를 확인해 줘." >&2
  fi
) &
ready_pid=$!

ros2 launch "$launch_file" map_path:="$map_dir"
