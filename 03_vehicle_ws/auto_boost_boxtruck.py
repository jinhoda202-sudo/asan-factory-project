import carla
import json
import time
from pathlib import Path

BOOST = 4.0

client = carla.Client("127.0.0.1", 2000)
client.set_timeout(10.0)

print("[BOOST] 박스트럭 자동 엔진 설정 시작", flush=True)

last_id = None
last_error_time = 0

while True:
    try:
        world = client.get_world()

        trucks = list(
            world.get_actors().filter(
                "vehicle.project.boxtruck"
            )
        )

        if len(trucks) != 1:
            last_id = None
            time.sleep(2)
            continue

        truck = trucks[0]
        physics = truck.get_physics_control()

        backup = (
            Path.home()
            / f"boxtruck_physics_{truck.id}.json"
        )

        # 기존 원본 엔진 데이터 사용
        if backup.exists():
            original = json.loads(
                backup.read_text()
            )
        else:
            original = {
                "torque_curve": [
                    [p.x, p.y]
                    for p in physics.torque_curve
                ],
                "use_gear_autobox":
                    physics.use_gear_autobox
            }

            backup.write_text(
                json.dumps(original, indent=2)
            )

        curve = original["torque_curve"]

        if not curve:
            raise RuntimeError(
                "엔진 토크 곡선이 비어 있습니다."
            )

        desired = [
            carla.Vector2D(rpm, torque * BOOST)
            for rpm, torque in curve
        ]

        current = physics.torque_curve

        needs_update = (
            len(current) != len(desired)
            or any(
                abs(a.y - b.y) > 0.01
                or abs(a.x - b.x) > 0.01
                for a, b in zip(current, desired)
            )
        )

        if (
            len(physics.forward_gears) >= 2
            and not physics.use_gear_autobox
        ):
            needs_update = True

        if needs_update:
            physics.torque_curve = desired

            if len(physics.forward_gears) >= 2:
                physics.use_gear_autobox = True

            truck.apply_physics_control(physics)

            print(
                f"[BOOST] 트럭 ID={truck.id} | "
                f"엔진 토크 {BOOST}배 적용 완료",
                flush=True
            )

        elif truck.id != last_id:
            print(
                f"[BOOST] 트럭 ID={truck.id} | "
                "엔진 설정 유지 중",
                flush=True
            )

        last_id = truck.id

    except KeyboardInterrupt:
        break

    except Exception as e:
        now = time.monotonic()
        if now - last_error_time > 10:
            print("[BOOST] 재시도:", e, flush=True)
            last_error_time = now

    time.sleep(2)
