# 장애물 회피 기능 요약

트럭이 장애물을 만났을 때 쓰는 Autoware 기능을 정리한 문서입니다. **피하기 3가지**와 **멈추기·감속 7가지**를 켜 두었습니다.

이 폴더에는 우리가 수정한 **정적 회피** 코드만 있습니다. 나머지는 Autoware 1.9.0에 들어 있는 기능을 수정 없이 켜서 씁니다.

## 한눈에 보기

| 상황 | 트럭의 동작 |
|---|---|
| 서 있는 차량, 옆 공간 충분 | 옆으로 피해 지나간 뒤 원래 차로로 복귀 |
| 서 있는 차량, 옆 공간 부족 | 약 10 m 앞에 멈춤 |
| 앞에서 천천히 가는 차량 | 간격을 두고 따라감 |
| 사람 | **피하지 않고 멈춤** |

## 1. 피하기 (경로를 옆으로 옮김)

| 기능 | 하는 일 | 코드 |
|---|---|---|
| **정적 회피**<br>`static_obstacle_avoidance` | **서 있는** 차량을 옆으로 피함. 주로 쓰는 기능 | **우리가 수정** |
| **동적 회피**<br>`dynamic_obstacle_avoidance` | **움직이는** 차량, 자전거 등을 차로 안에서 조금 비켜 감 | Autoware 원본 |
| **차선 변경 회피**<br>`avoidance_by_lane_change` | 같은 방향 옆 차로가 있으면 차선을 바꿔 피함 | Autoware 원본 |

- 세 기능 모두 사람의 승인 없이 **자동으로 실행**됩니다.
- 동적 회피는 Autoware 기본값이 꺼짐이어서 우리가 켰습니다.

### 정적 회피의 순서

1. **고르기:** LiDAR로 찾은 물체 중 경로를 막고 서 있는 차량을 고릅니다.
2. **공간 확인:** 옆으로 지나갈 폭이 있는지 계산합니다.
3. **경로 만들기:** 부드럽게 옆으로 옮겼다가 돌아오는 경로를 만듭니다.
4. **안전 검사:** 주변 차량이나 사람과 부딪힐 위험이 있으면 실행하지 않습니다.

### 우리가 바꾼 점

| 항목 | 원본 | 변경 |
|---|---|---|
| 피하는 방향 | 한쪽만 확인 | 공간이 없으면 **반대쪽도 확인** |
| 차량 옆 최소 간격 설정 | 승용차·트럭·버스 0.2 m | 0.25 m |
| 정차했다고 판단하는 시간 (애매한 차량) | 3초 | 1초 |
| 애매하게 선 차량 | 사람이 승인 | 자동 회피 |
| 회피할 때 기준 속도 | 30 km/h | 15 km/h |
| 사람 | 회피 대상 | **회피 대상에서 제외**, 멈추기만 함 |

옆으로 옮기는 거리는 최대 5 m입니다 (원본 그대로).

## 2. 멈추기·감속 (경로는 그대로, 속도만 조절)

모두 Autoware 원본 기능입니다.

| 기능 | 하는 일 |
|---|---|
| `obstacle_stop` | 경로를 막은 장애물 앞에 멈춤. 정지 거리를 5 m에서 **10 m**로 늘림 |
| `obstacle_slow_down` | 장애물 가까이 지나갈 때 감속 |
| `obstacle_cruise` | 앞에서 움직이는 차량과 간격을 두고 따라감 |
| `dynamic_obstacle_stop` | 움직이는 물체가 곧 지나갈 자리에 들어가지 않도록 멈춤 |
| `run_out` | 경로로 다가오는 물체와 부딪힐 것 같으면 감속하거나 멈춤 |
| `road_user_stop` | 도로 위나 근처의 사람, 자전거 앞에 멈춤 |
| `obstacle_velocity_limiter` | 장애물 쪽으로 달릴 때 속도를 제한 |

## 3. 확인한 것과 한계

| 항목 | 상태 |
|---|---|
| 서 있는 차량 피하기 (직선) | 시험 14가지 모두 한 번 이상 성공 |
| 서 있는 사람 앞에 멈추기 | 시험 3가지 성공. 사람을 회피 대상에서 빼기 전 설정으로 시험 |
| **길을 건너는 사람 앞에 멈추기** | **미해결.** 6번 중 5번 부딪힘 |
| 동적 회피, 차선 변경 회피 | 켜진 것은 확인. **실제로 피하는지는 따로 시험하지 않음** |

- LiDAR가 장애물을 찾지 못하면 위 기능도 작동하지 않습니다. 특히 사람은 잘 찾지 못합니다.
- 정적 회피는 반대 방향 차로까지 쓸 수 있는 원본 설정을 유지합니다. 실제 차량에는 사용하지 마세요.

## 4. 켜졌는지 확인하기

`bash run.sh autoware`를 실행한 터미널에 `[NATIVE CHECK] PASS`가 나오면 피하기 3가지가 켜진 것입니다.

| 찾는 것 | 위치 |
|---|---|
| 기능을 켜고 설정을 바꾸는 코드 | [`asan_native_all_avoidance.py`](../../v7/asan_native_all_avoidance.py) |
| 반대쪽 회피 수정 코드 | [`src/utils.cpp`](src/utils.cpp)의 `retryOppositeSide` |
| 시험 결과와 남은 일 | [장애물_회피_정리.md](../../장애물_회피_정리.md) |
| Autoware 원문 설명 (영어) | [정적 회피](https://github.com/autowarefoundation/autoware_universe/tree/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module) · [동적 회피](https://github.com/autowarefoundation/autoware_universe/tree/main/planning/behavior_path_planner/autoware_behavior_path_dynamic_obstacle_avoidance_module) · [차선 변경 회피](https://github.com/autowarefoundation/autoware_universe/tree/main/planning/behavior_path_planner/autoware_behavior_path_avoidance_by_lane_change_module) |
