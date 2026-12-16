# 아산 산업단지 자율주행 트럭

CARLA 시뮬레이터 속 아산 산업단지에서 트럭이 스스로 화물을 운송하는 프로젝트입니다. 화면에서 공장을 고르면 트럭이 자율주행으로 이동해 화물을 싣고 내린 뒤 집결지로 돌아옵니다.

- **자율주행:** Autoware 1.9.0 (ROS 2 Humble)
- **시뮬레이터:** CARLA 0.9.16, 아산 공장 맵과 박스트럭
- **장애물 대응:** LiDAR로 인식. 차량은 옆으로 피하고, 공간이 부족하거나 사람이 있으면 멈춤
- **운송 화면:** 공장 호출, 상차, 발송, 하차, 복귀

## 1. 필요한 것

| 항목 | 조건 |
|---|---|
| 운영체제 | Ubuntu 22.04 (x86_64) |
| 그래픽카드 | NVIDIA (검증한 PC는 8 GB) |
| 메모리 | 14 GB 이상 |
| 여유 공간 | 80 GB 이상 |
| 깃허브 계정 | **이 저장소에 초대된 계정** (비공개 저장소) |

## 2. 설치 링크

CARLA와 Autoware는 용량이 커서 이 저장소의 코드에 들어 있지 않습니다. **3번의 설치 명령이 아래 주소에서 자동으로 받으므로 직접 받을 필요는 없습니다.**

| 항목 | 설치 링크 | 크기 |
|---|---|---|
| **CARLA** (아산 공장 맵과 트럭 포함) | [프로젝트용 CARLA 받기](https://github.com/jinhoda202-sudo/asan-autonomous-driving/releases/tag/runtime-v1) | 약 7.2 GB |
| **Autoware 1.9.0** | [Autoware 공식 저장소](https://github.com/autowarefoundation/autoware/tree/1.9.0) | 소스 약 1.4 GB |
| 인식 모델 | [인식 모델 받기](https://github.com/jinhoda202-sudo/asan-autonomous-driving/releases/tag/runtime-v1) | 약 3.2 GB |

> **CARLA 공식 배포판을 설치하면 실행되지 않습니다.** 아산 맵과 트럭이 없기 때문입니다. 위의 프로젝트용 CARLA를 사용하세요. CARLA 자체에 대한 설명은 [CARLA 0.9.16 공식 페이지](https://github.com/carla-simulator/carla/releases/tag/0.9.16)에 있습니다.

## 3. 설치

터미널에 아래 명령을 차례로 붙여넣습니다.

**① 프로젝트 받기**
```bash
sudo apt update && sudo apt install -y git gh
gh auth login
gh auth setup-git
gh repo clone jinhoda202-sudo/asan-autonomous-driving ~/asan_autonomous_driving
```

**② 한 번에 설치하기**
```bash
cd ~/asan_autonomous_driving
bash install/install.sh all
```

- PC 비밀번호를 몇 번 묻습니다. ngrok 토큰은 외부 접속용이므로 없으면 Enter로 넘어갑니다.
- 다시 시작하라는 안내가 나오면 PC를 다시 시작하고 **② 명령을 한 번 더** 실행합니다.
- Autoware를 빌드하므로 몇 시간 걸릴 수 있습니다. 중간에 멈춰도 같은 명령으로 이어집니다.

`설치 확인 완료`가 나오면 끝입니다. 단계별 설명은 [설치 방법.md](설치%20방법.md)에 있습니다.

## 4. 실행

터미널 3개를 열고 **순서대로** 실행합니다.

**터미널 1: CARLA** (창에 지도가 보이면 다음으로)
```bash
cd ~/asan_autonomous_driving && bash run.sh carla
```

**터미널 2: Autoware** (`[NATIVE CHECK] PASS`와 `[LIDAR CHECK] ... result=PASS`가 나오면 다음으로)
```bash
cd ~/asan_autonomous_driving && bash run.sh autoware
```

**터미널 3: 운송 화면** (처음 실행하면 공유 비밀번호를 정함)
```bash
cd ~/asan_autonomous_driving && bash run.sh ui
```

브라우저에서 http://127.0.0.1:8765/control 을 엽니다.

**끌 때**는 운송 화면 → Autoware → CARLA 순서로 각 터미널에서 `Ctrl+C`를 누릅니다.

## 5. 사용 방법

**공장 호출 → 상차 → 다음 공장으로 발송 → 하차 → 집결지 복귀** 순서로 누릅니다.

- 한 번에 최대 1,500 kg까지 실을 수 있습니다.
- 화물이 남아 있으면 집결지로 갈 수 없습니다.
- CARLA를 다시 켰다면 Autoware와 운송 화면도 다시 켜야 합니다.

자세한 사용법과 문제 해결은 [실행 방법.md](실행%20방법.md)에 있습니다.

## 6. 알아 둘 점

- **시뮬레이션 전용입니다.** 실제 차량에 사용하지 마세요.
- **걸어서 길을 건너는 사람 앞에서는 멈추지 못할 수 있습니다.** 서 있는 사람 앞에서는 멈춥니다.
- LiDAR만 쓰는 최신 버전으로 전체 운송을 완주한 것은 D→C 경로 1회입니다.

켜 둔 회피 기능은 [장애물 회피 기능 요약](avoidance_fix/src/static_obstacle_avoidance/README.md)에, 시험 결과와 남은 일은 [장애물_회피_정리.md](avoidance_fix/장애물_회피_정리.md)에 있습니다.

## 폴더

| 위치 | 내용 |
|---|---|
| `run.sh` | 실행 명령 |
| `install` | 설치 스크립트, Autoware 소스 버전 목록 |
| `01_entry` | CARLA와 운송 화면 실행 파일 |
| `03_vehicle_ws` | 박스트럭 ROS 패키지 |
| `04_autoware_changes` | Autoware에 적용할 변경 내용 |
| `06_map_data` | 점군 지도, 공장 위치 |
| `avoidance_fix` | Autoware 실행 파일, LiDAR 인식과 장애물 회피 |
