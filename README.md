# 아산 산업단지 자율주행

CARLA 0.9.16, Autoware 1.9.0, NOGEAR UI로 아산 산업단지에서 트럭 운송을 시뮬레이션합니다. UI에서 공장을 고르면 트럭이 자율주행으로 이동해 화물을 싣고 내립니다.

## 필요한 것

- Ubuntu 22.04, NVIDIA 그래픽카드와 드라이버, 메모리 14 GB 이상, 여유 공간 60 GB 이상
- 이미 실행되는 PC(기존 PC)와 22 GB 이상의 외장 디스크. CARLA와 인식 모델은 너무 커서 저장소에 없습니다.
- 기존 PC와 같은 ngrok 계정의 인증 토큰

## 설치

**1. 기존 PC에서 큰 파일 묶기** (외장 디스크의 빈 폴더 지정)
```bash
cd ~/asan_autonomous_driving
bash install/pack_large_files.sh /media/사용자/디스크/asan_bundle
```

**2. 새 PC에서 저장소 받기**
```bash
sudo apt update && sudo apt install -y git gh
gh auth login
gh auth setup-git
gh repo clone jinhoda202-sudo/asan-autonomous-driving ~/asan_autonomous_driving
```

**3. 새 PC에 설치**
```bash
cd ~/asan_autonomous_driving
bash install/install.sh check
bash install/install.sh deps        # 끝나면 PC를 다시 시작
bash install/install.sh autoware    # 몇 시간 걸릴 수 있음
bash install/install.sh truck
bash install/install.sh assets --bundle /media/사용자/디스크/asan_bundle
bash install/install.sh verify
ngrok config add-authtoken 인증토큰
```
`설치 확인 완료`가 나오면 설치가 끝난 것입니다. 자세한 내용은 [설치 방법.md](설치%20방법.md)에 있습니다.

## 실행

터미널 3개를 열고 순서대로 실행합니다. 각 터미널에서 먼저 `cd ~/asan_autonomous_driving`을 입력합니다.

| 순서 | 명령 | 다음으로 넘어가는 시점 |
|---|---|---|
| 1 | `bash run.sh carla` | CARLA 창에 지도가 보일 때 |
| 2 | `bash run.sh autoware` | `[NATIVE CHECK] PASS`와 `[LIDAR CHECK] ... result=PASS`가 나올 때 |
| 3 | `bash run.sh ui` | 처음 실행하면 공유 비밀번호를 정함 |

브라우저에서 http://127.0.0.1:8765/control 을 열고 **공장 호출 → 상차 → 다음 공장으로 발송 → 하차 → 집결지 복귀** 순서로 사용합니다. 화물이 남아 있으면 집결지로 갈 수 없습니다.

끌 때는 UI → Autoware → CARLA 순서로 `Ctrl+C`를 누릅니다. 사용법과 문제 해결은 [실행 방법.md](실행%20방법.md)에 있습니다.

## 폴더

| 위치 | 내용 |
|---|---|
| `run.sh` | 실행 명령 |
| `install` | 설치 스크립트, Autoware 소스 버전 목록 |
| `01_entry` | CARLA와 UI 실행 파일, 기본 실행 파일 |
| `03_vehicle_ws` | 박스트럭 ROS 패키지 |
| `04_autoware_changes` | Autoware에 적용할 변경 내용 |
| `06_map_data` | 점군 지도, 공장 위치 |
| `avoidance_fix` | Autoware 실행 파일과 장애물 회피 모듈 |
