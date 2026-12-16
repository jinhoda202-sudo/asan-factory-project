#!/usr/bin/env bash
# Installs everything needed to run the Asan stack on a new PC.
# Usage: bash install/install.sh <step>
set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
aw="$HOME/autoware"
ws="$HOME/box_truck_autoware_ws"
models="$HOME/autoware_data/ml_models"
carla="$HOME/carla_truck_src/Dist/AsanVisualLoading"
aw_tag=1.9.0
aw_commit=10718787ba6e28f038a0cb29ff99cc627b5abfd2
module=autoware_behavior_path_static_obstacle_avoidance_module
gh_repo=jinhoda202-sudo/asan-factory-project
release=runtime-v1
sums="$repo/install/release_files.sha256"
cache="$HOME/.cache/asan_install"

say() { printf '\n[%s] %s\n' "$step" "$*"; }
die() { printf '\n[오류] %s\n' "$*" >&2; exit 1; }
usage() {
  cat <<'E'
사용법: bash install/install.sh <단계>

  all       처음부터 끝까지 설치. 중간에 멈추면 같은 명령을 다시 실행
  check     PC 사양 확인 (아무것도 설치하지 않음)
  deps      그래픽 드라이버, ROS 2, CUDA, TensorRT, ngrok 등 설치 (sudo 필요)
  autoware  Autoware 1.9.0 내려받기, 변경 적용, 빌드
  truck     박스트럭 패키지와 회피 모듈 빌드
  assets    CARLA와 인식 모델 내려받기, 지도 배치
  ngrok     외부 접속용 ngrok 토큰 등록 (선택)
  verify    설치 결과 확인
E
}

# ROS setup files read unset variables.
ros_env() {
  set +u
  source /opt/ros/humble/setup.bash
  if [[ -f "$aw/install/local_setup.bash" ]]; then source "$aw/install/local_setup.bash"; fi
  set -u
}

# One compile job per 4 GB of RAM, so the build does not run out of memory.
jobs_for_ram() {
  local gb n
  gb=$(awk '/MemTotal/ {print int($2/1048576)}' /proc/meminfo)
  n=$(( gb / 4 )); (( n < 1 )) && n=1; (( n > $(nproc) )) && n=$(nproc)
  echo "$n"
}

do_check() {
  local bad=0 mem free gpu
  . /etc/os-release
  if [[ "$VERSION_ID" == 22.04 ]]; then echo "OK   Ubuntu 22.04"; else echo "실패 Ubuntu 22.04가 필요합니다 (현재 $VERSION_ID)"; bad=1; fi
  if [[ "$(uname -m)" == x86_64 ]]; then echo "OK   x86_64"; else echo "실패 x86_64 PC가 필요합니다"; bad=1; fi
  if gpu=$(nvidia-smi --query-gpu=name,memory.total --format=csv,noheader 2>/dev/null); then echo "OK   GPU $gpu"
  elif grep -qi 0x10de /sys/bus/pci/devices/*/vendor; then
    echo "OK   NVIDIA 그래픽카드 (드라이버는 deps 단계에서 설치)"
    if command -v mokutil >/dev/null && mokutil --sb-state 2>/dev/null | grep -q enabled; then
      echo "주의 Secure Boot가 켜져 있습니다. BIOS에서 끄지 않으면 드라이버가 동작하지 않을 수 있습니다"
    fi
  else echo "실패 NVIDIA 그래픽카드가 없습니다"; bad=1; fi
  mem=$(awk '/MemTotal/ {print int($2/1048576)}' /proc/meminfo)
  if (( mem >= 14 )); then echo "OK   메모리 ${mem} GB"; else echo "주의 메모리 ${mem} GB. 검증한 PC는 14 GB입니다"; fi
  free=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
  if (( free >= 80 )); then echo "OK   여유 공간 ${free} GB"; else echo "주의 여유 공간 ${free} GB. 새로 설치하려면 80 GB 이상을 권장합니다"; fi
  return "$bad"
}

get_autoware() {
  if [[ ! -e "$aw" ]]; then
    git clone --branch "$aw_tag" https://github.com/autowarefoundation/autoware.git "$aw"
  fi
  [[ "$(git -C "$aw" rev-parse HEAD 2>/dev/null)" == "$aw_commit" ]] ||
    die "$aw 이 Autoware $aw_tag 이 아닙니다. 폴더 이름을 바꾼 뒤 다시 실행하세요."
}

do_deps() {
  command -v git >/dev/null || { sudo apt-get update; sudo apt-get install -y git; }
  get_autoware
  say "Autoware 공식 설치 도구 실행 (오래 걸립니다)"
  bash "$aw/ansible/scripts/install-ansible.sh"
  export PATH="$HOME/.local/bin:$PATH"
  cd "$aw"
  ansible-galaxy collection install -f -r ansible-galaxy-requirements.yaml
  # Keep a working graphics driver; install one only when there is none.
  local driver=true; if nvidia-smi >/dev/null 2>&1; then driver=false; fi
  # Models come from the GitHub release, so the artifacts download is skipped.
  ansible-playbook autoware.dev_env.install_dev_env --ask-become-pass --skip-tags artifacts \
    -e "{\"cuda_install_drivers\": $driver}"
  sudo apt-get install -y curl python3-pip python3-colcon-common-extensions python3-rosdep \
    ros-humble-rmw-cyclonedds-cpp xdg-user-dirs zstd libvulkan1
  python3 -m pip install --user carla==0.9.16 shapely==2.1.2
  # Only for access from outside; the local screen works without it.
  command -v ngrok >/dev/null || sudo snap install ngrok || echo "주의: ngrok을 설치하지 못했습니다. 외부 접속만 사용할 수 없습니다."
}

apply_patch() {
  local dir="$aw/src/$1" name="$2" patch="$repo/04_autoware_changes/$2.patch"
  # A copy of what was applied, so a later version of the patch can replace it.
  local applied="$dir/.git/asan_applied.patch"
  [[ "$(git -C "$dir" rev-parse HEAD)" == "$(cat "$repo/04_autoware_changes/$name.revision")" ]] ||
    die "$dir 의 버전이 다릅니다."
  if git -C "$dir" apply --reverse --check "$patch" 2>/dev/null; then echo "이미 적용됨: $name"; cp -- "$patch" "$applied"; return; fi
  if [[ -f "$applied" ]] && ! cmp -s -- "$applied" "$patch" && git -C "$dir" apply --reverse --check "$applied" 2>/dev/null; then
    git -C "$dir" apply --reverse "$applied"; rm -f -- "$applied"; echo "이전 변경 내용 되돌림: $name"
  fi
  if git -C "$dir" apply --check "$patch"; then git -C "$dir" apply "$patch"; cp -- "$patch" "$applied"; echo "적용: $name"
  else die "$name 변경 내용을 적용하지 못했습니다. $dir 에 다른 수정이 있는지 확인하세요."; fi
}

do_autoware() {
  get_autoware
  mkdir -p "$aw/src"
  say "소스 내려받기"
  vcs import --skip-existing "$aw/src" < "$repo/install/autoware_pinned.repos"
  apply_patch core/autoware_core autoware_core
  apply_patch universe/autoware_universe autoware_universe
  apply_patch launcher/autoware_launch autoware_launch
  ros_env
  say "의존 패키지 설치"
  [[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || sudo rosdep init
  rosdep update
  rosdep install -y --from-paths "$aw/src" --ignore-src --rosdistro humble
  local n; n=$(jobs_for_ram)
  say "Autoware 빌드 (작업 $n 개, 몇 시간 걸릴 수 있습니다)"
  cd "$aw"
  # Parallel packages with one job each: total compile jobs stay at $n.
  MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --symlink-install --parallel-workers "$n" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
}

# The launcher compares against unmodified avoidance modules and refuses to start without this build.
build_stock_modules() {
  local names=(static_obstacle_avoidance dynamic_obstacle_avoidance avoidance_by_lane_change)
  local universe="$aw/src/universe/autoware_universe" rev work pkg path n name
  local pkgs=()
  rev="$(git -C "$universe" rev-parse HEAD)"
  work="$HOME/.cache/asan_native_all_avoidance/stock-${rev:0:12}"
  if [[ -f "$work/complete" ]]; then echo "이미 빌드됨: $work"; return; fi
  for name in "${names[@]}"; do
    pkg="autoware_behavior_path_${name}_module"; pkgs+=("$pkg")
    path="$(colcon list --base-paths "$universe" --packages-select "$pkg" --paths-only)"
    [[ -f "$path/package.xml" ]] || die "Autoware 소스에서 $pkg 을 찾지 못했습니다."
    mkdir -p "$work/src/$pkg"
    git -C "$universe" archive "HEAD:$(git -C "$path" rev-parse --show-prefix)" | tar -x -C "$work/src/$pkg"
  done
  n=$(jobs_for_ram)
  MAKEFLAGS="-j$n" CMAKE_BUILD_PARALLEL_LEVEL="$n" colcon --log-base "$work/log" build \
    --base-paths "$work/src" --build-base "$work/build" --install-base "$work/install" --parallel-workers 1 \
    --packages-select "${pkgs[@]}" --allow-overriding "${pkgs[@]}" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  touch "$work/complete"
}

do_truck() {
  [[ -f "$aw/install/local_setup.bash" ]] || die "autoware 단계를 먼저 실행하세요."
  ros_env
  say "박스트럭 패키지 빌드"
  mkdir -p "$ws"
  if [[ -e "$ws/src" ]] && ! diff -rq -x __pycache__ -x '*.before*' "$repo/03_vehicle_ws/src" "$ws/src" >/dev/null; then
    die "$ws/src 의 내용이 저장소와 다릅니다. 폴더 이름을 바꾼 뒤 다시 실행하세요."
  fi
  cp -rn "$repo/03_vehicle_ws/src" "$ws/"
  cp -n "$repo/03_vehicle_ws/auto_boost_boxtruck.py" "$ws/"
  cd "$ws"
  colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
  say "순정 회피 모듈 빌드"
  build_stock_modules
  say "개선된 회피 모듈 빌드"
  local tmp n; tmp="$(mktemp -d)"; n=$(jobs_for_ram)
  MAKEFLAGS="-j$n" CMAKE_BUILD_PARALLEL_LEVEL="$n" colcon --log-base "$tmp/log" build \
    --base-paths "$repo/avoidance_fix/src" --build-base "$tmp/build" --install-base "$repo/avoidance_fix/install" \
    --packages-select "$module" --allow-overriding "$module" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  rm -rf -- "$tmp"
}

place() {
  if [[ ! -e "$2" ]]; then install -D -m 644 -- "$1" "$2"
  elif cmp -s -- "$1" "$2"; then echo "이미 있음: $2"
  else die "$2 이 이미 있고 내용이 다릅니다. 옮긴 뒤 다시 실행하세요."; fi
}

part_ok() { (cd "$cache" && grep -F "  $1" "$sums" | sha256sum -c --status 2>/dev/null); }

# Continues a cut-off download from where it stopped. A connection below 1 kB/s for 60 s is opened again.
get_part() {
  local try want
  want="$(awk -v f="$1" '$2==f {print $1}' "$sums")"
  for try in $(seq 20); do
    if [[ -f "$cache/$1.part" && "$(sha256sum "$cache/$1.part" | cut -d' ' -f1)" == "$want" ]]; then mv -- "$cache/$1.part" "$cache/$1"; return; fi
    (( try == 1 )) || { echo "이어받기 ($try/20): $1"; sleep 5; }
    if curl -fL --connect-timeout 30 --speed-limit 1000 --speed-time 60 -C - -o "$cache/$1.part" \
      "https://github.com/$gh_repo/releases/download/$release/$1"; then mv -- "$cache/$1.part" "$cache/$1"; return; fi
  done
  die "$1 을 받지 못했습니다. 인터넷을 확인하고 다시 실행하세요. 받은 곳부터 이어집니다. 계속 실패하면 $cache/$1.part 를 지우고 다시 실행하세요."
}

# Downloads one archive from the GitHub release part by part, then unpacks it.
fetch() {
  local name="$1" target="$2" part stage parts=()
  if [[ -e "$target" ]]; then echo "이미 있어 건너뜀: $target"; return; fi
  mapfile -t parts < <(awk '{print $2}' "$sums" | grep "^$name\.tar\.zst\.")
  (( ${#parts[@]} > 0 )) || die "$sums 에 $name 파일이 없습니다."
  mkdir -p "$cache"
  for part in "${parts[@]}"; do
    if part_ok "$part"; then echo "받아 둔 파일 사용: $part"; continue; fi
    echo "내려받는 중: $part"
    get_part "$part"
    part_ok "$part" || { rm -f -- "$cache/$part"; die "$part 이 손상됐습니다. 다시 실행하세요."; }
  done
  # Extract beside the target first, so an interrupted copy is never taken as complete.
  mkdir -p "$(dirname "$target")"
  stage="$(mktemp -d "$(dirname "$target")/.unpack-XXXXXX")"
  (cd "$cache" && cat -- "${parts[@]}") | zstd -dc | tar -x -C "$stage"
  mv -- "$stage/$name" "$target"
  rmdir -- "$stage"
  (cd "$cache" && rm -f -- "${parts[@]}")
  echo "배치 완료: $target"
}

do_assets() {
  local downloads; downloads="$(xdg-user-dir DOWNLOAD)"
  place "$repo/06_map_data/pointcloud_map_0p6m.pcd" "$downloads/pointcloud_map_0p6m.pcd"
  place "$repo/06_map_data/map_projector_info.yaml" "$downloads/map_projector_info.yaml"
  place "$repo/01_entry/asan_start_left_turn_fix.sh" "$downloads/asan_start_left_turn_fix.sh"
  # Depot and factory positions. An existing file may hold positions recorded on this PC, so keep it.
  local places="${XDG_CONFIG_HOME:-$HOME/.config}/asan_dispatch/ag_locations_AsanFactory02.json"
  [[ -e "$places" ]] || install -D -m 600 -- "$repo/06_map_data/ag_locations_AsanFactory02.json" "$places"
  say "CARLA와 인식 모델 내려받기"
  fetch AsanVisualLoading "$carla"
  fetch ml_models "$models"
}

do_ngrok() {
  if ! command -v ngrok >/dev/null; then echo "ngrok이 없어 건너뜁니다."; return; fi
  if ngrok config check >/dev/null 2>&1; then echo "ngrok 설정이 이미 있습니다."; return; fi
  local token
  echo "휴대폰 등 외부에서 UI에 접속할 때만 필요합니다. 프로젝트 ngrok 계정의 토큰이 없으면 Enter를 눌러 건너뛰세요."
  read -rsp "ngrok 인증 토큰 (선택): " token || true; echo
  if [[ -z "$token" ]]; then echo "건너뜀: 이 PC의 UI는 그대로 사용할 수 있습니다."; return; fi
  ngrok config add-authtoken "$token" >/dev/null
  echo "ngrok 등록 완료"
}

do_verify() {
  bash "$repo/run.sh" check
  ros_env
  set +u; source "$ws/install/local_setup.bash"; source "$repo/avoidance_fix/install/local_setup.bash"; set -u
  python3 -c 'import carla, shapely, rclpy, yaml' || die "파이썬 패키지가 부족합니다. deps 단계를 다시 실행하세요."
  local p
  for p in autoware_launch autoware_carla_interface autoware_lidar_centerpoint box_truck_carla_support "$module"; do
    ros2 pkg prefix "$p" >/dev/null || die "ROS 패키지가 없습니다: $p"
  done
  [[ "$(ros2 pkg prefix "$module")" == "$repo/avoidance_fix/install/$module" ]] || die "회피 모듈 위치가 다릅니다."
  [[ -f "${XDG_CONFIG_HOME:-$HOME/.config}/asan_dispatch/ag_locations_AsanFactory02.json" ]] || die "공장 위치 파일이 없습니다. assets 단계를 다시 실행하세요."
  compgen -G "$HOME/.cache/asan_native_all_avoidance/*/complete" >/dev/null || die "순정 회피 모듈이 없습니다. truck 단계를 다시 실행하세요."
  [[ -d "$models/lidar_centerpoint" ]] || die "인식 모델이 없습니다: lidar_centerpoint"
  echo "설치 확인 완료"
}

do_all() {
  do_check || die "위의 실패 항목을 해결한 뒤 다시 실행하세요."
  mkdir -p "$cache"
  step=deps
  if [[ ! -f "$cache/deps.done" ]]; then say "시작"; do_deps; touch "$cache/deps.done"; fi
  if ! nvidia-smi >/dev/null 2>&1; then
    printf '\n그래픽 드라이버를 설치했습니다. PC를 다시 시작한 뒤 같은 명령을 다시 실행하세요.\n'; exit 0
  fi
  step=ngrok; say "시작"; do_ngrok
  if [[ ! -f "$cache/autoware.done" ]]; then step=autoware; say "시작"; do_autoware; touch "$cache/autoware.done"; fi
  if [[ ! -f "$cache/truck.done" ]]; then step=truck; say "시작"; do_truck; touch "$cache/truck.done"; fi
  step=assets; say "시작"; do_assets
  step=verify; say "시작"; do_verify
}

step="${1:-}"
[[ $# -eq 1 ]] || { usage; exit 2; }
[[ $EUID -ne 0 ]] || die "sudo 없이 실행하세요. 필요한 단계에서만 비밀번호를 묻습니다."
case "$step" in
  all|check|deps|autoware|truck|assets|ngrok|verify) "do_$step" ;;
  *) usage; exit 2 ;;
esac
