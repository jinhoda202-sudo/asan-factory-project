#!/usr/bin/env bash
# Installs everything needed to run the Asan stack on a new PC.
# Usage: bash install/install.sh <step> [--bundle DIR]
set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
aw="$HOME/autoware"
ws="$HOME/box_truck_autoware_ws"
models="$HOME/autoware_data/ml_models"
carla="$HOME/carla_truck_src/Dist/AsanVisualLoading"
aw_tag=1.9.0
aw_commit=10718787ba6e28f038a0cb29ff99cc627b5abfd2
module=autoware_behavior_path_static_obstacle_avoidance_module
bundle=""

say() { printf '\n[%s] %s\n' "$step" "$*"; }
die() { printf '\n[오류] %s\n' "$*" >&2; exit 1; }
usage() {
  cat <<'E'
사용법: bash install/install.sh <단계> [--bundle 묶음폴더]

  check     PC 사양 확인 (아무것도 설치하지 않음)
  deps      ROS 2, CUDA, TensorRT, ngrok 등 설치 (sudo 필요)
  autoware  Autoware 1.9.0 내려받기, 변경 적용, 빌드
  truck     박스트럭 패키지와 회피 모듈 빌드
  assets    CARLA, 인식 모델, 지도 배치 (--bundle 필요)
  verify    설치 결과 확인
  all       위 단계를 순서대로 모두 실행 (--bundle 필요)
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
  else echo "실패 NVIDIA 드라이버를 먼저 설치하세요: sudo ubuntu-drivers install"; bad=1; fi
  mem=$(awk '/MemTotal/ {print int($2/1048576)}' /proc/meminfo)
  if (( mem >= 14 )); then echo "OK   메모리 ${mem} GB"; else echo "주의 메모리 ${mem} GB. 검증한 PC는 14 GB입니다"; fi
  free=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
  if (( free >= 60 )); then echo "OK   여유 공간 ${free} GB"; else echo "주의 여유 공간 ${free} GB. 새로 설치하려면 60 GB 이상을 권장합니다"; fi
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
  # Models come from the bundle, so the artifacts download is skipped.
  ansible-playbook autoware.dev_env.install_dev_env --ask-become-pass --skip-tags artifacts
  sudo apt-get install -y python3-vcstool python3-colcon-common-extensions python3-rosdep \
    ros-humble-rmw-cyclonedds-cpp xdg-user-dirs zstd
  python3 -m pip install --user carla==0.9.16 shapely==2.1.2
  command -v ngrok >/dev/null || sudo snap install ngrok
}

apply_patch() {
  local dir="$aw/src/$1" name="$2" patch="$repo/04_autoware_changes/$2.patch"
  [[ "$(git -C "$dir" rev-parse HEAD)" == "$(cat "$repo/04_autoware_changes/$name.revision")" ]] ||
    die "$dir 의 버전이 다릅니다."
  if git -C "$dir" apply --reverse --check "$patch" 2>/dev/null; then echo "이미 적용됨: $name"
  elif git -C "$dir" apply --check "$patch"; then git -C "$dir" apply "$patch"; echo "적용: $name"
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

unpack() {
  local name="$1" target="$2"
  if [[ -e "$target" ]]; then echo "이미 있어 건너뜀: $target"; return; fi
  compgen -G "$bundle/$name.tar.zst.*" >/dev/null || die "$bundle 에 $name.tar.zst.* 파일이 없습니다."
  # Extract beside the target first, so an interrupted copy is never taken as complete.
  mkdir -p "$(dirname "$target")"
  local stage; stage="$(mktemp -d "$(dirname "$target")/.unpack-XXXXXX")"
  cat "$bundle/$name.tar.zst."* | zstd -dc | tar -x -C "$stage"
  mv -- "$stage/$name" "$target"
  rmdir -- "$stage"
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
  if [[ ! -e "$carla" || ! -e "$models" ]]; then
    [[ -n "$bundle" ]] || die "--bundle 로 묶음 폴더를 지정하세요."
    [[ -f "$bundle/SHA256SUMS" ]] || die "$bundle/SHA256SUMS 파일이 없습니다."
    say "묶음 파일 검사"
    (cd "$bundle" && sha256sum -c --quiet SHA256SUMS) || die "묶음 파일이 손상됐습니다. 다시 복사하세요."
  fi
  say "CARLA와 인식 모델 배치"
  unpack AsanVisualLoading "$carla"
  unpack ml_models "$models"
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

step="${1:-}"; [[ $# -gt 0 ]] && shift
while [[ $# -gt 0 ]]; do
  case "$1" in
    --bundle) [[ $# -ge 2 ]] || die "--bundle 뒤에 폴더를 적으세요."; bundle="$(realpath -- "$2")"; shift 2 ;;
    *) usage; exit 2 ;;
  esac
done
[[ $EUID -ne 0 ]] || die "sudo 없이 실행하세요. 필요한 단계에서만 비밀번호를 묻습니다."
case "$step" in
  check|deps|autoware|truck|assets|verify) "do_$step" ;;
  all)
    [[ -n "$bundle" ]] || die "--bundle 로 묶음 폴더를 지정하세요."
    for step in check deps autoware truck assets verify; do say "시작"; "do_$step"; done ;;
  *) usage; exit 2 ;;
esac
