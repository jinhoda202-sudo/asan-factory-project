#!/usr/bin/env bash
# Usage: bash run.sh {check|carla|autoware|ui}
set -euo pipefail
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# Own ROS channel: other ROS computers on the same network use the default 0 and break AUTO.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
case "${1:-}" in
  autoware)
    [[ -f "$repo/avoidance_fix/install/local_setup.bash" ]] ||
      { echo '회피 모듈이 없습니다. bash install/install.sh truck 을 먼저 실행하세요.' >&2; exit 1; }
    exec bash "$repo/avoidance_fix/run_autoware_fix.sh" ;;
  check|carla|ui) exec bash "$repo/01_entry/ASAN_EXEC_5500.sh" "$1" ;;
  *) echo '사용법: bash run.sh {check|carla|autoware|ui}' >&2; exit 2 ;;
esac
