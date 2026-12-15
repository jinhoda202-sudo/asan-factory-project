#!/usr/bin/env bash
# Starts the improved V7 Autoware. Use instead of: ASAN_EXEC_5500.sh autoware
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ASAN_BASE_LAUNCHER="${ASAN_BASE_LAUNCHER:-$(dirname "$here")/01_entry/asan_start_left_turn_fix.sh}"
cd "$HOME"
exec python3 -u "$here/v7/asan_native_all_avoidance.py" "$@"
