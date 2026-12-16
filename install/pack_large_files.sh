#!/usr/bin/env bash
# Only for updating the GitHub release: packs CARLA and the models on the PC that already works.
# Usage: bash install/pack_large_files.sh <output folder>
set -euo pipefail
[[ $# -eq 1 ]] || { echo '사용법: bash install/pack_large_files.sh <저장할 폴더>' >&2; exit 2; }
dist="$HOME/carla_truck_src/Dist"
data="$HOME/autoware_data"
for d in "$dist/AsanVisualLoading" "$data/ml_models"; do [[ -d "$d" ]] || { echo "폴더가 없습니다: $d" >&2; exit 1; }; done
[[ -z "$(find "$dist/AsanVisualLoading" -xtype l -print -quit)" ]] || { echo 'CARLA 폴더에 끊어진 링크가 있습니다.' >&2; exit 1; }
mkdir -p "$1"; out="$(realpath -- "$1")"
[[ -z "$(ls -A "$out")" ]] || { echo "빈 폴더를 지정하세요: $out" >&2; exit 1; }
free=$(df -BG --output=avail "$out" | tail -1 | tr -dc 0-9)
(( free >= 22 )) || { echo "여유 공간이 부족합니다: ${free} GB (22 GB 필요)" >&2; exit 1; }

# -h stores the real files: this build is mostly links into another local folder.
# GitHub release files must stay below 2 GB each. TensorRT .engine caches are per GPU.
pack() {
  echo "묶는 중: $2"
  tar -h -c -C "$1" --exclude='*.engine' --exclude='*/Saved/Logs/*' --exclude='*/Saved/Crashes/*' "$2" | zstd -q -T0 -9 | split -b 1900M -d - "$out/$2.tar.zst."
}
pack "$dist" AsanVisualLoading
pack "$data" ml_models
cd "$out"
sha256sum -- *.tar.zst.* > SHA256SUMS
du -sh "$out"
echo "완료: *.tar.zst.* 파일을 깃허브 릴리스에 올리고, SHA256SUMS를 install/release_files.sha256으로 저장하세요."
