"""Select the supplied Asan vector map in either launcher layout."""
import shlex

SHOULDER_COUNT = 347


def select_complete_map(text, map_file):
    source = '"$downloads/lanelet2_map.osm"'
    map_list = "for filename in lanelet2_map.osm pointcloud_map_0p6m.pcd map_projector_info.yaml; do"
    common_list = "for filename in pointcloud_map_0p6m.pcd map_projector_info.yaml; do"
    launch = 'ros2 launch "$launch_file" map_path:="$map_dir"'
    selection = f"asan_complete_map={shlex.quote(str(map_file))}\n"
    old_anchor = f"if ! python3 - {source} "
    new_anchor = 'if ! python3 - "$vector_map" '
    complete_anchor = 'if ! python3 - "$asan_complete_map" '
    if text.count(old_anchor) == 1 and text.count(map_list) == 1:
        text = text.replace(map_list, selection + common_list, 1)
        text = text.replace(old_anchor, complete_anchor, 1)
    elif text.count(new_anchor) == 1 and text.count(f"vector_map={source}") == 1:
        text = text.replace(f"vector_map={source}", selection + 'vector_map="$asan_complete_map"', 1)
        text = text.replace(new_anchor, complete_anchor, 1)
    else:
        raise ValueError("아산 런처에서 Lanelet2 지도 적용 위치를 확인하지 못했어요.")
    if text.count(launch) != 1:
        raise ValueError("아산 런처에서 Autoware 실행 위치를 확인하지 못했어요.")
    check = f'''asan_loaded_map="$map_dir/lanelet2_map.osm"
asan_shoulder_count="$(grep -c 'v="hatched_road_markings"' "$asan_loaded_map" || true)"
if [[ "$asan_shoulder_count" != "{SHOULDER_COUNT}" ]]; then
  printf '[지도] 갓길 %s개 확인. {SHOULDER_COUNT}개가 아니어서 실행을 중단해. 경로 %s\\n' "$asan_shoulder_count" "$asan_loaded_map" >&2
  exit 1
fi
printf '[지도] 적용 확인 · 갓길 %s개 · %s\\n' "$asan_shoulder_count" "$asan_loaded_map"
'''
    return text.replace(launch, check + launch, 1)
