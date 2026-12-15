"""Install the supplied Asan OSM in the isolated launcher map directory."""

OLD = 'map_dir="$HOME/autoware_data/maps/$map_name"'
NEW = 'map_dir="$runtime_dir/$map_name"'


def isolate(text):
    if text.count(OLD) != 1:
        raise RuntimeError('기존 지도 출력 경로를 하나로 확인하지 못했습니다. 원본 보호를 위해 중단합니다.')
    return text.replace(OLD, NEW, 1)


def install_map(text):
    start = 'if ! python3 - "$asan_complete_map" "$runtime_dir/right_corner.osm" <<\'ASAN_CORNER_MAP\''
    end = '\nASAN_LEFT_TURN_MAP\n'
    if text.count(start) != 1 or text.count(end) != 1:
        raise RuntimeError('구형 지도 보정 블록을 확인하지 못했습니다. 원본 보호를 위해 중단합니다.')
    a = text.index(start)
    b = text.index(end, a) + len(end)
    recovery = 'if [[ "$shoulder_mode" == 1 ]]; then\n  vector_map="$runtime_dir/recovery.osm"'
    recovery_start = text.find(recovery, 0, a)
    if recovery_start != -1:
        # The integrated map already contains the shoulder changes.
        a = recovery_start
    block = r'''if ! install -m 644 -- "$asan_complete_map" "$map_dir/lanelet2_map.osm"; then
  printf '[지도] OSM 복사 실패 · %s\n' "$asan_complete_map" >&2
  exit 1
fi
printf '[ASAN_MAP] OSM 적용 · %s\n' "$asan_complete_map"
'''
    return text[:a] + block + text[b:]
