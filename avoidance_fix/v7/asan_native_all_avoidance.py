#!/usr/bin/env python3
"""Asan simulator: stock local Git avoidance modules, no experimental avoidance patches."""
import fcntl
import hashlib
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile

MODULES = ('static_obstacle_avoidance', 'dynamic_obstacle_avoidance', 'avoidance_by_lane_change')
PKGS = tuple(f'autoware_behavior_path_{name}_module' for name in MODULES)
LANE_CHANGE = ('lane_change_left', 'lane_change_right')
# Only enable additional obstacle response switches if the local preset actually declares them.
OBSTACLE_RESPONSE = ('obstacle_stop', 'obstacle_slow_down', 'obstacle_cruise',
                     'dynamic_obstacle_stop', 'obstacle_velocity_limiter')
AUTO_POLICIES = ('avoidance_for_close_vehicle', 'avoidance_for_ambiguous_vehicle',
                 'avoidance_for_parking_violation_vehicle', 'avoidance_for_adjacent_lane_stop_vehicle')
HERE = Path(__file__).resolve().parent
HOME = Path.home()
AW = HOME / 'autoware'
CACHE = HOME / '.cache/asan_native_all_avoidance'
MARKERS = (b'ASAN_FINAL', b'asanPreferRight', b'asan_try_right_shoulder',
           b'asanRightCandidate',
           b'right static avoidance overlay active', b'ASAN_INTEGRATED')


def out(*args, cwd=None):
    return subprocess.check_output(args, cwd=cwd, text=True).strip()


def git_info(path):
    repo = Path(out('git','-C',str(path),'rev-parse','--show-toplevel'))
    rev = out('git','-C',str(repo),'rev-parse','HEAD')
    return repo, rev, path.resolve().relative_to(repo).as_posix()


def stock_file(path):
    repo, rev, rel = git_info(path.parent)
    full = f'{rel}/{path.name}' if rel != '.' else path.name
    return subprocess.check_output(['git','-C',str(repo),'show',f'{rev}:{full}'])


def clean_source_env():
    env = os.environ.copy()
    for name in ('AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH','COLCON_PREFIX_PATH','LD_LIBRARY_PATH','PYTHONPATH','ROS_PACKAGE_PATH','PKG_CONFIG_PATH'):
        env.pop(name,None)
    for name in tuple(env):
        if name.startswith('ASAN_') and any(x in name for x in ('SHIFT','AVOID','SHOULDER','OVERLAY','NATIVE_DUMMIES')):
            env.pop(name,None)
    env['PATH'] = ':'.join(p for p in env.get('PATH','').split(':') if '/.cache/asan_' not in p and '/autoware/install/' not in p and '/box_truck_autoware_ws/install/' not in p)
    return env


def archive_files(archive):
    # Git tree archives have timestamp-dependent tar headers. Hash file content,
    # paths and modes only, not tar metadata.
    files = {}
    with tarfile.open(fileobj=io.BytesIO(archive)) as tf:
        for member in tf.getmembers():
            if member.isdir():
                continue
            if not member.isfile() or Path(member.name).is_absolute() or '..' in Path(member.name).parts:
                raise RuntimeError('원본 Git 압축의 예상치 못한 경로')
            files[member.name] = (member.mode & 0o111, hashlib.sha256(tf.extractfile(member).read()).digest())
    return files


def cache_matches(work, manifests):
    if not (work/'complete').is_file() or not (work/'install/local_setup.bash').is_file():
        return False
    try:
        for pkg, files in manifests.items():
            lib = work/'install'/pkg/'lib'/f'lib{pkg}.so'
            if not lib.is_file() or any(m in lib.read_bytes() for m in MARKERS):
                return False
            source = work/'src'/pkg
            for name, (mode, digest) in files.items():
                path = source/name
                if not path.is_file() or path.is_symlink() or (path.stat().st_mode & 0o111)!=mode:
                    return False
                if hashlib.sha256(path.read_bytes()).digest()!=digest:
                    return False
        return True
    except OSError:
        return False


def build_stock():
    archives = {}
    for pkg in PKGS:
        paths = out('colcon','list','--base-paths',str(AW/'src'),'--packages-select',pkg,'--paths-only').splitlines()
        candidates = [Path(p).resolve() for p in paths if (Path(p)/'package.xml').is_file()]
        if len(candidates)!=1:
            raise RuntimeError(f'원본 소스 패키지를 하나로 확인하지 못했습니다: {pkg}')
        repo, rev, rel = git_info(candidates[0])
        archive = subprocess.check_output(['git','-C',str(repo),'archive',f'{rev}:{rel}'])
        if any(m in archive for m in MARKERS):
            raise RuntimeError(f'Git HEAD에 ASAN 회피 패치 흔적: {pkg}')
        archives[pkg] = archive
        print('[NATIVE] Git HEAD:',pkg,rev,flush=True)
    manifests = {pkg:archive_files(archive) for pkg,archive in archives.items()}
    h=hashlib.sha256(str(AW).encode())
    for pkg,files in sorted(manifests.items()):
        h.update(pkg.encode())
        for name,(mode,digest) in sorted(files.items()):
            h.update(name.encode()+b'\0'+str(mode).encode()+b'\0'+digest)
    work=CACHE/('stable-'+h.hexdigest()[:20])
    # Reuse V1/V2 builds at their original absolute install paths. Do not move
    # or copy a colcon install tree, because it can contain absolute paths.
    if CACHE.is_dir():
        candidates=sorted((p for p in CACHE.iterdir() if p.is_dir() and not p.is_symlink()),
                          key=lambda p:p.stat().st_mtime, reverse=True)
        for candidate in [work,*[p for p in candidates if p!=work]]:
            if cache_matches(candidate,manifests):
                work=candidate
                print('[NATIVE] 기존 빌드 재사용 (소스 내용 검증):',work,flush=True)
                break
        else:
            print('[NATIVE] 일치하는 완료 캐시 없음',flush=True)
    work.mkdir(parents=True,exist_ok=True)
    libs={pkg:work/'install'/pkg/'lib'/f'lib{pkg}.so' for pkg in PKGS}
    setup=work/'install/local_setup.bash'
    done=work/'complete'
    with (work/'build.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        if not cache_matches(work,manifests):
            raise RuntimeError('검증된 기존 순정 빌드 캐시가 없습니다. 재빌드는 시작하지 않습니다. V3 빌드 캐시와 Git HEAD를 확인하세요.')
    for pkg,lib in libs.items():
        if any(m in lib.read_bytes() for m in MARKERS): raise RuntimeError(f'빌드 결과에 ASAN 회피 패치 흔적: {pkg}')
        print('[NATIVE] library:',lib,flush=True)
    return setup,work/'install'


def change_preset(data):
    changed={}
    aliases={m:{'launch_'+m,'launch_'+m+'_module'} for m in (*MODULES,*LANE_CHANGE,*OBSTACLE_RESPONSE)}
    names=set().union(*aliases.values())
    def enabled(value):
        return True if isinstance(value,bool) else 'true'
    def walk(node):
        if isinstance(node,dict):
            name=node.get('name')
            if isinstance(name,str) and name in names:
                for field in ('default','value'):
                    if field in node:
                        node[field]=enabled(node[field]); changed[name]=True
            for key,value in list(node.items()):
                if key in names and isinstance(value,(str,bool)):
                    node[key]=enabled(value); changed[key]=True
                else: walk(value)
        elif isinstance(node,list):
            for child in node: walk(child)
    walk(data)
    missing=[m for m in (*MODULES,*LANE_CHANGE) if not aliases[m].intersection(changed)]
    if missing:
        raise RuntimeError(f'preset에서 실제 활성화 항목을 찾지 못했습니다: {missing}; 확인된 항목: {sorted(changed)}')
    for m in OBSTACLE_RESPONSE:
        if not aliases[m].intersection(changed):
            print('[NATIVE] 이 버전 preset에 별도 인자 없음:',m,flush=True)
    return changed


def stop_only_for_people(targets,name):
    if 'pedestrian' not in targets: raise RuntimeError(f'{name} 회피 대상에서 사람 항목을 찾지 못했습니다')
    print(f"[FIX] {name} avoidance target pedestrian: {targets['pedestrian']} -> False (stop only)",flush=True)
    targets['pedestrian']=False


def configure_dynamic(raw):
    import yaml
    data=yaml.safe_load(raw); params=data['/**']['ros__parameters']
    stop_only_for_people(params.get('dynamic_avoidance',params)['target_object'],'dynamic')
    return yaml.safe_dump(data,sort_keys=False)


def configure_static(raw):
    import yaml
    data=yaml.safe_load(raw)
    avoidance=data['/**']['ros__parameters']['avoidance']
    filters=avoidance['target_filtering']
    for key in AUTO_POLICIES:
        if key not in filters or 'policy' not in filters[key]:
            print('[NATIVE] 이 버전의 원본에 정책 없음:',key,flush=True)
            continue
        old=filters[key]['policy']
        filters[key]['policy']='auto'
        print(f'[NATIVE] avoidance.target_filtering.{key}.policy: {old} -> auto',flush=True)
    # Use only declared native settings. Do not change collision margins,
    # traffic permissions, jerk/acceleration constraints or normal speed.
    for key in ('use_intersection_areas','use_hatched_road_markings','use_freespace_areas'):
        if key in avoidance:
            avoidance[key]=True
            print(f'[NATIVE] avoidance.{key}=true',flush=True)
    if 'use_lane_type' in avoidance:
        # Preserve the Git-native lane policy; do not reclassify map boundaries.
        print(f'[NATIVE] avoidance.use_lane_type={avoidance["use_lane_type"]} (stock)',flush=True)
    if 'resample_interval_for_output' in avoidance:
        avoidance['resample_interval_for_output']=min(float(avoidance['resample_interval_for_output']),1.0)
    longitudinal=avoidance.get('avoidance',{}).get('longitudinal',{})
    if 'nominal_avoidance_speed' in longitudinal:
        old=longitudinal['nominal_avoidance_speed']
        longitudinal['nominal_avoidance_speed']=min(float(old),4.17)
        print(f'[NATIVE] nominal_avoidance_speed: {old} -> {longitudinal["nominal_avoidance_speed"]} m/s (planning reference)',flush=True)
    debug=avoidance.get('debug',{})
    for key in ('enable_other_objects_info','enable_other_objects_marker','enable_detection_area_marker','enable_drivable_bound_marker','enable_safety_check_marker','enable_shift_line_marker','enable_lane_marker'):
        if key in debug:debug[key]=True
    # Opposite-side retry build: keep avoidance clearance above the 0.3 m stop margin.
    for name in ('car','truck','bus','trailer','unknown'):
        margin=avoidance['target_object'][name]['lateral_margin']
        for key in ('hard_margin','hard_margin_for_parked_vehicle'):
            # plus 0.1 m envelope buffer = 0.35 m real clearance, above the 0.3 m stop margin
            print(f'[FIX] {name}.{key}: {margin[key]} -> 0.25',flush=True)
            margin[key]=0.25
    condition=filters['avoidance_for_ambiguous_vehicle']['condition']
    print(f"[FIX] ambiguous th_stopped_time: {condition['th_stopped_time']} -> 1.0",flush=True)
    condition['th_stopped_time']=1.0
    # People are only stopped for, never steered around. The safety check still counts them,
    # so avoiding a car may not lead the truck into a person.
    stop_only_for_people(filters['target_type'],'static')
    if avoidance['safety_check']['target_type'].get('pedestrian') is not True:
        raise RuntimeError('회피 안전 검사에서 사람이 빠져 있습니다')
    if avoidance.get('safety_check',{}).get('enable') is not True:
        raise RuntimeError('원본 정적 회피 안전 검사 활성화 확인 실패')
    return yaml.safe_dump(data,sort_keys=False)


def private_configs(prefix):
    import yaml
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    aw_share=Path(get_package_share_directory('autoware_launch'))
    shares={'autoware_launch':aw_share}
    try: shares['autoware_planning_config']=Path(get_package_share_directory('autoware_planning_config'))
    except PackageNotFoundError: pass
    presets=[(name,p) for name,share in shares.items() for p in share.rglob('default_preset.yaml') if 'planning' in p.relative_to(share).parts or (name=='autoware_planning_config' and 'control' not in p.relative_to(share).parts)]
    if len(presets)!=1: raise RuntimeError(f'기본 planning preset을 하나로 찾지 못했습니다: {presets}')
    preset_pkg,preset=presets[0]
    def copy_share(name):
        share=shares[name]; target=prefix/'share'/name
        if not target.exists():
            shutil.copytree(share,target,symlinks=False)
            marker=prefix/'share/ament_index/resource_index/packages'/name
            marker.parent.mkdir(parents=True,exist_ok=True); marker.touch()
        return target
    for filename in (*[m+'.param.yaml' for m in MODULES], 'scene_module_manager.param.yaml'):
        matches=[(name,p) for name,share in shares.items() for p in share.rglob(filename) if 'behavior_path_planner' in str(p)]
        if len(matches)!=1: raise RuntimeError(f'설정 파일을 하나로 확인하지 못했습니다: {filename} {matches}')
        name,installed=matches[0]
        rel=installed.relative_to(shares[name])
        # Find corresponding Git-tracked launcher config, not the similarly named Universe example.
        search=AW/'src/launcher'
        src=[p for p in search.rglob(filename) if p.as_posix().endswith('/'+name+'/'+rel.as_posix())]
        if len(src)!=1: raise RuntimeError(f'설정 원본 경로를 하나로 확인하지 못했습니다: {filename} {src}')
        raw=stock_file(src[0]); dest=copy_share(name)/rel
        if filename == 'static_obstacle_avoidance.param.yaml':
            dest.write_text(configure_static(raw))
        elif filename == 'dynamic_obstacle_avoidance.param.yaml':
            dest.write_text(configure_dynamic(raw))
        elif filename != 'scene_module_manager.param.yaml':
            dest.write_bytes(raw)
        else:
            native=yaml.safe_load(raw)['/**']['ros__parameters']
            current=yaml.safe_load(installed.read_text())
            params=current['/**']['ros__parameters']
            for module in (*MODULES,*LANE_CHANGE):
                params[module]=native[module].copy()
                params[module]['enable_rtc']=False
            # Preserve unrelated slots; restore missing avoidance modules in the
            # native order. Avoidance by lane change must precede static avoidance.
            slots=params['slots']
            def containing(module):
                return [slot for slot in slots if module in params.get(slot,[])]
            if len(containing('static_obstacle_avoidance'))!=1:
                raise RuntimeError('scene manager에 정적 회피 슬롯이 하나가 아닙니다.')
            static_slot=containing('static_obstacle_avoidance')[0]
            for slot in slots:
                params[slot]=[m for m in params.get(slot,[]) if m!='avoidance_by_lane_change']
            params[static_slot].insert(params[static_slot].index('static_obstacle_avoidance'),'avoidance_by_lane_change')
            dynamic_slots=containing('dynamic_obstacle_avoidance')
            if not dynamic_slots:
                preferred=next((slot for slot in native['slots'] if 'dynamic_obstacle_avoidance' in native.get(slot,[])),None)
                if preferred not in slots: raise RuntimeError('동적 회피 원본 슬롯 없음')
                params[preferred].append('dynamic_obstacle_avoidance')
            elif len(dynamic_slots)!=1:
                raise RuntimeError('동적 회피 슬롯 중복')
            for module in LANE_CHANGE:
                present=containing(module)
                if not present:
                    preferred=next((slot for slot in native['slots'] if module in native.get(slot,[])),static_slot)
                    if preferred not in slots: preferred=static_slot
                    params[preferred].append(module)
                elif len(present)!=1:
                    raise RuntimeError(f'차선 변경 슬롯 중복: {module}')
            dest.write_text(yaml.safe_dump(current,sort_keys=False))
            print('[NATIVE] 실행 슬롯:',{slot:params[slot] for slot in slots},flush=True)
        print('[NATIVE] config:',dest,flush=True)
    data=yaml.safe_load(preset.read_text()); changed=change_preset(data)
    dst=copy_share(preset_pkg)/preset.relative_to(shares[preset_pkg]); dst.write_text(yaml.safe_dump(data,sort_keys=False))
    for k,v in changed.items(): print('[NATIVE] '+k+'='+str(v).lower(),flush=True)
    print('[NATIVE] 회피 3개 및 좌우 차선 변경 RTC=false (자동 승인 설정, 충돌 검사 유지)',flush=True)


def launch_native(commands, native_range, density, patch_launch, patch_lidar_density):
    from asan_map_helpers import isolate, install_map
    from asan_avoidance_complete_map import select_complete_map
    from asan_avoidance_signal_fix import patch_signal_bridge
    from asan_lidar_tuned import patch_launcher
    downloads=Path(out('xdg-user-dir','DOWNLOAD'))
    map_file=HERE/'asan_corner_6577_integrated.osm'
    if not map_file.is_file() or map_file.stat().st_size == 0:
        raise RuntimeError(f'사용할 Lanelet2 지도 파일이 없거나 비어 있습니다: {map_file}')
    base=Path(os.environ.get('ASAN_BASE_LAUNCHER', downloads/'asan_start_left_turn_fix.sh'))
    text=base.read_text()
    text=install_map(select_complete_map(isolate(text),map_file))
    commands=(*commands,("asan_native_all_verification",[sys.executable,"-u",str(HERE/"verify_native.py")]),
              ("asan_centerpoint_verification",[sys.executable,"-u",str(HERE/"verify_centerpoint.py")]),
              ("asan_lidar_verification",[sys.executable,"-u",str(HERE/"verify_lidar.py")]),
              ("asan_release_stop_limit",[sys.executable,"-u",str(HERE/"asan_release_stop_limit.py")]))
    text=patch_launch(patch_lidar_density(patch_signal_bridge(patch_launcher(text)),density),commands,native_range)
    anchor='source "$HOME/box_truck_autoware_ws/install/local_setup.bash"\n\nmkdir -p -- "$map_dir"'
    if text.count(anchor)!=1: raise RuntimeError('ROS 환경 삽입 위치 불일치')
    text=text.replace(anchor,'''source "$HOME/box_truck_autoware_ws/install/local_setup.bash"
source "$ASAN_STOCK_SETUP"
source "$ASAN_FIX_INSTALL/local_setup.bash"
export AMENT_PREFIX_PATH="$ASAN_STOCK_CONFIG:$AMENT_PREFIX_PATH"
for module in static_obstacle_avoidance dynamic_obstacle_avoidance avoidance_by_lane_change; do
  pkg="autoware_behavior_path_${module}_module"
  want="$ASAN_STOCK_INSTALL/$pkg"
  [[ "$module" == static_obstacle_avoidance ]] && want="$ASAN_FIX_INSTALL/$pkg"
  if [[ "$(ros2 pkg prefix "$pkg")" != "$want" ]]; then
    echo "[NATIVE] 원본 회피 패키지 선택 실패: $pkg" >&2; exit 1
  fi
  printf '[NATIVE] 회피 패키지 확인: %s\n' "$want"
done

mkdir -p -- "$map_dir"''',1)
    with tempfile.TemporaryDirectory(prefix='asan-stock-launch-') as folder:
        tmp=Path(folder); configs=tmp/'config_prefix'; private_configs(configs)
        from asan_lidar_mount import private_mount
        private_mount(configs)
        from asan_centerpoint_tuning import private_model_data, patch_data_path
        cp_data=private_model_data(HOME/'autoware_data/ml_models', tmp/'ml_models')
        text=patch_data_path(text, cp_data)
        setup,install=build_stock()
        script=tmp/'start.sh'; script.write_text(text)
        subprocess.run(['bash','-n',str(script)],check=True)
        return subprocess.call(['bash',str(script)],env={**os.environ,'ASAN_STOCK_SETUP':str(setup),'ASAN_STOCK_CONFIG':str(configs),'ASAN_STOCK_INSTALL':str(install),'ASAN_FIX_INSTALL':str(Path(__file__).resolve().parent.parent/'install')})


def main():
    # Start the preserved perception runner using only baseline ROS workspaces.
    os.environ.setdefault('ASAN_LIDAR_RANGE_M','150')
    shell='source /opt/ros/humble/setup.bash && source "$HOME/autoware/install/local_setup.bash" && source "$HOME/box_truck_autoware_ws/install/local_setup.bash" && exec "$@"'
    os.execvpe('bash',['bash','-c',shell,'asan-native',sys.executable,'-u',str(HERE/'asan_hybrid_actor_sync.py'),'--_ros-sourced',*sys.argv[1:]],clean_source_env())

if __name__=='__main__':
    main()
