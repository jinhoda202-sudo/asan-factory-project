"""Private CenterPoint metadata profile for CARLA. Never modify installed YAML.
Matches the distance-binned parameters in the local Universe commit 6e477c6.
"""
from pathlib import Path
import math
import shutil
import yaml

TARGETS = {'CAR': 0.25, 'TRUCK': 0.20, 'BUS': 0.20, 'PEDESTRIAN': 0.10}


def tune_metadata(raw):
    data = yaml.safe_load(raw)
    params = data['/**']['ros__parameters']
    model = params['model_params']
    thresholds = model['detection_score_thresholds']
    bins = thresholds['distance_bin_upper_limits']
    scores = thresholds['min_confidence_scores']
    if not bins or any(not isinstance(v, (float, int)) or not math.isfinite(v) for v in bins):
        raise ValueError('CenterPoint distance bins invalid')
    if any(b <= a for a, b in zip(bins, bins[1:])):
        raise ValueError('CenterPoint distance bins not increasing')
    changes = {}
    for cls, target in TARGETS.items():
        if cls not in model['class_names'] or cls not in scores:
            continue
        old = scores[cls]
        if len(old) != len(bins) or any(type(v) not in (float, int) or not 0.0 <= v <= 1.0 for v in old):
            raise ValueError(f'CenterPoint invalid thresholds: {cls}')
        # Far buckets only; keep the V6 near thresholds. Do not change model grid.
        lower = [0.0, *bins[:-1]]
        new = [float(min(v, 0.18 if cls in ('TRUCK','BUS') and lo >= 40.0 else target))
               for v, lo in zip(old, lower)]
        scores[cls] = new
        changes[cls] = (list(old), new)
    if not {'TRUCK', 'BUS'} <= changes.keys():
        raise ValueError('CenterPoint TRUCK/BUS threshold fields not found')
    return yaml.safe_dump(data, sort_keys=False), changes


def private_model_data(source, dest):
    """Mirror model data; copy CenterPoint metadata and writable engine files.
    Other model packages use their original data directories as before.
    """
    source = Path(source).resolve()
    dest = Path(dest)
    if not source.is_dir():
        raise RuntimeError(f'[CENTERPOINT] model data root missing: {source}')
    cp = source / 'lidar_centerpoint'
    if not cp.is_dir():
        raise RuntimeError(f'[CENTERPOINT] model folder missing: {cp}')
    dest.mkdir(parents=True, exist_ok=False)
    for path in source.iterdir():
        if path.name != 'lidar_centerpoint':
            (dest / path.name).symlink_to(path, target_is_directory=path.is_dir())
    output = dest / 'lidar_centerpoint'
    output.mkdir()
    count = 0
    # The user's recorded Universe commit uses flat <model>_ml_package.param.yaml
    # files. Also allow per-variant folders without altering unrelated metadata.
    def mirror(src, dst):
        nonlocal count
        for p in sorted(src.iterdir()):
            q = dst / p.name
            if p.is_dir():
                q.mkdir()
                mirror(p, q)
            elif p.name.endswith('_ml_package.param.yaml') or p.name == 'ml_package.param.yaml':
                try:
                    text, changes = tune_metadata(p.read_text())
                except (KeyError, TypeError, ValueError, yaml.YAMLError) as e:
                    raise RuntimeError(f'[CENTERPOINT] unsupported metadata {p}: {e}') from e
                q.write_text(text)
                count += 1
                for cls, (old, new) in changes.items():
                    print(f'[CENTERPOINT] {p.relative_to(cp)} {cls}: {old} -> {new}', flush=True)
            elif p.suffix.lower() in ('.engine', '.plan', '.trt', '.cache') or p.suffix.lower() in ('.yaml', '.yml', '.json'):
                shutil.copy2(p, q)
            else:
                # ONNX weights are read-only inputs. Reuse their original files.
                q.symlink_to(p)
    mirror(cp, output)
    if not count:
        raise RuntimeError(f'[CENTERPOINT] no model metadata found: {cp}')
    print(f'[CENTERPOINT] private model root: {dest}; metadata files={count}', flush=True)
    return dest


def patch_data_path(text, path):
    old = 'include(sim, map_path=str(map_path), data_path=LaunchConfiguration("data_path"),'
    new = f'include(sim, map_path=str(map_path), data_path={str(path)!r},'
    if text.count(old) != 1:
        raise RuntimeError('[CENTERPOINT] data_path insertion point not unique')
    return text.replace(old, new, 1)
