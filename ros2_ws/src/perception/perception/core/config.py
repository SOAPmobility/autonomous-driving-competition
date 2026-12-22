"""params.yaml(ROS 파라미터) <-> 인지 파이썬 설정 객체."""
from dataclasses import fields
import numpy as np

from .birdeye import BirdEye
from .lane import LaneParams

BEV_DEFAULTS = {
    'bev.image_pts': [180.0, 460.0, 460.0, 460.0, 400.0, 300.0, 240.0, 300.0],
    'bev.ground_pts': [-0.45, 0.6, 0.45, 0.6, 0.45, 1.6, -0.45, 1.6],
    'bev.x_min': -1.5,
    'bev.x_max': 1.5,
    'bev.y_min': 0.4,
    'bev.y_max': 2.5,
    'bev.res': 0.01,
}


def lane_defaults():
    return {f'lane.{f.name}': f.default for f in fields(LaneParams)}


def build_birdeye(get):
    img = np.asarray(get('bev.image_pts'), float).reshape(-1, 2)
    gnd = np.asarray(get('bev.ground_pts'), float).reshape(-1, 2)
    return BirdEye(img, gnd, get('bev.x_min'), get('bev.x_max'), get('bev.y_min'), get('bev.y_max'), get('bev.res'))


def build_dataclass(cls, prefix, get):
    kw = {}
    for f in fields(cls):
        v = get(f'{prefix}.{f.name}')
        kw[f.name] = type(f.default)(v)
    return cls(**kw)


def load_yaml_params(path):
    """ROS 형식 yaml('/**: ros__parameters: ...')을 평평한 dict로."""
    import yaml
    with open(path, encoding='utf-8') as fp:
        data = yaml.safe_load(fp)
    flat = {}

    def walk(d, pre=''):
        for k, v in d.items():
            key = f'{pre}.{k}' if pre else k
            if isinstance(v, dict):
                walk(v, key)
            else:
                flat[key] = v

    for node_block in data.values():
        walk(node_block.get('ros__parameters', {}))
    merged = dict(BEV_DEFAULTS)
    merged.update(lane_defaults())
    merged.update(flat)
    return merged
