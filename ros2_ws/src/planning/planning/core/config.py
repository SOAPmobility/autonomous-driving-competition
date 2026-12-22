"""params.yaml(ROS 파라미터) <-> 판단 파이썬 설정 객체."""
from dataclasses import fields

from .avoid import AvoidParams
from .control import ControlParams


def control_defaults():
    return {f'control.{f.name}': f.default for f in fields(ControlParams)}


def build_control_params(get):
    kw = {}
    for f in fields(ControlParams):
        v = get(f'control.{f.name}')
        kw[f.name] = type(f.default)(v)
    return ControlParams(**kw)


def avoid_defaults():
    return {f'avoid.{f.name}': f.default for f in fields(AvoidParams)}


def build_avoid_params(get):
    return AvoidParams(**{f.name: type(f.default)(get(f'avoid.{f.name}')) for f in fields(AvoidParams)})
