"""fleet_manager.launch.py 인자 → Node 파라미터. launch 없이 시험한다.

충전·에너지·인터럽트 인자는 비우면(기본) 넘기지 않는다. 예전에는 launch 기본값(charging false 등)을 늘 넘겨서
extra_params_file(시연 프로필 yaml)에 적은 값이 그 뒤에 덮여 꺼졌다. 비운 인자는 설정 파일(fleet_manager.yaml →
extra_params_file 순서) 값을 쓰고, 그 기본값은 예전 launch 기본값과 같다 (fleet_manager.yaml).
"""

from __future__ import annotations

import os
from typing import Callable, Mapping

import yaml


def _bool(value: str) -> bool:
    return value.lower() == 'true'


def _floats(value: str) -> list[float]:
    return [float(v) for v in yaml.safe_load(value)]


def _peaks(value: str) -> list[float]:
    # [시작, 끝, ...]. 비운 목록([])은 노드가 "끔"으로 읽는 [0.0]으로 넘긴다 (ROS 파라미터는 빈 목록 형을 모른다)
    return [float(v) for v in (yaml.safe_load(value) or [0.0])]


# (Node 파라미터, launch 인자, 형 변환). launch 인자가 빈 문자열이면 넘기지 않는다
OPTIONAL_ARGS: list[tuple[str, str, Callable[[str], object]]] = [
    ('charging.enabled', 'charging', _bool),
    ('charging.policy', 'charging_policy', str),
    ('charging.low_percent', 'charge_low_percent', float),
    ('charging.min_in_service', 'min_in_service', int),
    ('charging.stations_file', 'stations_file', str),
    ('charging.map_origin_in_world', 'map_origin_in_world', _floats),
    ('charging.peaks', 'peaks', _peaks),
    ('charging.pre_peak_s', 'pre_peak_s', float),
    ('charging.peak_max_charging', 'peak_max_charging', int),
    ('charging.peak_target_percent', 'peak_target_percent', float),
    ('energy.enabled', 'energy_check', _bool),
    ('energy.move_per_m', 'energy_move_per_m', float),
    ('energy.idle_per_s', 'energy_idle_per_s', float),
    ('energy.speed_mps', 'energy_speed_mps', float),
    ('energy.path_factor', 'energy_path_factor', float),
    ('assignment.battery_weight', 'battery_weight', float),
    ('interrupt.enabled', 'interrupt', _bool),
    ('interrupt.reserve_percent', 'interrupt_reserve_percent', float),
    ('assignment.standing_radius_m', 'standing_radius_m', float),
    ('assignment.idle_return_s', 'idle_return_s', float),
    ('assignment.stuck_after_failures', 'stuck_after_failures', int),
    ('assignment.stall_s', 'stall_s', float),
]


def optional_overrides(values: Mapping[str, str]) -> dict:
    """비우지 않은 충전·에너지 인자만 Node 파라미터로 바꾼다."""
    out = {}
    for param, name, convert in OPTIONAL_ARGS:
        value = values.get(name, '')
        if value != '':
            out[param] = convert(value)
    return out


def params_files(value: str, config_dir: str) -> list[str]:
    """extra_params_file: 쉼표로 여러 개 (앞에서부터 차례로 얹는다). 상대 이름이면 config_dir 아래."""
    files = [v.strip() for v in value.split(',') if v.strip()]
    return [f if os.path.isabs(f) else os.path.join(config_dir, f) for f in files]
