"""로봇 위 상태 표시: 설정·텍스처·상태 이름이 서로 맞는지 (config/robot_status_display.yaml, models/robot_status)"""
import os
import re

import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CFG = yaml.safe_load(open(os.path.join(PKG, 'config', 'robot_status_display.yaml'), encoding='utf-8'))
TEX = os.path.join(PKG, 'models', 'robot_status', 'materials', 'textures')
LOGIC = open(os.path.join(PKG, 'include', 'amr_gazebo', 'robot_status_logic.hpp'), encoding='utf-8').read()


def test_every_state_has_texture_and_color():
    for key, st in CFG['states'].items():
        assert os.path.exists(os.path.join(TEX, f'state_{key}.png')), key
        assert st['color'] in CFG['colors'], key
        assert st['sub'] in ('dest', 'battery', 'none'), key


def test_logic_states_are_configured():
    used = set(re.findall(r'd\.state = [^;]*', LOGIC))
    names = set()
    for line in used:
        names.update(re.findall(r'"([a-z_]+)"', line))
    names.discard('loading')
    names.discard('unloading')
    missing = names - set(CFG['states'])
    assert not missing, missing


def test_battery_and_numbers():
    step = CFG['battery_step']
    for p in range(0, 101, step):
        assert os.path.exists(os.path.join(TEX, f'batt_{p}.png')), p
    for n in range(1, 11):
        assert os.path.exists(os.path.join(TEX, f'num_{n}.png')), n
    assert os.path.exists(os.path.join(TEX, 'blank.png'))


def test_restaurant_stations_have_destination():
    import importlib.util
    spec = importlib.util.spec_from_file_location('mst', os.path.join(PKG, 'scripts', 'make_status_textures.py'))
    mst = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mst)
    path = os.path.join(PKG, '..', '..', 'fleet', 'amr_fleet_manager', 'config', CFG['stations_file'])
    if not os.path.exists(path):
        return  # 설치본에서만 돌 때
    stations = yaml.safe_load(open(path, encoding='utf-8'))['stations']
    for name in stations:
        label = mst.station_label(name, CFG['destinations'])
        assert label, name
        assert os.path.exists(os.path.join(TEX, f'dest_{name}.png')), name
    assert mst.station_label('t05', CFG['destinations']) == '5번 테이블'
    assert mst.station_label('stall_3', CFG['destinations']) == '3번 매장'
    assert mst.station_label('charger_c2', CFG['destinations']) == '충전소'
    assert mst.station_label('c01', CFG['destinations']) == 'C1 테이블'
    assert mst.station_label('L03', CFG['destinations']) == 'L3 테이블'


def test_screen_stays_out_of_lidar_plane():
    # 라이다 스캔 평면 지면 0.33~0.405 m에는 시각 요소 금지 (계약). 화면은 머리(1.29 m) 위
    assert CFG['screen']['z'] > 1.29
