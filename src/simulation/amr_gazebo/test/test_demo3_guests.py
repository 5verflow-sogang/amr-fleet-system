"""시연 3 손님 파일(guest_routines_restaurant_demo3.yaml → dynamic_obstacles_restaurant_routine_demo3.yaml) 관문 (12/5 손님엉킴).
ROS 없이 돈다. 저장소 밖(설치본)에서 원본 파일이 없으면 건너뛴다."""
import math
import os
from pathlib import Path

import pytest
import yaml

from amr_gazebo import handoff_story
from amr_gazebo.guest_routes import load_spec

HERE = os.path.dirname(__file__)


def _repo_file(rel):
    for up in Path(__file__).resolve().parents:
        if (up / rel).exists():
            return up / rel
    return None


def _demo3_guests():
    with open(os.path.join(HERE, '..', 'config', 'dynamic_obstacles_restaurant_routine_demo3.yaml'), encoding='utf-8') as f:
        return yaml.safe_load(f)['obstacles']


def test_load_spec_replace_swaps_the_included_guest_in_place(tmp_path):
    # replace: true인 손님은 include한 같은 id 손님을 그 자리(순서)에서 바꾸고, replace 키는 결과에 남지 않는다.
    # replace 없이 같은 id면 예전처럼 오류, include에 없는 id를 replace하면 오류
    (tmp_path / 'base.yaml').write_text(yaml.safe_dump({
        'places': {'a': [0, 0], 'b': [1, 0]},
        'guests': [{'id': 'g1', 'start': 'a', 'steps': [{'go': 'a', 'wait_s': [1, 1]}]},
                   {'id': 'g2', 'start': 'a', 'steps': [{'go': 'a', 'wait_s': [1, 1]}]}]}))
    new_g1 = {'id': 'g1', 'replace': True, 'start': 'b', 'steps': [{'go': 'b', 'wait_s': [2, 2]}]}
    (tmp_path / 'top.yaml').write_text(yaml.safe_dump({'include': ['base.yaml'], 'guests': [new_g1]}))
    spec = load_spec(tmp_path / 'top.yaml')
    assert [g['id'] for g in spec['guests']] == ['g1', 'g2']
    assert spec['guests'][0]['start'] == 'b' and 'replace' not in spec['guests'][0]
    (tmp_path / 'dup.yaml').write_text(yaml.safe_dump({'include': ['base.yaml'],
                                                        'guests': [{k: v for k, v in new_g1.items() if k != 'replace'}]}))
    with pytest.raises(ValueError):
        load_spec(tmp_path / 'dup.yaml')
    (tmp_path / 'miss.yaml').write_text(yaml.safe_dump({'include': ['base.yaml'], 'guests': [{**new_g1, 'id': 'g9'}]}))
    with pytest.raises(ValueError):
        load_spec(tmp_path / 'miss.yaml')


def test_demo3_walkers_do_not_sit_at_delivered_tables():
    # 배달 테이블(시연 3 작업 dropoff)의 '테이블 가운데 1 m 안'(handoff_story가 받는 손님·자리 지키기로 보는 범위)에 앉는 단계는
    # 판 시작부터 그 의자에 앉아 있던 손님(주인)의 자기 의자뿐이다. 걷다 와 남의 배달 테이블에 앉으면 음식을 받거나
    # '음식 기다림'으로 붙잡힌다 (12/5 GCP: routine_02 @ t04 231~243 s, routine_10 @ t14 250~258 s)
    tasks = _repo_file('tools/harness/tasks/demo_s3.yaml')
    stations_file = _repo_file('src/fleet/amr_fleet_manager/config/stations_restaurant.yaml')
    if tasks is None or stations_file is None:
        pytest.skip('원본 트리가 아니다')
    stations = handoff_story.load_stations(str(stations_file))
    with open(tasks, encoding='utf-8') as f:
        steps = yaml.safe_load(f)['steps']
    assert len(steps) == 1                              # 몰림 한 단계 (아래 주문 시각 계산의 가정)
    rush = steps[0]
    # 주문(작업 표에 오르는) 시각 ≈ 기동 5 s + 한가 delay + gap × 순번. 그 테이블의 마지막 주문
    ordered = {}
    for i, t in enumerate(rush['tasks']):
        if t['type'] == 'delivery':
            ordered[t['dropoff']] = 5.0 + rush['after']['delay_s'] + rush['gap_s'] * i
    delivered = set(ordered)
    assert {'t04', 't14', 't03', 't09'} <= delivered
    centers = {t: handoff_story.table_center(stations[t]) for t in delivered}
    bad, owners = [], set()
    for g in _demo3_guests():
        spawn = [g['spawn']['x'], g['spawn']['y']]
        for st in g['steps']:
            if not st.get('seated'):
                continue
            seat = st['path'][-1]
            for t, c in centers.items():
                if math.dist(seat, c) < handoff_story.TABLE_SEAT_R:
                    if seat != spawn:
                        bad.append((g['id'], st['name'], t))
                    else:
                        owners.add(t)
                        # 주인은 주문이 들어올 때까지(+ 여유 15 s) 첫 자리에 앉아 있다: 그때 앉아 있어야 handoff_story가
                        # 음식 + 30 s까지 붙잡는다. 먼저 떠나면 빈 테이블에 온 로봇이 늦은 손님·직원 대신(45 s)을 기다린다
                        first = g['steps'][0]
                        if first.get('seated') and first['path'][-1] == spawn:
                            if first['wait_s'][0] < ordered[t] + 15.0:
                                bad.append((g['id'], 'first wait', t, first['wait_s'][0], ordered[t]))
    assert bad == []
    assert {'t04', 't14', 't03', 't09'} <= owners         # 기본 손님 테이블에도 받을 주인은 남아 있다


def test_demo3_right_bench_guests_sit_clear_of_backrest_and_robot_stops():
    # 홀 동쪽 1/4(6인석 벤치 L01~L04)에 판 내내 앉은 손님이 있다 (12/5 손님엉킴: 8분 내내 비어 있던 흠).
    # 걷지 않는다(경로 = 의자 한 점, 앉은 채 시작). 앉는 점은 로봇 정차 자리에서 0.6 m 넘게, 몸 구(0.25 m)가 벤치 등받이 안쪽 면에
    # 안 닿게 (등받이: 벤치 모델 원점에서 등 쪽 0.219 m, 두께 0.08 m — restaurant.sdf L0N_bench_w/e)
    stations_file = _repo_file('src/fleet/amr_fleet_manager/config/stations_restaurant.yaml')
    world = _repo_file('src/simulation/amr_gazebo/worlds/restaurant.sdf')
    if stations_file is None or world is None:
        pytest.skip('원본 트리가 아니다')
    import re
    stops = [s[:2] for s in handoff_story.load_stations(str(stations_file)).values()]
    benches = {}
    for m in re.finditer(r'<model name="(L0\d)_bench_([we])"><static>true</static><pose>([^<]+)</pose>',
                         world.read_text(encoding='utf-8')):
        x, y = (float(v) for v in m.group(3).split()[:2])
        face = x + (-0.219 + 0.04 if m.group(2) == 'w' else 0.219 - 0.04)     # 등받이 안쪽 면 x
        benches[(m.group(1), m.group(2))] = (face, y)
    assert len(benches) == 8
    bench = [g for g in _demo3_guests() if 5.0 <= g['spawn']['x'] <= 10.5 and -2.5 <= g['spawn']['y'] <= 3.0]
    assert 2 <= len(bench) <= 4
    for g in bench:
        p = (g['spawn']['x'], g['spawn']['y'])
        assert all(st.get('seated') and st['path'] == [list(p)] for st in g['steps']), g['id']
        assert min(math.dist(p, s) for s in stops) >= 0.6, g['id']
        face, by = min(benches.values(), key=lambda b: math.hypot(b[0] - p[0], b[1] - p[1]))
        assert abs(p[1] - by) <= 0.936 - 0.25, g['id']                   # 벤치 길이(1.872 m) 안
        assert abs(p[0] - face) >= 0.25, g['id']                         # 등받이에 몸이 안 닿는다


def test_demo3_bench_guests_are_not_pushed_up_by_the_l_table_top():
    # 벤치 손님 몸 구(반지름 0.25 m, 앉으면 중심 z 약 0.82)가 L 식탁 위판 충돌체와 겹치면 위판이 손님(0x02)을 밀어 올려 판 내내 못 앉았다
    # (12/5 맥 통합 판: 몸 z 0.089에 굳음). 겹치는 위판은 collide_bitmask 0x01이어야 한다 (의자와 같은 방식, 로봇은 그대로 부딪힘)
    world = _repo_file('src/simulation/amr_gazebo/worlds/restaurant.sdf')
    if world is None:
        pytest.skip('원본 트리가 아니다')
    import re
    tops = {}
    for line in world.read_text(encoding='utf-8').splitlines():
        m = re.match(r'\s*<model name="(L0\d)"><static>true</static><pose>([^<]+)</pose>', line)
        if not m:
            continue
        x, y = (float(v) for v in m.group(2).split()[:2])
        c = re.search(r'<collision name="top"><pose>([^<]+)</pose><geometry><box><size>([^<]+)</size></box></geometry>(.*?)</collision>',
                      line)
        cz = float(c.group(1).split()[2])
        sx, sy, sz = (float(v) for v in c.group(2).split())
        tops[m.group(1)] = (x, y, cz, sx, sy, sz, '<collide_bitmask>0x01</collide_bitmask>' in c.group(3))
    assert len(tops) == 4
    bench = [g for g in _demo3_guests() if 5.0 <= g['spawn']['x'] <= 10.5 and -2.5 <= g['spawn']['y'] <= 3.0]
    assert bench
    for g in bench:
        p = (g['spawn']['x'], g['spawn']['y'], 0.82)
        for name, (x, y, cz, sx, sy, sz, guest_free) in tops.items():
            q = (min(max(p[0], x - sx / 2), x + sx / 2), min(max(p[1], y - sy / 2), y + sy / 2),
                 min(max(p[2], cz - sz / 2), cz + sz / 2))
            if math.dist(p, q) < 0.25:
                assert guest_free, (g['id'], name)
