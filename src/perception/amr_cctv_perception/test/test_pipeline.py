"""카메라 한 대 프레임 처리 (BT02, BT06)와 인식 한 주기. 검출기는 가짜로 넣는다. ROS 없이 돈다."""

from pathlib import Path

import numpy as np
import pytest
import yaml

from amr_cctv_perception.calibration import load_calibration
from amr_cctv_perception.pipeline import DUPLICATE, CameraPipeline, FrameResult, PipelineConfig, run_cycle, to_bgr
from amr_cctv_perception.projection import CameraModel, HomographyModel

TOP = CameraModel.from_pose([0.0, 0.0, 15.0, 0.0, 1.5708, 1.5708], 1280, 720, 90.0)
FRAME = np.zeros((720, 1280, 3), dtype=np.uint8)
REPO = Path(__file__).resolve().parents[4]


def box_at(x, y, h=0.8, half=10.0, conf=0.9):
    """map (x, y)에 선 사람의 탑뷰 상자 (중심이 높이 h 평면에서 (x, y))."""
    u, v = TOP.project((x, y, h))
    return (u - half, v - half, u + half, v + half), conf


def pipe(**kw):
    return CameraPipeline('top', TOP, PipelineConfig(map_bounds=(-12.5, 12.5, -8.5, 8.5), **kw))


def test_zero_people_is_valid_and_three_people_are_counted_after_confirmation():
    p = pipe()
    r = p.process(1.0, FRAME, lambda img: [])
    assert r.valid and r.people == []                         # 정상 영상 0명 = valid + 빈 목록 (unknown 아님)
    people = [(-5.0, 1.0), (2.0, -3.0), (8.0, 2.0)]
    r = p.process(1.2, FRAME, lambda img: [box_at(x, y) for x, y in people])
    assert r.valid and r.people == []                         # 첫 프레임: 아직 확정 전 (한 프레임 오검출 거름)
    r = p.process(1.4, FRAME, lambda img: [box_at(x, y) for x, y in people])
    assert len(r.people) == 3 and len({q.track_id for q in r.people}) == 3
    got = [c for xy in sorted(q.xy for q in r.people) for c in xy]
    assert got == pytest.approx([c for xy in sorted(people) for c in xy], abs=1e-6)


def test_invalid_frames_and_inference_errors_are_not_zero_people():
    p = pipe()
    assert not p.process(1.0, np.zeros((480, 640, 3), np.uint8), lambda img: []).valid     # 보정과 다른 해상도
    assert not p.process(1.1, None, lambda img: []).valid

    def broken(img):
        raise RuntimeError('cuda out of memory')

    r = p.process(1.2, FRAME, broken)
    assert not r.valid and 'inference' in r.reason


def test_out_of_frame_off_map_and_low_confidence_boxes_are_dropped():
    p = pipe(min_confidence=0.35)
    off_map = box_at(14.0, 0.0)                               # 화면 안이지만 지도(x ≤ 12.5) 밖
    outside = ((1290.0, 10.0, 1300.0, 20.0), 0.9)             # 화면 밖 중심
    low = box_at(0.0, 0.0, conf=0.2)
    for t in (1.0, 1.2):
        r = p.process(t, FRAME, lambda img: [off_map, outside, low])
    assert r.valid and r.people == [] and r.detections == 3


def test_predicted_only_tracks_are_not_published_and_ids_are_unique_per_frame():
    p = pipe()
    for t in (1.0, 1.2):
        p.process(t, FRAME, lambda img: [box_at(0.0, 0.0), box_at(0.3, 0.0)])
    r = p.process(1.4, FRAME, lambda img: [box_at(0.0, 0.0), box_at(0.3, 0.0)])
    assert len(r.people) == 2 and len({q.track_id for q in r.people}) == 2    # 가까운 두 사람을 하나로 세지 않는다
    r = p.process(1.6, FRAME, lambda img: [box_at(0.0, 0.0)])                 # 한 사람이 가려짐
    assert len(r.people) == 1                                                  # 예측만 한 트랙은 내지 않는다


def test_duplicate_and_backwards_timestamps():
    p = pipe()
    p.process(5.0, FRAME, lambda img: [box_at(0.0, 0.0)])
    p.process(5.2, FRAME, lambda img: [box_at(0.0, 0.0)])
    assert p.process(5.2, FRAME, lambda img: [box_at(0.0, 0.0)]).reason == DUPLICATE    # 같은 프레임 다시 안 함
    # 시각이 거꾸로 감(시뮬레이션 리셋): 지난 트랙을 버리고 새로 시작 (잘못된 캐시를 이어 쓰지 않는다)
    r = p.process(1.0, FRAME, lambda img: [box_at(0.0, 0.0)])
    assert r.valid and r.people == [] and p.resets == 1


def test_to_bgr_conversions():
    rgb = np.array([[[10, 20, 30], [40, 50, 60]]], dtype=np.uint8)              # 1 x 2, rgb8
    assert to_bgr(rgb.tobytes(), 2, 1, 6, 'rgb8').tolist() == [[[30, 20, 10], [60, 50, 40]]]
    assert to_bgr(rgb.tobytes(), 2, 1, 6, 'bgr8').tolist() == rgb.tolist()
    padded = np.zeros((1, 8), np.uint8)                                         # step이 행보다 긴 경우 (끝 2 B 채움)
    padded[0, :6] = rgb.reshape(-1)
    assert to_bgr(padded.tobytes(), 2, 1, 8, 'rgb8').tolist() == [[[30, 20, 10], [60, 50, 40]]]
    rgba = np.array([[[10, 20, 30, 255]]], dtype=np.uint8)
    assert to_bgr(rgba.tobytes(), 1, 1, 4, 'rgba8').tolist() == [[[30, 20, 10]]]
    for bad in (('mono8', 6), ('rgb8', 2)):
        with pytest.raises(ValueError):
            to_bgr(rgb.tobytes(), 2, 1, bad[1], bad[0])



def test_hold_keeps_missed_person_for_hold_frames_at_last_observed_position_with_age():
    p = pipe(hold_frames=1, coast_frames=2)
    for t in (1.0, 2.0):
        p.process(t, FRAME, lambda img: [box_at(3.0, 1.0)])
    r = p.process(4.5, FRAME, lambda img: [])                 # 한 프레임 놓침: 마지막 실제 관측 위치로, age 2.5 s
    assert len(r.people) == 1 and r.people[0].age_s == pytest.approx(2.5)
    assert r.people[0].xy == pytest.approx((3.0, 1.0), abs=1e-6) and r.people[0].confidence == 0.9
    r = p.process(5.0, FRAME, lambda img: [])                 # 두 프레임째: 유지 1프레임 넘김 → 내지 않는다 (트랙은 남음)
    assert r.people == [] and len(p.tracker.tracks) == 1
    p.process(5.5, FRAME, lambda img: [])                     # 세 프레임째: coast 2프레임 넘김 → 트랙을 지운다
    assert p.tracker.tracks == []
    for bad in (dict(hold_frames=3, coast_frames=2), dict(coast_frames=0), dict(hold_frames=-1), dict(hold_frames=0.5)):
        with pytest.raises(ValueError):
            pipe(**bad)


@pytest.mark.parametrize('cycle', [0.2, 1.0, 2.5, 3.2, 10.0])
def test_one_missed_frame_is_held_whatever_the_camera_cycle(cycle):
    # #378 리뷰 재현: 맞음, 맞음, 놓침, 맞음. 예전(hold_s 1 s, max_coast_time 3 s)은 이 카메라 주기가 1.0 s면 [0, 1, 1, 1],
    # 2.5 s면 [0, 1, 0, 1], 3.2 s면 [0, 1, 0, 0]이었다 (나이를 같은 카메라 프레임 사이로 재 늘 한 주기 이상이다)
    p = pipe(confirm_hits=2, hold_frames=1, coast_frames=3)
    counts, ids = [], set()
    for k, hit in enumerate([True, True, False, True]):
        r = p.process(1.0 + k * cycle, FRAME, (lambda img: [box_at(3.0, 1.0)]) if hit else (lambda img: []))
        counts.append(len(r.people))
        ids |= {q.track_id for q in r.people}
    assert counts == [0, 1, 1, 1] and len(ids) == 1          # 같은 트랙이 이어진다 (다시 확정을 기다리지 않는다)


def test_track_is_kept_for_coast_frames_misses_then_deleted():
    seen, gone = [True, True, False, False, False, True], [True, True, False, False, False, False, True]
    for pattern, want in ((seen, 1), (gone, 0)):
        p = pipe(confirm_hits=2, hold_frames=0, coast_frames=3)
        for k, hit in enumerate(pattern):
            r = p.process(1.0 + 3.0 * k, FRAME, (lambda img: [box_at(3.0, 1.0)]) if hit else (lambda img: []))
        # 3프레임 놓친 뒤 다시 보이면 같은 트랙을 바로 낸다. 4프레임 놓치면 지워져 새 트랙이 다시 확정을 기다린다
        assert len(r.people) == want


def test_invalid_frames_are_not_counted_as_missed():
    p = pipe(confirm_hits=2, hold_frames=0, coast_frames=1)
    for t in (1.0, 2.0):
        p.process(t, FRAME, lambda img: [box_at(3.0, 1.0)])
    for t in (3.0, 4.0, 5.0):
        assert not p.process(t, None, lambda img: []).valid        # 영상 문제: 추적기에 안 넣는다
    r = p.process(6.0, FRAME, lambda img: [box_at(3.0, 1.0)])
    assert len(r.people) == 1                                     # 놓친 프레임이 아니라 트랙이 그대로 남았다


def test_people_beyond_max_range_from_camera_are_dropped():
    west = CameraModel.from_pose([-10.0, -7.8, 1.6, 0.0, 0.15, 1.5708], 1280, 720, 70.0)
    p = CameraPipeline('west', west, PipelineConfig(view='oblique', plane_height_m=0.0, max_range_m=6.0))

    def feet(x, y):
        u, v = west.project((x, y, 0.0))
        return (u - 10, v - 40, u + 10, v), 0.9          # 발이 상자 아래 가운데

    for t in (1.0, 2.0):
        r = p.process(t, FRAME, lambda img: [feet(-10.0, -3.0), feet(-10.0, 0.0)])   # 4.8 m, 7.8 m
    assert [q.xy for q in r.people] == [pytest.approx((-10.0, -3.0), abs=1e-6)]


def test_max_range_also_applies_to_homography_calibration():
    # 실제 CCTV(바닥 대응점)도 카메라 바로 아래 점(camera_xy)에서 거리를 잰다. 없으면 거리 제한을 조용히 빼지 않고 알린다
    west = CameraModel.from_pose([-10.0, -7.8, 1.6, 0.0, 0.15, 1.5708], 1280, 720, 70.0)
    grounds = [(-12.0, -4.0), (-8.0, -4.0), (-7.0, 1.0), (-13.0, 1.0), (-10.0, -2.0)]
    pixels = [west.project((x, y, 0.0)) for x, y in grounds]
    h = HomographyModel.fit(pixels, grounds, 1280, 720, nadir_xy=(-10.0, -7.8))
    p = CameraPipeline('door', h, PipelineConfig(view='oblique', plane_height_m=0.0, max_range_m=6.0))

    def feet(x, y):
        u, v = h.project((x, y))
        return (u - 10, v - 40, u + 10, v), 0.9

    for t in (1.0, 2.0):
        r = p.process(t, FRAME, lambda img: [feet(-10.0, -3.0), feet(-10.0, 0.0)])   # 4.8 m, 7.8 m
    assert [q.xy for q in r.people] == [pytest.approx((-10.0, -3.0), abs=1e-6)]
    with pytest.raises(ValueError):
        CameraPipeline('door', HomographyModel.fit(pixels, grounds, 1280, 720), PipelineConfig(max_range_m=6.0))
    CameraPipeline('door', HomographyModel.fit(pixels, grounds, 1280, 720), PipelineConfig())   # 제한 없음이면 된다


def test_one_cycle_takes_every_frame_first_so_overlapping_cameras_count_once():
    # #378 리뷰 1 재현: 천장 CCTV 다섯 대(5 Hz)를 [sw, s, se, nw, ne] 순서로 추론(한 장 0.6 s)하는 동안 영상이 계속 들어온다.
    # 카페 손님 2명을 se·ne가 같이 본다 (식당 혼잡도 값: 합치기 1.2 m, 시각 창 0.6 s, 시야 파일)
    from amr_fleet_core.cctv_fusion import Observation, fuse
    cams = ['cctv_sw', 'cctv_s', 'cctv_se', 'cctv_nw', 'cctv_ne']
    cal = load_calibration(str(REPO / 'src/simulation/amr_gazebo/config/cctv_cameras_restaurant.yaml'), cams)
    config = REPO / 'src/fleet/amr_fleet_manager/config'
    shipped = yaml.safe_load((config / 'cctv_coverage_restaurant.yaml').read_text(encoding='utf-8'))['cameras']
    coverage = {c: [tuple(p) for p in poly] for c, poly in shipped.items()}
    fusion = yaml.safe_load((config / 'congestion_cctv_restaurant.yaml').read_text(encoding='utf-8'))
    fusion = fusion['congestion']['ros__parameters']['cctv']
    guests = [(8.0, -2.0), (10.0, -1.0)]

    def boxes(model):
        out = []
        for x, y in guests:
            uv = model.project((x, y, 0.0))
            if uv is not None and model.in_image(*uv):
                out.append(((uv[0] - 10, uv[1] - 40, uv[0] + 10, uv[1]), 0.9))     # 발이 상자 아래 가운데
        return out

    def one_by_one(latest, camera_ids, process):
        # 예전 _tick: 카메라마다 최신 영상을 꺼내자마자 추론 (그동안 뒤 카메라 영상이 새로 들어온다)
        out = []
        for cam in camera_ids:
            frame = latest.pop(cam, None)
            if frame is not None:
                out.append((cam, frame, process(cam, frame)))
        return out

    def count(take):
        oblique = PipelineConfig(view='oblique', plane_height_m=0.0, max_range_m=12.0)
        pipes = {c: CameraPipeline(c, cal[c].model, oblique) for c in cams}
        clock = {'ms': 100_000}
        latest = {}

        def feed():                    # 카메라 5 Hz: 지금까지 나온 가장 새 영상 시각 [s]
            for c in cams:
                latest[c] = clock['ms'] // 200 * 200 / 1000.0

        def process(cam, stamp):
            clock['ms'] += 600         # 한 장 추론하는 동안 영상이 계속 들어온다
            feed()
            return pipes[cam].process(stamp, FRAME, lambda img: boxes(cal[cam].model))

        for _ in range(3):             # confirm_hits 2를 채운다
            feed()
            out = take(latest, cams, process)
            clock['ms'] += 1000
        obs = [Observation(cam, r.stamp, q.xy) for cam, _, r in out for q in r.people]
        stamps = {cam: r.stamp for cam, _, r in out}
        return len(fuse(obs, fusion['fusion_distance_m'], fusion['fusion_time_window_s'], coverage)), stamps

    n, stamps = count(one_by_one)
    assert stamps['cctv_ne'] - stamps['cctv_se'] == pytest.approx(1.2) and n == 4     # 예전: 같은 손님을 두 번 셌다
    n, stamps = count(run_cycle)
    assert max(stamps.values()) - min(stamps.values()) <= 0.2 and n == 2


def test_run_cycle_skips_cameras_without_new_frames_and_duplicates():
    latest = {'a': 1.0, 'c': 2.0}
    seen = []

    def process(cam, frame):
        seen.append(cam)
        latest['a'] = 9.0              # 처리 중에 들어온 영상은 다음 주기 몫이다
        return FrameResult(frame, False, reason=DUPLICATE if cam == 'c' else 'x')

    out = run_cycle(latest, ['a', 'b', 'c'], process)
    assert seen == ['a', 'c'] and [(cam, frame) for cam, frame, _ in out] == [('a', 1.0)] and latest == {'a': 9.0}
