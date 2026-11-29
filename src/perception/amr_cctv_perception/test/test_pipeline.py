"""카메라 한 대 프레임 처리 (BT02, BT06). 검출기는 가짜로 넣는다. ROS 없이 돈다."""

import numpy as np
import pytest

from amr_cctv_perception.pipeline import DUPLICATE, CameraPipeline, PipelineConfig, to_bgr
from amr_cctv_perception.projection import CameraModel

TOP = CameraModel.from_pose([0.0, 0.0, 15.0, 0.0, 1.5708, 1.5708], 1280, 720, 90.0)
FRAME = np.zeros((720, 1280, 3), dtype=np.uint8)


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



def test_hold_keeps_missed_person_at_last_observed_position_with_age():
    p = pipe(hold_s=1.0, max_coast_time=2.0)
    for t in (1.0, 2.0):
        p.process(t, FRAME, lambda img: [box_at(3.0, 1.0)])
    r = p.process(2.5, FRAME, lambda img: [])                 # 놓침: 마지막 실제 관측 위치로, age 0.5 s
    assert len(r.people) == 1 and r.people[0].age_s == pytest.approx(0.5)
    assert r.people[0].xy == pytest.approx((3.0, 1.0), abs=1e-6) and r.people[0].confidence == 0.9
    r = p.process(3.5, FRAME, lambda img: [])                 # hold 1 s 넘김 → 내지 않는다
    assert r.people == []
    with pytest.raises(ValueError):
        pipe(hold_s=3.0, max_coast_time=2.0)


def test_people_beyond_max_range_from_camera_are_dropped():
    west = CameraModel.from_pose([-10.0, -7.8, 1.6, 0.0, 0.15, 1.5708], 1280, 720, 70.0)
    p = CameraPipeline('west', west, PipelineConfig(view='oblique', plane_height_m=0.0, max_range_m=6.0))

    def feet(x, y):
        u, v = west.project((x, y, 0.0))
        return (u - 10, v - 40, u + 10, v), 0.9          # 발이 상자 아래 가운데

    for t in (1.0, 2.0):
        r = p.process(t, FRAME, lambda img: [feet(-10.0, -3.0), feet(-10.0, 0.0)])   # 4.8 m, 7.8 m
    assert [q.xy for q in r.people] == [pytest.approx((-10.0, -3.0), abs=1e-6)]
