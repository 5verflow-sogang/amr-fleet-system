"""픽셀 → map 바닥 투영 (BT01). ROS 없이 돈다."""

import math
from pathlib import Path

import pytest

from amr_cctv_perception.calibration import load_calibration
from amr_cctv_perception.projection import CameraModel, HomographyModel, coverage_polygon, ground_point, view_of

TOP = [0.0, 0.0, 15.0, 0.0, 1.5708, 1.5708]          # amr_gazebo demo_cameras_restaurant.yaml top
WEST = [-10.0, -7.8, 1.6, 0.0, 0.15, 1.5708]          # 눈높이 서쪽 통로 카메라 (비스듬)
REPO = Path(__file__).resolve().parents[4]


def overlay(x, y, z):
    """tools/demo/overlay.py의 탑뷰 식 (실제 녹화로 확인된 식): u = 640 + x f, v = 360 − y f, f = 640/(15 − z)."""
    f = 640.0 / (15.0 - z)
    return 640.0 + x * f, 360.0 - y * f


@pytest.fixture
def top():
    return CameraModel.from_pose(TOP, 1280, 720, 90.0)


def test_top_center_and_corners_match_recorded_formula(top):
    # 화면 가운데와 네 모서리 근처: 화면 위 = 북(+y), 오른쪽 = 동(+x), 축 뒤집힘·배율 오류 없음
    for x, y, z in [(0.0, 0.0, 0.0), (12.0, 7.0, 0.0), (-12.0, 7.0, 0.0), (-12.0, -7.0, 0.0), (12.0, -7.0, 0.0),
                    (3.0, -2.0, 0.8)]:
        u, v = overlay(x, y, z)
        assert top.project((x, y, z)) == pytest.approx((u, v), abs=0.05)
        assert top.pixel_to_plane(u, v, z) == pytest.approx((x, y), abs=0.01)
    assert top.pixel_to_plane(1280.0, 360.0) == pytest.approx((15.0, 0.0), abs=0.02)   # 가로 30 m
    assert top.pixel_to_plane(640.0, 0.0) == pytest.approx((0.0, 8.4375), abs=0.02)    # 세로 16.9 m


def test_map_origin_moves_camera():
    m = CameraModel.from_pose(TOP, 1280, 720, 90.0, map_origin_in_world=(1.0, -2.0, 0.0))
    # pitch 1.5708은 π/2와 3.7e-6 rad 다르다 (15 m에서 0.06 mm)
    assert m.pixel_to_plane(640.0, 360.0) == pytest.approx((-1.0, 2.0), abs=1e-3)


def test_oblique_camera_round_trip_and_rays_that_miss_the_floor():
    west = CameraModel.from_pose(WEST, 1280, 720, 70.0)
    for x, y in [(-10.0, -3.0), (-9.0, 0.0), (-11.0, -5.0)]:
        u, v = west.project((x, y, 0.0))
        assert west.in_image(u, v)
        assert west.pixel_to_plane(u, v) == pytest.approx((x, y), abs=1e-6)
    # 화면 위쪽(수평선 위)은 바닥과 만나지 않는다, 카메라 뒤 점은 투영하지 않는다
    assert west.pixel_to_plane(640.0, 0.0) is None
    assert west.project((-10.0, -12.0, 0.0)) is None
    # 카메라와 같은 높이의 평면과는 나란하다
    level = CameraModel.from_pose([0.0, 0.0, 1.0, 0.0, 0.0, 0.0], 640, 480, 60.0)
    assert level.pixel_to_plane(320.0, 240.0, plane_z=1.0) is None
    assert level.pixel_to_plane(float('nan'), 0.0) is None


def test_footprint_covers_restaurant_hall(top):
    # 탑뷰 시야는 축에 나란한 사각형: 바닥에서 가로 30 m, 세로 16.9 m (식당 혼잡도 구역 x ±11.9, y -7.3~4.63을 덮는다)
    poly = top.footprint()
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    assert len(poly) == 4
    assert (min(xs), max(xs), min(ys), max(ys)) == pytest.approx((-15.0, 15.0, -8.4375, 8.4375), abs=0.01)


def test_homography_fit_and_check_errors(top):
    grounds = [(-10.0, -6.0), (10.0, -6.0), (10.0, 4.0), (-10.0, 4.0), (0.0, 0.0), (5.0, -3.0)]
    pixels = [top.project((x, y, 0.0)) for x, y in grounds]
    h = HomographyModel.fit(pixels[:4], grounds[:4], 1280, 720)
    assert max(h.errors(pixels[4:], grounds[4:])) < 1e-6
    with pytest.raises(ValueError):
        HomographyModel.fit(pixels[:3], grounds[:3], 1280, 720)                 # 4점 미만
    with pytest.raises(ValueError):
        line = [(float(i), 0.0) for i in range(5)]
        HomographyModel.fit([(100.0 * i, 50.0) for i in range(5)], line, 1280, 720)   # 한 줄 위


def test_ground_point_and_view():
    assert ground_point((10, 20, 30, 60), 'nadir') == (20.0, 40.0)
    assert ground_point((10, 20, 30, 60), 'oblique') == (20.0, 60.0)
    with pytest.raises(ValueError):
        ground_point((0, 0, 1, 1), 'side')
    assert view_of(1.5708) == 'nadir' and view_of(0.15) == 'oblique'


def test_loads_gazebo_camera_file_used_for_spawning():
    # Gazebo가 스폰하는 바로 그 파일을 읽는다 (보정과 스폰이 어긋나지 않게)
    path = REPO / 'src/simulation/amr_gazebo/config/demo_cameras_restaurant.yaml'
    cal = load_calibration(str(path), ['top', 'west'])
    assert cal['top'].view == 'nadir' and cal['top'].plane_height_m == 0.8
    assert cal['west'].view == 'oblique' and cal['west'].plane_height_m == 0.0
    assert cal['top'].model.pixel_to_plane(640.0, 360.0, 0.0) == pytest.approx((0.0, 0.0), abs=1e-3)
    assert math.isclose(cal['west'].model.fx, 640.0 / math.tan(math.radians(35.0)))
    with pytest.raises(ValueError):
        load_calibration(str(path), ['nope'])


def test_homography_calibration_file(tmp_path, top):
    grounds = [(-10.0, -6.0), (10.0, -6.0), (10.0, 4.0), (-10.0, 4.0)]
    pixels = [list(top.project((x, y, 0.0))) for x, y in grounds]
    f = tmp_path / 'cams.yaml'
    f.write_text('defaults: {width: 1280, height: 720}\ncameras:\n  door:\n'
                 f'    homography: {{pixels: {pixels}, ground: {[list(g) for g in grounds]}}}\n'
                 f'    check: {{pixels: [{list(top.project((1.0, 1.0, 0.0)))}], ground: [[1.0, 1.0]]}}\n')
    cal = load_calibration(str(f), ['door'])['door']
    assert cal.view == 'oblique' and cal.check_errors_m[0] < 1e-6 and cal.model.nadir_xy is None
    f.write_text(f.read_text() + '    camera_xy: [0.0, 0.0]\n')
    assert load_calibration(str(f), ['door'])['door'].model.nadir_xy == (0.0, 0.0)


def _cctv_s():
    cal = load_calibration(str(REPO / 'src/simulation/amr_gazebo/config/cctv_cameras_restaurant.yaml'), ['cctv_s'])
    return cal['cctv_s'].model


def test_homography_rejects_pixels_above_the_horizon():
    # #378 리뷰: 지평선 위 픽셀은 w 부호가 바뀌어 카메라 뒤 바닥으로 갔다 (cctv_s 화면 위 모서리가 y −29). 버린다
    cam = _cctv_s()                                       # 남쪽 벽(0, −7.8) 3 m에서 북쪽을 내려다본다
    grounds = [(-4.0, -4.0), (4.0, -4.0), (5.0, 2.0), (-5.0, 2.0), (0.0, 0.0)]
    h = HomographyModel.fit([cam.project((x, y, 0.0)) for x, y in grounds], grounds, 1280, 720, nadir_xy=(0.0, -7.8))
    assert cam.pixel_to_plane(0.0, 0.0) is None and h.pixel_to_plane(0.0, 0.0) is None
    assert h.pixel_to_plane(1280.0, 0.0) is None
    for u, v in [(640.0, 360.0), (100.0, 700.0), (1200.0, 500.0)]:     # 바닥이 보이는 픽셀은 자세·화각 보정과 같다
        assert h.pixel_to_plane(u, v) == pytest.approx(cam.pixel_to_plane(u, v), abs=1e-6)
    assert h.project((0.0, -12.0)) is None                # 카메라 뒤 바닥은 화면에 안 나온다
    assert h.project((3.0, 1.0)) == pytest.approx(cam.project((3.0, 1.0, 0.0)), abs=1e-6)
    # 시야: 위 모서리는 화면 안쪽으로 줄여 찾고(자세·화각과 같다), 12 m로 자른 시야도 같다
    assert [c for q in h.footprint() for c in q] == pytest.approx([c for q in cam.footprint() for c in q], rel=1e-6)
    assert [c for q in coverage_polygon(h, 0.0, 12.0) for c in q] == pytest.approx(
        [c for q in coverage_polygon(cam, 0.0, 12.0) for c in q], abs=2e-3)
    # 대응점에 지평선 위(카메라 뒤로 넘어간) 점이 섞이면 맞추지 않는다
    behind = (21.198, -29.003)                            # 예전 식이 (0, 0) 픽셀을 보낸 곳
    with pytest.raises(ValueError):
        HomographyModel.fit([cam.project((x, y, 0.0)) for x, y in grounds[:4]] + [(0.0, 0.0)],
                            grounds[:4] + [behind], 1280, 720)


def test_homography_coverage_needs_camera_position_for_range():
    cam = _cctv_s()
    grounds = [(-4.0, -4.0), (4.0, -4.0), (5.0, 2.0), (-5.0, 2.0)]
    h = HomographyModel.fit([cam.project((x, y, 0.0)) for x, y in grounds], grounds, 1280, 720)
    with pytest.raises(ValueError):                       # AttributeError가 아니라 이유를 알린다
        coverage_polygon(h, 0.0, 12.0)
    assert len(coverage_polygon(h, 0.0)) == 4             # 거리 제한이 없으면 화면 시야



def test_congestion_coverage_file_matches_ceiling_cameras():
    # 혼잡도 노드가 쓰는 시야 다각형(amr_fleet_manager)이 천장 CCTV 보정 파일 + 12 m 유효 거리로 만든 것과 같다
    import yaml
    from amr_cctv_perception.projection import coverage_polygon
    cams = ['cctv_sw', 'cctv_s', 'cctv_se', 'cctv_nw', 'cctv_ne']
    cal = load_calibration(str(REPO / 'src/simulation/amr_gazebo/config/cctv_cameras_restaurant.yaml'), cams)
    shipped = yaml.safe_load((REPO / 'src/fleet/amr_fleet_manager/config/cctv_coverage_restaurant.yaml').read_text())
    assert sorted(shipped['cameras']) == sorted(cams)
    for cam in cams:
        assert cal[cam].view == 'oblique' and cal[cam].plane_height_m == 0.0
        poly = coverage_polygon(cal[cam].model, 0.0, 12.0)
        assert len(poly) == len(shipped['cameras'][cam])
        assert [c for p in poly for c in p] == pytest.approx([c for p in shipped['cameras'][cam] for c in p], abs=2e-3)


def test_coverage_polygon_is_limited_by_range_and_image():
    west = CameraModel.from_pose(WEST, 1280, 720, 70.0)
    from amr_cctv_perception.projection import coverage_polygon
    poly = coverage_polygon(west, 0.0, 8.0)
    assert len(poly) >= 3
    # 꼭짓점은 1 mm로 반올림한다 (1 cm·1 px 여유)
    assert all(math.dist(p, (WEST[0], WEST[1])) <= 8.01 for p in poly)
    for x, y in poly:
        u, v = west.project((x, y, 0.0))
        assert -1.0 <= u <= 1281.0 and -1.0 <= v <= 721.0
