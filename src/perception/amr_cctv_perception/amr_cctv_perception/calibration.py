"""카메라 보정 파일 → 카메라별 투영 모델 (ROS 비의존).

형식은 amr_gazebo config/demo_cameras_restaurant.yaml과 같다 (defaults에 카메라마다 덮어쓴다). Gazebo 고정 카메라는
그 파일을 그대로 읽어 스폰한 자세·화각과 보정이 어긋나지 않게 한다. 실제 CCTV는 같은 형식의 별도 파일에 homography를 쓴다.

    defaults: {width: 1280, height: 720, fov_deg: 90}
    cameras:
      top:                                   # 자세·화각 (CameraModel.from_pose)
        pose: [0.0, 0.0, 15.0, 0.0, 1.5708, 1.5708]
        view: nadir                          # 선택. 없으면 pitch ≥ 80°면 nadir, 아니면 oblique
        plane_height_m: 0.8                  # 선택. nadir 대표점(상자 중심) 높이. oblique는 0 (발)
        max_range_m: 12.0                    # 선택. 이보다 먼 사람은 버린다 (없으면 노드 max_range_m, 0이면 제한 없음)
      door:                                  # 바닥 대응점 Homography (HomographyModel.fit)
        width: 1920
        height: 1080
        homography: {pixels: [[u, v], ...], ground: [[x, y], ...]}   # map 좌표, 4점 이상
        check: {pixels: [...], ground: [...]}                        # 선택. 검증 점 (오차를 로그로 남긴다)
        camera_xy: [x, y]                    # 카메라 바로 아래 바닥 점 (map). 유효 거리(max_range_m)를 쓰면 필요하다
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence, Union

import yaml

from .projection import CameraModel, HomographyModel, view_of

Model = Union[CameraModel, HomographyModel]

# 수직 탑뷰 대표점(사람 상자 중심)의 기본 높이 [m]. 손님 메시 키 1.64 m의 절반쯤. Gazebo 실측으로 정했다 (README)
DEFAULT_PLANE_HEIGHT_M = 0.8


@dataclass(frozen=True)
class CameraCalibration:
    camera_id: str
    model: Model
    view: str
    plane_height_m: float
    # homography 검증 점 오차 [m] (없으면 빈 튜플)
    check_errors_m: tuple = ()
    # 카메라별 유효 거리 [m]. None이면 노드 기본값
    max_range_m: Optional[float] = None


def load_calibration(path: str, camera_ids: Sequence[str],
                     map_origin_in_world: Sequence[float] = (0.0, 0.0, 0.0)) -> dict[str, CameraCalibration]:
    """camera_ids의 보정만 읽는다. 파일에 없는 카메라면 ValueError (보정 없이 돌리지 않는다)."""
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    defaults = data.get('defaults') or {}
    cameras = data.get('cameras') or {}
    out = {}
    for cam in camera_ids:
        if cam not in cameras:
            raise ValueError(f'보정 파일 {path}에 카메라 {cam}가 없다 (있는 것: {sorted(cameras)})')
        spec = {**defaults, **(cameras[cam] or {})}
        width, height = int(spec['width']), int(spec['height'])
        errors: tuple = ()
        if 'homography' in spec:
            h = spec['homography']
            nadir = spec.get('camera_xy')
            if nadir is not None and len(nadir) != 2:
                raise ValueError(f'{cam}: camera_xy는 [x, y] (카메라 바로 아래 바닥 점, map): {nadir}')
            model: Model = HomographyModel.fit([tuple(p) for p in h['pixels']], [tuple(g) for g in h['ground']],
                                               width, height, nadir)
            view = spec.get('view', 'oblique')
            if 'check' in spec:
                errors = tuple(model.errors([tuple(p) for p in spec['check']['pixels']],
                                            [tuple(g) for g in spec['check']['ground']]))
        elif 'pose' in spec:
            pose = [float(v) for v in spec['pose']]
            model = CameraModel.from_pose(pose, width, height, float(spec['fov_deg']), map_origin_in_world)
            view = spec.get('view', view_of(pose[4]))
        else:
            raise ValueError(f'{cam}: pose(자세·화각) 또는 homography(바닥 대응점)가 필요하다')
        if view not in ('nadir', 'oblique'):
            raise ValueError(f'{cam}: view는 nadir 또는 oblique: {view}')
        plane = float(spec.get('plane_height_m', DEFAULT_PLANE_HEIGHT_M if view == 'nadir' else 0.0))
        rng = float(spec['max_range_m']) if 'max_range_m' in spec else None
        out[cam] = CameraCalibration(cam, model, view, plane, errors, rng)
    return out
