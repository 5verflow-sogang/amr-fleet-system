"""고정 카메라 픽셀 → map 바닥 평면 좌표 (ROS 비의존, numpy만).

두 가지 보정 방식을 둔다 (기능 개선 명세 B.4).

1. 자세·화각 (CameraModel.from_pose, Gazebo 고정 카메라 기본):
   Gazebo 카메라 링크는 +x를 보고 +z가 영상 위, −y가 영상 오른쪽이다 (amr_gazebo demo_cameras.py, tools/demo/overlay.py).
   SDF 자세 [x, y, z, roll, pitch, yaw]의 회전은 R = Rz(yaw)·Ry(pitch)·Rx(roll)이다. optical 좌표(z 앞, x 오른쪽, y 아래)를
   링크 좌표로 바꾸는 회전 L = [[0, 0, 1], [−1, 0, 0], [0, −1, 0]]을 곱해 R_map_from_optical을 만든다.
   내부 파라미터는 fx = fy = (W/2)/tan(hfov/2), (cx, cy) = (W/2, H/2) (Gazebo 카메라: 정사각 픽셀, 왜곡 없음).
   픽셀 좌표는 **픽셀 모서리 기준**(왼쪽 위 모서리가 (0, 0), ultralytics xyxy와 같다)이다.

       ray_cam = K⁻¹ [u, v, 1]ᵀ,  ray_map = R ray_cam
       |ray_map.z| < eps → 버림 (평면과 나란함),  s = (h − origin.z) / ray_map.z,  s ≤ 0 → 버림 (평면이 카메라 뒤)
       p_map = origin + s ray_map

   h는 대표점의 높이다: 수직 탑뷰에서 사람 상자 중심은 발이 아니라 몸 가운데쯤이라 h > 0 평면에 투영한다.
   기울어진 카메라는 상자 아래 가운데(발)를 h = 0에 투영한다 (ground_point).

2. 바닥 대응점 Homography (HomographyModel.fit, 실제 CCTV): 비공선 대응점 4개 이상으로 H(image → map)를 맞추고 남은
   점으로 오차를 본다. 렌즈 왜곡은 먼저 펴야 하고, 해상도·잘라내기를 바꾸면 다시 맞춘다.
   H의 부호는 대응점(바닥이 보이는 픽셀)에서 w > 0이 되게 맞춘다. w ≤ 0인 픽셀은 지평선 위(하늘)다: 식으로는 부호가
   뒤집혀 카메라 **뒤** 바닥 점이 나오므로 버린다 (cctv_s 화면 위 모서리가 카메라 뒤 y −29로 갔다, #378 리뷰).
   H만으로는 카메라 위치를 모르므로, 유효 거리(max_range_m)를 쓰려면 카메라 바로 아래 바닥 점(nadir_xy)을 따로 준다.

좌표는 map 기준 m다. world → map은 map_origin_in_world [x, y, yaw](식당은 [0, 0, 0])로 옮긴다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

Point2 = Tuple[float, float]

# optical(z 앞, x 오른쪽, y 아래) → Gazebo 카메라 링크(x 앞, y 왼쪽, z 위)
LINK_FROM_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
# 수평에 이만큼 가까운 ray는 평면과 만나지 않는 것으로 본다
_EPS = 1e-9


def rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class CameraModel:
    """핀홀 카메라 (왜곡 없음). origin·R은 map 기준."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    origin: Tuple[float, float, float]
    # R_map_from_optical (3×3, 행 우선 9개)
    rotation: Tuple[float, ...]

    def __post_init__(self):
        if self.width <= 0 or self.height <= 0 or not (self.fx > 0 and self.fy > 0):
            raise ValueError(f'영상 크기·초점 거리는 양수: {self.width}x{self.height}, fx={self.fx}, fy={self.fy}')
        if len(self.rotation) != 9:
            raise ValueError('rotation은 3×3 (9개)')

    @classmethod
    def from_pose(cls, pose: Sequence[float], width: int, height: int, hfov_deg: float,
                  map_origin_in_world: Sequence[float] = (0.0, 0.0, 0.0)) -> 'CameraModel':
        """Gazebo SDF 카메라 자세 [x, y, z, roll, pitch, yaw] (world)와 수평 화각으로 만든다."""
        if len(pose) != 6:
            raise ValueError(f'pose는 [x, y, z, roll, pitch, yaw]: {pose}')
        if not 0.0 < hfov_deg < 180.0:
            raise ValueError(f'hfov_deg는 (0, 180): {hfov_deg}')
        x, y, z, roll, pitch, yaw = (float(v) for v in pose)
        ox, oy, oyaw = (float(v) for v in map_origin_in_world)
        # world → map: p_map = Rz(−yaw0)(p_world − t0)
        to_map = rot_z(-oyaw)
        origin = to_map @ np.array([x - ox, y - oy, z])
        r = to_map @ rot_z(yaw) @ rot_y(pitch) @ rot_x(roll) @ LINK_FROM_OPTICAL
        f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        return cls(int(width), int(height), f, f, width / 2.0, height / 2.0, tuple(float(v) for v in origin),
                   tuple(float(v) for v in r.reshape(-1)))

    @property
    def R(self) -> np.ndarray:
        return np.array(self.rotation).reshape(3, 3)

    def ray(self, u: float, v: float) -> np.ndarray:
        """픽셀 (u, v)의 시선 방향 (map, 정규화 안 함)."""
        return self.R @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])

    def pixel_to_plane(self, u: float, v: float, plane_z: float = 0.0) -> Optional[Point2]:
        """픽셀 → 높이 plane_z 평면 위 (x, y). 평면과 안 만나거나 카메라 뒤면 None."""
        if not (math.isfinite(u) and math.isfinite(v)):
            return None
        d = self.ray(u, v)
        if abs(d[2]) < _EPS:
            return None
        s = (plane_z - self.origin[2]) / d[2]
        if not s > 0.0:
            return None
        p = np.array(self.origin) + s * d
        return float(p[0]), float(p[1])

    def project(self, point: Sequence[float]) -> Optional[Point2]:
        """map 점 (x, y, z) → 픽셀 (u, v). 카메라 뒤면 None (화면 밖이어도 값은 준다)."""
        p_cam = self.R.T @ (np.asarray(point, dtype=float) - np.array(self.origin))
        if p_cam[2] <= _EPS:
            return None
        return float(self.fx * p_cam[0] / p_cam[2] + self.cx), float(self.fy * p_cam[1] / p_cam[2] + self.cy)

    def in_image(self, u: float, v: float) -> bool:
        return 0.0 <= u <= self.width and 0.0 <= v <= self.height

    @property
    def nadir_xy(self) -> Point2:
        """카메라 바로 아래 바닥 점 (map x, y). 유효 거리(max_range_m)를 여기서 잰다."""
        return float(self.origin[0]), float(self.origin[1])

    def footprint(self, plane_z: float = 0.0) -> list[Point2]:
        """화면 네 모서리가 평면에 닿는 다각형 (시야 coverage). 수평선 위 모서리는 화면 안쪽으로 줄여 찾는다."""
        return _image_footprint(self, plane_z)


def _image_footprint(model, plane_z: float) -> list[Point2]:
    corners = [(0.0, 0.0), (model.width, 0.0), (model.width, model.height), (0.0, model.height)]
    out = []
    for u, v in corners:
        p = model.pixel_to_plane(u, v, plane_z)
        # 기울어진 카메라의 위쪽 모서리가 하늘을 보면 화면 가운데 아래쪽으로 옮겨 가며 바닥에 닿는 곳을 쓴다
        k = 0
        while p is None and k < 50:
            k += 1
            v2 = v + (model.height - v) * k / 50.0
            p = model.pixel_to_plane(u, v2, plane_z)
        if p is not None:
            out.append(p)
    return out


@dataclass(frozen=True)
class HomographyModel:
    """바닥 평면 Homography: (x, y, w)ᵀ = H (u, v, 1)ᵀ, map (x/w, y/w). 바닥이 보이는 픽셀에서 w > 0 (fit이 부호를 맞춘다)."""

    width: int
    height: int
    # 3×3 행 우선 9개
    h: Tuple[float, ...]
    # 카메라 바로 아래 바닥 점 (map x, y). 유효 거리(max_range_m)·시야 파일에 쓴다. 모르면 None (거리 제한을 걸 수 없다)
    nadir_xy: Optional[Point2] = None

    def __post_init__(self):
        if len(self.h) != 9:
            raise ValueError('homography는 3×3 (9개)')
        if self.nadir_xy is not None and len(self.nadir_xy) != 2:
            raise ValueError(f'nadir_xy는 [x, y]: {self.nadir_xy}')

    @classmethod
    def fit(cls, pixels: Sequence[Point2], grounds: Sequence[Point2], width: int, height: int,
            nadir_xy: Optional[Sequence[float]] = None) -> 'HomographyModel':
        """대응점(픽셀 ↔ map 바닥) 4개 이상으로 DLT. 셋 이상이 한 줄이면(퇴화), 대응점이 지평선 양쪽이면 ValueError."""
        if len(pixels) != len(grounds) or len(pixels) < 4:
            raise ValueError(f'대응점은 4개 이상, 픽셀·바닥 수가 같아야 한다: {len(pixels)}, {len(grounds)}')
        rows = []
        for (u, v), (x, y) in zip(pixels, grounds):
            rows.append([-u, -v, -1.0, 0.0, 0.0, 0.0, u * x, v * x, x])
            rows.append([0.0, 0.0, 0.0, -u, -v, -1.0, u * y, v * y, y])
        a = np.array(rows)
        _, s, vt = np.linalg.svd(a)
        # 해가 하나로 정해지지 않으면(공선 등) 두 번째로 작은 특잇값도 0에 가깝다
        if s[-2] < 1e-9 * s[0]:
            raise ValueError('대응점이 퇴화했다 (한 줄 위 등). 비공선 점 4개 이상이 필요하다')
        h = vt[-1].reshape(3, 3)
        h = h / abs(h[2, 2]) if abs(h[2, 2]) > 1e-12 else h
        # 부호: 대응점은 모두 보이는 바닥이라 w가 한 부호다. 그 부호를 +로 맞춘다 (w ≤ 0 = 지평선 위로 버린다)
        w = np.array([[u, v, 1.0] for u, v in pixels]) @ h[2]
        if np.all(w < 0.0):
            h, w = -h, -w
        if not np.all(w > 1e-12):
            raise ValueError('대응점이 지평선 양쪽에 있다 (바닥이 아닌 점이 섞였다)')
        nadir = None if nadir_xy is None else (float(nadir_xy[0]), float(nadir_xy[1]))
        return cls(int(width), int(height), tuple(float(v) for v in h.reshape(-1)), nadir)

    @property
    def H(self) -> np.ndarray:
        return np.array(self.h).reshape(3, 3)

    def pixel_to_plane(self, u: float, v: float, plane_z: float = 0.0) -> Optional[Point2]:
        """픽셀 → 바닥 (x, y). 지평선 위(w ≤ 0, 카메라 뒤로 넘어간다)면 None."""
        # 바닥 평면 하나만 안다 (plane_z는 무시, 사람 대표점은 발 위치를 쓴다)
        p = self.H @ np.array([u, v, 1.0])
        if not np.all(np.isfinite(p)) or not p[2] > 1e-12:
            return None
        return float(p[0] / p[2]), float(p[1] / p[2])

    def project(self, point: Sequence[float]) -> Optional[Point2]:
        """바닥 점 (x, y[, z]) → 픽셀 (u, v) (z는 무시). 카메라 뒤(지평선 너머)면 None (화면 밖이어도 값은 준다)."""
        try:
            q = np.linalg.solve(self.H, np.array([float(point[0]), float(point[1]), 1.0]))
        except np.linalg.LinAlgError:
            return None
        # H(u, v, 1) = w(x, y, 1)에서 w > 0인 픽셀만 바닥이다 → q = (u, v, 1)/w의 셋째 값도 양수
        if not np.all(np.isfinite(q)) or not q[2] > 1e-12:
            return None
        return float(q[0] / q[2]), float(q[1] / q[2])

    def in_image(self, u: float, v: float) -> bool:
        return 0.0 <= u <= self.width and 0.0 <= v <= self.height

    def errors(self, pixels: Sequence[Point2], grounds: Sequence[Point2]) -> list[float]:
        """검증용 대응점의 재투영 오차 [m]."""
        out = []
        for px, g in zip(pixels, grounds):
            p = self.pixel_to_plane(*px)
            out.append(math.inf if p is None else math.dist(p, g))
        return out

    def footprint(self, plane_z: float = 0.0) -> list[Point2]:
        """화면 네 모서리가 바닥에 닿는 다각형. 지평선 위 모서리는 화면 안쪽으로 줄여 찾는다 (CameraModel과 같다)."""
        return _image_footprint(self, plane_z)


def ground_point(box_xyxy: Sequence[float], view: str) -> Point2:
    """사람 상자 → 바닥 위치를 찾을 대표 픽셀. nadir(수직 탑뷰): 상자 중심 / oblique(비스듬): 아래 가운데(발)."""
    x0, y0, x1, y1 = (float(v) for v in box_xyxy)
    if view == 'nadir':
        return (x0 + x1) / 2.0, (y0 + y1) / 2.0
    if view == 'oblique':
        return (x0 + x1) / 2.0, y1
    raise ValueError(f'view는 nadir 또는 oblique: {view}')


def view_of(pitch_rad: float) -> str:
    """카메라 기울기로 기본 대표점 방식을 고른다: 아래로 80° 넘게 숙이면 수직 탑뷰."""
    return 'nadir' if pitch_rad >= math.radians(80.0) else 'oblique'



def coverage_polygon(model, plane_z: float = 0.0, max_range_m: float = math.inf, samples: int = 72,
                     rings: int = 24) -> list[Point2]:
    """카메라가 믿을 만하게 보는 바닥 영역: 화면 시야 ∩ 카메라 바로 아래에서 max_range_m 안 (볼록 다각형, 반시계).

    원(반경 max_range_m) 위·안의 표본점 중 화면 안에 투영되는 점들의 볼록 껍질이다. max_range_m이 무한이면 화면 시야
    (footprint)를 쓴다. 혼잡도 노드 시야 파일(cctv_coverage)을 이 함수로 만든다 (cctv_coverage 명령).
    Homography 보정은 카메라 바로 아래 점(nadir_xy, 보정 파일 camera_xy)이 있어야 거리로 자를 수 있다. 없으면 ValueError.
    """
    if not math.isfinite(max_range_m):
        return model.footprint(plane_z)
    if model.nadir_xy is None:
        raise ValueError('유효 거리로 시야를 자르려면 카메라 바로 아래 바닥 점이 필요하다 (homography 보정 파일의 camera_xy)')
    ox, oy = model.nadir_xy
    pts = set()
    for k in range(samples):
        a = 2.0 * math.pi * k / samples
        for i in range(1, rings + 1):
            r = max_range_m * i / rings
            p = (ox + r * math.cos(a), oy + r * math.sin(a))
            uv = model.project((p[0], p[1], plane_z))
            if uv is not None and model.in_image(*uv):
                pts.add((round(p[0], 3), round(p[1], 3)))
    return _convex_hull(sorted(pts))


def _convex_hull(pts: list[Point2]) -> list[Point2]:
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    if len(pts) < 3:
        return pts
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]
