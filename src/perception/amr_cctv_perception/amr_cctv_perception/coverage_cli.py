"""카메라 보정 파일 → 혼잡도 노드 시야 파일 (amr_fleet_manager congestion source:=cctv의 cctv.coverage_file).

    ros2 run amr_cctv_perception cctv_coverage <보정 yaml> --cameras cctv_s,cctv_sw --range 12 --out cctv_coverage.yaml

카메라마다 화면 시야 ∩ 유효 거리(--range, 검출이 믿을 만한 거리) 다각형을 map 좌표로 쓴다. 기울어진 카메라는 발 높이(0),
수직 탑뷰는 사람 대표점 높이(plane_height_m)에서 잰다. 가림(기둥·칸막이)은 넣지 않는다 - 실제 CCTV는 손으로 뺀다.
"""

import argparse
import math

from .calibration import load_calibration
from .projection import coverage_polygon


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('calibration')
    ap.add_argument('--cameras', required=True, help='쉼표로 구분한 카메라 이름')
    ap.add_argument('--range', type=float, default=math.inf, help='유효 거리 [m] (카메라 바로 아래부터)')
    ap.add_argument('--map-origin', default='0,0,0', help='world에서 본 map 원점 x,y,yaw')
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)
    origin = [float(v) for v in args.map_origin.split(',')]
    cams = [c.strip() for c in args.cameras.split(',') if c.strip()]
    cal = load_calibration(args.calibration, cams, origin)
    lines = [f'# amr_cctv_perception cctv_coverage로 만든 카메라 시야 (map 좌표). 보정 {args.calibration}, '
             f'유효 거리 {args.range:g} m', 'cameras:']
    for cam in cams:
        c = cal[cam]
        poly = coverage_polygon(c.model, c.plane_height_m if c.view == 'nadir' else 0.0, args.range)
        lines.append(f'  {cam}:')
        lines += [f'    - [{x:.3f}, {y:.3f}]' for x, y in poly]
    with open(args.out, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'{args.out}: {len(cams)}대')


if __name__ == '__main__':
    main()
