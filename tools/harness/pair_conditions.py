#!/usr/bin/env python3
"""켬·끔처럼 조건 여럿을 같은 seed로 짝지은 조건 목록을 만든다 (gcp_batch.py 입력).

    # 식당 1-1 켬·끔 20쌍, 3개씩 묶어 (묶음 하나 = Actions 실행 하나 = VM 하나)
    python3 tools/harness/pair_conditions.py demo_s11 --seeds 101-120 --batch 3 \\
        --mode on cost_fn=congestion --mode off cost_fn=euclidean \\
        --set duration_s=360 --set stop_at_order_phase=loading --set record_video=false --fresh > s11.txt
    caffeinate -i python3 tools/harness/gcp_batch.py s11.txt --slots c1,c2 --ref <40자리 SHA>

- 묶음마다 조건을 차례로 놓고 먼저 도는 조건을 묶음마다 바꾼다. 슬롯이 조건 수와 같으면 같은 seed의 켬·끔이 같은 때 다른
  슬롯에서 돈다 (같은 종류 VM이어야 한다: gcp_batch.py가 종류가 다른 슬롯을 막는다)
- 끝에 1개짜리 묶음이 생기면 앞 묶음과 나눠 2개로 만든다 (묶음마다 VM 기동·이미지 빌드 약 5분이 붙는다)
- 묶음 크기: 실행 하나가 길면 줄인다. 워크플로 제한 240분 안에 (실행 시간 × 묶음 + 10분)이 들어야 한다
  (식당 시연 영상 끔 1회 약 8분, 갇히면 약 30분 → 3)
- seed는 --seed-base로 넘긴다 (meta.json seed = 실제 값, 워크플로가 라벨을 요구한다)
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from harness.batch import pair_conditions, parse_seeds  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='켬·끔 짝 조건 목록 (gcp_batch.py 입력)')
    ap.add_argument('scenario', help='하네스 시나리오 (tools/harness/scenarios/<이름>.yaml)')
    ap.add_argument('--seeds', required=True, help='seed 범위 (예: 101-120)')
    ap.add_argument('--batch', type=int, default=3, help='묶음 하나의 seed 수 (= Actions 실행 하나의 반복 수)')
    ap.add_argument('--mode', nargs='+', action='append', required=True, metavar='LABEL NAME=VALUE',
                    help='조건 하나: 라벨과 그 조건의 값들 (예: --mode on cost_fn=congestion). 둘 이상')
    ap.add_argument('--set', action='append', default=[], metavar='NAME=VALUE', help='모든 조건에 같이 줄 값')
    ap.add_argument('--fresh', action='store_true', help='반복마다 새 컨테이너 (Nav2 시나리오)')
    a = ap.parse_args(argv)
    try:
        if len(a.mode) < 2:
            raise ValueError('--mode를 둘 이상 준다 (짝 비교)')
        modes = [(m[0], m[1:]) for m in a.mode]
        labels = [label for label, _ in modes]
        if len(set(labels)) != len(labels):
            raise ValueError(f'라벨이 겹친다: {labels}')
        for kv in [kv for _, sets in modes for kv in sets] + a.set:
            if '=' not in kv:
                raise ValueError(f'값은 이름=값: {kv}')
        lines = pair_conditions(a.scenario, modes, parse_seeds(a.seeds), a.batch, a.set, a.fresh)
    except ValueError as e:
        print(f'오류: {e}', file=sys.stderr)
        return 2
    print(f'# {a.scenario} seed {a.seeds}, 묶음 {a.batch}, 조건 {", ".join(labels)} ({len(lines)}줄)')
    print('\n'.join(lines))
    return 0


if __name__ == '__main__':
    sys.exit(main())
