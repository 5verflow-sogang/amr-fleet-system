#!/usr/bin/env python3
"""gcp_batch.py 기록(CSV)에 있는 실행만 버킷에서 받는다. 같은 라벨로 다른 날 돈 결과가 섞이지 않는다.

    python3 tools/harness/gcp_fetch.py s11.txt.log.csv --out runs_s11
    python3 tools/harness/gcp_fetch.py s11.txt.log.csv s12.txt.log.csv --out runs --with-video

받는 곳: <out>/<시나리오>-<라벨>/<실행 폴더>/ (experiments/restaurant_demo/analyze.py, summarize.py가 읽는 모양).
버킷 경로: gs://<버킷>/runs/<시나리오>-<라벨>/<날짜>_<Actions 실행 번호>/<실행 폴더>/ (fleet-test.yml "Upload results").
- 성공한 실행만 받는다. 한 조건이 재시도로 두 번 성공했으면 둘 다 받는다 (analyze가 seed별로 먼저 끝난 것을 고른다)
- 영상·카메라 bag은 기본으로 뺀다 (영상은 실행마다 수 MB~수십 MB). --with-video면 같이 받는다
- 다 받은 실행 폴더에는 .fetched를 남겨 다시 돌리면 건너뛴다
필요: gcloud (gcloud auth login, 팀 버킷 읽기 권한)
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from harness.batch import fetch_plan, read_log  # noqa: E402

SKIP = r'(^|.*/)(video|camera_bag)/.*'
# 큰 파일(rosbag)을 조각으로 나눠 받다가 gcloud가 죽는 일이 있어 조각 받기를 끈다
# (gcloud 589 + Python 3.14, 12/4: ExecutionError로 끝나고 rosbag_0.db3_.gstmp만 남음)
ENV = {**os.environ, 'CLOUDSDK_STORAGE_SLICED_OBJECT_DOWNLOAD_THRESHOLD': '0'}


def gcloud(*args: str) -> subprocess.CompletedProcess:
    return subprocess.run(['gcloud', 'storage', *args], capture_output=True, text=True, env=ENV)


def run_dirs(bucket: str, scenario: str, label: str, run_id: str) -> list[str]:
    """그 Actions 실행이 올린 실행 폴더들 (gs://.../<실행 폴더>/)."""
    proc = gcloud('ls', f'gs://{bucket}/runs/{scenario}-{label}/*_{run_id}/')
    if proc.returncode != 0:
        return []
    return [line.strip() for line in proc.stdout.splitlines() if line.strip().endswith('/')]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='gcp_batch.py 기록의 실행만 버킷에서 받는다')
    ap.add_argument('logs', type=Path, nargs='+', help='gcp_batch.py 기록 CSV (<조건 목록>.log.csv)')
    ap.add_argument('--out', type=Path, required=True, help='받을 폴더')
    ap.add_argument('--bucket', default='amr-fleet-results')
    ap.add_argument('--with-video', action='store_true', help='영상·카메라 bag도 받는다')
    ap.add_argument('--dry-run', action='store_true', help='받을 실행만 보여 준다')
    a = ap.parse_args(argv)

    plan = [p for log in a.logs for p in fetch_plan(read_log(log))]
    if not plan:
        print('받을 실행 없음 (성공한 실행이 기록에 없다)', file=sys.stderr)
        return 1
    got = missing = 0
    for scenario, label, run_id in plan:
        dirs = run_dirs(a.bucket, scenario, label, run_id)
        if not dirs:
            print(f'못 찾음: {scenario}-{label} 실행 {run_id} (gs://{a.bucket}/runs/{scenario}-{label}/*_{run_id}/)')
            missing += 1
            continue
        for src in dirs:
            dest = a.out / f'{scenario}-{label}' / Path(src.rstrip('/')).name
            if (dest / '.fetched').exists():
                continue
            print(f'{src} → {dest}')
            if a.dry_run:
                continue
            dest.mkdir(parents=True, exist_ok=True)
            args = ['rsync', '--recursive', src, str(dest)]
            if not a.with_video:
                args[1:1] = ['--exclude', SKIP]
            proc = gcloud(*args)
            if proc.returncode != 0:
                print(f'  실패: {proc.stderr.strip().splitlines()[-1] if proc.stderr.strip() else proc.returncode}')
                missing += 1
                continue
            (dest / '.fetched').touch()
            got += 1
    print(f'받음 {got}개, 못 받음 {missing}개 → {a.out}')
    return 0 if missing == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
