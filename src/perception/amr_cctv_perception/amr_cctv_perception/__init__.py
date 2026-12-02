"""고정 카메라(CCTV) 사람 인식 → map 좌표 (혼잡도 입력). 기능 개선 명세 B.

numpy(OpenBLAS) 스레드를 1개로 둔다 (amr_tracking과 같은 까닭: 작은 행렬뿐이라 스레드가 바쁘게 기다리는 비용만 크다).
numpy를 처음 불러오기 전이어야 하므로 패키지 맨 앞에서 정한다. 환경 변수에 값이 있으면 그 값을 쓴다.
"""

import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
