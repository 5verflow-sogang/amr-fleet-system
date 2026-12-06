"""실시간 시연 RViz 로봇 자리 이어 그리기 (tools/demo/live_panel.py interp). ROS 없이 돈다 (ROS는 main 안에서만 부른다)."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from live_panel import interp  # noqa: E402


def test_interp_between_reports_and_clamps_ends():
    hist = [(10.0, 0.0, 0.0, 0.0), (10.5, 0.25, 0.0, 0.0)]
    assert interp(hist, 9.0) == (0.0, 0.0, 0.0)
    assert interp(hist, 10.25) == pytest.approx((0.125, 0.0, 0.0))
    assert interp(hist, 11.0) == (0.25, 0.0, 0.0)          # 다음 보고 전에는 마지막 자리에서 기다린다


def test_interp_turns_the_short_way_across_pi():
    hist = [(0.0, 0.0, 0.0, math.pi - 0.1), (1.0, 0.0, 0.0, -math.pi + 0.1)]
    _, _, yaw = interp(hist, 0.5)
    assert abs(abs(yaw) - math.pi) < 1e-9                  # 0을 돌아 한 바퀴 가까이 돌지 않는다
