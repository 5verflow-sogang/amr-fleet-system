"""관제 콜백 예외 감싸기 (callback_guard, 12/5 4시간 새 눈 검토 C-2)."""

import pytest

from amr_fleet_manager.callback_guard import LOG_EVERY, LOG_FIRST, LOG_PREFIX, guarded


def test_exception_is_logged_with_traceback_and_the_next_call_still_runs():
    logs, counts, calls = [], {}, []

    def tick(x):
        calls.append(x)
        if x == 1:
            raise KeyError('t9')
        return x * 2

    g = guarded(tick, logs.append, counts)
    assert g(1) is None
    assert g(2) == 4                                   # 다음 주기는 그대로 돈다
    assert calls == [1, 2]
    assert len(logs) == 1 and logs[0].startswith(LOG_PREFIX) and 'KeyError' in logs[0] and 'Traceback' in logs[0]
    assert sum(counts.values()) == 1


def test_repeated_exception_logs_are_thinned_but_all_counted():
    logs, counts = [], {}

    def boom():
        raise ValueError('x')

    g = guarded(boom, logs.append, counts)
    for _ in range(2 * LOG_EVERY):
        g()
    assert sum(counts.values()) == 2 * LOG_EVERY
    assert len(logs) == LOG_FIRST + 2                  # 처음 3번 + 100번째 + 200번째


def test_shutdown_signals_are_not_swallowed():
    def stop():
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        guarded(stop, lambda _: None, {})()


def test_wrapped_callback_keeps_its_name_for_the_log():
    def _assign():
        raise RuntimeError

    logs = []
    g = guarded(_assign, logs.append, {})
    g()
    assert g.__name__ == '_assign' and '_assign' in logs[0]
