#!/usr/bin/env python3
"""multi_explore_mapping.switch_logic の単体テスト。ROS 非依存(rclpy を import しない)。

    cd ~/ros2_ws
    colcon test --packages-select multi_explore_mapping
  または
    cd ~/ros2_ws/src/multi_explore_mapping
    python3 -m pytest test/test_switch_logic.py -v
"""
import random

import pytest

from multi_explore_mapping.switch_logic import (
    MonitorParams,
    SwitchMonitor,
    first_sustained,
)


def test_warmup_blocks_judgement_and_history():
    # window_sec*0.8 を0にするため window_sec=0 にはできない(0.8*0=0 は常に満たされ、
    # warmup との切り分けができなくなる)。warmup 境界ちょうどの最初のステップは
    # dt=0 になるため、warmup を抜けても history 不足で None になることを確認する。
    p = MonitorParams(window_sec=20.0, check_period_sec=5.0, warmup_sec=10.0,
                       sustained_checks=3, mode="cells", threshold=100.0)
    m = SwitchMonitor(p, start_time=0.0)

    r = m.step(5.0, known_cells=1000, known_area_m2=None)   # warmup中
    assert r.value is None
    assert r.streak == 0

    r = m.step(10.0, known_cells=1000, known_area_m2=None)  # warmupちょうど抜けた直後
    assert r.value is None  # dt=0 < window*0.8
    assert r.streak == 0


def test_insufficient_history_returns_none_until_80_percent_window():
    p = MonitorParams(window_sec=20.0, check_period_sec=5.0, warmup_sec=0.0,
                       sustained_checks=3, mode="cells", threshold=100.0)
    m = SwitchMonitor(p, start_time=0.0)

    assert m.step(0.0, 1000, None).value is None   # dt=0
    assert m.step(5.0, 1000, None).value is None   # dt=5 < 16
    assert m.step(10.0, 1000, None).value is None  # dt=10 < 16
    assert m.step(15.0, 1000, None).value is None  # dt=15 < 16 (16 = 20*0.8)
    r = m.step(16.0, 1000, None)                   # dt=16 == 20*0.8 ちょうど -> 判定開始
    assert r.value is not None


def test_history_trim_keeps_boundary_sample_and_at_least_one():
    p = MonitorParams(window_sec=10.0, check_period_sec=5.0, warmup_sec=0.0,
                       sustained_checks=99, mode="cells", threshold=-1.0)
    m = SwitchMonitor(p, start_time=0.0)

    m.step(0.0, 0, None)
    m.step(5.0, 0, None)
    m.step(10.0, 0, None)   # cutoff = 10-10 = 0 -> t=0 はちょうど境界、残るはず
    ts = [t for t, _ in m._hist]
    assert ts == [0.0, 5.0, 10.0]

    m.step(15.0, 0, None)   # cutoff = 5 -> t=0 (< 5) は消え、t=5 は残る
    ts = [t for t, _ in m._hist]
    assert ts == [5.0, 10.0, 15.0]

    # 極端な例: 最低1個は残る(全部 cutoff より古くても空にはしない)
    p2 = MonitorParams(window_sec=1.0, check_period_sec=100.0, warmup_sec=0.0,
                        sustained_checks=99, mode="cells", threshold=-1.0)
    m2 = SwitchMonitor(p2, start_time=0.0)
    m2.step(0.0, 0, None)
    m2.step(1000.0, 0, None)
    assert len(m2._hist) == 1


def test_streak_increments_and_resets_and_ignores_none_steps():
    p = MonitorParams(window_sec=10.0, check_period_sec=5.0, warmup_sec=0.0,
                       sustained_checks=10, mode="cells", threshold=50.0)
    m = SwitchMonitor(p, start_time=0.0)

    m.step(0.0, 0, None)
    m.step(5.0, 0, None)
    r = m.step(8.0, known_cells=None, known_area_m2=None)   # 地図まだ無し -> None、streak不変
    assert r.value is None and r.streak == 0

    r = m.step(10.0, 10, None)     # value = 10-0 = 10 < 50 -> streak 1
    assert r.value == 10 and r.streak == 1

    r = m.step(15.0, 20, None)     # 直近10sの窓の最古値基準で増分を計算、引き続き<50 -> streak 2
    assert r.streak == 2

    r = m.step(20.0, 1000, None)   # 増分が閾値以上 -> streak リセット
    assert r.value is not None and r.value >= 50
    assert r.streak == 0


def test_value_equal_to_threshold_is_not_below():
    # sustained_checks を高めにして、境界ステップより前に switched してしまわないようにする
    p = MonitorParams(window_sec=10.0, check_period_sec=5.0, warmup_sec=0.0,
                       sustained_checks=5, mode="cells", threshold=100.0)
    m = SwitchMonitor(p, start_time=0.0)
    m.step(0.0, 0, None)
    m.step(8.0, 0, None)   # value=0<100 -> streak=1 (sustained_checks=5なのでまだswitchしない)
    r = m.step(10.0, 100, None)   # value == 100 == threshold -> 閾値未満ではない -> streakリセット
    assert r.value == 100.0
    assert r.streak == 0
    assert r.switched is False


def test_rate_mode_divides_by_actual_elapsed_time():
    # window_sec=15 なので dt=12 は窓(15s)の中に収まり、最初のサンプルは
    # トリムされずに基準点として残る。割るのは window_sec ではなく実際の経過時間 dt。
    p = MonitorParams(window_sec=15.0, check_period_sec=5.0, warmup_sec=0.0,
                       sustained_checks=1, mode="rate", threshold=1.0)
    m = SwitchMonitor(p, start_time=0.0)
    m.step(0.0, None, known_area_m2=0.0)
    r = m.step(12.0, None, known_area_m2=24.0)   # dt=12 >= window*0.8=12 ちょうど -> 判定する
    assert r.value == pytest.approx(24.0 / 12.0)


def test_switched_monitor_stays_inert():
    p = MonitorParams(window_sec=10.0, check_period_sec=5.0, warmup_sec=0.0,
                       sustained_checks=1, mode="cells", threshold=100.0)
    m = SwitchMonitor(p, start_time=0.0)
    m.step(0.0, 0, None)
    r = m.step(8.0, 0, None)   # value=0 < 100 -> 即座に switched
    assert r.switched is True
    assert m.has_switched is True

    r2 = m.step(100.0, 999999, None)
    assert r2.value is None
    assert r2.switched is False
    assert m.has_switched is True


def test_known_cells_none_is_not_pushed_to_history():
    p = MonitorParams(window_sec=10.0, check_period_sec=5.0, warmup_sec=0.0,
                       sustained_checks=5, mode="cells", threshold=1.0)
    m = SwitchMonitor(p, start_time=0.0)
    m.step(0.0, known_cells=None, known_area_m2=None)
    m.step(5.0, known_cells=None, known_area_m2=None)
    assert len(m._hist) == 0
    m.step(8.0, known_cells=42, known_area_m2=None)
    assert len(m._hist) == 1


def test_first_sustained_matches_switch_monitor_over_random_series():
    # 判定値(value)は窓内の履歴だけで決まり、threshold/sustained_checksには依存しない。
    # ただし SwitchMonitor は一度 switched になると以降ずっと None を返す(test参照)ため、
    # 値を集めるための1回だけの実行では、switched に絶対到達しないよう
    # sustained_checks を到達不能な大きさにしておく(threshold は何でもよい)。
    # こうして集めた値の列に対する first_sustained の結果が、しきい値・Nごとに
    # 実際にSwitchMonitorを動かした結果と一致することを確認する(sweep.py の高速化の前提)。
    p = MonitorParams(window_sec=30.0, check_period_sec=5.0, warmup_sec=10.0,
                       sustained_checks=10**9, mode="cells", threshold=float("inf"))

    rng = random.Random(42)
    monitor = SwitchMonitor(p, start_time=0.0)
    values = []
    knowns = []
    known = 0
    t = 0.0
    for _ in range(300):
        known += rng.randint(0, 20)   # 単調増加(増分0もあり得る)
        knowns.append(known)
        r = monitor.step(t, known_cells=known, known_area_m2=None)
        values.append(r.value)
        t += p.check_period_sec

    for threshold in (0.0, 1.0, 5.0, 10.0, 50.0, 1000.0):
        for n in (1, 2, 3, 5, 8):
            expected = first_sustained(values, threshold, n)

            m2 = SwitchMonitor(
                MonitorParams(window_sec=p.window_sec, check_period_sec=p.check_period_sec,
                              warmup_sec=p.warmup_sec, sustained_checks=n,
                              mode="cells", threshold=threshold),
                start_time=0.0)
            actual = None
            tt = 0.0
            for i, k in enumerate(knowns):
                r = m2.step(tt, known_cells=k, known_area_m2=None)
                if r.switched:
                    actual = i
                    break
                tt += p.check_period_sec

            assert actual == expected, f"threshold={threshold} n={n}"


def test_matches_legacy_check_cells_mode():
    """改修前の explore_mode_monitor._check の判定部分(cellsモード)を関数として
    再現し、同じ既知セル数列を与えたとき、切り替わるステップが一致することを確認する。
    """
    def legacy_check(known_series, window_sec, min_increase, warmup_sec,
                      sustained_checks, check_period_sec):
        from collections import deque
        history = deque()
        low_streak = 0
        switched_at = None
        now = 0.0
        for k in known_series:
            if now - 0.0 < warmup_sec:
                now += check_period_sec
                continue
            history.append((now, k))
            cutoff = now - window_sec
            while len(history) > 1 and history[0][0] < cutoff:
                history.popleft()
            oldest_t, oldest_known = history[0]
            if now - oldest_t < window_sec * 0.8:
                now += check_period_sec
                continue
            increase = k - oldest_known
            if increase < min_increase:
                low_streak += 1
            else:
                low_streak = 0
            if low_streak >= sustained_checks and switched_at is None:
                switched_at = now
                break
            now += check_period_sec
        return switched_at

    rng = random.Random(7)
    known_series = []
    known = 0
    for _ in range(300):
        known += rng.randint(0, 15)
        known_series.append(known)

    window_sec, min_increase, warmup_sec, sustained_checks, check_period = 60.0, 100.0, 30.0, 3, 5.0

    expected_t = legacy_check(known_series, window_sec, min_increase, warmup_sec,
                               sustained_checks, check_period)

    p = MonitorParams(window_sec=window_sec, check_period_sec=check_period,
                       warmup_sec=warmup_sec, sustained_checks=sustained_checks,
                       mode="cells", threshold=min_increase)
    m = SwitchMonitor(p, start_time=0.0)
    actual_t = None
    now = 0.0
    for k in known_series:
        r = m.step(now, known_cells=k, known_area_m2=None)
        if r.switched:
            actual_t = now
            break
        now += check_period

    assert actual_t == expected_t


def test_rise_anchors_warmup_to_exploration_start():
    # 地図が増え始めるまでは判定も履歴への積み込みもせず、warmup は増え始めた
    # 時刻から数える(探査ノードの起動遅延・走り出しのもたつきを無視する)。
    p = MonitorParams(window_sec=10.0, check_period_sec=5.0, warmup_sec=10.0,
                      sustained_checks=1, mode="cells", threshold=1e9,
                      rise_area_m2=2.0)
    m = SwitchMonitor(p, start_time=0.0)

    # t=0..50: 面積が初期値(10)から2m^2を超えて増えない -> 何もしない
    for t in range(0, 55, 5):
        r = m.step(float(t), known_cells=100, known_area_m2=10.0 + (2.0 if t >= 25 else 0.0))
        assert r.value is None
    assert m.explore_start_time is None
    assert len(m._hist) == 0

    r = m.step(55.0, known_cells=200, known_area_m2=12.5)   # 初めて +2m^2 を超えた
    assert m.explore_start_time == 55.0
    assert r.value is None                                  # ここから warmup 開始

    assert m.step(60.0, 200, 13.0).value is None            # warmup 中
    r = m.step(65.0, 200, 13.0)                             # warmup 明け(dt=0)
    assert r.value is None
    assert m.step(75.0, 200, 13.0).value is not None        # 履歴が溜まって判定開始


def test_min_gain_blocks_switch_until_enough_area():
    p = MonitorParams(window_sec=10.0, check_period_sec=5.0, warmup_sec=0.0,
                      sustained_checks=2, mode="cells", threshold=100.0,
                      min_gain_area_m2=20.0)
    m = SwitchMonitor(p, start_time=0.0)

    # 増加量は常に閾値未満だが、既知面積の増加が 20m^2 に届くまでは streak が進まない
    m.step(0.0, 0, 50.0)
    r = m.step(10.0, 0, 55.0)
    assert r.value == 0 and r.streak == 0
    r = m.step(15.0, 0, 65.0)
    assert r.streak == 0
    r = m.step(20.0, 0, 70.0)        # 増加 20m^2 に到達 -> 以降カウント
    assert r.streak == 1 and not r.switched
    r = m.step(25.0, 0, 70.0)
    assert r.switched is True


def test_new_params_default_off_keeps_original_behavior():
    # rise_area_m2 / min_gain_area_m2 の既定値(0)では、面積を渡しても渡さなくても
    # 従来と同じタイミングで切り替わる。
    base = dict(window_sec=20.0, check_period_sec=5.0, warmup_sec=10.0,
                sustained_checks=3, mode="cells", threshold=50.0)
    rng = random.Random(3)
    knowns = []
    k = 0
    for _ in range(100):
        k += rng.randint(0, 30)
        knowns.append(k)

    def run(with_area):
        m = SwitchMonitor(MonitorParams(**base), start_time=0.0)
        for i, kk in enumerate(knowns):
            r = m.step(i * 5.0, kk, kk * 0.0025 if with_area else None)
            if r.switched:
                return i
        return None

    assert run(True) == run(False)
