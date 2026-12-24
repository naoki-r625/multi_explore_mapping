#!/usr/bin/env python3
"""
探査モード切り替え(センサーベース→フロンティアベース)の判定ロジック。

ROS に一切依存しない(rclpy も msg 型も import しない)。実機の
`scripts/explore_mode_monitor.py` と、オフライン解析ツールの両方が
このモジュールの `SwitchMonitor` を使うことで、同じ判定を再現する。

docs/switch_threshold_analysis.md §4 の仕様どおりに実装している。
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Sequence, Tuple

EPS = 1e-6


@dataclass
class MonitorParams:
    window_sec: float = 60.0
    check_period_sec: float = 5.0
    warmup_sec: float = 30.0
    sustained_checks: int = 3
    mode: str = "cells"          # "cells" | "rate"
    threshold: float = 300.0     # cells: [cells/window], rate: [m^2/s]
    # > 0: warmup を start_time からではなく、既知面積が最初の観測値から
    #      この値 [m^2] 以上増えた時刻(=実際に探査が動き出した時刻)から数える。
    #      探査ノードの起動遅延や、走り出しのもたつきで判定が早まるのを防ぐ。
    rise_area_m2: float = 0.0
    # > 0: 既知面積が最初の観測値からこの値 [m^2] 以上増えるまでは切り替えない
    #      (センサーベースである程度の地図を作ってから切り替えるための下限)。
    min_gain_area_m2: float = 0.0


@dataclass
class StepResult:
    value: Optional[float]   # 判定値。判定しなかった場合 None
    streak: int
    switched: bool            # このステップで初めて切り替え条件を満たしたら True


class SwitchMonitor:
    """1ロボット分の切り替え判定の状態machine。

    `step()` は check_period_sec ごとに1回呼ばれる想定。
    """

    def __init__(self, params: MonitorParams, start_time: float):
        self._p = params
        self._start_time = start_time
        self._hist: Deque[Tuple[float, float]] = deque()  # [(t, q), ...]
        self._streak = 0
        self._switched = False
        self._first_area: Optional[float] = None
        # warmup の起点。rise_area_m2 <= 0 なら従来どおり start_time。
        self._origin: Optional[float] = start_time if params.rise_area_m2 <= 0.0 else None

    @property
    def has_switched(self) -> bool:
        return self._switched

    @property
    def explore_start_time(self) -> Optional[float]:
        """warmup の起点。rise_area_m2 > 0 で、まだ探査が動き出していなければ None。"""
        return self._origin

    def step(self, now: float, known_cells: Optional[int],
             known_area_m2: Optional[float]) -> StepResult:
        p = self._p

        if self._switched:
            return StepResult(value=None, streak=self._streak, switched=False)

        if known_area_m2 is not None and self._first_area is None:
            self._first_area = known_area_m2

        if self._origin is None:
            if (known_area_m2 is None or
                    known_area_m2 - self._first_area <= p.rise_area_m2 + EPS):
                return StepResult(value=None, streak=self._streak, switched=False)
            self._origin = now

        if now - self._origin < p.warmup_sec - EPS:
            return StepResult(value=None, streak=self._streak, switched=False)

        q: Optional[float]
        if p.mode == "rate":
            q = known_area_m2
        else:
            q = known_cells

        if q is None:
            return StepResult(value=None, streak=self._streak, switched=False)

        self._hist.append((now, float(q)))

        cutoff = now - p.window_sec
        while len(self._hist) > 1 and self._hist[0][0] < cutoff - EPS:
            self._hist.popleft()

        oldest_t, oldest_q = self._hist[0]
        dt = now - oldest_t

        if dt < p.window_sec * 0.8 - EPS:
            return StepResult(value=None, streak=self._streak, switched=False)

        if p.mode == "rate":
            # dt==0 は dt < window_sec*0.8 の時点で弾かれる(window_sec > 0 の前提)ので
            # ここに来る時点で dt > 0 が保証されている。
            value = (q - oldest_q) / dt
        else:
            value = q - oldest_q

        eligible = p.min_gain_area_m2 <= 0.0 or (
            known_area_m2 is not None and self._first_area is not None and
            known_area_m2 - self._first_area >= p.min_gain_area_m2 - EPS)

        if value < p.threshold and eligible:
            self._streak += 1
        else:
            self._streak = 0

        switched = False
        if self._streak >= p.sustained_checks:
            self._switched = True
            switched = True

        return StepResult(value=value, streak=self._streak, switched=switched)


def first_sustained(values: Sequence[Optional[float]], threshold: float, n: int) -> Optional[int]:
    """values を先頭から見て、value < threshold が n 回連続した最初のインデックスを返す。

    None(判定しなかったステップ)は streak を変えずに飛ばす。見つからなければ None。
    """
    streak = 0
    for i, v in enumerate(values):
        if v is None:
            continue
        if v < threshold:
            streak += 1
            if streak >= n:
                return i
        else:
            streak = 0
    return None


def count_known(data) -> int:
    """OccupancyGrid.data (int8 のシーケンス) のうち、-1(未知)以外の個数。"""
    return sum(1 for c in data if c != -1)


def known_area(known: int, resolution: float) -> float:
    """既知セル数 -> 既知面積 [m^2]。"""
    return known * resolution ** 2
