"""pos_link v4 业务逻辑 —— 纯 Python，不 import rclpy / ROS 消息。

放在单独模块的原因：坐标单位换算、场地边界夹紧、上行命令去重、火源连发
这几件事全是纯状态机，可以在没有 ROS、没有树莓派的机器上直接单测。
`bridge_node.py` 只负责把这些逻辑接到话题和 socket 上。

**安全边界**：本模块只认识 `TYPE_MISSION_START`（上行任务启动）。
急停、立即降落等紧急指令**不在协议内**，必须走遥控器硬链路。
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

from pos_link.frame import (
    TYPE_MISSION_START,
    RawFrame,
    decode_mission_start,
)

INT16_MIN = -32768
INT16_MAX = 32767


@dataclass(frozen=True)
class FieldBoundsConfig:
    """场地边界（cm）。默认对应赛题 48 dm × 40 dm。"""

    x_min_cm: float = 0.0
    x_max_cm: float = 480.0
    y_min_cm: float = 0.0
    y_max_cm: float = 400.0
    #: 超出边界但在该容差内 → 夹紧；超出容差 → 整帧拒绝。
    clamp_margin_cm: float = 30.0
    enforce: bool = True


def apply_field_origin(
    x_m: float,
    y_m: float,
    origin_x_m: float = 0.35,
    origin_y_m: float = 0.35,
    origin_yaw_rad: float = 0.0,
) -> Tuple[float, float]:
    """把局部定位坐标 (map/odom, m) 按起飞点刚体偏置换算为场地坐标 (m)。

    默认起飞点在 7×7 dm 黑色起降块中心 (0.35, 0.35) m、航向 0 rad；
    仅做纯数学换算，NaN/Inf 与场地越界仍交由 `convert_and_validate_xy()` 统一拦截。
    """
    cos_y = math.cos(origin_yaw_rad)
    sin_y = math.sin(origin_yaw_rad)
    fx = origin_x_m + x_m * cos_y - y_m * sin_y
    fy = origin_y_m + x_m * sin_y + y_m * cos_y
    return fx, fy


def _clamp_int16(value: int) -> Tuple[int, bool]:
    if value < INT16_MIN:
        return INT16_MIN, True
    if value > INT16_MAX:
        return INT16_MAX, True
    return value, False


def convert_and_validate_xy(
    x: float, y: float, unit: str, bounds: FieldBoundsConfig
) -> Tuple[Optional[Tuple[int, int]], Optional[str], bool]:
    """把上游坐标换算成 cm 并按场地边界校验/夹紧。

    返回 `((x_cm, y_cm), None, clamped)`；被拒绝时返回
    `(None, 原因字符串, False)`。

    规则：
      * `NaN` / `Inf` 一律拒绝。
      * `unit="m"` 乘 100，`unit="cm"` 原样；未知单位拒绝。
      * `bounds.enforce=True` 时，超出 `[min, max]` 但在 `±margin` 内 → 夹紧；
        超出 `±margin` → 拒绝。
      * 最终结果再夹到 int16，保证 `build_raw_frame()` 不会抛溢出。
    """
    if not (math.isfinite(x) and math.isfinite(y)):
        return None, "坐标不是有限数（NaN/Inf）", False

    if unit == "m":
        scale = 100.0
    elif unit == "cm":
        scale = 1.0
    else:
        return None, f"未知单位 {unit!r}（只支持 'm' / 'cm'）", False

    x_cm = float(x) * scale
    y_cm = float(y) * scale
    clamped = False

    if bounds.enforce:
        margin = max(0.0, float(bounds.clamp_margin_cm))
        axes = (
            ("x", x_cm, float(bounds.x_min_cm), float(bounds.x_max_cm)),
            ("y", y_cm, float(bounds.y_min_cm), float(bounds.y_max_cm)),
        )
        checked = []
        for name, value, low, high in axes:
            if value < low - margin or value > high + margin:
                return (
                    None,
                    f"{name}={value:.1f}cm 超出场地范围 "
                    f"[{low:g}, {high:g}] ± {margin:g}cm",
                    False,
                )
            if value < low:
                value = low
                clamped = True
            elif value > high:
                value = high
                clamped = True
            checked.append(value)
        x_cm, y_cm = checked

    ix, x_clipped = _clamp_int16(int(round(x_cm)))
    iy, y_clipped = _clamp_int16(int(round(y_cm)))
    if x_clipped or y_clipped:
        clamped = True

    return (ix, iy), None, clamped


class CarCommandFilter:
    """上行 `0x10 MISSION_START` 白名单 + `(seq, mission_id)` 窗口去重。

    小车按键后会连发 2~3 次相同 seq 的帧，这里保证一次按压只产生一条
    `CarCommand`。任何非 `0x10` 类型、非法魔数、越界任务号都在此拦截。
    """

    def __init__(self, dedup_window_s: float = 3.0) -> None:
        self._dedup_window_s = max(0.0, float(dedup_window_s))
        self._seen: Dict[Tuple[int, int], float] = {}
        self._lock = threading.Lock()

    def accept(self, frame: RawFrame, now_s: Optional[float] = None) -> Optional[int]:
        """合法且未在去重窗口内 → 返回 mission_id；否则返回 None。"""
        if frame.msg_type != TYPE_MISSION_START:
            return None

        mission_id = decode_mission_start(frame.p1, frame.p2)
        if mission_id is None:
            return None

        now = time.monotonic() if now_s is None else float(now_s)
        key = (frame.seq & 0xFF, mission_id)

        with self._lock:
            # 清掉已过期条目，避免长时间运行后字典无界增长
            self._seen = {
                k: t for k, t in self._seen.items() if now - t < self._dedup_window_s
            }
            previous = self._seen.get(key)
            if previous is not None and now - previous < self._dedup_window_s:
                return None
            self._seen[key] = now

        return mission_id


class FireBurstTracker:
    """火源坐标连发调度：默认 5 帧、间隔 200 ms。

    `trigger()` 之后由调用方立即 `poll_due()` 发第 1 帧，其余交给 50 ms
    定时器轮询补发——这样第 1 帧没有调度延迟。
    """

    def __init__(self, burst_count: int = 5, interval_s: float = 0.2) -> None:
        if burst_count < 0:
            raise ValueError("burst_count 不能为负数")
        self._burst_count = int(burst_count)
        self._interval_s = max(0.0, float(interval_s))
        self._coords: Optional[Tuple[int, int]] = None
        self._remaining = 0
        self._next_due_s = 0.0
        self._lock = threading.Lock()

    @property
    def remaining(self) -> int:
        with self._lock:
            return self._remaining

    def trigger(
        self, x_cm: int, y_cm: int, now_s: Optional[float] = None
    ) -> None:
        """记录火源坐标，重置剩余次数（重复触发以最新坐标为准）。"""
        now = time.monotonic() if now_s is None else float(now_s)
        with self._lock:
            self._coords = (int(x_cm), int(y_cm))
            self._remaining = self._burst_count
            self._next_due_s = now

    def poll_due(self, now_s: Optional[float] = None) -> Optional[Tuple[int, int]]:
        """到点则返回一次 `(x_cm, y_cm)` 并递减剩余次数，否则返回 None。"""
        now = time.monotonic() if now_s is None else float(now_s)
        with self._lock:
            if self._remaining <= 0 or self._coords is None:
                return None
            # 加 1e-9 s 容差，避免 0.4 + 0.2 = 0.6000000000000001 这类二进制浮点累加误差
            if now + 1e-9 < self._next_due_s:
                return None

            coords = self._coords
            self._remaining -= 1
            self._next_due_s = now + self._interval_s
            if self._remaining <= 0:
                self._coords = None
            return coords
