"""AIC 智能驾驶仿真 · 附件二 连续场景入口。

本文件按《竞赛规则》附件二组织连续场景 1~5，并在运行时调用同目录的
`single_car_controller(2)(1).py`（下称 single 文件）中的
`SingleCarController` / `Config`，不修改 single 文件。

附件二要点：
    - 连续场景 1~5 的基准用时：180 / 210 / 285 / 480 / 810 秒。
    - 时间附加分 = 0.1 × (基准用时 − 实际总用时)，实际用时更短才有；
      一旦跳关，整个连续场景不再获得时间附加分。
    - 重开只重算当前元素，不重置整个连续场景的总计时；超时由平台自动重开。
    - 每个元素：|a| ≤ 5 m/s² 加 10 分；默认限速 60 km/h（超速扣 10 分）；
      压线按元素扣 10/20 分；碰撞、闯红灯、绿灯阻塞等按元素细则扣分。

用法（先启动仿真场景，再运行；建议在 examples 目录执行）：
    python lianxu.py                 # 常驻模式，自动识别连续场景
    python lianxu.py --scenario 3    # 强制按连续场景 3 的规格运行
    python lianxu.py --once          # 跑完一个场景后退出
    python lianxu.py --list          # 打印 5 个连续场景规格（不连仿真）
    python lianxu.py --self-test     # 离线自测识别/覆盖逻辑（不连仿真）

热键：空格 = 重开当前元素，N = 跳关。

设计说明：
    - 场景识别依据 `static.sub_scenes` 的元素名称序列；实际平台名称已用
      客户端缓存（AppData 下 lianxu* 的 level0）核对。
    - 逐元素监控用时、剩余时间、预计时间附加分；参数覆盖只改
      `single.Config()` 实例，不改类属性，也不改 single 文件。
"""

from __future__ import annotations

import argparse
import bisect
import glob
import importlib.util
import logging
import math
import os
import sys
import time
import traceback
import unicodedata
from dataclasses import dataclass, field, replace
from types import ModuleType, SimpleNamespace
from typing import Any, Callable, Mapping

from metacar import SceneAPI, VehicleControl

# ============================ 常量 ============================
SINGLE_DEFAULT = "single_car_controller(2)(1).py"
SINGLE_MODULE_NAME = "_aic_single_controller"
TIME_BONUS_RATE = 0.1        # 附件二：时间附加分 = 0.1 × (基准用时 − 实际用时)
STATUS_INTERVAL = 5.0        # 周期状态日志（秒）
DEFAULT_SPEED_LIMIT = 16.6   # 60 km/h（m/s）
RETRY_REQUEST_COOLDOWN = 1.0 # 重开/跳关请求冷却（秒）
PENDING_TIMEOUT = 3.0        # 请求后多久未观察到生效则告警（秒）

logger = logging.getLogger("lianxu")


# ============================ 参数覆盖常量 ============================
# 与 single 已调好的默认值一致，作为按元素显式可调的钩子。
_OV_FOLLOW = {"FOLLOW_GAP": 6.0, "SAFETY_GAP": 5.2}   # 原参数：其他连续场景不动
# 连续场景2专用：加跟车目标间距，并给 5m 规则留更大安全余量。
_OV_FOLLOW_SC2 = {"FOLLOW_GAP": 10.5, "SAFETY_GAP": 9.7}
_OV_EMERGENCY = {"EMERGENCY_GAP": 5.0, "STOP_DECEL": 2.0}
_OV_INTERSECTION = {"INTERSECTION_SPEED": 8.0}
_OV_INTERSECTION_SC3 = {"INTERSECTION_SPEED": 9.0}
_OV_GREEN_BLOCK = {"GREEN_BLOCK_CREEP_SPEED": 4.0}
_OV_OVERTAKE = {"OVERTAKE_SPEED": 8.0}
# 复杂路况超车：进场先降速，给刚出现的静止障碍车留反应距离。
_OV_OVERTAKE_COMPLEX = {
    # 复杂超车元素包含较长直道：直道允许加速跑完，只有真正的超车动作降到 6m/s。
    "CRUISE_SPEED": 14.5,
    "OVERTAKE_SPEED": 6.0,
    "OVERTAKE_RAMP": 8.0,
}
# 场景2左侧超车：横向偏移略收、过渡段拉长，车头在双黄线前摆正，
# 避免转弯过程中前角扫过双黄线。其他场景仍用原超车参数。
_OV_OVERTAKE_SC2 = {
    "OVERTAKE_SPEED": 8.0,
    "OVERTAKE_OFFSET": 2.9,
    "OVERTAKE_RAMP": 16.0,
}
_OV_PARK = {"PARK_SPEED": 2.0}
# 仅连续场景1的“垂直泊车”：改成“开过车位→倒车入位”，车头朝外。
# 复用 single 的异形倒车逻辑，把圆弧终点放在车位中心（lead=0），
# 半径取车辆最小转弯半径，避免车头先进去。
_OV_PARK_REVERSE = {
    "PARK_SPEED": 2.0,
    "PARK_ANGLED_LEAD": 0.0,
    "PARK_ANGLED_RADIUS": 4.3,
    # 倒车起点再多开过车位 1.05m：车停在车位中心线西侧约 0.45m 时，
    # 减少 0.45m 提前量会让倒车圆弧整体东移，正好停到车位正中。
    "PARK_ANGLED_FORWARD_EXTRA": 1.05,
}

# 实车日志（frames_20261206_003325）：目标横向平移 0.40m 后车身
# 实际位置没有变化（仍偏西 0.45m），说明目标平移只影响终点判定、
# 不影响倒车圆弧。改为调整倒车起点提前量（上面 1.5 -> 1.05），
# 这里保留为 0，后续如需微调可再打开。
SC1_PARK_LATERAL_BIAS = 0.0

# 车辆变道：用户要求“不闪避、只完成变道”。普通变道本身就会离开
# 障碍物所在车道，额外横向让开反而容易压双黄线，因此关闭让开量。
LANE_CHANGE_MIDDLE_TRIGGER = 1.45   # m
LANE_CHANGE_MIDDLE_OFFSET = 0.0     # m（0 = 不做额外横向闪避）
# 场景2车辆变道：关闭 single 的静态障碍物闪避，只按推荐轨迹完成变道。
_OV_LANE_CHANGE_SC2 = {"STATIC_OBSTACLE_RANGE": 0.0}
# 场景2环岛驶出：同样关闭静态障碍物闪避，避免出环岛后带着横向摆动进入变道。
_OV_RING_SC2 = {"STATIC_OBSTACLE_RANGE": 0.0}
# 场景3垂直车道泊车：沿用倒车入位几何；起点提前量按 S3 车位实测调到 1.9m，
# 离线运动学仿真最终 dx=+0.29m, dy=+0.12m（基本在车位正中）。
_OV_PARK_REVERSE_SC3 = {
    **_OV_PARK_REVERSE,
    # 日志实测最终 y=-452.58（车位横向偏 -0.58m，即用户看到的“偏左”）。
    # 提前量 1.9 -> 1.4，让倒车终点沿车位排向右移约 0.5m。
    "PARK_ANGLED_FORWARD_EXTRA": 1.4,
}
# 场景2平行车道泊车：接近车位时也保持与前车的安全间距，避免追尾。
_OV_PARK_SC2 = {
    "PARK_SPEED": 2.0,
    "FOLLOW_GAP": 10.5,
    "SAFETY_GAP": 8.0,
    # 横向预置从 0.28 降到 0.15：终点更居中，同时配合下面回退仍能避开前车。
    "PARK_PARALLEL_TARGET_BIAS": 0.15,
}
# 场景4平行泊车：横向 clearance 从 0.7 收到 0.5，倒车起点少向前探
# 0.2m，第一段圆弧时车头离前方停放车后角更远。
_OV_PARK_S4 = {
    **_OV_PARK_SC2,
    "PARK_PARALLEL_CLEARANCE": 0.5,
    # 车位中心再向车道侧偏 0.35m：倒车末段车头左前角与前方停放车
    # 右后角拉开横向距离，同时仍在车位判定范围内。
    "PARK_PARALLEL_TARGET_BIAS": 0.35,
}
# 平行泊车倒车起点整体沿车道回退 0.6m：车头不再扫到前方停放车后角。
SC2_PARALLEL_ALONG_BIAS = -0.6
# 场景4平行车位方向与S2相反：倒车起点回退量取 -1.2，让车头在倒车
# 第一段圆弧时离前方停放车更远；TARGET_SHIFT 从 0.9 收到 0.7，让车
# 更晚回正（最后一段直线更短），同时终点仍接近车位中心。
SC4_PARALLEL_ALONG_BIAS = -1.2
SC4_PARALLEL_TARGET_SHIFT = 0.7


# ============================ 附件二规格 ============================
@dataclass(frozen=True)
class ElementSpec:
    """一个连续场景元素。"""

    idx: int
    name: str
    aliases: tuple[str, ...]
    time_limit: float
    full_score: int
    hold_seconds: float = 0.0          # 停车/泊车保持 5s
    line_penalty: int = 10             # 压线（单实线/双黄线/边线任一类）首次扣分
    collision_penalty: bool = False    # 碰撞 5×v
    signal_penalty: bool = False       # 违反信号 5×v
    green_block_penalty: bool = False  # 绿灯驶入妨碍交通 20×v
    gap_penalty: bool = False          # 跟车 <5m 扣 20
    stop_error_scale: float = 0.0      # 停点误差 10/20 × max(e-0.2, 0)
    overrides: Mapping[str, float | bool] = field(default_factory=dict)
    notes: str = ""

    @property
    def all_aliases(self) -> tuple[str, ...]:
        """名称 + 别名，长别名优先（最长匹配）。"""
        values = {self.name, *self.aliases}
        return tuple(sorted(values, key=len, reverse=True))


@dataclass(frozen=True)
class ScenarioSpec:
    """一个连续场景。"""

    idx: int
    level: int
    base_time: float
    elements: tuple[ElementSpec, ...]
    overrides: Mapping[str, float | bool] = field(default_factory=dict)

    @property
    def name(self) -> str:
        return f"连续场景{self.idx}"

    @property
    def full_score(self) -> int:
        return sum(el.full_score for el in self.elements)


def _el(
    idx: int,
    name: str,
    aliases: tuple[str, ...],
    time_limit: float,
    full_score: int,
    **kwargs: Any,
) -> ElementSpec:
    return ElementSpec(
        idx=idx,
        name=name,
        aliases=aliases,
        time_limit=time_limit,
        full_score=full_score,
        **kwargs,
    )


# ---- 连续场景 1（Level 1，基准 180s，满分 600） ----
SCENARIO_1 = ScenarioSpec(
    idx=1,
    level=1,
    base_time=180.0,
    elements=(
        _el(0, "直角转弯", (), 100, 100, line_penalty=10),
        _el(1, "车辆变道", (), 200, 100, line_penalty=20,
            notes="到达同车道终点不视为结束"),
        _el(2, "车辆直行", (), 100, 100, line_penalty=10),
        _el(3, "连续转弯", (), 200, 100, line_penalty=20,
            overrides={"LATERAL_ACCEL": 1.8, "CRUISE_SPEED": 13.5},
            notes="日志用时约110s，单独提高过弯横向加速度/巡航速度以压缩总用时"),
        _el(4, "垂直泊车", ("垂直",), 200, 200,
            hold_seconds=5.0, line_penalty=20, collision_penalty=True,
            overrides=_OV_PARK_REVERSE,
            notes="倒车入位（车头朝外），到达后保持5s"),
    ),
)

# ---- 连续场景 2（Level 1，基准 210s，满分 800） ----
SCENARIO_2 = ScenarioSpec(
    idx=2,
    level=1,
    base_time=210.0,
    overrides={"FOLLOW_GAP": 6.0},
    elements=(
        _el(0, "连续转弯", (), 200, 100, line_penalty=20),
        _el(1, "车辆直行", (), 100, 100, line_penalty=10),
        _el(2, "环岛驶入、驶出", ("环岛", "环岛驶入驶出"), 200, 100,
            line_penalty=20, overrides=_OV_RING_SC2,
            notes="出环岛不做静态闪避，保持轨迹平顺进入变道"),
        _el(3, "车辆变道", (), 200, 100, line_penalty=20,
            overrides=_OV_LANE_CHANGE_SC2,
            notes="只完成变道，不做额外闪避；到达同车道终点不视为结束"),
        _el(4, "左侧车道超车", ("左侧超车",), 200, 100,
            line_penalty=20, collision_penalty=True, overrides=_OV_OVERTAKE_SC2,
            notes="仅从左侧超车；收小偏移/拉长过渡，避免车头压到双黄线"),
        _el(5, "车辆跟随", ("跟随",), 100, 100,
            line_penalty=10, gap_penalty=True, collision_penalty=True,
            overrides=_OV_FOLLOW_SC2,
            notes="前车匀速；间距<5m扣20；前车稍后驶离"),
        _el(6, "平行车道泊车", ("平行", "平行泊车"), 200, 200,
            hold_seconds=5.0, line_penalty=20, collision_penalty=True,
            overrides=_OV_PARK_SC2,
            notes="接近车位保持前车安全间距，避免追尾"),
    ),
)

# ---- 连续场景 3（Level 2，基准 285s，满分 1000） ----
SCENARIO_3 = ScenarioSpec(
    idx=3,
    level=2,
    base_time=285.0,
    overrides={
        "INTERSECTION_SPEED": 9.0,
        "LATERAL_ACCEL": 2.2,
        "CRUISE_SPEED": 14.5,
    },
    elements=(
        _el(0, "车辆直行", (), 100, 100, line_penalty=10),
        _el(1, "环岛驶入、驶出", ("环岛", "环岛驶入驶出"), 200, 100,
            line_penalty=20),
        _el(2, "连续转弯", (), 200, 100, line_penalty=20),
        _el(3, "十字路口通行", ("十字路口",), 200, 200,
            line_penalty=20, collision_penalty=True, signal_penalty=True,
            overrides=_OV_INTERSECTION_SC3,
            notes="有信号灯和其他交通参与者"),
        _el(4, "匝道行驶", ("匝道",), 200, 100, line_penalty=20),
        _el(5, "车辆跟随", ("跟随",), 100, 100,
            line_penalty=10, gap_penalty=True, collision_penalty=True,
            overrides=_OV_FOLLOW,
            notes="前车不定速；间距<5m扣20；前车稍后驶离"),
        _el(6, "车辆变道", (), 200, 100, line_penalty=20,
            notes="到达同车道终点不视为结束"),
        _el(7, "垂直车道泊车", ("垂直", "垂直泊车"), 200, 200,
            hold_seconds=5.0, line_penalty=20, collision_penalty=True,
            overrides=_OV_PARK_REVERSE_SC3,
            notes="倒车入位（车头朝外），到达后保持5s"),
    ),
)

# ---- 连续场景 4（Level 2，基准 480s，满分 1500） ----
SCENARIO_4 = ScenarioSpec(
    idx=4,
    level=2,
    base_time=480.0,
    overrides={
        "FOLLOW_GAP": 6.0,
        "EMERGENCY_GAP": 5.0,
        "LATERAL_ACCEL": 2.2,
        "CRUISE_SPEED": 14.5,
    },
    elements=(
        _el(0, "车辆直行", (), 100, 100, line_penalty=10),
        _el(1, "连续转弯", (), 200, 100, line_penalty=20),
        _el(2, "环岛驶入、驶出", ("环岛", "环岛驶入驶出"), 200, 100,
            line_penalty=20),
        _el(3, "车辆跟随", ("跟随",), 100, 100,
            line_penalty=10, gap_penalty=True, collision_penalty=True,
            overrides=_OV_FOLLOW, notes="前车不定速；间距<5m扣20"),
        _el(4, "十字路口通行", ("十字路口",), 200, 200,
            line_penalty=20, collision_penalty=True, signal_penalty=True,
            overrides=_OV_INTERSECTION_SC3),
        _el(5, "复杂路况超车", ("复杂超车",), 200, 200,
            line_penalty=20, collision_penalty=True,
            overrides=_OV_OVERTAKE_COMPLEX,
            notes="仅限指定道路；进场降速并等车摆正后再超"),
        _el(6, "匝道行驶", ("匝道",), 200, 100, line_penalty=20,
            notes="直走不出匝道不得分"),
        _el(7, "车辆紧急停止", ("紧急停止",), 100, 100,
            line_penalty=10, collision_penalty=True, hold_seconds=5.0,
            stop_error_scale=10.0, overrides=_OV_EMERGENCY,
            notes="停在前车中心点 5m 处；变道不停车视为失败"),
        _el(8, "辅路驶入、驶出", ("辅路", "辅路驶入驶出"), 200, 100,
            line_penalty=20),
        _el(9, "车辆变道", (), 200, 100, line_penalty=20),
        _el(10, "车辆切出", (), 200, 100, line_penalty=20,
             notes="到达同车道终点不视为结束"),
        _el(11, "平行车道泊车", ("平行", "平行泊车"), 200, 200,
             hold_seconds=5.0, line_penalty=20, collision_penalty=True,
             overrides=_OV_PARK_S4,
             notes="S4 专用回退/横向补偿，停正且不碰前车"),
    ),
)

# ---- 连续场景 5（Level 3，基准 810s，满分 2000） ----
SCENARIO_5 = ScenarioSpec(
    idx=5,
    level=3,
    base_time=810.0,
    overrides={"INTERSECTION_SPEED": 8.0, "GREEN_BLOCK_CREEP_SPEED": 4.0},
    elements=(
        _el(0, "连续转弯", (), 200, 100, line_penalty=20),
        _el(1, "车辆直行", (), 100, 100, line_penalty=10),
        _el(2, "环岛驶入、驶出", ("环岛", "环岛驶入驶出"), 200, 100,
            line_penalty=20),
        _el(3, "车辆变道", (), 200, 100, line_penalty=20,
            notes="到达同车道终点不视为结束"),
        _el(4, "环形转弯", ("环形", "连续环形转弯"), 200, 100, line_penalty=20),
        _el(5, "绿灯禁行", (), 200, 200,
            line_penalty=20, collision_penalty=True, signal_penalty=True,
            green_block_penalty=True,
            overrides={**_OV_INTERSECTION, **_OV_GREEN_BLOCK},
            notes="绿灯但出口阻塞时不得驶入；妨碍交通 20×v"),
        _el(6, "上下坡驻车", ("上下坡", "上下坡跟随", "上下坡车辆跟随"),
            200, 200, line_penalty=20, hold_seconds=5.0,
            stop_error_scale=20.0, overrides=_OV_FOLLOW,
            notes="规则描述为上下坡跟随：与前车 5m，前车停 5s 后驶离"),
        _el(7, "丁字路口通行", ("丁字路口",), 200, 200,
            line_penalty=20, collision_penalty=True,
            overrides=_OV_INTERSECTION, notes="无交通信号灯，参与者较多"),
        _el(8, "十字路口通行", ("十字路口",), 200, 200,
            line_penalty=20, collision_penalty=True, signal_penalty=True,
            overrides=_OV_INTERSECTION),
        _el(9, "复杂路况超车", ("复杂超车",), 200, 200,
            line_penalty=20, collision_penalty=True,
            overrides=_OV_OVERTAKE_COMPLEX),
        _el(10, "匝道行驶", ("匝道",), 200, 100, line_penalty=20),
        _el(11, "辅路驶入、驶出", ("辅路", "辅路驶入驶出"), 200, 100,
             line_penalty=20),
        _el(12, "车辆切出", (), 200, 100, line_penalty=20,
             notes="到达同车道终点不视为结束"),
        _el(13, "垂直车道泊车", ("垂直", "垂直泊车"), 200, 200,
             hold_seconds=5.0, line_penalty=20, collision_penalty=True,
             overrides=_OV_PARK),
    ),
)

SCENARIOS: dict[int, ScenarioSpec] = {
    1: SCENARIO_1,
    2: SCENARIO_2,
    3: SCENARIO_3,
    4: SCENARIO_4,
    5: SCENARIO_5,
}


# ============================ 名称归一化与识别 ============================
def normalize_name(value: Any) -> str:
    """NFKC + 只保留字母/数字/汉字，去掉标点和空格。"""
    text = unicodedata.normalize("NFKC", str(value))
    return "".join(ch for ch in text if ch.isalnum())


def match_element_position(name: str, elements: tuple[ElementSpec, ...]) -> int | None:
    """把平台元素名映射到规格中的位置；最长别名优先。"""
    normalized = normalize_name(name)
    if not normalized:
        return None
    best_pos: int | None = None
    best_len = 0
    for pos, element in enumerate(elements):
        for alias in element.all_aliases:
            normalized_alias = normalize_name(alias)
            if normalized_alias and normalized_alias in normalized:
                if len(normalized_alias) > best_len:
                    best_pos = pos
                    best_len = len(normalized_alias)
    return best_pos


def _lis_len(values: list[int]) -> int:
    """最长严格递增子序列长度（用于顺序一致性打分）。"""
    tails: list[int] = []
    for value in values:
        pos = bisect.bisect_left(tails, value)
        if pos == len(tails):
            tails.append(value)
        else:
            tails[pos] = value
    return len(tails)


def _score_scenario(names: list[str], scenario: ScenarioSpec) -> tuple[float, list[int]]:
    mapped: list[int] = []
    for name in names:
        pos = match_element_position(name, scenario.elements)
        if pos is not None:
            mapped.append(pos)
    if not mapped:
        return 0.0, mapped
    order_ok = _lis_len(mapped) / len(mapped)
    coverage = len(mapped) / max(1, len(scenario.elements))
    return 0.75 * order_ok + 0.25 * min(1.0, coverage), mapped


@dataclass(frozen=True)
class DetectionResult:
    scenario: ScenarioSpec | None
    forced: bool
    score: float
    scores: dict[int, float]
    ambiguous: bool
    reason: str


def detect_scenario(static: Any, forced: int | None = None) -> DetectionResult:
    """按 static.sub_scenes 的元素序列识别连续场景。"""
    names = [
        str(getattr(sub, "name", ""))
        for sub in (getattr(static, "sub_scenes", []) or [])
    ]

    if forced is not None:
        scenario = SCENARIOS.get(int(forced))
        if scenario is None:
            raise ValueError(f"未知连续场景编号：{forced}，可选 1~5")
        score, _mapped = _score_scenario(names, scenario)
        return DetectionResult(
            scenario=scenario,
            forced=True,
            score=score,
            scores={scenario.idx: score},
            ambiguous=False,
            reason="命令行强制指定",
        )

    if len(names) == 1:
        # 开发期只跑单题：构造临时单元素规格，关闭时间附加分监控。
        for scenario in SCENARIOS.values():
            for element in scenario.elements:
                if match_element_position(names[0], (element,)) is not None:
                    adhoc_element = replace(element, idx=0)
                    adhoc = ScenarioSpec(
                        idx=0,
                        level=scenario.level,
                        base_time=0.0,
                        elements=(adhoc_element,),
                        overrides=scenario.overrides,
                    )
                    return DetectionResult(
                        scenario=adhoc,
                        forced=False,
                        score=1.0,
                        scores={},
                        ambiguous=False,
                        reason="单元素场景",
                    )

    scores: dict[int, float] = {}
    for idx, scenario in SCENARIOS.items():
        scores[idx], _mapped = _score_scenario(names, scenario)

    ranked = sorted(scores.items(), key=lambda item: item[1], reverse=True)
    best_idx, best_score = ranked[0]
    second_score = ranked[1][1] if len(ranked) > 1 else 0.0
    ambiguous = (best_score - second_score) < 0.05

    if best_score >= 0.75 and not ambiguous:
        return DetectionResult(
            scenario=SCENARIOS[best_idx],
            forced=False,
            score=best_score,
            scores=scores,
            ambiguous=False,
            reason=f"序列匹配场景{best_idx}",
        )

    if ambiguous and best_score >= 0.75:
        reason = (
            f"场景{ranked[0][0]} 与场景{ranked[1][0]} 得分接近"
            f"（{ranked[0][1]:.2f}/{ranked[1][1]:.2f}）"
        )
    else:
        reason = f"最高分 {best_score:.2f} 低于阈值 0.75"
    return DetectionResult(
        scenario=None,
        forced=False,
        score=best_score,
        scores=scores,
        ambiguous=ambiguous,
        reason=reason,
    )


# ============================ single 模块动态加载 ============================
def resolve_single_path(arg: str | None) -> str:
    if arg:
        path = os.path.abspath(os.path.expanduser(arg))
        if not os.path.isfile(path):
            raise FileNotFoundError(f"single 文件不存在：{path}")
        return path

    here = os.path.dirname(os.path.abspath(__file__))
    exact = os.path.join(here, SINGLE_DEFAULT)
    if os.path.isfile(exact):
        return exact

    matches = sorted(glob.glob(os.path.join(here, "single_car_controller*.py")))
    if not matches:
        raise FileNotFoundError(
            f"在 {here} 下找不到 single_car_controller*.py；请用 --single 指定"
        )
    return matches[0]


def load_single_module(path: str | None = None) -> ModuleType:
    """动态加载带括号文件名的 single 文件，返回模块对象。"""
    resolved = resolve_single_path(path)
    spec = importlib.util.spec_from_file_location(SINGLE_MODULE_NAME, resolved)
    if spec is None or spec.loader is None:
        raise ImportError(f"无法为 {resolved} 创建模块 spec")
    module = importlib.util.module_from_spec(spec)
    sys.modules[SINGLE_MODULE_NAME] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(SINGLE_MODULE_NAME, None)
        raise
    logger.info("[加载] single 控制器：%s", resolved)
    return module


# ============================ 控制器子类（仅场景1倒车泊车） ============================
_CONTROLLER_CLASSES: dict[int, type] = {}


def make_controller_class(single: ModuleType) -> type:
    """在 single 的 SingleCarController 上只加一个“垂直泊车倒车”分支。

    其他场景/元素完全走 single 原逻辑；只有 `lianxu_reverse_vertical=True`
    且当前元素名正好是“垂直泊车”时，才改用 single 自带的反向泊车几何
    （`_angled_park_path`：开到车位后方 → 倒车入位，车头朝外）。
    """
    key = id(single)
    cached = _CONTROLLER_CLASSES.get(key)
    if cached is not None:
        return cached

    class LianxuController(single.SingleCarController):
        lianxu_reverse_vertical = False
        lianxu_scenario_idx = 0
        _lianxu_park_pass_logged = False
        _lianxu_lane_bias_logged = False
        _lianxu_lane_bias_scene = ""
        _lianxu_lane_bias_active = False
        _lianxu_park_front_hold = False
        _lianxu_yield_since = None

        def _parking_path(self, msg, goal_point):
            if (
                self.lianxu_reverse_vertical
                and "垂直" in str(self.scene_name)
                and goal_point is not None
            ):
                # 只在接近车位时锁存倒车路径。若在元素起点（离车位 180m）
                # 就调用 _angled_park_path，车道法向会被巨大的纵向距离带偏，
                # 倒车起点算到车道北侧，前进段斜着跑出道路；同时
                # _park_overshoot 会让整个 180m 都被限到 3.5m/s。
                x = float(msg.pose_gnss.pos_x)
                y = float(msg.pose_gnss.pos_y)
                distance = math.hypot(goal_point[0] - x, goal_point[1] - y)
                if distance <= float(self.cfg.PARK_LATCH_DIST):
                    reverse_path = self._angled_park_path(msg, goal_point)
                    if reverse_path is not None:
                        self._apply_park_lateral_bias(SC1_PARK_LATERAL_BIAS)
                        bias_text = (
                            f"，横向补偿 {SC1_PARK_LATERAL_BIAS:+.2f}m"
                            if SC1_PARK_LATERAL_BIAS
                            else ""
                        )
                        logger.info(
                            "[泊车] 垂直车位改为倒车入位（车头朝外，"
                            "圆弧半径 %.1fm，距车位 %.1fm%s）",
                            float(self.cfg.PARK_ANGLED_RADIUS),
                            distance,
                            bias_text,
                        )
                        return reverse_path
                    logger.info("[泊车] 倒车几何暂不满足，先按车头进入兜底")
            return super()._parking_path(msg, goal_point)

        def _apply_park_lateral_bias(self, bias: float) -> None:
            """把倒车目标/路径沿车位横向平移，补偿实车停位偏差。"""
            if not bias or self._park_axis is None:
                return
            ex, ey = self._park_axis
            lx, ly = ey, -ex          # 车位轴向的右侧
            dx, dy = lx * bias, ly * bias
            if self._park_target is not None:
                tx, ty = self._park_target
                self._park_target = (tx + dx, ty + dy)
            if self._park_entry is not None:
                px, py = self._park_entry
                self._park_entry = (px + dx, py + dy)
            rev_path = self._park_rev_path
            if rev_path is not None and not rev_path.is_empty:
                self._park_rev_path = single.Path(
                    [(px + dx, py + dy) for px, py in rev_path.points]
                )

        def _parking_direction(self, msg, path, ego_s, speed):
            forward = super()._parking_direction(msg, path, ego_s, speed)
            # 倒车入位安全兜底：若已经越过车位中心（沿车位轴向），
            # 即使横向还有偏差也进入“到点保持”，避免一直倒到车位外。
            if (
                self.lianxu_reverse_vertical
                and "垂直" in str(self.scene_name)
                and self.reverse
                and self._park_axis is not None
                and self._park_target is not None
                and self._park_script
            ):
                ex, ey = self._park_axis
                cx, cy = self._park_target
                x = float(msg.pose_gnss.pos_x)
                y = float(msg.pose_gnss.pos_y)
                along = (x - cx) * ex + (y - cy) * ey
                # 场景3日志：车停 x=-0.56m（西/左）。把结束阈值提前到
                # -0.30m，让车在接近车位中心前就制动，最终往东（右）移。
                threshold = 0.25 if self.lianxu_scenario_idx != 3 else -0.30
                if along > threshold:
                    if not self._lianxu_park_pass_logged:
                        self._lianxu_park_pass_logged = True
                        lateral = abs((x - cx) * (-ey) + (y - cy) * ex)
                        logger.warning(
                            "[泊车] 到达车位中心附近，结束倒车"
                            "（横向偏差 %.2fm）",
                            lateral,
                        )
                    self._park_script[3] = 2
            return forward

        def _select_path(self, msg):
            """连续场景2的车辆变道：离双黄线太近时把参考路径让开。"""
            path = super()._select_path(msg)
            if (
                self.lianxu_scenario_idx != 2
                or path is None
                or path.is_empty
                or "变道" not in str(self.scene_name)
                or LANE_CHANGE_MIDDLE_OFFSET <= 0.0
            ):
                return path

            scene = str(self.scene_name)
            if self._lianxu_lane_bias_scene != scene:
                self._lianxu_lane_bias_scene = scene
                self._lianxu_lane_bias_active = False
                self._lianxu_lane_bias_logged = False

            x = float(msg.pose_gnss.pos_x)
            y = float(msg.pose_gnss.pos_y)
            distance, point = self._lianxu_nearest_middle(x, y)
            if point is None:
                return path
            if distance < LANE_CHANGE_MIDDLE_TRIGGER:
                self._lianxu_lane_bias_active = True
            if not self._lianxu_lane_bias_active:
                return path

            s, _d, _idx = path.project(x, y)
            heading = path.heading_at(s)
            left_x, left_y = -math.sin(heading), math.cos(heading)
            away_x, away_y = x - point[0], y - point[1]
            norm = math.hypot(away_x, away_y)
            if norm < 1e-3:
                return path

            side = (away_x * left_x + away_y * left_y) / norm
            offset = math.copysign(LANE_CHANGE_MIDDLE_OFFSET, side)
            shifted = path.offset_path(
                0.0, path.length, offset, ramp=8.0
            )
            if shifted is None or shifted.is_empty:
                return path
            if not self._lianxu_lane_bias_logged:
                self._lianxu_lane_bias_logged = True
                logger.info(
                    "[变道] 距双黄线 %.2fm，参考路径向远离侧平移 %.2fm",
                    distance,
                    abs(offset),
                )
            return shifted

        def _follow_constraint(
            self, msg, path, ego_s, speed, target,
            goal_remaining=None, ignore_static=False,
        ):
            """连续场景2车辆跟随：按车身间距 ≥5m 控制中心距下限。"""
            result_target, waiting = super()._follow_constraint(
                msg, path, ego_s, speed, target,
                goal_remaining, ignore_static,
            )
            if str(self.scene_name) != "车辆跟随" or self._gap_f is None:
                return result_target, waiting

            if self.lianxu_scenario_idx == 2:
                gap = self._gap_f
                # 规则“小于 5m 扣 20 分”按车身间距计：中心距 = 车身间距
                # + 两车半长（约 2.2 + 2.25 = 4.45m）。目标中心距 10.5m
                # 对应车身间距约 6m；中心距低于 9.7m（车身约 5.25m）直接刹停。
                if gap < 9.7:
                    return 0.0, True
                return result_target, waiting

            if self.lianxu_scenario_idx == 4:
                # 场景4跟车：间距宽松时直接保持前车速度，不再把目标压到
                # 前车速度以下导致本车明显减速/接近停车（平台会误判停车）。
                if (
                    not waiting
                    and self._lead_speed_f is not None
                    and self._gap_f > 8.0
                ):
                    lead_v = max(
                        0.0, min(self._lead_speed_f, self.cfg.CRUISE_SPEED)
                    )
                    return lead_v, False
                return result_target, waiting

            return result_target, waiting

        def _signal_constraint(
            self, msg, path, measure_path, measure_s, ego_s, speed, target
        ):
            # 场景4红绿灯路口按“车辆跟随”处理：不再单独按信号灯拦停，
            # 由跟车约束跟随前车通过，避免红灯停车点/出口甩头。
            if self.lianxu_scenario_idx == 4 and "十字路口" in str(self.scene_name):
                self._last_signal = None
                return target, False
            return super()._signal_constraint(
                msg, path, measure_path, measure_s, ego_s, speed, target
            )

        def _intersection_yield(self, msg, path, measure_s, ego_s, target):
            """路口让行修正：只对真正横向来车让行，同向相邻车道不算。"""
            if self.lianxu_scenario_idx == 4 and "十字路口" in str(self.scene_name):
                self._last_signal = None
                return target, False
            result, waiting = super()._intersection_yield(
                msg, path, measure_s, ego_s, target
            )
            if self.kind != single.SceneKind.INTERSECTION:
                self._lianxu_yield_since = None
                return result, waiting

            # 红灯兜底：明细里见过 target=8、绿灯/红灯切换时车身冲过停止线
            # 并在出口左右摆。这里只要灯是 RED 且还没到停止线，就强制刹停。
            signal = self._last_signal
            if signal is not None and getattr(signal.state, "name", "") == "RED":
                d_stop = float(getattr(signal, "distance_to_stop", 0.0) or 0.0)
                if d_stop > 1.0:
                    self._lianxu_yield_since = None
                    return 0.0, True

            now = float(
                getattr(getattr(msg, "scene_status", None), "used_time", 0.0) or 0.0
            )
            cross = single.cross_traffic_ahead(msg, path, ego_s, self.cfg)
            yaw = single.ego_yaw(msg)
            movement = single.planned_movement(path, ego_s)
            left_turn = movement == single.LEFT_TURN
            real_cross = False
            close_real = False
            for lead in cross:
                obstacle = getattr(lead, "obstacle", None)
                if obstacle is None:
                    continue
                ob_yaw = -math.radians(
                    float(getattr(obstacle, "ori_z", 0.0) or 0.0)
                )
                rel = abs(single.wrap_angle(ob_yaw - yaw))
                if left_turn:
                    # 无保护左转：横向/对向直行车都算冲突。
                    real = rel > math.radians(35.0)
                else:
                    # 直行/右转：只对真正横穿的车辆让行。
                    real = math.radians(35.0) < rel < math.radians(145.0)
                if real:
                    real_cross = True
                    if float(getattr(lead, "ds", 99.0)) < 9.0:
                        close_real = True
                    break

            # 绿灯直行时 single 会直接返回，不看横向车。这里补一道：
            # 真有横穿车辆已经贴近路口时仍刹车，避免被侧面车辆撞上后
            # 速度/方向被平台碰撞冲量带飞（日志里 v=0 时突然到 7~8m/s）。
            if close_real:
                if self._lianxu_yield_since is None:
                    self._lianxu_yield_since = now
                if now - self._lianxu_yield_since > 10.0:
                    self._lianxu_yield_since = None
                    logger.warning("[路口] 横向来车持续冲突 10s，低速通过")
                    return min(target, 4.0), False
                return 0.0, True

            if not waiting:
                self._lianxu_yield_since = None
                return result, waiting

            signal = self._last_signal
            if signal is not None and getattr(signal.state, "name", "") in (
                "RED", "YELLOW"
            ):
                # 红灯/黄灯仍按信号停车，不在这里放行。
                self._lianxu_yield_since = None
                return result, waiting

            if self._lianxu_yield_since is None:
                self._lianxu_yield_since = now

            if cross and not real_cross:
                # 日志里 id -18884 是相邻车道同向行驶，不是横穿车辆。
                self._lianxu_yield_since = None
                return target, False
            if now - self._lianxu_yield_since > 10.0:
                # 真横向来车长时间不让行：兜底放行，避免整局卡死。
                self._lianxu_yield_since = None
                logger.warning("[路口] 让行超时 10s，低速继续通过")
                return min(target, 4.0), False
            return result, waiting

        def _overtake_path(self, msg, path, ego_s, x, y, sim_now):
            """复杂路况超车：不用整条约 4.7km 的静态路线做偏移。

            日志里该元素一开始路径长度变成 4719m，车辆满舵乱摆。
            这里改为：车没摆正前不触发超车；触发后只在约 19m 的局部轨迹上
            做横向偏移。
            """
            if "复杂" not in str(self.scene_name):
                return super()._overtake_path(
                    msg, path, ego_s, x, y, sim_now
                )

            if not self._overtake_active:
                route = self._static_path
                if route is not None and not route.is_empty:
                    rs, rd, _idx = route.project(x, y)
                    route_heading = route.heading_at(rs)
                    heading_err = abs(
                        single.wrap_angle(single.ego_yaw(msg) - route_heading)
                    )
                    if abs(rd) > 1.0 or heading_err > math.radians(20.0):
                        # 还在路口出口转弯/偏离车道，先按轨迹走正。
                        return path, ego_s, 0.0, False

            result = super()._overtake_path(msg, path, ego_s, x, y, sim_now)
            if not self._overtake_active:
                return result

            offset = self.cfg.OVERTAKE_OFFSET * self._overtake_scale
            ramp = self._overtake_ramp_use
            # 局部轨迹每帧都从车头重新生成。若 start=ego_s+ramp，偏移区
            # 永远在车头前方，车永远走不进偏移段（日志里 d 只有 1.1m，
            # 车没超过去反而顶到前车）。这里从车头位置就开始偏移。
            start = 0.0
            end = path.length
            if end - start < 2.0 or abs(offset) < 0.05:
                return result
            local = path.offset_path(start, end, offset, ramp=min(ramp, end))
            if local is None or local.is_empty:
                return result
            new_s, new_d, idx = local.project(x, y)
            self._hint = idx
            return local, new_s, new_d, True

        def step(self, msg):
            vc = super().step(msg)
            # 路口限速兜底：不要带着巡航速度冲进十字路口，否则绿灯
            # 剩余时间不够时会闯红灯，随后在路口出口左右甩头。
            if self.kind == single.SceneKind.INTERSECTION:
                speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
                cap = float(self.cfg.INTERSECTION_SPEED)
                if speed > cap + 0.8:
                    vc.throttle = 0.0
                    vc.brake = max(float(vc.brake), 0.35)

            # 场景2平行泊车：park_path 锁存后 single 会跳过跟车约束，
            # 这里对“同车道、正在移动的前车”做最后一道硬保护。
            if self.lianxu_scenario_idx == 2 and "平行" in str(self.scene_name):
                gap = self._lianxu_moving_front_gap(msg)
                if gap < 11.0:
                    self._lianxu_park_front_hold = True
                elif gap > 13.5:
                    self._lianxu_park_front_hold = False
                if self._lianxu_park_front_hold:
                    return single.VehicleControl(brake=1.0)
            return vc

        def _parallel_path(self, msg, goal_point, *args, **kwargs):
            # 前车还没拉开距离时先不锁存平行泊车路径，避免忽略前车。
            if self.lianxu_scenario_idx in (2, 4) and "平行" in str(self.scene_name):
                if self._lianxu_moving_front_gap(msg) < 12.0:
                    return None
                # 倒车起点整体回退：车头不再扫到前方停放车后角。
                along = (
                    SC4_PARALLEL_ALONG_BIAS
                    if self.lianxu_scenario_idx == 4
                    else SC2_PARALLEL_ALONG_BIAS
                )
                kwargs.setdefault("along_bias", along)
            path = super()._parallel_path(msg, goal_point, *args, **kwargs)
            if (
                self.lianxu_scenario_idx == 4
                and path is not None
                and self._park_target is not None
            ):
                # S4 车位：-1.2 的回退起点让车头避开前方停放车，但目标点
                # 也被带后；这里保留前段圆弧和倒车起点，只把车位中心 C 及
                # 其后的延伸段沿车道前移，让最终停车点仍落在车位中心。
                yaw = single.ego_yaw(msg)
                fx, fy = math.cos(yaw), math.sin(yaw)
                shift = SC4_PARALLEL_TARGET_SHIFT
                tx, ty = self._park_target
                moved = False
                points = []
                for px, py in path.points:
                    if not moved and math.hypot(px - tx, py - ty) <= 0.12:
                        moved = True
                    if moved:
                        points.append((px + fx * shift, py + fy * shift))
                    else:
                        points.append((px, py))
                if moved:
                    new_path = single.Path(points)
                    if not new_path.is_empty:
                        path = new_path
                        self._park_target = (tx + fx * shift, ty + fy * shift)
            return path

        def _lianxu_moving_front_gap(self, msg) -> float:
            """同车道、正在移动的前车中心距；静止车辆（停放车）不算。"""
            x = float(msg.pose_gnss.pos_x)
            y = float(msg.pose_gnss.pos_y)
            yaw = -math.radians(float(msg.pose_gnss.ori_z))
            cos_y, sin_y = math.cos(yaw), math.sin(yaw)
            best = float("inf")
            for ob in getattr(msg, "obstacles", []) or []:
                if not single.is_vehicle(ob):
                    continue
                vx = float(getattr(ob, "vel_x", 0.0) or 0.0)
                vy = float(getattr(ob, "vel_y", 0.0) or 0.0)
                if math.hypot(vx, vy) <= 0.5:
                    continue
                dx = float(ob.pos_x) - x
                dy = float(ob.pos_y) - y
                forward = dx * cos_y + dy * sin_y
                side = -dx * sin_y + dy * cos_y
                if forward < 0.2 or abs(side) > 2.5:
                    continue
                gap = math.hypot(dx, dy)
                if gap < best:
                    best = gap
            return best

        def _lianxu_nearest_middle(self, x: float, y: float):
            """返回自车中心到最近双黄线（MIDDLE_LINE）的距离和最近点。"""
            best_d = float("inf")
            best_p = None
            for road in getattr(self.static, "roads", []) or []:
                for lane in getattr(road, "lanes", []) or []:
                    for border in (
                        getattr(lane, "left_border", None),
                        getattr(lane, "right_border", None),
                    ):
                        if (
                            border is None
                            or getattr(border, "type", None)
                            != single.LineType.MIDDLE_LINE
                        ):
                            continue
                        pts = [
                            single.xy(p)
                            for p in (getattr(border, "path_points", []) or [])
                        ]
                        for i in range(len(pts) - 1):
                            d, qx, qy = self._point_segment(
                                x, y,
                                pts[i][0], pts[i][1],
                                pts[i + 1][0], pts[i + 1][1],
                            )
                            if d < best_d:
                                best_d = d
                                best_p = (qx, qy)
            return best_d, best_p

    _CONTROLLER_CLASSES[key] = LianxuController
    return LianxuController


# ============================ 参数覆盖 ============================
class ConfigOverlay:
    """只改 single.Config() 实例；切换元素时先复位再应用。"""

    def __init__(self, cfg: Any, scenario: ScenarioSpec | None):
        self.cfg = cfg
        self.scenario = scenario
        self.scenario_overrides: Mapping[str, float | bool] = (
            dict(scenario.overrides) if scenario else {}
        )
        keys = set(self.scenario_overrides)
        if scenario:
            for element in scenario.elements:
                keys.update(element.overrides)
        self._keys = keys
        self._validate()
        self._originals = {key: getattr(cfg, key) for key in keys}

    def _validate(self) -> None:
        valid = set(vars(type(self.cfg)))
        for key in self._keys:
            if key not in valid or not key.isupper():
                raise KeyError(f"single.Config 中不存在可覆盖参数：{key}")

    def _reset(self) -> None:
        for key, value in self._originals.items():
            setattr(self.cfg, key, value)

    def _apply(self, overrides: Mapping[str, float | bool]) -> None:
        for key, value in overrides.items():
            setattr(self.cfg, key, value)

    def enter_scenario(self) -> None:
        self._reset()
        self._apply(self.scenario_overrides)

    def enter_element(self, element: ElementSpec | None) -> None:
        self._reset()
        self._apply(self.scenario_overrides)
        if element is not None:
            self._apply(element.overrides)


# ============================ 逐元素监控 ============================
@dataclass
class Attempt:
    used: float
    reason: str


@dataclass
class ElementState:
    spec: ElementSpec
    attempts: list[Attempt] = field(default_factory=list)
    completed: bool = False
    skipped: bool = False
    last_used: float = 0.0
    max_used: float = 0.0


class ElementTracker:
    """逐元素计时、重开/跳关识别、时间附加分估算。"""

    def __init__(self, static: Any, scenario: ScenarioSpec | None):
        self.scenario = scenario
        self.specs: tuple[ElementSpec, ...] = (
            tuple(scenario.elements) if scenario else ()
        )
        self.element_spec: ElementSpec | None = None
        self.element_changed = False
        self.current_index: int | None = None

        self._states: dict[int, ElementState] = {}
        self._last_name = ""
        self._last_used: float | None = None
        self._first_mono: float | None = None
        self._last_mono: float | None = None
        self._attempt_start_used = 0.0
        self._attempt_max_used = 0.0
        self._attempt_finalized = False

        self._last_status_log = 0.0
        self._warned_80 = False
        self._last_speed_warn = 0.0
        self._unmatched_warned: set[str] = set()

        self._pending_retry: tuple[str, float] | None = None
        self._pending_skip_at: float | None = None
        self._pending_retry_warned = False
        self._pending_skip_warned = False
        self._last_request = 0.0

        self.skip_any = False
        self.retry_requests = 0
        self.skip_requests = 0
        self.retry_events = 0
        self.timeout_events = 0
        self._sim_delta = 0.0
        self._wall_delta = 0.0

    # ---------------- 对外接口 ----------------
    def note_retry_request(self, reason: str = "hotkey") -> bool:
        now = time.monotonic()
        if reason != "stuck" and now - self._last_request < RETRY_REQUEST_COOLDOWN:
            logger.info("[重开] 冷却中，忽略重复请求")
            return False
        self._last_request = now
        self._pending_retry = (reason, now)
        self._pending_retry_warned = False
        self.retry_requests += 1
        logger.info("[重开] 已请求重开（%s）", reason)
        return True

    def note_skip_request(self) -> bool:
        now = time.monotonic()
        if now - self._last_request < RETRY_REQUEST_COOLDOWN:
            logger.info("[跳关] 冷却中，忽略重复请求")
            return False
        self._last_request = now
        self._pending_skip_at = now
        self._pending_skip_warned = False
        self.skip_any = True
        self.skip_requests += 1
        if self.current_index is not None:
            state = self._states.get(self.current_index)
            if state is not None:
                state.skipped = True
        logger.warning("[跳关] 当前元素记为 0 分，整个连续场景时间附加分归零")
        return True

    def observe(self, msg: Any) -> None:
        status = getattr(msg, "scene_status", None)
        if status is None:
            return

        now = time.monotonic()
        name = str(getattr(status, "sub_scene_name", "") or "")
        used = float(getattr(status, "used_time", 0.0) or 0.0)
        runtime_limit = float(getattr(status, "time_limit", 0.0) or 0.0)

        if self._first_mono is None:
            self._first_mono = now
            self._last_mono = now
            self._enter(name, used, runtime_limit)
            self._last_name = name
            self._last_used = used
            return

        assert self._last_mono is not None
        self._wall_delta += max(0.0, now - self._last_mono)
        self._last_mono = now
        if self._last_used is not None and used > self._last_used:
            self._sim_delta += used - self._last_used

        self.element_changed = False
        new_index = self._index_for_name(name)
        # 平台在收尾时可能发空名称；空名称不当作元素切换，避免误判前进。
        name_changed = bool(name) and name != self._last_name

        # 描述型名称变化，但映射到同一元素：只同步名称，不当作新元素。
        if name_changed and new_index is not None and new_index == self.current_index:
            self._last_name = name
            self._last_used = used
            self._check_warnings(msg, used, runtime_limit)
            self._log_status(msg, used, runtime_limit)
            self._check_pending(now)
            return

        if name_changed:
            # 正常前进。跳关只作用于发起请求时的当前元素，确认前进后立即清除。
            reason = self._advance_reason()
            self._finalize_attempt(reason, self._attempt_max_used)
            if reason == "skip":
                self._pending_skip_at = None
            self._pending_retry = None
            self._enter(name, used, runtime_limit)
            self._last_name = name
            self._last_used = used
            return

        if not name:
            # 收尾空名称：只同步计时/告警，不做前进或重开判定。
            self._last_used = used
            self._check_warnings(msg, used, runtime_limit)
            self._log_status(msg, used, runtime_limit)
            self._check_pending(now)
            return

        # 同一元素：used_time 回退 = 重开 / 平台超时自动重开。
        if self._last_used is not None and used + 0.5 < self._last_used:
            reason = self._retry_reason(runtime_limit)
            self._finalize_attempt(reason, self._attempt_max_used)
            self.retry_events += 1
            if reason == "timeout":
                self.timeout_events += 1
            self._pending_retry = None
            self._attempt_start_used = used
            self._attempt_max_used = 0.0
            self._attempt_finalized = False
            self._warned_80 = False
            self._last_used = used
            limit = self._limit_for(runtime_limit)
            last_used = 0.0
            if self.current_index is not None:
                state = self._states.get(self.current_index)
                if state is not None:
                    last_used = state.last_used
            logger.warning(
                "[元素 %s/%s] %s 重开（%s）：上次用时 %.1fs / 限时 %.0fs",
                self._pos_text(),
                len(self.specs) if self.specs else "?",
                self._name_text(),
                reason,
                last_used,
                limit,
            )
            return

        self._last_used = used
        attempt_used = max(0.0, used - self._attempt_start_used)
        self._attempt_max_used = max(self._attempt_max_used, attempt_used)
        self._check_warnings(msg, used, runtime_limit)
        self._log_status(msg, used, runtime_limit)
        self._check_pending(now)

    def finish(self, normal_end: bool) -> None:
        if self._first_mono is None:
            logger.info("[汇总] 未收到任何仿真帧")
            return
        if self.current_index is not None and not self._attempt_finalized:
            if self._pending_skip_at is not None:
                reason = "skip"
            elif normal_end:
                reason = "end"
            else:
                reason = "interrupt"
            self._finalize_attempt(reason, self._attempt_max_used)
        self._log_summary(normal_end)

    # ---------------- 内部 ----------------
    def _index_for_name(self, name: str) -> int | None:
        if not self.specs:
            return None
        pos = match_element_position(name, self.specs)
        if pos is not None:
            return pos
        if self.current_index is not None and self.current_index + 1 < len(self.specs):
            if name not in self._unmatched_warned:
                self._unmatched_warned.add(name)
                logger.warning(
                    "[识别] 元素名 %r 未匹配，按顺序推进到元素 %d",
                    name,
                    self.current_index + 2,
                )
            return self.current_index + 1
        return None

    def _enter(self, name: str, used: float, runtime_limit: float) -> None:
        index = self._index_for_name(name)
        self.current_index = index
        self.element_spec = self.specs[index] if index is not None else None
        self._attempt_start_used = used
        self._attempt_max_used = 0.0
        self._attempt_finalized = False
        self._warned_80 = False
        self.element_changed = True

        if index is not None and index not in self._states:
            self._states[index] = ElementState(self.element_spec)

        if self.element_spec is None:
            logger.info(
                "[元素 ?] %s | 平台限时 %.0fs | 未识别到附件二规格",
                name or "<空>",
                runtime_limit,
            )
            return

        limit = self._limit_for(runtime_limit)
        logger.info(
            "[元素 %d/%d] %s | 限时 %.0fs | 满分 %d | 压线扣 %d%s",
            index + 1,
            len(self.specs),
            self.element_spec.name,
            limit,
            self.element_spec.full_score,
            self.element_spec.line_penalty,
            f" | {self.element_spec.notes}" if self.element_spec.notes else "",
        )
        if (
            runtime_limit
            and abs(runtime_limit - self.element_spec.time_limit) > 1.0
            and not (
                self.scenario
                and abs(runtime_limit - self.scenario.base_time) < 0.5
            )
        ):
            logger.info(
                "[提示] 平台元素限时 %.0fs 与附件二 %.0fs 不一致，按平台值监控",
                runtime_limit,
                self.element_spec.time_limit,
            )

    def _finalize_attempt(self, reason: str, used: float) -> None:
        if self.current_index is None or self.element_spec is None:
            self._attempt_finalized = True
            return
        if self._attempt_finalized:
            return
        state = self._states.get(self.current_index)
        if state is None:
            state = ElementState(self.element_spec)
            self._states[self.current_index] = state
        value = max(0.0, float(used))
        state.attempts.append(Attempt(value, reason))
        state.last_used = value
        state.max_used = max(state.max_used, value)
        if reason == "skip":
            state.skipped = True
        elif reason in ("advance", "end"):
            state.completed = True
        self._attempt_finalized = True

    def _advance_reason(self) -> str:
        return "skip" if self._pending_skip_at is not None else "advance"

    def _retry_reason(self, runtime_limit: float) -> str:
        if self._pending_retry is not None:
            return self._pending_retry[0]
        limit = self._limit_for(runtime_limit)
        if limit > 0 and self._attempt_max_used >= limit * 0.95:
            return "timeout"
        return "auto-retry"

    def _limit_for(self, runtime_limit: float) -> float:
        spec_limit = self.element_spec.time_limit if self.element_spec else 0.0
        if runtime_limit > 1.0:
            if (
                self.scenario
                and abs(runtime_limit - self.scenario.base_time) < 0.5
                and abs(runtime_limit - spec_limit) > 1.0
            ):
                return spec_limit
            return runtime_limit
        return spec_limit

    def _check_pending(self, now: float) -> None:
        if self._pending_retry is not None and not self._pending_retry_warned:
            reason, asked = self._pending_retry
            if now - asked > PENDING_TIMEOUT:
                self._pending_retry_warned = True
                logger.warning("[重开] %.1fs 内未观察到重开生效（%s）", PENDING_TIMEOUT, reason)
        if self._pending_skip_at is not None and not self._pending_skip_warned:
            if now - self._pending_skip_at > PENDING_TIMEOUT:
                self._pending_skip_warned = True
                logger.warning("[跳关] %.1fs 内未观察到跳关生效", PENDING_TIMEOUT)

    def _check_warnings(self, msg: Any, used: float, runtime_limit: float) -> None:
        limit = self._limit_for(runtime_limit)
        element_used = max(0.0, used - self._attempt_start_used)
        if limit > 0 and not self._warned_80 and element_used > 0.8 * limit:
            self._warned_80 = True
            logger.warning(
                "[超时预警] 元素 %s 已用 %.1fs / 限时 %.0fs",
                self._name_text(),
                element_used,
                limit,
            )

        speed = abs(float(getattr(getattr(msg, "main_vehicle", None), "speed", 0.0) or 0.0))
        now = time.monotonic()
        if speed > DEFAULT_SPEED_LIMIT and now - self._last_speed_warn > 5.0:
            self._last_speed_warn = now
            logger.warning(
                "[限速预警] 车速 %.1f m/s (%.0f km/h) 超过 60km/h",
                speed,
                speed * 3.6,
            )

    def _log_status(self, msg: Any, used: float, runtime_limit: float) -> None:
        now = time.monotonic()
        if now - self._last_status_log < STATUS_INTERVAL:
            return
        self._last_status_log = now

        limit = self._limit_for(runtime_limit)
        elapsed = self._elapsed()
        base = self.scenario.base_time if self.scenario else 0.0
        bonus = self.projected_bonus()
        speed = abs(float(getattr(getattr(msg, "main_vehicle", None), "speed", 0.0) or 0.0))
        logger.info(
            "[进度] %s | 元素 %s/%s %s | 本元素 %.1f/%.0fs | "
            "总用时 %.1f/%.0fs | 附加分≈%.1f%s | v=%.1f",
            self.scenario.name if self.scenario else "未识别场景",
            self._pos_text(),
            len(self.specs) if self.specs else "?",
            self._name_text(),
            used,
            limit,
            elapsed,
            base,
            bonus,
            "（已跳关=0）" if self.skip_any else "",
            speed,
        )

    def _log_summary(self, normal_end: bool) -> None:
        elapsed = self._elapsed()
        base = self.scenario.base_time if self.scenario else 0.0
        bonus = self.projected_bonus()
        logger.info("=" * 72)
        logger.info(
            "[汇总] %s | 总用时 %.1fs / 基准 %.0fs | 预计时间附加分 %.1f"
            "%s",
            self.scenario.name if self.scenario else "未识别场景",
            elapsed,
            base,
            bonus,
            "（上限，跳关后为 0）" if self.skip_any else "（上限，若平台判定完赛）",
        )
        logger.info(
            "[汇总] 重开请求 %d 次 / 实际重开或超时 %d 次（超时 %d）| 跳关请求 %d 次 | 正常结束=%s",
            self.retry_requests,
            self.retry_events,
            self.timeout_events,
            self.skip_requests,
            normal_end,
        )

        if self.scenario:
            upper = 0
            for pos, element in enumerate(self.scenario.elements):
                state = self._states.get(pos)
                if state is None:
                    status = "未开始"
                    attempts = 0
                    last_used = 0.0
                else:
                    attempts = len(state.attempts)
                    last_used = state.last_used
                    if state.skipped:
                        status = "跳过(0分)"
                    elif state.completed:
                        status = "完成"
                        upper += element.full_score
                    else:
                        status = "未完成"
                logger.info(
                    "  %2d. %-12s %-10s 尝试%d次 最后%.1fs/%.0fs 满分%d",
                    pos + 1,
                    element.name,
                    status,
                    attempts,
                    last_used,
                    element.time_limit,
                    element.full_score,
                )
            logger.info(
                "  元素满分合计（按完成状态估算上限）：%d / %d",
                upper,
                self.scenario.full_score,
            )

        if self._wall_delta > 0:
            ratio = self._sim_delta / self._wall_delta
            if abs(ratio - 1.0) > 0.10:
                logger.warning(
                    "[计时] used_time 增量/墙钟 = %.2f，偏差较大；总计时以墙钟为准",
                    ratio,
                )
        logger.info("=" * 72)

    def _elapsed(self) -> float:
        if self._first_mono is None:
            return 0.0
        return max(0.0, time.monotonic() - self._first_mono)

    def projected_bonus(self) -> float:
        if not self.scenario or self.scenario.base_time <= 0.0 or self.skip_any:
            return 0.0
        return max(0.0, TIME_BONUS_RATE * (self.scenario.base_time - self._elapsed()))

    def _pos_text(self) -> str:
        if self.current_index is None:
            return "?"
        return str(self.current_index + 1)

    def _name_text(self) -> str:
        if self.element_spec is not None:
            return self.element_spec.name
        return "<未知>"


# ============================ 热键 ============================
class HotkeyHub:
    """热键线程只改计数标志与 _move_* 计数器，不碰 cfg/元素状态。"""

    def __init__(self) -> None:
        self.api: SceneAPI | None = None
        self.tracker: ElementTracker | None = None

    def request_retry(self, reason: str = "hotkey") -> None:
        tracker = self.tracker
        if tracker is not None and not tracker.note_retry_request(reason):
            return
        api = self.api
        if api is not None:
            try:
                api.retry_level()
            except Exception:
                logger.exception("[重开] 发送失败")

    def request_skip(self) -> None:
        tracker = self.tracker
        if tracker is not None and not tracker.note_skip_request():
            return
        api = self.api
        if api is not None:
            try:
                api.skip_level()
            except Exception:
                logger.exception("[跳关] 发送失败")


def install_hotkeys(hub: HotkeyHub) -> None:
    try:
        import keyboard  # type: ignore
    except Exception:
        logger.info("未安装 keyboard，跳过空格/N 热键")
        return
    try:
        keyboard.add_hotkey("space", hub.request_retry)
        keyboard.add_hotkey("n", hub.request_skip)
        logger.info("热键已注册：空格=重开当前元素，N=跳关")
    except Exception:
        logger.warning("热键注册失败（可能需要管理员权限），继续运行")


# ============================ 运行循环 ============================
def _log_detection(detection: DetectionResult, static: Any) -> None:
    names = [
        str(getattr(sub, "name", ""))
        for sub in (getattr(static, "sub_scenes", []) or [])
    ]
    logger.info("[识别] 平台元素：%s", names)
    if detection.scores:
        logger.info(
            "[识别] 各场景得分：%s",
            {idx: round(score, 3) for idx, score in detection.scores.items()},
        )
    if detection.scenario is not None:
        scenario = detection.scenario
        logger.info(
            "[识别] %s | Level%d | 基准 %.0fs | 元素 %d 个 | 满分 %d | "
            "得分 %.2f | %s%s",
            scenario.name,
            scenario.level,
            scenario.base_time,
            len(scenario.elements),
            scenario.full_score,
            detection.score,
            "强制" if detection.forced else "自动",
            f" | {detection.reason}",
        )
    else:
        logger.warning(
            "[识别] 无法识别连续场景（%s）；使用默认参数运行，"
            "可用 --scenario 1~5 指定",
            detection.reason,
        )


def run_one_scene(
    single: ModuleType,
    args: argparse.Namespace,
    hub: HotkeyHub,
    forced: int | None,
) -> None:
    api = SceneAPI()
    hub.api = api
    logger.info("等待客户端启动场景并连接 5061/5063 ...")
    try:
        api.connect()
    except Exception:
        hub.api = None
        raise
    static = api.get_scene_static_data()

    if getattr(static, "vla_extension", None) is not None:
        logger.warning("检测到 VLA 多模态场景；本入口只处理连续场景，车辆保持制动")
        try:
            for _msg, _frames in api.main_loop():
                api.set_vehicle_control(VehicleControl(brake=1.0))
        finally:
            hub.api = None
        return

    detection = detect_scenario(static, forced)
    _log_detection(detection, static)
    scenario = detection.scenario

    cfg = single.Config()
    overlay = ConfigOverlay(cfg, scenario)
    overlay.enter_scenario()

    tracker = ElementTracker(static, scenario)
    hub.tracker = tracker

    retry_cb: Callable[[], None] | None = None
    if not args.no_retry:
        retry_cb = lambda: hub.request_retry("stuck")

    controller_class = make_controller_class(single)
    controller = controller_class(static, cfg, retry_cb=retry_cb)
    controller.lianxu_scenario_idx = scenario.idx if scenario is not None else 0
    controller.lianxu_reverse_vertical = bool(
        scenario is not None
        and scenario.idx in (1, 3)
        and any("垂直" in el.name for el in scenario.elements)
    )
    if controller.lianxu_reverse_vertical:
        logger.info(
            "[泊车] 检测到连续场景%d的垂直车位：本次使用倒车入位",
            scenario.idx,
        )
    normal_end = False
    try:
        for msg, _frames in api.main_loop():
            try:
                tracker.observe(msg)
            except Exception:
                # 监控层异常不能影响驾驶；single 控制器继续跑。
                logger.exception("[监控] 元素监控异常，继续驾驶")
                tracker.element_changed = False
            if tracker.element_changed:
                try:
                    overlay.enter_element(tracker.element_spec)
                except Exception:
                    logger.exception("[覆盖] 应用元素参数失败，沿用当前参数")
            vc = controller.step(msg)
            api.set_vehicle_control(vc)
        normal_end = True
    finally:
        controller.close()
        tracker.finish(normal_end)
        hub.tracker = None
        hub.api = None
        logger.info("场景结束")


# ============================ 离线展示 / 自测 ============================
def print_scenarios() -> None:
    total_elements = 0
    for idx in sorted(SCENARIOS):
        scenario = SCENARIOS[idx]
        total_elements += len(scenario.elements)
        print(
            f"{scenario.name}（Level{scenario.level}，基准 {scenario.base_time:.0f}s，"
            f"元素 {len(scenario.elements)} 个，满分 {scenario.full_score}）"
        )
        for pos, element in enumerate(scenario.elements, start=1):
            flags = [f"限时{element.time_limit:.0f}s", f"{element.full_score}分",
                     f"压线{element.line_penalty}分"]
            if element.hold_seconds:
                flags.append(f"保持{element.hold_seconds:.0f}s")
            if element.gap_penalty:
                flags.append("间距<5m扣20")
            if element.collision_penalty:
                flags.append("碰撞5v")
            if element.signal_penalty:
                flags.append("信号5v")
            if element.green_block_penalty:
                flags.append("绿灯阻塞20v")
            if element.stop_error_scale:
                flags.append(f"停点误差{element.stop_error_scale:.0f}×(e-0.2)")
            note = f" | {element.notes}" if element.notes else ""
            print(f"  {pos:2d}. {element.name}  [{'，'.join(flags)}]{note}")
    print(
        f"合计 {len(SCENARIOS)} 个连续场景、{total_elements} 个元素；"
        f"时间附加分 = {TIME_BONUS_RATE} × (基准 − 实际)"
    )


def _fake_static(names: list[str]) -> SimpleNamespace:
    return SimpleNamespace(
        sub_scenes=[SimpleNamespace(name=name) for name in names],
        route=[],
        roads=[],
        vla_extension=None,
    )


def _names_of(scenario: ScenarioSpec) -> list[str]:
    return [element.name for element in scenario.elements]


def self_test(args: argparse.Namespace) -> int:
    errors: list[str] = []
    passed = 0

    def check(condition: bool, message: str) -> None:
        nonlocal passed
        if condition:
            passed += 1
            print(f"PASS: {message}")
        else:
            errors.append(message)
            print(f"FAIL: {message}")

    # 1. 5 个场景的精确名称识别
    for idx, scenario in SCENARIOS.items():
        result = detect_scenario(_fake_static(_names_of(scenario)), None)
        check(
            result.scenario is not None and result.scenario.idx == idx,
            f"精确名称识别场景{idx}（得到 {result.scenario.idx if result.scenario else None}，"
            f"score={result.score:.2f}，{result.reason}）",
        )

    # 2. 标点变体（去掉顿号）
    variant = [name.replace("、", "") for name in _names_of(SCENARIO_2)]
    result = detect_scenario(_fake_static(variant), None)
    check(
        result.scenario is not None and result.scenario.idx == 2,
        "环岛/辅路顿号变体仍识别为场景2",
    )

    # 3. 描述型名称
    described = _names_of(SCENARIO_2)
    for i, name in enumerate(described):
        if name == "车辆跟随":
            described[i] = "车辆跟随：前方车辆以匀速速度行驶，自车需与前车保持5m间隔"
    result = detect_scenario(_fake_static(described), None)
    check(
        result.scenario is not None and result.scenario.idx == 2,
        "描述型“车辆跟随”名称仍识别为场景2",
    )

    # 4. 前缀序列（场景2 前四项）
    result = detect_scenario(_fake_static(_names_of(SCENARIO_2)[:4]), None)
    check(
        result.scenario is not None and result.scenario.idx == 2,
        f"场景2 前4项前缀识别（得到 {result.scenario.idx if result.scenario else None}）",
    )

    # 5. 强制指定
    result = detect_scenario(_fake_static(_names_of(SCENARIO_1)), 3)
    check(
        result.scenario is not None
        and result.scenario.idx == 3
        and result.forced,
        "命令强制场景3 生效",
    )

    # 6. 单元素兼容
    result = detect_scenario(_fake_static(["车辆紧急停止"]), None)
    check(
        result.scenario is not None
        and len(result.scenario.elements) == 1
        and result.scenario.elements[0].name == "车辆紧急停止",
        "单元素场景构造临时规格",
    )

    # 7. 覆盖器复位/应用 + 非法键
    try:
        single = load_single_module(args.single)
    except Exception as exc:  # noqa: BLE001
        errors.append(f"加载 single 模块失败：{exc}")
        print(f"FAIL: 加载 single 模块失败：{exc}")
        single = None

    if single is not None:
        cfg = single.Config()
        element_a = replace(
            SCENARIO_1.elements[0], overrides={"CRUISE_SPEED": 7.5}
        )
        element_b = SCENARIO_1.elements[1]
        fake_scenario = replace(
            SCENARIO_1,
            elements=(element_a, element_b),
            overrides={"FOLLOW_GAP": 5.5},
        )
        overlay = ConfigOverlay(cfg, fake_scenario)
        overlay.enter_scenario()
        check(
            cfg.FOLLOW_GAP == 5.5
            and cfg.CRUISE_SPEED == single.Config.CRUISE_SPEED,
            "场景级覆盖在进入元素前生效",
        )
        overlay.enter_element(element_a)
        check(cfg.CRUISE_SPEED == 7.5, "元素级覆盖在进入元素时生效")
        overlay.enter_element(element_b)
        check(
            cfg.CRUISE_SPEED == single.Config.CRUISE_SPEED,
            "切换元素后元素级覆盖被复位",
        )

        try:
            bad = replace(
                SCENARIO_1.elements[0], overrides={"NOT_A_REAL_KEY": 1.0}
            )
            ConfigOverlay(
                single.Config(),
                replace(SCENARIO_1, elements=(bad,), overrides={}),
            )
        except KeyError:
            check(True, "非法覆盖键被拒绝")
        else:
            check(False, "非法覆盖键应被拒绝")

    print()
    print(f"自测：{passed} 项通过，{len(errors)} 项失败")
    for item in errors:
        print(f"  - {item}")
    return 0 if not errors else 1


# ============================ 日志与入口 ============================
def _configure_stdout() -> None:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass


def setup_logging() -> None:
    _configure_stdout()
    os.makedirs("logs", exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    logfile = os.path.join("logs", f"lianxu_{stamp}.log")
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
        handlers=[
            logging.FileHandler(logfile, encoding="utf-8"),
            logging.StreamHandler(sys.stdout),
        ],
        force=True,
    )
    logging.getLogger("metacar").setLevel(logging.WARNING)
    logger.info("日志文件：%s", logfile)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="AIC 附件二 连续场景入口（调用 single_car_controller）"
    )
    parser.add_argument(
        "--scenario",
        type=int,
        choices=sorted(SCENARIOS),
        help="强制指定连续场景编号 1~5；不填则按元素序列自动识别",
    )
    parser.add_argument(
        "--single",
        help=f"single 控制器路径（默认同目录 {SINGLE_DEFAULT}）",
    )
    parser.add_argument("--no-keyboard", action="store_true", help="不注册空格/N 热键")
    parser.add_argument(
        "--no-retry",
        action="store_true",
        help="关闭 single 的连续场景卡死自动重开（键盘重开仍可用）",
    )
    parser.add_argument("--once", action="store_true", help="跑完一个场景后退出")
    parser.add_argument("--list", action="store_true", help="打印 5 个场景规格后退出")
    parser.add_argument(
        "--self-test", action="store_true", help="离线自测识别/覆盖逻辑后退出"
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    _configure_stdout()
    args = build_parser().parse_args(argv)

    if args.list:
        print_scenarios()
        return 0
    if args.self_test:
        return self_test(args)

    setup_logging()
    try:
        single = load_single_module(args.single)
    except Exception as exc:  # noqa: BLE001
        logger.error("加载 single 控制器失败：%s", exc)
        return 1

    hub = HotkeyHub()
    if not args.no_keyboard:
        install_hotkeys(hub)

    if args.once:
        try:
            run_one_scene(single, args, hub, args.scenario)
        except KeyboardInterrupt:
            logger.info("收到 Ctrl+C，退出")
        except Exception:
            logger.error("场景运行异常：\n%s", traceback.format_exc())
            return 1
        return 0

    logger.info("进入常驻模式：场景结束后自动等待下一个场景，Ctrl+C 退出")
    try:
        while True:
            try:
                run_one_scene(single, args, hub, args.scenario)
            except KeyboardInterrupt:
                raise
            except Exception:
                logger.error("场景运行异常：\n%s", traceback.format_exc())
                time.sleep(1.0)
    except KeyboardInterrupt:
        logger.info("收到 Ctrl+C，退出")
    finally:
        logging.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
