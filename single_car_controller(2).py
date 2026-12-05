"""单车场景元素题控制器（覆盖附件一 27 题 + 附件二连续场景）。

用法（conda bs 环境，先启动仿真场景，再运行本脚本）：
    /c/ProgramData/anaconda3/envs/bs/python.exe single_car_controller.py

设计思路：
    SingleCarController 内部是一个按 sub_scene_name 分类的状态机：
        DRIVE         —— 直行/转弯/变道/环岛/匝道/汇入切出，跟踪推荐轨迹
        STOP          —— 车辆停止/上下坡驻车，到点蠕行并保持 5s
        FOLLOW        —— 车辆跟随/紧急停止，按中心点间距跟车
        OVERTAKE      —— 左侧超车/复杂路况超车，路径横向偏移后自动回位
        INTERSECTION  —— 丁字/十字/无保护左转/有行人右转/绿灯禁行，信号灯+让行
        PARK          —— 垂直泊车用锁存的 90° 几何进场路径，其余泊车跟踪推荐轨迹
    每帧的约束优先级：
        到点停车 > 红灯/绿灯禁行 > 行人让行 > 路口让行 > 超车偏移 > 跟车防撞

    评分口径（附件一）：
        - 默认限速 60km/h，巡航 13m/s、硬上限 15.8m/s；
        - |a| <= 5 m/s² 每题加 10 分，纵向控制带加速度反馈抑制；
        - 红灯停车按“车头距停止线 0~3m”，停车点已扣除半个车长；
        - 跟车目标中心点间距 6m（规则下限 5m），紧急停止目标 5m。

    仅使用附件五公开字段；VLA 场景会被识别并保持制动（本入口不做多模态任务）。
"""

import json
import math
import os
import time
import traceback
from dataclasses import dataclass
from enum import Enum
from typing import Any, Callable

try:
    import keyboard
except ImportError:  # keyboard 库可选，没装就不注册热键
    keyboard = None

from metacar import (
    SceneAPI,
    GearMode,
    VehicleControl,
    SimCarMsg,
    SceneStaticData,
    ObstacleType,
    TrafficLightState,
    LineType,
)


# ============================ 配置 ============================
class Config:
    # 纵向
    CRUISE_SPEED = 13.0          # 巡航速度 m/s ≈46.8km/h，留出 60km/h 限速余量
    INTERSECTION_SPEED = 8.0     # 十字路口场景巡航速度，放慢便于观察红绿灯停车工况
    MAX_SPEED = 15.8             # 硬上限，低于 16.67m/s
    SPEED_LIMIT_MARGIN = 0.8     # 限速牌速度留 0.8m/s 余量
    LIMIT_SCENE_STARTUP = 5.0    # 限速场景未见牌前的起步限速（<20km/h）
    ACCEL = 4.0                  # 规划加速度
    DECEL = 3.0                  # 停车线规划减速度
    STOP_DECEL = 2.0             # 紧急/让行减速
    GOAL_DECEL = 3.0             # 终点接近：先匀速巡航，再按 3m/s² 匀减速（|a|<5）
    LATERAL_ACCEL = 1.5          # 过弯横向加速度上限（急弯更慢、不切内角）
    MAX_ACCEL_FEEDBACK = 4.0     # 实测加速度超过该值抑制油门
    MAX_DECEL_FEEDBACK = 5.5     # 实测减速度超过该值抑制刹车

    # 横向
    LOOKAHEAD_MIN = 1.2
    LOOKAHEAD_GAIN = 0.40
    LOOKAHEAD_MAX = 8.0
    REVERSE_LOOKAHEAD = 3.0
    STEERING_GAIN = 2.0          # 与官方示例一致：°/45 * 2
    STEERING_RATE = 0.35         # 每帧最大转向变化量

    # 跟车
    FOLLOW_GAP = 6.0             # 停止/泊车场景的前车目标间距
    FOLLOW_SCENE_GAP = 10.0      # 车辆跟随场景目标间距：留足余量、不用追赶
    FOLLOW_MIN_GAP = 6.0         # 跟车硬下限：留 1m 给执行延迟，绝不 <5m
    EMERGENCY_GAP = 5.0          # 紧急停止目标间距
    FOLLOW_LATERAL = 2.2         # 同车道前车横向容差
    FOLLOW_HORIZON = 50.0
    SAFETY_GAP = 5.2             # 任意场景防撞硬间距（4.5m 车身留 1m 余量）
    STATIC_OBSTACLE_RANGE = 30.0 # 静态障碍（锥桶/水马/施工物）观察距离
    STATIC_OBSTACLE_SIDE = 4.5   # 进入该横向范围内才视为挡路
    STATIC_OBSTACLE_SPEED = 6.0  # 变道/绕障区限速，留出横向移动时间

    # 交通灯
    # 灯可能装在路口远侧、离停止线约 40m（十字路口地图：停止线 y=20，
    # 灯 y≈-20）。若按“灯到自车”卡 45m，看到灯时距停止线只剩约 5m，
    # 8m/s 下刹停要 12m，车头必然冲过停止线/斑马线。灯用更大的发现距离，
    # 制动仍按停止线距离计算。
    SIGNAL_LIGHT_HORIZON = 120.0
    STOP_LINE_MARGIN = 1.5       # 车头停在停止线前 1.5m（规则 0~3m）
    ZEBRA_STOP_GAP = 3.0         # 车头停在第一条斑马线前约 3.5m，确保整车在线后
    SIGNAL_LATERAL = 12.0
    YELLOW_EXTRA_DIST = 2.0
    UNPROTECTED_LEFT_WAIT = 3.0   # 无保护左转红灯超时（秒），超时按圆形绿灯放行
    RIGHT_TURN_STOP_HOLD = 0.8    # 有行人右转：停稳后等待行人离开的最短停车时间
    SIGNAL_STUCK_WAIT = 20.0      # 其他路口红灯持续不变的故障兜底
    SIGNAL_STUCK_SPEED = 6.0      # 信号故障/红灯右转放行后的限速 m/s

    # 路口
    INTERSECTION_HORIZON = 35.0
    CROSS_TRAFFIC_HORIZON = 20.0
    PEDESTRIAN_HORIZON = 16.0
    PEDESTRIAN_LATERAL = 5.0
    DOWNSTREAM_BLOCK_DIST = 18.0
    # 绿灯禁行：前方进口阻塞时，第一个绿灯只低速度到停止线前等待，
    # 等一个完整红灯过去后的下一个绿灯再驶入，避免卡在路口中间。
    GREEN_BLOCK_CREEP_SPEED = 4.0

    # 超车
    OVERTAKE_OFFSET = 3.3     # 左侧超车横向偏移；3.8 会太靠左、回正时蹭右边线
    OVERTAKE_TRIGGER = 30.0   # 提前触发，避免贴近前车才开始变道
    OVERTAKE_RAMP = 12.0
    OVERTAKE_SPEED = 8.0      # 超车过程限速，横向动作更稳定

    # 泊车
    PARK_SPEED = 2.0
    PARK_APPROACH_DECEL = 1.2   # 泊车进场减速：v=sqrt(2*a*d)，提前平滑降到 2m/s
    PARK_LATCH_DIST = 35.0      # 距车位多远时锁存固定泊车路径（出生即锁存）
    PARK_MIN_RADIUS = 4.3       # 进场最小转弯半径，按满舵能力取，避免圆弧跟不上
    PARK_PARALLEL_MIN_RADIUS = 4.2  # 平行泊车 S 弯半径：越大起点越靠后，转弯时后角会扫到后车
    PARK_OVERSHOOT_SPEED = 3.5  # 平行泊车：开过车位到倒车起点的速度
    PARK_REVERSE_SPEED = 1.2    # 平行泊车倒车速度
    PARK_SLOPE_REVERSE_SPEED = 0.35  # 斜坡泊车倒车速度：转向执行对速度敏感，
                                     # 1.2m/s 时实际圆弧半径≈4.3m（规划3.8m），
                                     # 两段弧横向多走0.9m，终点偏右（西）0.8m；
                                     # 0.35m/s 实测半径≈3.8m，正好落在车位中心
                                     # （日志 104336 vs 202920）
    PARK_OVERSHOOT_DECEL = 1.2  # 倒车起点前的减速
    PARK_PARALLEL_ARRIVE = 0.55  # 平行泊车倒车到点判定半径（<0.2 会因跟踪误差永远到不了）
    PARK_PARALLEL_CLEARANCE = 0.7  # 倒车前先并入左车道（横向让出 0.7m），再倒车入位
    PARK_PARALLEL_TARGET_BIAS = 0.28  # 倒车横向补偿（越前量 0.2m 时日志 204458 偏西 0.21m，按 1.4 倍响应取 0.28）
    PARK_REVERSE_STEER_GAIN = 4.05  # 倒车等效轴距/舵角增益（日志 202154/202652 反算 κ≈0.216@0.88）
    PARK_REV_HEADING_GAIN = 1.5     # 倒车路径跟踪：航向误差 -> 曲率（1/rad）
    PARK_REV_LATERAL_GAIN = 0.3     # 倒车路径跟踪：横向误差 -> 曲率（1/m）
    PARK_ANGLED_STEER_BOOST = 1.30  # 异形倒车圆弧曲率放大系数（>1 倒车角度更大，车更快转到位）
                                    # 1.15 时倒车第一秒实际 R≈7.1m（规划 5m），轨迹持续外漂 0.87m 蹭左车
    PARK_ANGLED_RADIUS = 5.0     # 异形斜列倒车圆弧半径：R 越小转向越早、圆弧越早贴近车位轴线，
                                 # 车尾不会再一直贴着停车排横移（7.5m 时左后角扫到左侧车）
    PARK_ANGLED_FORWARD_EXTRA = 0.3  # 异形倒车：倒车起点沿车道再前移量（m）
    PARK_ANGLED_LEAD = 3.3       # 倒车圆弧终点距车位中心的提前量（沿车位轴线朝车道侧）：
                                 # 越大转向完成得越早，随后沿车位轴线直倒入位，远离邻车
    PARK_DEPTH = 5.5            # 未拿到车位尺寸时的默认车位深度
    ENABLE_SCRIPTED_PARKING = False  # 无推荐轨迹时的脚本化泊车（待标定）

    # 行为
    HOLD_SECONDS = 5.2
    ARRIVE_DIST = 0.25
    HOLD_SPEED = 0.15
    STUCK_SPEED = 0.15
    STUCK_SECONDS = 12.0
    RETRY_COOLDOWN = 20.0
    AUTO_RETRY_CONTINUOUS = True

    # 调试
    LOG_INTERVAL = 1.0
    RECORD_FRAMES = True
    RESIDENT_MODE = True         # 场景结束后等待下一个场景


CONFIG = Config()


# ============================ 枚举与分类 ============================
class SceneKind(Enum):
    DRIVE = "drive"                 # 直行/转弯/变道/环岛/匝道/汇入切出
    STOP = "stop"                   # 车辆停止/上下坡驻车
    FOLLOW = "follow"               # 车辆跟随/紧急停止
    OVERTAKE = "overtake"           # 左侧超车/复杂路况超车
    INTERSECTION = "intersection"   # 丁字/十字/无保护左转/有行人右转/绿灯禁行
    PARK = "park"                   # 垂直/平行/异形/斜坡泊车


# 关键词按优先级排列，越靠前越具体。
_SCENE_RULES = [
    (("紧急停止",), SceneKind.FOLLOW),
    (("跟随",), SceneKind.FOLLOW),
    (("泊车",), SceneKind.PARK),
    (("超车",), SceneKind.OVERTAKE),
    (("路口", "左转", "右转", "禁行"), SceneKind.INTERSECTION),
    (("停止", "驻车"), SceneKind.STOP),
    # 其余：直行、直角转弯、U 型弯、连续转弯、环形转弯、限速、匝道、
    # 变道、辅路、环岛、汇入、切出 → 按推荐轨迹巡航。
]


def classify_scene(name: str) -> SceneKind:
    for keywords, kind in _SCENE_RULES:
        for keyword in keywords:
            if keyword in name:
                return kind
    return SceneKind.DRIVE


# ============================ 几何工具 ============================
def clamp(value: float, lower: float, upper: float) -> float:
    return lower if value < lower else upper if value > upper else value


def _norm(x_: float, y_: float):
    n = math.hypot(x_, y_)
    if n < 1e-6:
        return None
    return (x_ / n, y_ / n)


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def xy(point: Any) -> tuple[float, float]:
    if hasattr(point, "x") and hasattr(point, "y"):
        return float(point.x), float(point.y)
    return float(point[0]), float(point[1])


def ego_yaw(msg: Any) -> float:
    """航向角。官方示例用 -radians(ori_z) 与 msg.trajectory 对齐。"""
    return -math.radians(float(msg.pose_gnss.ori_z))


def smoothstep(t: float) -> float:
    t = clamp(t, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def dedupe_points(points, min_dist: float = 0.05) -> list[tuple[float, float]]:
    result: list[tuple[float, float]] = []
    for point in points:
        x, y = xy(point)
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        if not result or math.hypot(x - result[-1][0], y - result[-1][1]) >= min_dist:
            result.append((x, y))
    return result


class Path:
    """离散路径 + 弧长参数化投影（Frenet 坐标 s/d）。"""

    def __init__(self, points):
        pts = dedupe_points(points)
        if len(pts) == 1:
            pts = [pts[0], pts[0]]
        self.points = pts
        self.seg_len: list[float] = []
        self.s: list[float] = [0.0]
        total = 0.0
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            length = math.hypot(x1 - x0, y1 - y0)
            self.seg_len.append(length)
            total += length
            self.s.append(total)
        self.length = total

    @property
    def is_empty(self) -> bool:
        return len(self.points) < 2 or self.length < 0.5

    @property
    def end(self) -> tuple[float, float]:
        return self.points[-1]

    def project(
        self, x: float, y: float, hint: int | None = None, window: int = 120
    ) -> tuple[float, float, int]:
        """返回 (s, d, 段索引)；d 左侧为正。"""
        n = len(self.points)
        if n < 2:
            return 0.0, math.hypot(x - self.points[0][0], y - self.points[0][1]), 0
        if hint is None:
            i0, i1 = 0, n - 2
        else:
            i0 = max(0, hint - window)
            i1 = min(n - 2, hint + window)

        best_d2 = float("inf")
        best_s = best_d = 0.0
        best_i = i0
        for i in range(i0, i1 + 1):
            ax, ay = self.points[i]
            bx, by = self.points[i + 1]
            vx, vy = bx - ax, by - ay
            length2 = vx * vx + vy * vy
            if length2 < 1e-12:
                t = 0.0
            else:
                t = clamp(((x - ax) * vx + (y - ay) * vy) / length2, 0.0, 1.0)
            px, py = ax + t * vx, ay + t * vy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_i = i
                best_s = self.s[i] + t * self.seg_len[i]
                seg_len = math.sqrt(length2)
                best_d = 0.0 if seg_len < 1e-9 else (
                    vx * (y - ay) - vy * (x - ax)
                ) / seg_len
        if hint is not None and math.sqrt(best_d2) > 8.0:
            return self.project(x, y, hint=None)
        return best_s, best_d, best_i

    def _segment_index(self, s: float) -> int:
        s = clamp(s, 0.0, self.length)
        lo, hi = 0, len(self.seg_len) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if self.s[mid + 1] < s:
                lo = mid + 1
            else:
                hi = mid
        return lo

    def point_at(self, s: float) -> tuple[float, float]:
        s = clamp(s, 0.0, self.length)
        i = self._segment_index(s)
        seg = self.seg_len[i]
        if seg < 1e-9:
            return self.points[i]
        t = (s - self.s[i]) / seg
        ax, ay = self.points[i]
        bx, by = self.points[i + 1]
        return ax + t * (bx - ax), ay + t * (by - ay)

    def heading_at(self, s: float) -> float:
        s = clamp(s, 0.0, self.length)
        i = self._segment_index(s)
        ax, ay = self.points[i]
        bx, by = self.points[min(i + 1, len(self.points) - 1)]
        if math.hypot(bx - ax, by - ay) < 1e-9 and i + 2 < len(self.points):
            bx, by = self.points[i + 2]
        return math.atan2(by - ay, bx - ax)

    def smooth_heading(self, s: float, half: float = 2.0) -> float:
        """用 s±half 两点的连线求航向，抑制单点噪声。"""
        a = self.point_at(max(0.0, s - half))
        b = self.point_at(min(self.length, s + half))
        if math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-9:
            return self.heading_at(s)
        return math.atan2(b[1] - a[1], b[0] - a[0])

    def max_curvature_ahead(self, s: float, ahead: float, step: float = 3.0) -> float:
        s0 = clamp(s, 0.0, self.length)
        s1 = min(self.length, s0 + ahead)
        if s1 - s0 < step:
            return 0.0
        max_curv = 0.0
        cur = s0
        prev_heading = self.smooth_heading(cur)
        while cur < s1:
            nxt = min(s1, cur + step)
            heading = self.smooth_heading(nxt)
            curv = abs(wrap_angle(heading - prev_heading)) / max(nxt - cur, 1e-6)
            max_curv = max(max_curv, curv)
            prev_heading = heading
            cur = nxt
        return max_curv

    def curvature_at(self, s: float, half: float = 2.0) -> float:
        lo = max(0.0, s - half)
        hi = min(self.length, s + half)
        arc = hi - lo
        if arc < 0.5:
            return 0.0
        return abs(
            wrap_angle(self.smooth_heading(hi) - self.smooth_heading(lo))
        ) / arc

    def speed_limit_ahead(
        self,
        s: float,
        ahead: float,
        lateral_accel: float,
        decel: float,
        base: float,
    ) -> float:
        """带制动距离的弯道限速。

        远处的急弯不应该让车立刻慢下来，只要求“当前速度能在到达弯道前
        减到弯道允许速度”。这样直道段可以保持匀速，接近弯口再平滑减速。
        """
        cap = base
        d = 0.0
        while d <= ahead:
            pos = s + d
            if pos > self.length:
                break
            curv = self.curvature_at(pos)
            if curv > 1e-3:
                v_curve = math.sqrt(lateral_accel / curv)
                allowed = math.sqrt(v_curve * v_curve + 2.0 * decel * max(d, 0.0))
                cap = min(cap, allowed)
            d += 3.0
        return cap

    def offset_path(
        self, start_s: float, end_s: float, offset: float, ramp: float = 10.0
    ) -> "Path":
        """平滑横向偏移：offset>0 向左。区内按 0.75m 重采样。"""
        if abs(offset) < 0.05 or self.length < 1.0:
            return Path(self.points)

        start = max(0.0, start_s - ramp)
        end = min(self.length, end_s + ramp)
        samples: list[tuple[float, tuple[float, float]]] = []
        for s, point in zip(self.s, self.points):
            if s < start - 1e-6 or s > end + 1e-6:
                samples.append((s, point))
        count = max(1, int(math.ceil((end - start) / 0.75)))
        for i in range(count + 1):
            s = start + (end - start) * i / count
            if s <= start_s - ramp:
                weight = 0.0
            elif s < start_s:
                weight = smoothstep((s - (start_s - ramp)) / ramp)
            elif s <= end_s:
                weight = 1.0
            else:
                weight = smoothstep(((end_s + ramp) - s) / ramp)
            px, py = self.point_at(s)
            heading = self.heading_at(s)
            nx, ny = -math.sin(heading), math.cos(heading)
            samples.append((s, (px + nx * offset * weight, py + ny * offset * weight)))
        samples.sort(key=lambda item: item[0])
        return Path([point for _, point in samples])


# ============================ 感知关联 ============================
VEHICLE_TYPES = {
    ObstacleType.CAR,
    ObstacleType.TRUCK,
    ObstacleType.BUS,
    ObstacleType.SPECIAL_VEHICLE,
    ObstacleType.MOTORCYCLE,
    ObstacleType.DYNAMIC,
}
VULNERABLE_TYPES = {
    ObstacleType.PEDESTRIAN,
    ObstacleType.BICYCLE,
    ObstacleType.RIDER,
    ObstacleType.BICYCLE_STATIC,
}
NON_BLOCKING_TYPES = {
    ObstacleType.ROAD_MARK,
    ObstacleType.TRAFFIC_SIGN,
    ObstacleType.TRAFFIC_LIGHT,
    ObstacleType.SPEED_LIMIT_SIGN,
    ObstacleType.PARKING_SLOT,
}

STRAIGHT, LEFT_TURN, RIGHT_TURN = "straight", "left", "right"


@dataclass
class Lead:
    obstacle: Any
    s: float
    d: float
    ds: float
    gap: float
    speed: float


@dataclass
class SignalDecision:
    light_id: str
    road_id: str
    state: TrafficLightState
    remaining: float
    movement: str
    s_light: float
    s_stop_line: float
    distance_to_stop: float


def is_vehicle(ob: Any) -> bool:
    return ob.type in VEHICLE_TYPES


def is_pedestrian(ob: Any) -> bool:
    return ob.type in VULNERABLE_TYPES


def planned_movement(path: Path, ego_s: float) -> str:
    """按前方 20m 的航向变化判断直行/左转/右转。"""
    if path.length < 2.0:
        return STRAIGHT
    s0 = min(path.length, ego_s + 4.0)
    s1 = min(path.length, ego_s + 20.0)
    if s1 - s0 < 1.0:
        s0 = max(0.0, path.length - 20.0)
        s1 = path.length
    delta = wrap_angle(path.smooth_heading(s1) - path.smooth_heading(s0))
    if delta > 0.35:
        return LEFT_TURN
    if delta < -0.35:
        return RIGHT_TURN
    return STRAIGHT


def find_leads(
    msg: Any,
    _path: Path,
    ego_s: float,
    cfg: Config,
    lateral: float | None = None,
    include_pedestrians: bool = False,
    ref_yaw: float | None = None,
) -> list[Lead]:
    """按参考航向找正前方同车道的车辆。

    注意：不能再用 msg.trajectory 做投影。平台下发的 trajectory 是每帧
    从车头重新生成的约 19m 局部轨迹，用它的 s 算“前车间距”会随着轨迹
    缩短而误判前车越来越近，车就会走走停停、永远到不了终点。
    ref_yaw 用静态路线切线（车道方向）而不是自车航向：环岛出口/变道
    时车头偏 10~20°，用自车航向会把正前方前车算到侧向，跟车/超车
    判断变迟钝（日志 133803）。
    """
    lateral = cfg.FOLLOW_LATERAL if lateral is None else lateral
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    yaw = ego_yaw(msg) if ref_yaw is None else ref_yaw
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)

    leads: list[Lead] = []
    for ob in msg.obstacles:
        if not is_vehicle(ob) and not (include_pedestrians and is_pedestrian(ob)):
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < 0.2 or forward > cfg.FOLLOW_HORIZON:
            continue
        if abs(side) > lateral:
            continue
        raw_speed = math.hypot(float(ob.vel_x), float(ob.vel_y))
        # 障碍速度偶发跳变（日志 133803/135927 出现 373/1244/6268m/s），
        # 这种数据不可信，直接跳过，不能拿它做跟车/超车速度前馈。
        if raw_speed > cfg.MAX_SPEED + 5.0:
            continue
        leads.append(
            Lead(
                obstacle=ob,
                s=ego_s + forward,          # 仅供超车时在局部轨迹上取偏移段
                d=side,
                ds=forward,
                gap=math.hypot(dx, dy),     # 规则按车辆中心点间距计
                speed=raw_speed,
            )
        )
    leads.sort(key=lambda item: item.ds)
    return leads


def find_pedestrians(msg: Any, _path: Path, ego_s: float, cfg: Config) -> list[Lead]:
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    yaw = ego_yaw(msg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)

    result: list[Lead] = []
    for ob in msg.obstacles:
        if not is_pedestrian(ob):
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < 0.2 or forward > cfg.PEDESTRIAN_HORIZON:
            continue
        if abs(side) > cfg.PEDESTRIAN_LATERAL:
            continue
        result.append(
            Lead(
                obstacle=ob,
                s=ego_s + forward,
                d=side,
                ds=forward,
                gap=math.hypot(dx, dy),
                speed=math.hypot(float(ob.vel_x), float(ob.vel_y)),
            )
        )
    result.sort(key=lambda item: item.ds)
    return result


def find_static_blockers(msg: Any, cfg: Config) -> list[tuple[Any, float, float]]:
    """前方挡路的静态障碍（锥桶、水马、施工物、静止自行车）。

    返回 [(obstacle, forward, side)]，按 forward 排序。side>0 表示在自车左侧。
    车辆变道题里这些障碍在起步 10~24m 处，旧版只检测车辆类型，
    完全忽略了它们。
    """
    static_types = {
        ObstacleType.STATIC,
        ObstacleType.ROAD_OBSTACLE,
        ObstacleType.BICYCLE_STATIC,
    }
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    yaw = ego_yaw(msg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    result: list[tuple[Any, float, float]] = []
    for ob in msg.obstacles:
        if ob.type not in static_types:
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < 0.0 or forward > cfg.STATIC_OBSTACLE_RANGE:
            continue
        if abs(side) > cfg.STATIC_OBSTACLE_SIDE:
            continue
        result.append((ob, forward, side))
    result.sort(key=lambda item: item[1])
    return result


def _state_for_movement(light: Any, movement: str):
    if movement == LEFT_TURN:
        return light.left_state, light.left_remaining_time
    if movement == RIGHT_TURN:
        return light.right_state, light.right_remaining_time
    return light.straight_state, light.straight_remaining_time


def _first_zebra_s(
    static: Any, path: Path, ego_s: float, s_light: float
) -> float | None:
    """找自车前方、该路口附近的第一条斑马线（ZEBRA_CROSSING）弧长。

    斑马线可能在静态道路的车道边界里，而不是 RoadInfo.stop_line；
    取所有斑马线投影到路径后的最小 s，即路口前第一条。
    """
    if static is None:
        return None
    candidates: list[float] = []
    for road in getattr(static, "roads", []):
        for lane in getattr(road, "lanes", []) or []:
            for border in (
                getattr(lane, "left_border", None),
                getattr(lane, "right_border", None),
            ):
                if border is None:
                    continue
                typ = getattr(border, "type", None)
                is_zebra = (
                    typ == LineType.ZEBRA_CROSSING
                    or getattr(typ, "value", None) == LineType.ZEBRA_CROSSING.value
                )
                if not is_zebra:
                    continue
                for point in getattr(border, "path_points", []) or []:
                    px, py = xy(point)
                    s, _, _ = path.project(px, py)
                    if s < ego_s - 1.0:
                        continue
                    if abs(s - s_light) > 45.0:
                        continue
                    candidates.append(s)
    if not candidates:
        return None
    # 优先取“红绿灯前面”的斑马线（近端），排除灯后面/远端的第二条。
    # +5m 容忍灯装在斑马线边缘/后方一点的情况。
    before = [s for s in candidates if s <= s_light + 5.0]
    if before:
        return min(before)
    return min(candidates)


def _stop_line_s(
    static: Any, light: Any, path: Path, ego_s: float, s_light: float
) -> float | None:
    """在静态道路数据中找自车前方、该灯之前、离自车最近的停止线。

    跨所有道路搜索，用「停止线横穿路径 + 道路方向与路径一致」过滤，
    排除同路口横向道路的停止线（其投影可能与本车路径平行、或道路方向垂直）。
    """
    if static is None:
        return None
    zebra_s = _first_zebra_s(static, path, ego_s, s_light)
    if zebra_s is not None:
        return zebra_s
    route_heading = path.heading_at(min(ego_s + 1.0, path.length))
    candidates: list[float] = []
    for road in getattr(static, "roads", []):
        stop = getattr(road, "stop_line", []) or []
        if len(stop) < 2:
            continue
        p0 = xy(stop[0])
        p1 = xy(stop[-1])
        line_heading = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        # 停止线应横穿本车路径（两者接近垂直）；与路径平行的线是横向路的
        if abs(math.cos(wrap_angle(line_heading - route_heading))) > 0.6:
            continue
        begin = getattr(road, "begin_pos", None)
        end = getattr(road, "end_pos", None)
        if begin is not None and end is not None:
            bx, by = xy(begin)
            ex, ey = xy(end)
            road_heading = math.atan2(ey - by, ex - bx)
            # 道路方向应与本车路径一致；方向垂直的是横向路
            if abs(math.cos(wrap_angle(road_heading - route_heading))) < 0.5:
                continue
        for point in stop:
            px, py = xy(point)
            s, _, _ = path.project(px, py)
            if s < ego_s - 3.0:
                continue
            if s > s_light + 5.0:
                continue
            candidates.append(s)
    return min(candidates) if candidates else None


def _first_stop_line_s(
    static: Any,
    road_id: str,
    path: Path,
    ego_s: float,
    s_light: float,
    after_s: float,
) -> float | None:
    """找斑马线之后、灯附近的第一条道路停止线（第二个停车点）。"""
    if static is None:
        return None
    candidates: list[float] = []

    def add_point(point) -> None:
        px, py = xy(point)
        ps, _, _ = path.project(px, py)
        if ps < ego_s - 1.0:
            return
        if ps <= after_s + 0.5:
            return
        if abs(ps - s_light) > 45.0:
            return
        candidates.append(ps)

    for road in getattr(static, "roads", []):
        # 1) RoadInfo.stop_line
        for point in getattr(road, "stop_line", []) or []:
            add_point(point)
        # 2) 车道边界里的 STOP_LINE
        for lane in getattr(road, "lanes", []) or []:
            for border in (
                getattr(lane, "left_border", None),
                getattr(lane, "right_border", None),
            ):
                if border is None:
                    continue
                typ = getattr(border, "type", None)
                is_stop = (
                    typ == LineType.STOP_LINE
                    or getattr(typ, "value", None) == LineType.STOP_LINE.value
                )
                if not is_stop:
                    continue
                for point in getattr(border, "path_points", []) or []:
                    add_point(point)
    return min(candidates) if candidates else None


def _nearest_road_id(static: Any, x: float, y: float) -> str | None:
    """按车道中心线（或道路首尾线段）找自车最近的道路 ID。"""
    if static is None:
        return None
    best_id = None
    best_d = float("inf")
    for road in getattr(static, "roads", []):
        points = []
        for lane in getattr(road, "lanes", []) or []:
            points.extend(getattr(lane, "path_points", []) or [])
        if points:
            for point in points:
                px, py = xy(point)
                d = math.hypot(px - x, py - y)
                if d < best_d:
                    best_d = d
                    best_id = road.id
            continue
        begin = getattr(road, "begin_pos", None)
        end = getattr(road, "end_pos", None)
        if begin is None or end is None:
            continue
        ax, ay = xy(begin)
        bx, by = xy(end)
        vx, vy = bx - ax, by - ay
        length2 = vx * vx + vy * vy
        t = 0.0 if length2 < 1e-9 else max(
            0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / length2)
        )
        d = math.hypot(x - (ax + t * vx), y - (ay + t * vy))
        if d < best_d:
            best_d = d
            best_id = road.id
    return best_id


def find_signal(
    msg: Any,
    static: Any,
    path: Path,
    ego_s: float,
    cfg: Config,
    movement: str,
) -> SignalDecision | None:
    """找前方最近、且与本车规划方向相关的交通灯。"""
    best: SignalDecision | None = None
    best_key = float("inf")
    # 预计算自车所在道路及其前后继道路，用于排除同路口横向道路的灯。
    ex_, ey_ = path.point_at(ego_s)
    ego_road = _nearest_road_id(static, ex_, ey_)
    preferred: set[str] = set()
    if ego_road is not None:
        preferred.add(ego_road)
        for road_ in getattr(static, "roads", []):
            if road_.id == ego_road:
                preferred.update(getattr(road_, "predecessor_ids", []) or [])
                preferred.update(getattr(road_, "successor_ids", []) or [])
    for group in getattr(msg, "traffic_light_groups", []):
        for light in group.traffic_lights:
            lx, ly = float(light.position.x), float(light.position.y)
            s_light, d_light, _ = path.project(lx, ly)
            ds = s_light - ego_s
            # 用“灯的发现距离”而不是停止线距离：灯常挂在路口远侧，
            # 等灯进入 45m 时距停止线只剩几米，已经来不及刹停。
            if ds < -2.0 or ds > cfg.SIGNAL_LIGHT_HORIZON:
                continue
            if abs(d_light) > cfg.SIGNAL_LATERAL:
                continue
            state, remaining = _state_for_movement(light, movement)
            s_line = _stop_line_s(static, light, path, ego_s, s_light)
            if s_line is None:
                s_line = s_light - 6.0
            if s_line < ego_s - 0.5:
                continue
            # 停止线就在正前方的灯优先；对向/横向灯的停止线投影会更远
            key = (s_line - ego_s) + abs(d_light) * 0.2
            if preferred and str(getattr(light, "road_id", "")) not in preferred:
                key += 40.0
            # 本车道停止线应横穿路线；同路口横向道路的停止线与路线平行。
            # 对平行停止线的灯加惩罚，优先选择真正控制本车方向的灯。
            road = None
            for candidate_road in getattr(static, "roads", []):
                if candidate_road.id == getattr(light, "road_id", None):
                    road = candidate_road
                    break
            if road is not None:
                route_heading = path.heading_at(s_line)
                stop = getattr(road, "stop_line", []) or []
                if len(stop) >= 2:
                    p0 = xy(stop[0])
                    p1 = xy(stop[-1])
                    line_heading = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
                    if abs(math.cos(wrap_angle(line_heading - route_heading))) > 0.6:
                        key += 30.0
                # 灯所在道路方向应与本车路线一致；横向道路灯方向垂直
                begin = getattr(road, "begin_pos", None)
                end = getattr(road, "end_pos", None)
                if begin is not None and end is not None:
                    bx, by = xy(begin)
                    ex, ey = xy(end)
                    road_heading = math.atan2(ey - by, ex - bx)
                    if abs(math.cos(wrap_angle(road_heading - route_heading))) < 0.5:
                        key += 30.0
            if key < best_key:
                best_key = key
                best = SignalDecision(
                    light_id=str(getattr(light, "id", "")),
                    road_id=str(getattr(light, "road_id", "")),
                    state=state,
                    remaining=float(remaining),
                    movement=movement,
                    s_light=s_light,
                    s_stop_line=s_line,
                    distance_to_stop=s_line - ego_s,
                )
    return best


import re

_SPEED_LIMIT_RE = re.compile(r"(-?\d+(?:\.\d+)?)")


def speed_limit_mps(
    msg: Any, max_dist: float = 120.0, max_side: float = 16.0
) -> float | None:
    """解析前方限速牌 extra_info，例如 "SpeedLimit|20"（km/h）。

    实车日志里 20km/h 限速牌在起步时约 46m 外，旧版只看 40m，车先加到
    7.9m/s 才看到牌，随后猛刹到 0.25m/s 再加速到 5.78m/s，反而超速。
    这里把观察距离放到 120m，并只取前方、路侧的限速牌。
    """
    limits: list[float] = []
    ex = float(msg.pose_gnss.pos_x)
    ey = float(msg.pose_gnss.pos_y)
    yaw = ego_yaw(msg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    for ob in msg.obstacles:
        if ob.type != ObstacleType.SPEED_LIMIT_SIGN:
            continue
        dx = float(ob.pos_x) - ex
        dy = float(ob.pos_y) - ey
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < -3.0 or forward > max_dist:
            continue
        if abs(side) > max_side:
            continue
        info = getattr(ob, "extra_info", None) or ""
        match = _SPEED_LIMIT_RE.search(info)
        if not match:
            continue
        value = float(match.group(1))
        if value > 0:
            limits.append(value / 3.6)
    return min(limits) if limits else None


def downstream_blocked(
    msg: Any, path: Path, s_from: float, cfg: Config, ego_id: int | None = None
) -> bool:
    """绿灯禁行：停止线后一段被静止交通参与者占住。"""
    for ob in msg.obstacles:
        if ob.type in NON_BLOCKING_TYPES:
            continue
        if ego_id is not None and int(getattr(ob, "id", -1)) == ego_id:
            continue
        s, d, _ = path.project(float(ob.pos_x), float(ob.pos_y))
        ds = s - s_from
        if 0.0 <= ds <= cfg.DOWNSTREAM_BLOCK_DIST and abs(d) <= 3.0:
            if math.hypot(float(ob.vel_x), float(ob.vel_y)) < 0.8:
                return True
    return False


def cross_traffic_ahead(
    msg: Any, _path: Path, ego_s: float, cfg: Config, ego_id: int | None = None
) -> list[Lead]:
    """路口内可能与本车冲突、且正在移动的车辆（无保护左转/丁字路口让行）。

    同样用自车航向判断，不用局部轨迹投影。
    """
    x0 = float(msg.pose_gnss.pos_x)
    y0 = float(msg.pose_gnss.pos_y)
    yaw = ego_yaw(msg)
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)

    result: list[Lead] = []
    for ob in msg.obstacles:
        if not is_vehicle(ob):
            continue
        if ego_id is not None and int(getattr(ob, "id", -1)) == ego_id:
            continue
        dx = float(ob.pos_x) - x0
        dy = float(ob.pos_y) - y0
        forward = dx * cos_y + dy * sin_y
        side = -dx * sin_y + dy * cos_y
        if forward < -2.0 or forward > cfg.CROSS_TRAFFIC_HORIZON:
            continue
        if abs(side) > 6.0:
            continue
        speed = math.hypot(float(ob.vel_x), float(ob.vel_y))
        if speed < 0.8:
            continue
        result.append(
            Lead(
                obstacle=ob,
                s=ego_s + forward,
                d=side,
                ds=forward,
                gap=math.hypot(dx, dy),
                speed=speed,
            )
        )
    result.sort(key=lambda item: item.ds)
    return result


def approach_speed(distance: float, decel: float, floor: float = 0.0) -> float:
    return max(floor, math.sqrt(2.0 * max(decel, 0.1) * max(distance, 0.0)))


# ============================ 控制器 ============================
class LongitudinalController:
    """纵向级联控制：目标速度斜率前馈 + 速度误差 P + 积分。

    为什么不用简单速度 P：
    - 接近红灯/终点时目标速度按 sqrt(2ad) 持续下降，只跟速度误差会
      总是慢半拍，执行器延迟叠加后就冲过停止线；
    - 在误差很小的时候固定给 0.1 油门 / 0.1 刹车，会形成
      “给油→超速→刹车→掉速→再给油”的极限环，表现就是一顿一顿。
    这里把目标速度的导数作为加速度前馈，刹车能力在线估计，再把期望
    加速度映射成油门/刹车；执行器输出做速率限幅。
    """

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.last_throttle = 0.0
        self.last_brake = 0.0
        self.integral = 0.0
        self.brake_gain = 5.0          # m/s² / 满刹车，在线估计
        self._v_filter: float | None = None
        self._last_speed: float | None = None
        self._last_time: float | None = None
        self._last_target: float | None = None
        self._target_slope = 0.0
        self._accel = 0.0

    def reset(self):
        self.last_throttle = 0.0
        self.last_brake = 0.0
        self.integral = 0.0
        self.brake_gain = 5.0
        self._v_filter = None
        self._last_speed = None
        self._last_time = None
        self._last_target = None
        self._target_slope = 0.0
        self._accel = 0.0

    def command(self, speed: float, target: float, now: float) -> tuple[float, float]:
        cfg = self.cfg
        v = abs(speed)
        target = clamp(target, 0.0, cfg.MAX_SPEED)

        # 速度低通，抑制传感器/仿真步长带来的抖动
        if self._v_filter is None:
            self._v_filter = v
        else:
            self._v_filter += 0.35 * (v - self._v_filter)

        if self._last_time is None:
            dt = 1.0 / 30.0
        else:
            dt = clamp(now - self._last_time, 1.0 / 120.0, 0.2)
        if self._last_speed is not None:
            self._accel = clamp((v - self._last_speed) / dt, -12.0, 12.0)

        # 目标速度斜率 = 前馈减速度。红灯/终点接近时目标持续下降，
        # 这一项让车提前开始制动，而不是等速度误差变大才刹车。
        if self._last_target is None:
            raw_slope = 0.0
        else:
            raw_slope = (target - self._last_target) / dt
        self._target_slope += 0.40 * (
            clamp(raw_slope, -6.0, 6.0) - self._target_slope
        )
        self._last_target = target

        err = target - self._v_filter
        saturated = (
            (self.last_throttle > 0.98 and err > 0.0)
            or (self.last_brake > 0.95 and err < 0.0)
        )
        if target < 0.1:
            self.integral *= 0.85
        elif not saturated:
            self.integral = clamp(self.integral + err * dt, -3.0, 3.0)

        # 期望加速度（m/s²）
        # 目标斜率前馈只取负值（减速规划）。加速时如果也前馈，
        # 会在解除限速后与速度误差叠加，导致 14→17m/s 的冲速。
        a_des = min(self._target_slope, 0.0) + 0.90 * err + 0.20 * self.integral
        feedforward = clamp(0.06 + 0.011 * target, 0.05, 0.22)

        if target < 0.12:
            # 目标为 0：必须真正刹住。低速时不要按 v 反比调刹车——
            # 日志里停车后 v 在 0.02~0.25 的传感器噪声间跳动，刹车跟着
            # 0.36↔1.0 来回摆，看起来就是“一顿一顿”。停住后固定满刹车。
            throttle = 0.0
            if v < 1.0:
                brake = 1.0
            else:
                brake = clamp(0.45 + 0.30 * min(v, 2.0), 0.45, 0.95)
        elif a_des >= 0.0:
            throttle, brake = clamp(feedforward + a_des / 2.5, 0.0, 1.0), 0.0
        else:
            throttle = 0.0
            brake = clamp(-a_des / max(self.brake_gain, 2.0), 0.0, 0.95)

        # 用实测减速度在线估计“满刹车能减多少”，适配不同车辆/路面
        if self.last_brake > 0.2 and v > 1.0 and self._accel < -0.5:
            observed = clamp(-self._accel / self.last_brake, 2.0, 12.0)
            self.brake_gain += 0.08 * (observed - self.brake_gain)

        # 加速度反馈：过猛时抑制，保持连续
        if throttle > 0.0 and self._accel > cfg.MAX_ACCEL_FEEDBACK:
            throttle = max(
                0.03, throttle - (self._accel - cfg.MAX_ACCEL_FEEDBACK) * 0.12
            )
        if brake > 0.0 and self._accel < -cfg.MAX_DECEL_FEEDBACK:
            brake = max(
                0.05, brake - (-self._accel - cfg.MAX_DECEL_FEEDBACK) * 0.10
            )

        # 执行器变化率限幅
        throttle = clamp(
            throttle,
            max(0.0, self.last_throttle - 0.12),
            min(1.0, self.last_throttle + 0.12),
        )
        brake = clamp(
            brake,
            max(0.0, self.last_brake - 0.20),
            min(1.0, self.last_brake + 0.20),
        )
        if throttle > 0.02:
            brake = 0.0
        if brake > 0.02:
            throttle = 0.0

        self.last_throttle = throttle
        self.last_brake = brake
        self._last_speed = v
        self._last_time = now
        return throttle, brake

    def hold(self) -> tuple[float, float]:
        self.last_throttle = 0.0
        self.last_brake = 1.0
        return 0.0, 1.0


class PurePursuit:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.last_steering = 0.0

    def reset(self):
        self.last_steering = 0.0

    def lookahead(self, speed: float, forward: bool, tight: bool = False) -> float:
        cfg = self.cfg
        if not forward:
            # 泊车倒车用短前视，长前视会在 S 形弯里切内角、碰邻车
            return 2.5 if tight else cfg.REVERSE_LOOKAHEAD
        if tight:
            # 泊车：短前视，否则 2m 前视在 90° 入口会切内角、车头压向邻车
            return clamp(0.9 + 0.25 * abs(speed), 0.9, 3.0)
        return clamp(
            cfg.LOOKAHEAD_MIN + cfg.LOOKAHEAD_GAIN * abs(speed),
            cfg.LOOKAHEAD_MIN,
            cfg.LOOKAHEAD_MAX,
        )

    def command(
        self,
        msg: Any,
        path: Path,
        ego_s: float,
        speed: float,
        forward: bool = True,
        cross_track: float = 0.0,
        tight: bool = False,
        cross_gain: float = 0.10,
    ) -> float:
        if path.is_empty:
            self.last_steering *= 0.8
            return self.last_steering
        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        yaw = ego_yaw(msg)
        ld = self.lookahead(speed, forward, tight)
        s_target = min(path.length, ego_s + ld)
        tx, ty = path.point_at(s_target)
        if math.hypot(tx - x, ty - y) < 0.3:
            tx, ty = path.end
        beta = math.atan2(ty - y, tx - x)
        reference = yaw if forward else yaw + math.pi
        err = wrap_angle(beta - reference)
        steering = math.degrees(-err) / 45.0 * self.cfg.STEERING_GAIN
        # 横向偏差修正：纯追踪在急弯会切内角，加一点回正量把车压回路径。
        # ego_d > 0 表示车在路径左侧，需要向右修（正转向）。倒车也用同一
        # 项，符号由下面整体翻转处理；平行泊车倒车时离车位中心 0.5m 的
        # 横向偏差就靠它收回来。
        limit = max(0.25, cross_gain * 2.5)
        steering += clamp(cross_gain * cross_track, -limit, limit)
        if tight:
            # 末端航向对齐：纯追踪在最后几米只能修正横向偏差，车头仍可能
            # 斜着进车位（日志里约 5°）。剩余路径短于 5m 时叠加一个
            # 收敛到路径末端切线方向的航向项。
            remaining = max(path.length - ego_s, 0.0)
            weight = clamp(1.0 - remaining / 7.0, 0.0, 1.0)
            if weight > 0.0:
                herr = wrap_angle(path.heading_at(path.length) - reference)
                steering += (
                    -weight * 1.8 * math.degrees(herr)
                    / 45.0 * self.cfg.STEERING_GAIN
                )
        # 倒车时转向几何反向：同样想让车尾向左偏，方向盘要往右打。
        # 旧版正/倒车用同一个符号，倒车会越修正越偏，最后原地打转。
        if not forward:
            steering = -steering
            if tight:
                # 实车日志（201014）反算倒车满舵曲率≈0.29，等效轴距 3.4m，
                # 比正向增益大。旧版乘 1.3 会直接打满舵，实际半径 3.4m
                # 比路径 4.2m 紧 20%，倒车绕成一个大圈。这里改成限幅，
                # 4.2m 圆弧只需要约 0.8 的舵角。
                steering = clamp(steering, -0.85, 0.85)
        steering = clamp(steering, -1.0, 1.0)
        delta = clamp(
            steering - self.last_steering,
            -self.cfg.STEERING_RATE,
            self.cfg.STEERING_RATE,
        )
        steering = clamp(self.last_steering + delta, -1.0, 1.0)
        self.last_steering = steering
        return steering


class SingleCarController:
    def __init__(
        self,
        static: SceneStaticData,
        cfg: Config | None = None,
        retry_cb: Callable[[], None] | None = None,
    ):
        self.static = static
        self.cfg = cfg or CONFIG
        self.retry_cb = retry_cb
        self.continuous = len(getattr(static, "sub_scenes", []) or []) > 1

        self.longitudinal = LongitudinalController(self.cfg)
        self.pursuit = PurePursuit(self.cfg)

        self._static_path: Path | None = None
        if getattr(static, "route", None):
            self._static_path = Path(static.route)
        self._last_path: Path | None = None
        self._park_path: Path | None = None
        self._park_target: tuple[float, float] | None = None
        self._park_overshoot = False
        self._park_reverse_start: tuple[float, float] | None = None
        self._park_final_yaw: float | None = None
        self._park_angled = False
        self._park_entry: tuple[float, float] | None = None
        self._park_axis: tuple[float, float] | None = None
        self._park_rev_path: Path | None = None
        self._park_rev_hint: int | None = None
        self._park_script: tuple[float, float, float] | None = None
        self._park_still_since: float | None = None
        self._park_steer: float | None = None
        self._park_reverse_speed: float | None = None
        self._path_source = ""
        self._route_hint: int | None = None

        self.scene_name = ""
        self.kind = SceneKind.DRIVE
        self.hold_start: float | None = None
        self.reverse = False
        self._park_switch_brake = False
        self._last_signal: SignalDecision | None = None
        self._speed_cap: float | None = None

        self._stuck_since: float | None = None
        self._last_retry = 0.0
        self._last_used_time = 0.0

        # 跟车量测低通，避免前车速度/间距噪声导致目标速度抖动
        self._gap_f: float | None = None
        self._lead_speed_f: float | None = None
        # 原始（未滤波）间距和帧间隔，用于按间距变化估计前车真实速度：
        # 平台障碍物速度偶发异常（日志 133803/143735 出现 168/4667m/s），
        # 静止前车也会报 4~5m/s，只信 vel_x/vel_y 会追到 5m 以内。
        self._gap_raw: float | None = None
        self._gap_raw_t: float | None = None
        self._overshoot_warned = False
        # 基础速度低通（曲率/限速变化时平滑加减速）
        self._base_target: float | None = None
        self._base_time: float | None = None

        self._hint: int | None = None
        self._last_log = 0.0
        self._last_target = 0.0
        self._goal_dist: float | None = None
        self._measure_s: float | None = None
        self._signal_candidates = []
        self._red_commit = False
        # 路口入口停止线锁存：同一盏灯常挂在路口远侧，车头越过入口线后
        # 继续投影会选到远侧停止线，导致在路口中间再停一次。
        self._sig_latch_id = ""
        self._sig_latch_line: float | None = None
        self._sig_latch_light_s: float | None = None
        self._sig_latch_passed = False
        self._gb_seen_red = False
        self._sig_log_last = 0.0
        self._hold_s: float | None = None
        self._hold_point: tuple[float, float] | None = None
        self._dbg: dict[str, float] = {}
        self._frame_log = None
        if self.cfg.RECORD_FRAMES:
            try:
                os.makedirs("logs", exist_ok=True)
                stamp = time.strftime("%Y%m%d_%H%M%S")
                self._frame_log = open(
                    os.path.join("logs", f"frames_{stamp}.jsonl"),
                    "w",
                    encoding="utf-8",
                )
            except OSError:
                self._frame_log = None

    # ---------------- 每帧入口 ----------------
    def step(self, msg: SimCarMsg) -> VehicleControl:
        now = time.monotonic()
        self._refresh_scene(msg)

        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        speed = abs(float(msg.main_vehicle.speed))
        sim_now = float(msg.scene_status.used_time)

        path = self._select_path(msg)
        hint = self._hint if path is self._last_path else None
        ego_s, ego_d, idx = path.project(x, y, hint=hint)
        self._hint = idx
        self._last_path = path
        if path.is_empty:
            return self._brake()

        # 终点距离用“自车到 end_point 的直线距离”，绝不能用滚动轨迹的 s。
        # 只有变道偏移需要在局部轨迹上取点，因此终点足够近时才做局部投影。
        goal_dist, goal_point = self._goal(msg)
        goal_remaining = goal_dist
        self._goal_dist = goal_dist

        # 泊车：平台下发的 trajectory 临近终点会退化成“车到车位中心的
        # 直线”，沿它走就是斜切进车位（压双黄线、车头斜着停）。
        # 这里锁存一条固定的 90° 进场路径：车道直行 → 圆弧 → 车位轴向直线。
        if self.kind == SceneKind.PARK:
            if self._park_path is None and goal_point is not None:
                if "垂直" in self.scene_name:
                    self._park_path = self._parking_path(msg, goal_point)
                elif "平行" in self.scene_name:
                    self._park_path = self._parallel_path(msg, goal_point)
                elif "异形" in self.scene_name:
                    # 异形车位：车位与车道接近平行时走平行泊车（倒车入位）；
                    # 斜列车位按车位自身朝向做前进式斜列进场。
                    # 平台轨迹在这两种情况下都会把车带进停车排（日志 205442
                    # 在 x≈-8.4 被停放车辆挡死），所以必须自己规划。
                    self._park_path = self._angled_park_path(msg, goal_point)
                    if self._park_path is None:
                        self._park_path = self._parallel_path(msg, goal_point)
                elif "斜坡" in self.scene_name:
                    # 斜坡车位夹在前车 (-9.78,3.79) 与后车 (-9.78,-8.97)
                    # 之间，与坡道平行，必须倒车入位；平台轨迹会直接斜着
                    # 插到车位中间（日志 202538 终点 (-10.01,-2.87) 航向
                    # -152°，横在车位里）。倒车起点向车位侧收 0.5m，车头
                    # 摆动减小，最东只到 x≈-4.8（双黄线在 x=-4.3）；
                    # 目标向车位侧预置减到 0.1m，终点回到车位中心。
                    # 倒车必须慢：1.2m/s 时转向迟滞使实际半径比规划大
                    # 0.5m，两段弧横向多走 0.9m，车就停在车位偏右（西）。
                    self._park_reverse_speed = self.cfg.PARK_SLOPE_REVERSE_SPEED
                    self._park_path = self._parallel_path(
                        msg,
                        goal_point,
                        max_dist=45.0,
                        clearance=-0.5,
                        target_bias=0.1,
                    )
                    if self._park_path is None:
                        self._park_path = self._slope_park_path(msg, goal_point)
            if self._park_path is not None and not self._park_path.is_empty:
                path = self._park_path
                ego_s, ego_d, idx = path.project(x, y)
                self._hint = idx
                self._last_path = path
        # 泊车终点改用“两侧车辆同一深度”的目标点，否则会按标线中心
        # 提前 0.5m 触发到点判定，车停在车位外一截。
        if self._park_target is not None:
            tx, ty = self._park_target
            gx, gy = tx - x, ty - y
            gd = math.hypot(gx, gy)
            if not self._park_overshoot:
                yaw_now = ego_yaw(msg)
                motion_yaw = yaw_now + (math.pi if self.reverse else 0.0)
                if gx * math.cos(motion_yaw) + gy * math.sin(motion_yaw) < -0.5:
                    gd = -gd
            goal_dist = gd
            goal_remaining = gd
            self._goal_dist = gd

        # 静态避让：锁存一个固定右让/左让偏移（起步一次性决定）
        if self.kind == SceneKind.DRIVE:
            path, ego_s, ego_d = self._static_avoid_path(
                msg, path, ego_s, x, y, sim_now
            )
            self._last_path = path

        # 变道类任务：终点在相邻车道时平滑偏移参考路径
        if (
            self.kind == SceneKind.DRIVE
            and self._static_avoid_dir == 0.0
            and goal_point is not None
            and goal_dist is not None
            and 0.0 < goal_dist < 35.0
        ):
            local_goal_s, local_goal_d, _ = path.project(goal_point[0], goal_point[1])
            if 2.0 <= abs(local_goal_d) <= 8.0 and local_goal_s - ego_s > 16.0:
                start = max(ego_s + 14.0, local_goal_s - 25.0)
                path = path.offset_path(
                    start,
                    min(path.length, local_goal_s + 2.0),
                    local_goal_d,
                    ramp=10.0,
                )
                ego_s, ego_d, idx = path.project(x, y)
                self._hint = idx
                self._last_path = path

        # 信号灯/停止线/绿灯堵塞用静态全局路线，避免 19m 局部轨迹
        # 把远处的停止线截断成固定距离（红灯不减速、绿灯误判堵塞）。
        measure_path = path
        measure_s = ego_s
        if self._static_path is not None and not self._static_path.is_empty:
            rs, rd, ridx = self._static_path.project(
                x, y, hint=self._route_hint
            )
            if abs(rd) < 8.0:
                self._route_hint = ridx
                measure_path = self._static_path
                measure_s = rs
        self._measure_s = measure_s

        target = self._base_speed(msg, path, ego_s, sim_now)
        hold = False
        legitimate_wait = False
        self._dbg = {"base": target}

        target, stop_info = self._goal_constraint(
            msg, ego_s, speed, goal_dist, target, sim_now
        )
        self._dbg["goal"] = target
        if stop_info in ("hold", "arrived"):
            if stop_info == "arrived":
                target = 0.0
            self._dbg["goal"] = target
            hold = True
            legitimate_wait = True

        if not hold:
            target, signal_wait = self._signal_constraint(
                msg, path, measure_path, measure_s, ego_s, speed, target
            )
            self._dbg["signal"] = target
            legitimate_wait = legitimate_wait or signal_wait

        if not hold:
            target, second_wait = self._second_stop_constraint(
                msg, measure_path, measure_s, speed, target
            )
            self._dbg["zebra2"] = target
            legitimate_wait = legitimate_wait or second_wait

        if not hold:
            target, ped_wait = self._pedestrian_constraint(msg, path, ego_s, target)
            self._dbg["pedestrian"] = target
            legitimate_wait = legitimate_wait or ped_wait

        if not hold:
            target, yield_wait = self._intersection_yield(
                msg, path, measure_s, ego_s, target
            )
            self._dbg["yield"] = target
            legitimate_wait = legitimate_wait or yield_wait

        if not hold and self.kind == SceneKind.OVERTAKE:
            path, ego_s, ego_d, overtaking = self._overtake_path(
                msg, path, ego_s, x, y, sim_now
            )
            self._last_path = path
            if overtaking:
                target = min(target, self._overtake_speed_cap)

        if not hold and (self.kind != SceneKind.PARK or self._park_path is None):
            target, follow_wait = self._follow_constraint(
                msg, path, ego_s, speed, target, goal_remaining,
                ignore_static=(self.kind == SceneKind.PARK),
                sim_now=sim_now,
            )
            self._dbg["follow"] = target
            legitimate_wait = legitimate_wait or follow_wait
        else:
            follow_wait = False

        # 泊车段不走完整跟车，但前车就在正前方很近时仍要保 5m 间隔：
        # 连续场景二从跟随切到泊车时，间距掉到了 4.9m（日志 135238）。
        if (
            not hold
            and self.kind == SceneKind.PARK
            # 只在离车位还远（>8m）时做这道保护：已经到库口/进车位
            # 后，车位两侧的停放车会被投影成正前方近车，把车刹在
            # 库口（日志 144141 垂直泊车停在 fwd=3.2m 不动）。
            and self._goal_dist is not None
            and self._goal_dist > 8.0
        ):
            # 进车位后车头转了 90° 或在车位内倒车，投影会误判。
            ref_yaw = self._route_ref_yaw(msg)
            on_lane = True
            if self._static_path is not None and not self._static_path.is_empty:
                x0 = float(msg.pose_gnss.pos_x)
                y0 = float(msg.pose_gnss.pos_y)
                _, rd0, ridx0 = self._static_path.project(
                    x0, y0, hint=self._route_hint
                )
                self._route_hint = ridx0
                on_lane = abs(rd0) < 2.0
            if on_lane and abs(
                wrap_angle(ego_yaw(msg) - ref_yaw)
            ) < math.radians(20.0):
                leads = find_leads(
                    msg, path, ego_s, self.cfg, ref_yaw=ref_yaw
                )
                if (
                    leads
                    and abs(leads[0].d) < 1.6
                    and leads[0].gap < self.cfg.FOLLOW_MIN_GAP
                ):
                    target = 0.0
                    follow_wait = True
                    self._dbg["follow"] = 0.0

        # 强制放行（红灯超时/右转让行完成）期间压住车速：路口内切弯
        # 速度过高会压线、甩尾，日志里放行后 1s 就冲到 11.8m/s。
        if self._sig_forced_go and sim_now < self._sig_forced_until:
            target = min(target, self.cfg.SIGNAL_STUCK_SPEED)

        forward = True
        if self.kind == SceneKind.PARK:
            forward = self._parking_direction(msg, path, ego_s, speed)
            if self._park_switch_brake:
                target = 0.0
                hold = False
        if self.kind == SceneKind.PARK and not forward:
            reverse_cap = (
                self._park_reverse_speed
                if self._park_reverse_speed is not None
                else self.cfg.PARK_REVERSE_SPEED
            )
            target = min(target, reverse_cap)
        # 泊车卡死保护：目标有速度但车不动（顶到前/后车、路径到头）时
        # 先大油门顶 4s，再刹停。车库入口有路沿/坡，低速小油门会卡在
        # 车库口（日志 220737 停在 (-7.03,-2.02)，离车位中心 1.45m），
        # 需要足够的推力才能爬进去；4s 后仍不动就认为是真挡住了。
        park_push = False
        if self.kind == SceneKind.PARK and not hold and target > 0.4 and speed < 0.05:
            if self._park_still_since is None:
                self._park_still_since = sim_now
            elif sim_now - self._park_still_since > 4.0:
                print("[泊车] 车辆被挡住，刹车结束")
                hold = True
                target = 0.0
            else:
                park_push = not forward
        else:
            self._park_still_since = None
        self._last_target = target

        if hold:
            vc = self._brake()
            if self.hold_start is not None and self.kind in (
                SceneKind.STOP, SceneKind.PARK,
            ):
                vc.throttle, vc.brake = self._hill_hold(msg)
            vc.gear = GearMode.PARKING if self.kind == SceneKind.PARK else GearMode.DRIVE
        else:
            vc = VehicleControl()
            vc.gear = GearMode.DRIVE if forward else GearMode.REVERSE
            vc.throttle, vc.brake = self.longitudinal.command(speed, target, sim_now)
            if park_push:
                # 车库口路沿/坡：给足推力爬进去（4s 内），别在门口停住
                vc.throttle = max(vc.throttle, 0.75)
                vc.brake = 0.0
            parking = self.kind == SceneKind.PARK and self._park_path is not None
            straight_to_start = False
            if (
                parking
                and self._park_overshoot
                and not self.reverse
                and self._park_reverse_start is not None
            ):
                sx, sy = self._park_reverse_start
                straight_to_start = math.hypot(sx - x, sy - y) < 3.0
            if (
                self._park_switch_brake
                and self._park_angled
                and self._park_steer is not None
            ):
                # 挂倒挡前预打方向：实车转向执行有滞后，提前把方向盘
                # 打向倒车圆弧方向，换挡后第一米就能按规划曲率转。
                vc.steering = clamp(self._park_steer, -1.0, 1.0)
            elif straight_to_start:
                # 接近倒车起点时路径前方就是反向圆弧，纯追踪会提前把车
                # 带偏（日志里倒车起始航向偏了 6°）。这一段保持直行。
                vc.steering = 0.0
            elif parking and not forward and self._park_steer is not None:
                # 平行泊车倒车：按航向阈值执行两段圆弧脚本舵角
                vc.steering = clamp(self._park_steer, -1.0, 1.0)
            else:
                vc.steering = self.pursuit.command(
                    msg,
                    path,
                    ego_s,
                    speed,
                    forward=forward,
                    cross_track=ego_d,
                    tight=parking,
                    cross_gain=(
                        0.8 if (parking and self.reverse)
                        else 0.30 if parking else 0.10
                    ),
                )
            vc.left_blinker_on, vc.right_blinker_on = self._blinkers(path, ego_s, forward)

        self._update_retry(now, speed, hold or legitimate_wait or follow_wait)
        self._log(msg, path, ego_s, ego_d, speed, target, hold, vc)
        return vc

    # ---------------- 场景/路径 ----------------
    def _refresh_scene(self, msg: SimCarMsg):
        name = str(msg.scene_status.sub_scene_name)
        used = float(msg.scene_status.used_time)
        if name != self.scene_name or used + 0.5 < self._last_used_time:
            if self.scene_name:
                print(f"[场景切换] {self.scene_name} -> {name}")
            self.scene_name = name
            self.kind = classify_scene(name)
            self.hold_start = None
            self.reverse = False
            self._park_switch_brake = False
            self._last_signal = None
            self._speed_cap = None
            self._hint = None
            self._route_hint = None
            self._stuck_since = None
            self._gap_f = None
            self._lead_speed_f = None
            self._gap_raw = None
            self._gap_raw_t = None
            self._overshoot_warned = False
            self._park_path = None
            self._park_target = None
            self._park_overshoot = False
            self._park_reverse_start = None
            self._park_final_yaw = None
            self._park_angled = False
            self._park_entry = None
            self._park_axis = None
            self._park_rev_path = None
            self._park_rev_hint = None
            self._park_script = None
            self._park_steer = None
            self._park_still_since = None
            self._park_reverse_speed = None
            self._static_avoid_dir = 0.0
            self._static_avoid_until = 0.0
            self._static_avoid_scale = 0.0
            self._static_avoid_last = 0.0
            self._overtake_active = False
            self._overtake_scale = 0.0
            self._overtake_last = 0.0
            self._overtake_use_route = False
            self._overtake_waiting = False
            self._overtake_ramp_use = 12.0
            self._overtake_speed_cap = 8.0
            self._base_target = None
            self._base_time = None
            self._goal_dist = None
            self._measure_s = None
            self._red_commit = False
            self._red_stopped_since = None
            self._sig_two_stage = False
            self._sig_zebra_done = False
            self._sig_line_done = False
            self._sig_line_s = None
            self._sig_light_id = ""
            self._sig_line_stopped_since = None
            self._sig_red_since = None
            self._sig_right_stop_since = None
            self._sig_forced_go = False
            self._sig_forced_until = 0.0
            self._gb_seen_red = False
            self._sig_latch_id = ""
            self._sig_latch_line = None
            self._sig_latch_light_s = None
            self._sig_latch_passed = False
            self._sig_log_last = 0.0
            self._hold_s = None
            self._hold_point = None
            self.longitudinal.reset()
            self.pursuit.reset()
            print(f"[新场景] {name} | 类别={self.kind.value} | "
                  f"限时={float(msg.scene_status.time_limit):.0f}s")
        self._last_used_time = used

    def _select_path(self, msg: SimCarMsg) -> Path:
        traj = getattr(msg, "trajectory", None) or []
        if len(traj) >= 2:
            candidate = Path(traj)
            if not candidate.is_empty:
                self._path_source = "trajectory"
                return candidate
        if self._static_path is not None and not self._static_path.is_empty:
            self._path_source = "route"
            return self._static_path
        if self._last_path is not None:
            return self._last_path
        return Path([(0.0, 0.0), (0.0, 0.0)])

    def _goal(self, msg: SimCarMsg):
        """返回 (自车到终点的有符号直线距离, 终点坐标)；负值表示已越过。

        不能用 msg.trajectory 的弧长：它是每帧从车头重新生成的局部轨迹，
        长度会随车前进而缩短，用它算终点距离会让车误以为一直快到终点，
        反复刹车，产生顿挫且走不完全程。
        """
        end_point = getattr(msg.scene_status, "end_point", None)
        if end_point is None:
            return None, None
        ex, ey = xy(end_point)
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        dx, dy = ex - x, ey - y
        dist = math.hypot(dx, dy)
        yaw = ego_yaw(msg)
        along = dx * math.cos(yaw) + dy * math.sin(yaw)
        if along < -0.5:
            dist = -dist
        return dist, (ex, ey)

    def _base_speed(self, msg: SimCarMsg, path: Path, ego_s: float, sim_now: float) -> float:
        cfg = self.cfg
        cruise = (
            cfg.INTERSECTION_SPEED
            if self.kind == SceneKind.INTERSECTION
            else cfg.CRUISE_SPEED
        )
        target = min(cruise, cfg.MAX_SPEED)

        limit = speed_limit_mps(msg)
        if limit is not None:
            capped = max(2.0, limit - cfg.SPEED_LIMIT_MARGIN)
            self._speed_cap = (
                capped if self._speed_cap is None else min(self._speed_cap, capped)
            )
        if self._speed_cap is not None:
            target = min(target, self._speed_cap)
        elif "限速" in self.scene_name:
            # 限速场景还没看到限速牌时先用保守起步速度，避免先加速到
            # 13m/s，等牌子进入传感器范围后再猛刹（日志里的 7.9→0.25）。
            target = min(target, cfg.LIMIT_SCENE_STARTUP)

        # 弯道限速优先用静态全局路线。平台下发的 trajectory 只是约 19m
        # 的局部段，直角弯可能正好在段外，等局部段切过去再减速就来不及
        # （实车日志里进弯 15.5m/s，直接压线）。
        curv_path = path
        s_curv = ego_s
        if (
            self._park_path is None
            and self._static_path is not None
            and not self._static_path.is_empty
        ):
            x0 = float(msg.pose_gnss.pos_x)
            y0 = float(msg.pose_gnss.pos_y)
            rs, rd, ridx = self._static_path.project(
                x0, y0, hint=self._route_hint
            )
            if abs(rd) < 8.0:
                self._route_hint = ridx
                curv_path = self._static_path
                s_curv = rs
        if curv_path.length > s_curv + 2.0:
            # 带制动距离的弯道限速：直道维持巡航，接近弯口再平滑减速
            target = curv_path.speed_limit_ahead(
                s_curv + 1.0,
                45.0,
                cfg.LATERAL_ACCEL,
                2.5,
                target,
            )

        # 前方有锥桶/水马/施工物挡路时提前减速，留出变道/绕行的横向时间。
        # 车辆变道题起步 10~24m 就是三个静态障碍，13m/s 变道会蹭到。
        blockers = (
            find_static_blockers(msg, cfg)
            if self.kind == SceneKind.DRIVE
            else []
        )
        if blockers:
            nearest_forward = blockers[0][1]
            nearest_side = blockers[0][2]
            target = min(target, cfg.STATIC_OBSTACLE_SPEED)
            if nearest_forward < 8.0 and abs(nearest_side) < 1.8:
                target = min(target, 4.0)

        # 对基础目标速度做加减速限幅：曲率/限速突变时不要逐帧跳变
        if self._base_target is None:
            self._base_target = target
            self._base_time = sim_now
        else:
            dt = (
                1.0 / 30.0
                if self._base_time is None
                else clamp(sim_now - self._base_time, 1.0 / 120.0, 0.2)
            )
            target = clamp(
                target,
                self._base_target - (4.0 * dt + 0.05),
                self._base_target + (2.5 * dt + 0.05),
            )
            self._base_target = target
            self._base_time = sim_now
        return max(0.0, target)

    def _goal_constraint(
        self, msg, _ego_s, speed, goal_dist, target, sim_now
    ):
        cfg = self.cfg
        if self.kind not in (SceneKind.STOP, SceneKind.PARK):
            return target, None
        if goal_dist is None:
            return target, None
        d_goal = goal_dist

        # 平行泊车：先沿车道开过车位、到后方倒车起点 S 再倒车入位。
        # 这一段不做到点/越界停车判定，只按到 S 的距离平滑减速。
        if (
            self.kind == SceneKind.PARK
            and self._park_overshoot
            and not self.reverse
            and self._park_reverse_start is not None
        ):
            x = float(msg.pose_gnss.pos_x)
            y = float(msg.pose_gnss.pos_y)
            sx, sy = self._park_reverse_start
            d_start = math.hypot(sx - x, sy - y)
            allow = math.sqrt(
                2.0 * cfg.PARK_OVERSHOOT_DECEL * max(d_start - 0.2, 0.0)
            )
            return min(target, cfg.PARK_OVERSHOOT_SPEED, allow), None

        # 平行泊车倒车阶段：接近车位中心就刹停。两段圆弧倒车末端跟踪
        # 会有 0.3~0.5m 误差，按 0.2m 判定会一直蠕行冲过车位。
        script_done = self._park_script is not None and self._park_script[3] == 2
        if self.kind == SceneKind.PARK and self._park_overshoot and self.reverse:
            # 脚本两段圆弧都执行完（航向回到车道方向）就停，不再看距离：
            # 前进过量或半径饱和时圆弧终点可能离中心 >0.55m，看距离会一直
            # 倒下去（合成里冲到 y=+31，顶到前车）。
            if script_done:
                if speed < 0.12:
                    x = float(msg.pose_gnss.pos_x)
                    y = float(msg.pose_gnss.pos_y)
                    self.hold_start = sim_now
                    self._hold_s = self._measure_s
                    self._hold_point = (x, y)
                    print(f"[到达] {self.scene_name} d={d_goal:.3f}m，保持")
                    return 0.0, "hold"
                return 0.0, None
        if self.hold_start is not None:
            return 0.0, "hold"
        if d_goal < -0.3:
            if not self._overshoot_warned:
                print(f"[警告] 已越过目标点 {(-d_goal):.2f}m，立即制动")
                self._overshoot_warned = True
            return 0.0, "arrived"

        if self.kind == SceneKind.PARK:
            # 泊车要提前平滑减速：旧版在 15m 处把 7m/s 直接砍到 1.2m/s
            target = min(
                target,
                max(
                    cfg.PARK_SPEED,
                    math.sqrt(
                        2.0 * cfg.PARK_APPROACH_DECEL * max(d_goal - 0.3, 0.0)
                    ),
                ),
            )

        # 接近终点：保持一个最低蠕行速度，避免目标速度掉到 0.1m/s 附近时
        # 油门不足以克服阻力而卡住（走不完全程），也避免油门/刹车反复切换。
        if d_goal > 0.2:
            approach = approach_speed(max(d_goal - 0.05, 0.0), cfg.GOAL_DECEL)
            if self.kind == SceneKind.PARK:
                # 车位中心前约 2.6m 开始线性蠕行；旧版一直保持 1.2m/s，
                # 到 0.2m 才刹，车会冲过车位中心 0.6m 再急停，停得不标准。
                approach = min(approach, max(0.35, 0.8 * (d_goal - 0.1)))
            elif d_goal < 3.0:
                approach = max(approach, 0.5)
            target = min(target, approach)
        else:
            target = 0.0

        # 只有进入 ±0.2m 合规区后再锁死；否则继续蠕行，避免停在 0.25m
        # 附近被误判为“到点”而扣位置分。
        arrive = (
            cfg.PARK_PARALLEL_ARRIVE
            if (self.kind == SceneKind.PARK and self._park_overshoot)
            else 0.2
        )
        aligned = True
        if (
            self.kind == SceneKind.PARK
            and self._park_overshoot
            and self._park_final_yaw is not None
        ):
            aligned = abs(
                wrap_angle(ego_yaw(msg) - self._park_final_yaw)
            ) < math.radians(4.0)
        # 平行泊车要等倒车脚本两段走完；其他泊车（垂直/异形）按距离到点即可。
        arrive_ok = (
            script_done
            if (self.kind == SceneKind.PARK and self._park_overshoot)
            else True
        )
        if d_goal < arrive and speed < 0.12 and arrive_ok:
            self.hold_start = sim_now
            self._hold_s = self._measure_s
            self._hold_point = (
                float(msg.pose_gnss.pos_x),
                float(msg.pose_gnss.pos_y),
            )
            print(f"[到达] {self.scene_name} d={d_goal:.3f}m，保持 {cfg.HOLD_SECONDS}s")
            return 0.0, "hold"
        return target, None

    # ---------------- 交通灯 ----------------
    def _signal_constraint(
        self, msg, path, measure_path, measure_s, ego_s, speed, target
    ):
        cfg = self.cfg
        # 只有路口元素受信号灯约束；普通直行/停止/跟随场景里的环境灯
        # 不应把车拦停（否则会出现走走停停、到不了终点）。
        if self.kind != SceneKind.INTERSECTION:
            self._last_signal = None
            return target, False
        movement = planned_movement(path, ego_s)
        # 无保护左转没有专用左转箭头，应按圆形绿灯（直行相位）通行，
        # 再自行让行对向车流。日志里 left_state 长期 RED、但直行绿灯
        # 时车仍停在线前，就是读错了相位。
        light_movement = movement
        if "无保护左转" in self.scene_name and movement == LEFT_TURN:
            light_movement = STRAIGHT
        elif "有行人右转" in self.scene_name:
            # 有行人右转题按右转相位读灯；否则路径前 20m 还是直行时
            # 会读到直行红灯，车停在斑马线前一直不走。
            light_movement = RIGHT_TURN
        ex_, ey_ = measure_path.point_at(measure_s)
        self._ego_road_id = _nearest_road_id(self.static, ex_, ey_)
        signal = find_signal(
            msg, self.static, measure_path, measure_s, cfg, light_movement
        )
        if signal is not None:
            same_light = (
                signal.light_id == self._sig_latch_id
                and self._sig_latch_light_s is not None
                and abs(signal.s_light - self._sig_latch_light_s) < 5.0
            )
            if not same_light:
                # 新灯/新路口：锁存第一次看到的入口停止线。否则车头进入
                # 路口后投影会选到远侧停止线，红灯时在路口中间再停一次。
                self._sig_latch_id = signal.light_id
                self._sig_latch_line = signal.s_stop_line
                self._sig_latch_light_s = signal.s_light
                self._sig_latch_passed = False
            elif self._sig_latch_line is not None:
                # 同一盏灯：始终使用锁存的入口线，避免线随投影漂移。
                signal.s_stop_line = self._sig_latch_line
                signal.distance_to_stop = self._sig_latch_line - measure_s
            if (
                not self._sig_latch_passed
                and self._sig_latch_line is not None
                and measure_s + self._half_length(msg) > self._sig_latch_line
            ):
                self._sig_latch_passed = True
            if self._sig_latch_passed:
                # 车头已越过入口停止线：绿灯驶入路口后必须清空路口，
                # 不能再按远侧线停车（规则：绿灯驶入路口妨碍交通扣 20*v）。
                self._last_signal = signal
                return target, False
        if signal is not None and not self._sig_two_stage:
            zebra_s = _first_zebra_s(
                self.static, measure_path, measure_s, signal.s_light
            )
            if zebra_s is not None:
                line_s = _first_stop_line_s(
                    self.static,
                    signal.road_id,
                    measure_path,
                    measure_s,
                    signal.s_light,
                    zebra_s,
                )
                if line_s is not None and 2.0 < line_s - zebra_s < 25.0:
                    self._sig_two_stage = True
                    self._sig_line_s = line_s
                    self._sig_light_id = signal.light_id
        self._last_signal = signal
        # 记录所有候选灯的 id/road/相位，便于确认是否选到横向道路的灯
        candidates = []
        for group in getattr(msg, "traffic_light_groups", []):
            for light in group.traffic_lights:
                lx, ly = float(light.position.x), float(light.position.y)
                ls, ld, _ = measure_path.project(lx, ly)
                ds = ls - measure_s
                if ds < -2.0 or ds > cfg.SIGNAL_LIGHT_HORIZON:
                    continue
                if abs(ld) > cfg.SIGNAL_LATERAL:
                    continue
                st_, _ = _state_for_movement(light, light_movement)
                candidates.append({
                    "id": str(getattr(light, "id", "")),
                    "road": str(getattr(light, "road_id", "")),
                    "state": st_.name,
                    "left": light.left_state.name,
                    "straight": light.straight_state.name,
                    "right": light.right_state.name,
                    "ds": round(ds, 1),
                    "side": round(ld, 1),
                })
        self._signal_candidates = candidates[:4]
        if signal is None:
            return target, False
        if self._sig_forced_go:
            # 无保护左转红灯超时后已放行，本场景不再被该灯拦住
            return target, False

        # 绿灯禁行：前方进口阻塞，第一个绿灯不能驶入路口，否则车会停在
        # 路口中间堵住横向交通（日志 100335 在 y=-15.35 连等多个红灯）。
        # 策略：第一个绿灯只低速蠕行到停止线前；见过一次红灯后，
        # 下一个绿灯再通过路口。
        green_block_hold = False
        if "禁行" in self.scene_name:
            if signal.state.name == "RED":
                self._gb_seen_red = True
            elif signal.state.name == "GREEN" and not self._gb_seen_red:
                green_block_hold = True

        must_stop, _reason = self._must_stop_at_signal(
            msg, measure_path, signal, speed
        )
        if green_block_hold:
            must_stop = True
            target = min(target, cfg.GREEN_BLOCK_CREEP_SPEED)
        # 规则按车头距停止线 0~3m 判定，停车点再退半个车长。
        # 若参考的是第一条斑马线，则再多留 ZEBRA_STOP_GAP 的提前距离。
        gap = cfg.STOP_LINE_MARGIN
        zebra_s = _first_zebra_s(
            self.static, measure_path, measure_s, signal.s_light
        )
        if zebra_s is not None and abs(zebra_s - signal.s_stop_line) < 0.6:
            gap = cfg.ZEBRA_STOP_GAP
        s_stop = signal.s_stop_line - gap - self._half_length(msg)
        d_stop = s_stop - measure_s

        # 无保护左转：圆形绿灯可能不在平台下发的相位里/选错灯。
        # 在停车点前停稳后持续红灯超过 UNPROTECTED_LEFT_WAIT，则按
        # 圆形绿灯放行，先让行对向车流再左转。
        # 注意判定用“距实际停车点的距离 d_stop”，不要用固定 1.5m
        # 阈值去卡车头距离：斑马线停车点本就在线后 3m，正好卡在边界
        # 上，日志里会出现停稳了却永远不放行。
        # “有行人右转”交给下面专用的让行逻辑，不能用通用超时放行，
        # 否则行人还在 12~16m 时就被这里提前放走。
        if signal.state.name == "RED" and "有行人右转" not in self.scene_name:
            if speed < 0.3 and d_stop < 1.5:
                now_t = float(msg.scene_status.used_time)
                if self._sig_red_since is None:
                    self._sig_red_since = now_t
                if "无保护左转" in self.scene_name:
                    wait_limit = cfg.UNPROTECTED_LEFT_WAIT
                    reason = "无保护左转圆形绿灯"
                else:
                    wait_limit = cfg.SIGNAL_STUCK_WAIT
                    reason = "红灯长时间不变"
                if now_t - self._sig_red_since >= wait_limit:
                    # 放行前再确认没有行人进入本车路径走廊
                    peds = find_pedestrians(msg, measure_path, measure_s, cfg)
                    if not peds or peds[0].ds > 12.0:
                        self._sig_forced_go = True
                        self._sig_forced_until = now_t + 6.0
                        self._sig_red_since = None
                        self._red_commit = False
                        self._sig_zebra_done = True
                        print(f"[信号灯] {reason}，低速谨慎放行")
                        return target, False
                    self._sig_red_since = now_t
            else:
                self._sig_red_since = None
        else:
            self._sig_red_since = None

        # 有行人右转：日志里该相位的 right_state 长期恒为 RED
        # （190550 连续 59s 都是 RED，倒计时 20→10 循环重置），
        # 等绿灯必然超时失败。按“红灯右转必须让行”处理：
        # 先在第一条斑马线前停车（满足 0~3m 停车判定），
        # 确认冲突区没有行人后立即低速通过；行人重新进入时
        # 后面的 _pedestrian_constraint 仍会把车拦住。
        if "有行人右转" in self.scene_name:
            now_t = float(msg.scene_status.used_time)
            ped_near = any(
                ped.ds < cfg.PEDESTRIAN_HORIZON
                and abs(ped.d) < cfg.PEDESTRIAN_LATERAL
                for ped in find_pedestrians(msg, measure_path, measure_s, cfg)
            )
            if speed < 0.3 and d_stop < 1.5:
                if self._sig_right_stop_since is None:
                    self._sig_right_stop_since = now_t
                if (now_t - self._sig_right_stop_since >= cfg.RIGHT_TURN_STOP_HOLD
                        and not ped_near):
                    self._sig_forced_go = True
                    self._sig_forced_until = now_t + 12.0
                    self._sig_zebra_done = True
                    self._red_commit = False
                    print("[信号灯] 有行人右转：停车让行完成，红灯右转")
                    return target, False
            else:
                self._sig_right_stop_since = None

        # 红灯停车承诺：红灯出现且距停车点 <20m 时，先把这一脚刹车
        # 完成。即使绿灯在到线前亮起，也停稳后再起步，保证有明确的
        # 停-走过程（日志里常在 11m 处变绿，车就直接过去了）。
        if signal.state.name == "RED" and 0.0 < d_stop < 20.0:
            self._red_commit = True
        if not must_stop and signal.state.name == "GREEN" and self._red_commit:
            d_line_now = signal.s_stop_line - measure_s
            now_t = float(msg.scene_status.used_time)
            if speed < 0.5 and d_stop < 1.0:
                if self._red_stopped_since is None:
                    self._red_stopped_since = now_t
                # 必须真正停稳一小段时间（0.8s）才放行，避免车速
                # 瞬间低于阈值就立刻加速，看起来像没停就闯过去。
                # 绿灯剩余时间不多时不再额外停 0.8s，避免只剩尾段才起步
                hold_need = 0.8 if signal.remaining > 4.0 else 0.0
                if now_t - self._red_stopped_since >= hold_need:
                    self._red_commit = False
                    self._red_stopped_since = None
                    self._sig_zebra_done = True
                    self._sig_line_stopped_since = None
                else:
                    must_stop = True
            elif d_line_now < 0.0:
                self._red_commit = False
                self._red_stopped_since = None
                self._sig_zebra_done = True
                self._sig_line_stopped_since = None
            else:
                self._red_stopped_since = None
                must_stop = True

        if not must_stop:
            return target, False

        d_line = signal.s_stop_line - measure_s
        log_now = float(msg.scene_status.used_time)
        if log_now - self._sig_log_last >= 1.0:
            self._sig_log_last = log_now
            print(
                f"[信号灯] 停车 {signal.state.name} 车头距线={d_line:+.2f}m "
                f"速度={speed:.2f}m/s 剩余={signal.remaining:.1f}s "
                f"停车点距={d_stop:.2f}m 停线s={signal.s_stop_line:.1f} "
                f"灯s={signal.s_light:.1f} 自车s={measure_s:.1f} 两段={self._sig_two_stage}"
            )
        if d_stop < -0.3:
            # 已越过理想停车点但车头还没过线：继续制动，别放开油门冲红灯
            if d_line > 0.0:
                return 0.0, True
            return target, False
        if d_stop <= 0.8:
            return 0.0, True

        # 如果当前速度已经高于“以 DECEL 减速到停车点”的可达速度，
        # 直接制动；否则按运动学曲线限速。否则会先松油门再刹车，
        # 执行器延迟导致冲过停止线。
        required = speed * speed / (2.0 * max(d_stop, 0.1))
        if required > cfg.DECEL:
            return 0.0, True
        # 末段速度曲线：sqrt(2ad) 与线性 k*d 相切处切换，全程连续。
        # 旧版在 d<3m 处硬切到 max(1.0, 0.8d)，目标速度瞬间掉 1.8m/s，
        # 纵向前馈会把刹车从 0.36 顶到 0.67 再松开，就是停车前的“顿”。
        target = min(
            target,
            approach_speed(max(d_stop - 0.05, 0.0), cfg.DECEL),
            1.2 * max(d_stop, 0.0) + 0.35,
        )
        return max(0.0, target), True

    def _second_stop_constraint(
        self, msg, _measure_path, measure_s, speed, target
    ) -> tuple[float, bool]:
        """两段停车第二段：斑马线停车并绿灯起步后，在真正停止线前 0~3m 再停一次。"""
        if self._sig_forced_go:
            return target, False
        if not (
            self._sig_two_stage
            and self._sig_zebra_done
            and not self._sig_line_done
            and self._sig_line_s is not None
        ):
            return target, False
        s_stop = self._sig_line_s - self.cfg.STOP_LINE_MARGIN - self._half_length(msg)
        d_stop = s_stop - measure_s
        if d_stop < -0.5:
            self._sig_line_done = True
            return target, False
        now_t = float(msg.scene_status.used_time)
        if d_stop <= 0.8 or (speed < 0.25 and d_stop < 1.0):
            if speed < 0.25 and d_stop < 1.0:
                if self._sig_line_stopped_since is None:
                    self._sig_line_stopped_since = now_t
                if now_t - self._sig_line_stopped_since >= 0.6:
                    self._sig_line_done = True
                    # 停稳后若仍是红灯，在停止线前继续等待；绿灯则放行
                    light_state = self._signal_state_by_id(msg, self._sig_light_id)
                    if light_state == "RED":
                        return 0.0, True
                    return target, False
            return 0.0, True
        self._sig_line_stopped_since = None
        return min(
            target, approach_speed(max(d_stop - 0.05, 0.0), self.cfg.DECEL)
        ), True

    @staticmethod
    def _signal_state_by_id(msg, light_id: str) -> str | None:
        for group in getattr(msg, "traffic_light_groups", []):
            for light in group.traffic_lights:
                if str(getattr(light, "id", "")) == light_id:
                    return light.straight_state.name
        return None

    def _must_stop_at_signal(self, msg, measure_path, signal: SignalDecision, speed):
        cfg = self.cfg
        state = signal.state
        if state.name == "RED":
            return True, "red"
        if state.name == "YELLOW":
            brake_dist = speed * speed / (2 * cfg.DECEL) + cfg.YELLOW_EXTRA_DIST
            return signal.distance_to_stop > brake_dist, "yellow"
        # 只有“绿灯禁行”题才检查出口堵塞；十字/丁字/左转/右转题
        # 绿灯应正常通行（日志里 t=6 绿灯却停在停止线前）。
        if self.kind == SceneKind.INTERSECTION and "禁行" in self.scene_name:
            if downstream_blocked(
                msg, measure_path, signal.s_stop_line + 1.0, cfg,
                ego_id=int(getattr(msg.main_vehicle, "id", -1)),
            ):
                return True, "green_blocked"
        return False, ""

    # ---------------- 行人/路口 ----------------
    def _pedestrian_constraint(self, msg, path, ego_s, target):
        if self.kind != SceneKind.INTERSECTION:
            return target, False
        peds = find_pedestrians(msg, path, ego_s, self.cfg)
        if not peds:
            return target, False
        nearest = peds[0]
        if nearest.ds > self.cfg.PEDESTRIAN_HORIZON:
            return target, False
        d = max(nearest.ds - 4.0, 0.0)
        target = min(target, approach_speed(d, self.cfg.DECEL))
        if nearest.ds < 5.0:
            return 0.0, True
        return max(0.0, target), True

    def _intersection_yield(self, msg, path, measure_s, ego_s, target):
        if self.kind != SceneKind.INTERSECTION:
            return target, False
        movement = planned_movement(path, ego_s)
        signal = self._last_signal
        if signal is not None and signal.state.name == "GREEN" and movement != LEFT_TURN:
            return target, False
        cross = cross_traffic_ahead(msg, path, ego_s, self.cfg)
        if not cross:
            return target, False
        nearest = cross[0]
        if nearest.ds > self.cfg.INTERSECTION_HORIZON:
            return target, False
        if signal is not None:
            s_stop = (
                signal.s_stop_line - self.cfg.STOP_LINE_MARGIN - self._half_length(msg)
            )
            d_stop = s_stop - measure_s
            if d_stop > 0.3:
                return min(target, approach_speed(d_stop - 0.05, self.cfg.DECEL)), True
            return 0.0, True
        return min(target, max(0.0, nearest.ds - 6.0)), True

    # ---------------- 跟车/超车 ----------------
    def _follow_constraint(
        self, msg, path, ego_s, speed, target, goal_remaining=None,
        ignore_static=False, sim_now=None,
    ):
        cfg = self.cfg
        # 跟车/超车用车道方向判断同车道，避免车头偏摆时丢前车
        leads = find_leads(
            msg, path, ego_s, cfg, ref_yaw=self._route_ref_yaw(msg)
        )
        if ignore_static:
            # 泊车场景里前方静止车辆是停放车辆（也可能是车位旁的占位车），
            # 不是跟车目标；日志 205033 在异形泊车里被它拦停在 6.6m 外。
            # 但保留一道硬保护：中心距 <5.6m 且横向 <1.5m（即将贴到车身）
            # 时仍然刹停，避免平台轨迹真的穿车时撞上去。
            close_static = [
                lead for lead in leads
                if lead.speed <= 0.5 and lead.gap < 5.6 and abs(lead.d) < 1.5
            ]
            leads = [lead for lead in leads if lead.speed > 0.5]
            if close_static and not leads:
                return 0.0, True
        if not leads:
            self._gap_f = None
            self._lead_speed_f = None
            self._gap_raw = None
            self._gap_raw_t = None
            return target, False
        lead = leads[0]

        # 间距/前车速度低通。前车速度不能直接信 vel_x/vel_y：
        # - 日志 143735 前车速度偶发 168m/s（133803 出现 4667m/s），
        #   会把跟车目标瞬间带飞；
        # - 日志 095021/133803/140346/135238 进入平行泊车段后，前车
        #   实际静止却报 4~5m/s，控制器以为前车在走，只刹到中心间距
        #   4.80~4.95m，低于规则 5m 下限。
        # 用“自车速度 + 间距变化率”估计前车沿视线速度，并与报告值取小。
        raw_gap = float(lead.gap)
        reported = clamp(float(lead.speed), 0.0, cfg.MAX_SPEED + 2.0)
        lead_speed_est: float | None = None
        if sim_now is not None and self._gap_raw is not None and self._gap_raw_t is not None:
            dt = sim_now - self._gap_raw_t
            if 1e-3 < dt < 1.0:
                lead_speed_est = clamp(
                    speed + (raw_gap - self._gap_raw) / dt,
                    0.0,
                    cfg.MAX_SPEED + 2.0,
                )
        self._gap_raw = raw_gap
        self._gap_raw_t = sim_now
        meas_speed = (
            reported if lead_speed_est is None
            else min(reported, lead_speed_est + 1.0)
        )

        if self._gap_f is None:
            self._gap_f = raw_gap
            self._lead_speed_f = meas_speed
        else:
            self._gap_f += 0.25 * (raw_gap - self._gap_f)
            self._lead_speed_f += 0.25 * (meas_speed - (self._lead_speed_f or 0.0))

        def limit_speed(v_cmd: float, floor: float) -> float:
            """按剩余间距限制速度，保证能在 floor 之前停住。

            用原始间距（不是低通值）做预测制动，滞后期不会把车带进
            5m 以内；前车速度用间距变化估计，静止前车不会再被“追”。
            """
            est = self._lead_speed_f if lead_speed_est is None else lead_speed_est
            return min(
                v_cmd,
                max(0.0, est) + approach_speed(raw_gap - floor, cfg.DECEL),
            )

        # 左侧车道被占、暂时不超车时，按普通跟车保持 6m，避免贴着前车；
        # 一旦进入超车（路径已左偏 3.8m），前车不再落在本车道，跟车自然解除。
        if self.kind == SceneKind.OVERTAKE and not self._overtake_active:
            if self._overtake_waiting:
                # 左道有空隙但离前车太近：比前车慢 1.5m/s，主动拉开距离
                v_open = max(0.0, (self._lead_speed_f or 0.0) - 1.5)
                return min(target, v_open), True
            gap_target = cfg.FOLLOW_GAP
            gap_err = self._gap_f - gap_target
            rel_speed = (self._lead_speed_f or 0.0) - speed
            v_cmd = (self._lead_speed_f or 0.0) + 0.35 * gap_err + 0.5 * rel_speed
            v_cmd = clamp(v_cmd, 0.0, target)
            if self._gap_f < gap_target - 0.2 and (self._lead_speed_f or 0.0) < 0.5:
                return 0.0, True
            return v_cmd, (self._lead_speed_f or 0.0) < 0.3

        # 超车进行中：本车道的前车是要超越的对象，不能再按跟车把它
        # 当成障碍（否则最近 5m 的前车会把目标压到 2m/s，车根本动不了）。
        # 只对左前方更近的车做硬制动，避免变道后追尾左道车辆。
        if self.kind == SceneKind.OVERTAKE and self._overtake_active:
            # 用静态路线判断“是否在超车目标车道前方”：被超越的前车在
            # 右侧（相对目标车道偏 -3.3m），会被忽略；左道前方车辆
            # 相对目标车道约 0m，会触发制动，避免变道后追尾左道车辆。
            route = self._static_path
            if route is not None and not route.is_empty:
                x0 = float(msg.pose_gnss.pos_x)
                y0 = float(msg.pose_gnss.pos_y)
                rs_ego, ego_rd, ridx = route.project(
                    x0, y0, hint=self._route_hint
                )
                self._route_hint = ridx
                # 参考横向 = max(目标偏移, 实际横向)。起步时目标偏移
                # 让开右车道前车；回正过程中用实际横向，避免偏移淡出后
                # 把仍在左道的车身当成已回到右道而撞上左道前车。
                ref_off = max(
                    ego_rd, self.cfg.OVERTAKE_OFFSET * self._overtake_scale
                )
                for ob in msg.obstacles:
                    if not is_vehicle(ob):
                        continue
                    os_, od_, _ = route.project(
                        float(ob.pos_x), float(ob.pos_y)
                    )
                    ds = os_ - rs_ego
                    rel = od_ - ref_off
                    if 0.0 < ds < 7.0 and abs(rel) < 2.0:
                        # 已经在回正：允许低速蠕行把车拉回右车道，
                        # 否则会停在左道车前不动（“夹缝”过不去）。
                        if self._overtake_scale < 0.99:
                            return min(target, 1.0), True
                        return 0.0, True
            return target, False

        if self.kind == SceneKind.FOLLOW:
            emergency = "紧急" in self.scene_name
            # 最后几米以通过终点为准，但“紧急停止”除外：该题目标就是
            # 停在前车中心点 5m 处，不能因为接近终点就放开前车约束。
            # 其他跟随场景在前车已进入 5.3m 时必须停车，避免像日志里
            # 那样 goal=-0.57 时还以 2m/s 目标去撞 4.39m 外的前车。
            if (
                not emergency
                and goal_remaining is not None
                and goal_remaining < 3.0
            ):
                if raw_gap < cfg.EMERGENCY_GAP + 0.3:
                    return 0.0, True
                return limit_speed(min(target, 2.0), cfg.FOLLOW_MIN_GAP), False

            gap_target = cfg.EMERGENCY_GAP if emergency else cfg.FOLLOW_SCENE_GAP
            gap_err = self._gap_f - gap_target
            rel_speed = (self._lead_speed_f or 0.0) - speed
            # 规则：跟车过程间距不得 <5m。滤波后的间距有滞后，用实测
            # 间距一起判断，低于 6m 直接制动（紧急停止题除外，它要
            # 精确停在 5m）。
            if not emergency and min(self._gap_f, raw_gap) < cfg.FOLLOW_MIN_GAP:
                return 0.0, True
            # 间距 P + 相对速度阻尼：接近时提前收油，不会冲过头再刹。
            # 不再为了“尽快追到 5m”而允许超过巡航速度：日志 135927
            # 追赶时实际冲到 16.85m/s（60.7km/h）被判超速。
            v_cmd = (self._lead_speed_f or 0.0) + 0.35 * gap_err + 0.5 * rel_speed
            # 前车停住且还有明显间距时，给一个最低蠕行速度，避免目标
            # 速度掉到 0.1m/s 附近卡住（尤其是紧急停止的最后几米）
            if (self._lead_speed_f or 0.0) < 0.5 and gap_err > 0.2 and speed < 0.5:
                v_cmd = max(v_cmd, 0.4)
            v_cmd = clamp(v_cmd, 0.0, target)
            if self._gap_f < gap_target - 0.15 and (self._lead_speed_f or 0.0) < 0.4:
                return 0.0, True
            floor = cfg.EMERGENCY_GAP - 0.05 if emergency else cfg.FOLLOW_MIN_GAP
            return limit_speed(v_cmd, floor), (self._lead_speed_f or 0.0) < 0.3

        # “车辆停止”场景可能在停止线后放一辆静止对手车。前车在终点之后时，
        # 不能按跟车距离把它当成本车道的排队车，否则会停在离终点 2m 处不动。
        # 这种情况只保留“真的贴上”才制动的最小安全距离。
        if (
            self.kind in (SceneKind.STOP, SceneKind.PARK)
            and goal_remaining is not None
            and goal_remaining > 0.0
            and lead.ds > goal_remaining + 1.0
        ):
            if self._gap_f < cfg.SAFETY_GAP * 0.7:
                return 0.0, True
            return target, False

        # 停止/驻车场景前方有车时按 6m 跟车，避免坡道上贴车或
        # 前车减速时距离压到 4.6m 的硬安全线。
        if self.kind in (SceneKind.STOP, SceneKind.PARK):
            gap_target = cfg.FOLLOW_GAP
            gap_err = self._gap_f - gap_target
            rel_speed = (self._lead_speed_f or 0.0) - speed
            v_cmd = (self._lead_speed_f or 0.0) + 0.35 * gap_err + 0.5 * rel_speed
            v_cmd = clamp(v_cmd, 0.0, target)
            # 泊车段不走完整跟车，但还没到车位附近时仍要保 5m 间隔：
            # 日志 095021/133803/140346/135238 里，连续场景二从跟随
            # 切到平行泊车时，前车静止却报 4~5m/s，旧逻辑一帧冲过头
            # 停在中心间距 4.80~4.95m。离车位近了（<=8m）就不再加这道
            # 限制，否则会被车位两侧的停放车拦在库口。
            guard_follow = (
                self.kind == SceneKind.STOP
                or goal_remaining is None
                or goal_remaining > 8.0
            )
            if guard_follow:
                if raw_gap < cfg.FOLLOW_MIN_GAP:
                    return 0.0, True
                v_cmd = limit_speed(v_cmd, cfg.FOLLOW_MIN_GAP)
            if self._gap_f < gap_target - 0.2 and (self._lead_speed_f or 0.0) < 0.5:
                return 0.0, True
            if self._gap_f < cfg.SAFETY_GAP * 1.3:
                return 0.0, True
            return v_cmd, (self._lead_speed_f or 0.0) < 0.3

        if raw_gap < cfg.SAFETY_GAP:
            return 0.0, True

        # 非跟车场景只做“按可用减速度能在剩余间距内停住”的防撞限速，
        # 不再维持固定 8m 跟车间距，避免被前方静止车提前拖停。
        lead_speed = self._lead_speed_f or 0.0
        cap = lead_speed + approach_speed(
            max(raw_gap - cfg.SAFETY_GAP, 0.0), cfg.DECEL
        )
        target = min(target, cap)
        return max(0.0, target), (
            lead_speed < 0.3 and raw_gap < cfg.SAFETY_GAP + 2.5
        )

    def _overtake_path(self, msg, path, ego_s, x, y, sim_now):
        """锁存式左侧超车。

        旧版在 15m 内才触发，13m/s 时只剩 1s 做 3.3m 横移，来不及，
        而且路径每帧围绕前车重算，过去后转向在 ±1 之间摆动、蹭到前车。
        现在：
        - 30m 外就判定是否可以超车；
        - 左侧车道有车（含后方来车）就不超；
        - 锁定 +3.8m 左偏，固定 8m 过渡；
        - 超车全程限速 8m/s；
        - 前车完全过去（后方 6m）后 1s 内平滑回正。
        """
        cfg = self.cfg
        ego_speed = abs(float(msg.main_vehicle.speed))
        self._overtake_waiting = False
        leads = find_leads(msg, path, ego_s, cfg)
        lead = leads[0] if leads else None

        # 用“道路方向”而不是自车当前航向做前后/左右判断。
        # 超车过程中车头会明显左转，若用自车航向，前车会被算到侧后方
        # （日志里 side 从 -2 变成 -12），从而提前结束超车限速。
        ref_yaw = path.heading_at(ego_s) if not path.is_empty else ego_yaw(msg)
        cos_y, sin_y = math.cos(ref_yaw), math.sin(ref_yaw)
        nearby = False
        route_ref = self._static_path
        if route_ref is not None and not route_ref.is_empty:
            # 用静态路线判断是否还在被超车的“原车道前车”周围：
            # 原车道横向 |rd|<1.8；左道车辆 rd≈3.5 不算，避免超完
            # 前车后被左道前方那辆车一直锁在左道。
            rs0, _, ridx0 = route_ref.project(x, y, hint=self._route_hint)
            self._route_hint = ridx0
            for ob in msg.obstacles:
                if not is_vehicle(ob):
                    continue
                os_, od_, _ = route_ref.project(
                    float(ob.pos_x), float(ob.pos_y)
                )
                ds = os_ - rs0
                if -2.0 <= ds <= 40.0 and abs(od_) < 1.8:
                    nearby = True
                    break
        else:
            for ob in msg.obstacles:
                if not is_vehicle(ob):
                    continue
                dx = float(ob.pos_x) - x
                dy = float(ob.pos_y) - y
                forward = dx * cos_y + dy * sin_y
                side = -dx * sin_y + dy * cos_y
                if -6.0 <= forward <= 40.0 and abs(side) < 2.5:
                    nearby = True
                    break

        if not self._overtake_active:
            if lead is None:
                return path, ego_s, 0.0, False
            if lead.ds > cfg.OVERTAKE_TRIGGER or lead.gap < 4.0:
                return path, ego_s, 0.0, False
            # 用巡航速度判断前车是否慢，而不是已经跟车后的 target；
            # 否则 target 被压到前车速度，条件永远不成立（复杂路况不动）。
            if lead.speed > cfg.CRUISE_SPEED - 1.0:
                return path, ego_s, 0.0, False

            # 左侧车道必须整段空出来（含后方来车，避免别车）
            occupied = False
            for ob in msg.obstacles:
                if not is_vehicle(ob):
                    continue
                dx = float(ob.pos_x) - x
                dy = float(ob.pos_y) - y
                forward = dx * cos_y + dy * sin_y
                side = -dx * sin_y + dy * cos_y
                if 1.2 < side < 5.5:
                    if 0.0 <= forward <= 32.0:
                        occupied = True
                        break
                    if -12.0 <= forward < 0.0:
                        # 后方左道车只有比自车快、可能追上时才算危险；
                        # 比自车慢的车会自然落到后面，不应阻止并线。
                        ob_speed = math.hypot(
                            float(ob.vel_x), float(ob.vel_y)
                        )
                        if ob_speed > ego_speed + 1.0:
                            occupied = True
                            break
            if occupied:
                return path, ego_s, 0.0, False

            # 左道有空隙但离前车太近：先减速拉开距离，等 gap>=12m
            # 再做横向动作，避免贴着前车变道。
            if (
                lead.gap < 12.0
                and lead.speed > 0.5
                and ego_speed > lead.speed + 1.5
            ):
                # 自车明显在追近前车：先减速拉开，等 gap>=12m 再变道
                self._overtake_waiting = True
                return path, ego_s, 0.0, False
            # 前车停住时不等待（间距不会自己变大），按夹缝超车处理

            route = self._static_path
            if route is None or route.is_empty:
                return path, ego_s, 0.0, False
            rs, rd, ridx = route.project(x, y, hint=self._route_hint)
            if abs(rd) >= 8.0:
                return path, ego_s, 0.0, False
            self._route_hint = ridx
            tight = lead.gap < 10.0 and lead.speed < 0.5
            self._overtake_ramp_use = 4.0 if tight else cfg.OVERTAKE_RAMP
            self._overtake_speed_cap = 4.0 if tight else cfg.OVERTAKE_SPEED
            self._overtake_active = True
            self._overtake_scale = 1.0
            self._overtake_last = sim_now
            self._overtake_use_route = True
            # 触发时锁死世界坐标下的偏移区段，保持到很远的区段末端，
            # 回正靠 scale 淡出，而不是靠路径提前收敛。
            # ramp 从当前 s 开始，保证车头处偏移为 0，不会一触发就猛打方向
            self._overtake_route_start = rs + self._overtake_ramp_use
            self._overtake_route_end = min(route.length, rs + 130.0)
            print(f"[超车] 前车 #{getattr(lead.obstacle, 'id', '?')} "
                  f"gap={lead.gap:.1f}m speed={lead.speed:.1f}")

        if self._overtake_active:
            if nearby:
                self._overtake_scale = 1.0
            else:
                dt = clamp(sim_now - self._overtake_last, 1.0 / 120.0, 0.2)
                fast_return = False
                route_r = self._static_path
                if route_r is not None and not route_r.is_empty:
                    rs_e, rd_e, _ = route_r.project(x, y, hint=self._route_hint)
                    for ob2 in msg.obstacles:
                        if not is_vehicle(ob2):
                            continue
                        os2, od2, _ = route_r.project(
                            float(ob2.pos_x), float(ob2.pos_y)
                        )
                        ds2 = os2 - rs_e
                        if 0.0 < ds2 < 12.0 and abs(od2 - rd_e) < 2.0:
                            fast_return = True
                            break
                fade_time = 0.6 if fast_return else 2.0
                self._overtake_scale = max(
                    0.0, self._overtake_scale - dt / fade_time
                )
                if self._overtake_scale <= 0.01:
                    self._overtake_scale = 0.0
                    # 回正期间继续保持 8m/s 限速，直到横向误差 <0.6m；
                    # 否则一回到路径就加速，会冲过车道中心蹭到另一侧路边。
                    rd = 99.0
                    if self._static_path is not None:
                        _, rd, _ = self._static_path.project(x, y)
                    if abs(rd) > 0.6:
                        self._overtake_last = sim_now
                        ego_s, ego_d, _ = path.project(x, y)
                        return path, ego_s, ego_d, True
                    self._overtake_active = False
                    ego_s, ego_d, _ = path.project(x, y)
                    return path, ego_s, ego_d, False
            self._overtake_last = sim_now

        offset = cfg.OVERTAKE_OFFSET * self._overtake_scale
        ramp = self._overtake_ramp_use
        if self._overtake_use_route and self._static_path is not None:
            base = self._static_path
            start = self._overtake_route_start
            end = self._overtake_route_end
            if end - start < 2.0:
                ego_s, ego_d, _ = path.project(x, y)
                return path, ego_s, ego_d, self._overtake_active
            new_path = base.offset_path(start, end, offset, ramp=ramp)
            new_s, new_d, idx = new_path.project(x, y)
            self._hint = idx
            return new_path, new_s, new_d, self._overtake_active
        # 没有静态路线时退回局部轨迹偏移（仍用固定 ramp）
        start = ego_s + ramp
        end = path.length
        if end - start < 2.0:
            ego_s, ego_d, _ = path.project(x, y)
            return path, ego_s, ego_d, self._overtake_active
        new_path = path.offset_path(start, end, offset, ramp=ramp)
        new_s, new_d, idx = new_path.project(x, y)
        self._hint = idx
        return new_path, new_s, new_d, self._overtake_active

    # ---------------- 泊车/转向灯 ----------------
    @staticmethod
    def _append_straight(pts: list[tuple[float, float]],
                         a: tuple[float, float],
                         b: tuple[float, float],
                         step: float = 0.5) -> None:
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        if dist < 1e-6:
            return
        n = max(1, int(math.ceil(dist / step)))
        for i in range(1, n + 1):
            t = i / n
            pts.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))

    def _parking_path(self, msg, goal_point):
        """生成垂直车位进场路径：车道直行 → 90° 圆弧 → 车位轴向直线。

        几何：车位中心 C、车位口 P=C+u*half_depth、车道位于 C 的 u 侧
        （u 为车位轴向、指向自车）。车道中心到车位口的横向距离即转弯
        半径 R = h - half_depth，弧起点 A = P + u*R - v*R（v 为车道行驶
        方向）。这样车正好从车道切入车位口，最后一段沿车位轴向进中心，
        停车时车身与车位对齐，也不会为了对准中心斜着横穿车道。
        """
        cfg = self.cfg
        if goal_point is None:
            return None
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        cx, cy = goal_point
        dist = math.hypot(cx - x, cy - y)
        if dist > cfg.PARK_LATCH_DIST:
            return None
        yaw = ego_yaw(msg)
        fwd_x, fwd_y = math.cos(yaw), math.sin(yaw)

        half_depth = 0.5 * cfg.PARK_DEPTH
        slot = None
        best = float("inf")
        for ob in getattr(msg, "obstacles", []):
            if ob.type != ObstacleType.PARKING_SLOT:
                continue
            d = math.hypot(float(ob.pos_x) - cx, float(ob.pos_y) - cy)
            if d < 3.0 and d < best:
                best = d
                slot = ob
        if slot is not None:
            half_depth = clamp(
                0.5 * float(getattr(slot, "length", cfg.PARK_DEPTH) or cfg.PARK_DEPTH),
                2.0, 3.5,
            )

        # 车位排方向用“两侧停放车辆中心的连线”做主成分拟合。
        # 日志 194138 里车位 ori_z 给出的轴向比实际排方向差 10°，
        # 车虽然停进中心但车头是歪的；停放车辆的中心连线才是标线方向。
        row_pts: list[tuple[float, float]] = []
        for ob in getattr(msg, "obstacles", []):
            if ob.type not in VEHICLE_TYPES:
                continue
            if math.hypot(float(ob.vel_x), float(ob.vel_y)) > 0.5:
                continue
            rx = float(ob.pos_x) - cx
            ry = float(ob.pos_y) - cy
            if math.hypot(rx, ry) <= 9.0:
                row_pts.append((rx, ry))

        if len(row_pts) >= 2:
            n = float(len(row_pts))
            mx = sum(p[0] for p in row_pts) / n
            my = sum(p[1] for p in row_pts) / n
            sxx = sum((p[0] - mx) ** 2 for p in row_pts)
            syy = sum((p[1] - my) ** 2 for p in row_pts)
            sxy = sum((p[0] - mx) * (p[1] - my) for p in row_pts)
            ang = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
            vx, vy = math.cos(ang), math.sin(ang)      # 车位排 / 车道方向
            if vx * fwd_x + vy * fwd_y < 0.0:
                vx, vy = -vx, -vy
            ux, uy = -vy, vx                           # 车位轴向（进场方向）
            if (x - cx) * ux + (y - cy) * uy < 0.0:
                ux, uy = -ux, -uy
        else:
            # 没有两侧车辆参考时，用车道的垂直方向
            ux, uy = -math.sin(yaw), math.cos(yaw)
            if (x - cx) * ux + (y - cy) * uy < 0.0:
                ux, uy = -ux, -uy
            v1x, v1y = -uy, ux
            v2x, v2y = uy, -ux
            if v1x * fwd_x + v1y * fwd_y >= v2x * fwd_x + v2y * fwd_y:
                vx, vy = v1x, v1y
            else:
                vx, vy = v2x, v2y

        # 目标中心改到两侧停放车辆的同一深度。日志里车位标线中心
        # (-7.8) 比两侧车辆中心 (-8.37) 浅 0.57m，停在标线中心会明显
        # 比旁边车“浅一截”，也浪费了 0.57m 转弯半径。
        if row_pts:
            depths = sorted(rx * ux + ry * uy for rx, ry in row_pts)[:2]
            off = sum(depths) / len(depths)
            if abs(off) < 1.2:
                cx += ux * off
                cy += uy * off

        h = (x - cx) * ux + (y - cy) * uy               # 自车到车位的横向距离
        if h < 1.0:
            return None

        # 单圆弧半径受最小转弯半径限制：半径小于车辆满舵能力时，
        # 车会一直打满舵仍跟不上圆弧，进车位口时车头是斜的（日志 5°）。
        R = max(h - half_depth, cfg.PARK_MIN_RADIUS)
        if not (3.0 <= R <= 14.0):
            # 几何还不够：在车道里再走一段再锁存，别急着用兜底曲线
            if dist > 10.0:
                return None
            return self._park_bezier(msg, goal_point, (ux, uy))
        # 弧起点 A：在车道中心、车位口后方 R 处
        px, py = cx + ux * half_depth, cy + uy * half_depth
        ax, ay = px + ux * R - vx * R, py + uy * R - vy * R
        if (ax - x) * vx + (ay - y) * vy < -1.5:
            # 已经开过弧起点：退回三次贝塞尔平滑收尾
            if dist > 10.0:
                return None
            return self._park_bezier(msg, goal_point, (ux, uy))

        pts: list[tuple[float, float]] = [(x, y)]
        self._append_straight(pts, (x, y), (ax, ay), 0.7)
        # 圆弧：圆心在车道侧，半径 R，从 A 转到车位口 P
        ox = ax - ux * R
        oy = ay - uy * R
        a0 = math.atan2(ay - oy, ax - ox)
        cross = vx * (-uy) - vy * (-ux)                 # v × e，e=-u
        sweep = -math.pi / 2 if cross < 0 else math.pi / 2
        n = max(8, int(abs(sweep) * R / 0.4))
        for i in range(1, n + 1):
            ang = a0 + sweep * i / n
            pts.append((ox + R * math.cos(ang), oy + R * math.sin(ang)))
        # 终点后再沿车位轴延伸 1.5m：车在车位中心附近仍能看见“正前方”
        # 的路径点，纯追踪不会因为路径到头而失去航向约束，停得更正。
        self._append_straight(pts, pts[-1], (cx - ux * 1.5, cy - uy * 1.5), 0.4)
        path = Path(dedupe_points(pts, 0.05))
        if path.is_empty:
            return None
        print(
            f"[泊车] 锁存进场路径 R={R:.2f}m 车位深度={2*half_depth:.1f}m "
            f"横向距离={h:.2f}m 路径长={path.length:.1f}m "
            f"目标中心=({cx:.2f},{cy:.2f}) 参考车辆={len(row_pts)} "
            f"进场航向={math.degrees(math.atan2(-uy, -ux)):.0f}°"
        )
        print(f"[泊车] 车道参考：{self._lane_debug(x, y)}")
        self._park_target = (cx, cy)
        return path

    @staticmethod
    def _point_segment(
        px: float, py: float, ax: float, ay: float, bx: float, by: float
    ) -> tuple[float, float, float]:
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        if l2 < 1e-9:
            return math.hypot(px - ax, py - ay), ax, ay
        t = clamp(((px - ax) * vx + (py - ay) * vy) / l2, 0.0, 1.0)
        qx, qy = ax + vx * t, ay + vy * t
        return math.hypot(px - qx, py - qy), qx, qy

    def _middle_line_debug(self, x: float, y: float) -> str:
        """自车中心到最近中线（MIDDLE_LINE，即双黄线）的距离。"""
        best_d = float("inf")
        best_p = (0.0, 0.0)
        found = False
        for road in getattr(self.static, "roads", []) or []:
            for lane in getattr(road, "lanes", []) or []:
                for border in (
                    getattr(lane, "left_border", None),
                    getattr(lane, "right_border", None),
                ):
                    if border is None or getattr(border, "type", None) != LineType.MIDDLE_LINE:
                        continue
                    found = True
                    pts = [xy(p) for p in getattr(border, "path_points", []) or []]
                    for i in range(len(pts) - 1):
                        d, qx, qy = self._point_segment(
                            x, y, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]
                        )
                        if d < best_d:
                            best_d = d
                            best_p = (qx, qy)
        if not found:
            return "无中线"
        return f"距中线={best_d:.2f} 最近点=({best_p[0]:.1f},{best_p[1]:.1f})"

    def _route_ref_yaw(self, msg) -> float:
        """车道参考航向：静态路线在自车处的切线方向。

        环岛出口、变道时自车航向会偏离车道 10~20°，跟车/超车的前后
        左右判断必须用车道方向，否则正前方前车会被算到侧向。
        """
        route = self._static_path
        if route is None or route.is_empty:
            return ego_yaw(msg)
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        rs, _, idx = route.project(x, y, hint=self._route_hint)
        self._route_hint = idx
        return route.smooth_heading(min(route.length, rs + 2.0))

    def _route_debug(self, x: float, y: float) -> str:
        """打印自车相对静态路线的横向偏移，用于判断车道中心在哪。"""
        route = self._static_path
        if route is None or route.is_empty:
            return "无路线"
        s, d, _ = route.project(x, y)
        px, py = route.point_at(s)
        return f"d={d:.2f} 最近点=({px:.1f},{py:.1f})"

    def _lane_debug(self, x: float, y: float) -> str:
        """打印距自车最近车道的边界类型，用于核对双黄线位置。"""
        best = None
        best_d = float("inf")
        for road in getattr(self.static, "roads", []) or []:
            for lane in getattr(road, "lanes", []) or []:
                for point in getattr(lane, "path_point", []) or []:
                    px, py = xy(point)
                    d = math.hypot(px - x, py - y)
                    if d < best_d:
                        best_d = d
                        best = (road, lane)
        if best is None:
            return "无车道数据"

        def border_name(border) -> str:
            typ = getattr(border, "type", None)
            return str(getattr(typ, "name", typ))

        def border_dist(border) -> float | None:
            if border is None:
                return None
            dmin = float("inf")
            for point in getattr(border, "path_points", []) or []:
                px, py = xy(point)
                dmin = min(dmin, math.hypot(px - x, py - y))
            return None if dmin == float("inf") else dmin

        road, lane = best
        left = getattr(lane, "left_border", None)
        right = getattr(lane, "right_border", None)
        dl = border_dist(left)
        dr = border_dist(right)

        def fmt(d: float | None) -> str:
            return "?" if d is None else f"{d:.1f}"

        return (
            f"road={getattr(road, 'id', '?')} lane={getattr(lane, 'id', '?')} "
            f"宽={float(getattr(lane, 'width', 0.0) or 0.0):.1f} 距中线={best_d:.1f} "
            f"左边={border_name(left)}(距{fmt(dl)}) "
            f"右边={border_name(right)}(距{fmt(dr)})"
        )

    def _parallel_path(
        self,
        msg,
        goal_point,
        max_dist=None,
        clearance=None,
        target_bias=None,
        along_bias=0.0,
    ):
        """平行泊车：沿车道开过车位到倒车起点 S，再两段等半径圆弧倒车入位。

        路径点序即运动方向：先沿车道向 S（前进），S 之后 180° 折返，
        沿 S 形双圆弧倒车到车位中心 C。_parking_direction 用短探测距离
        （_park_overshoot=True 时 0.9m）在折返点附近切换倒档。
        旧版没有这个规划，直接跟平台路线斜插进车位排，日志里在
        x=-8.84 处与前车（停车排 x≈-9.78）碰撞。
        """
        cfg = self.cfg
        if goal_point is None:
            return None
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        cx, cy = goal_point
        latch_dist = cfg.PARK_LATCH_DIST if max_dist is None else max_dist
        if math.hypot(cx - x, cy - y) > latch_dist:
            return None
        for ob in getattr(msg, "obstacles", []):
            if ob.type != ObstacleType.PARKING_SLOT:
                continue
            if math.hypot(float(ob.pos_x) - cx, float(ob.pos_y) - cy) < 3.0:
                cx, cy = float(ob.pos_x), float(ob.pos_y)
                break

        yaw = ego_yaw(msg)
        ux, uy = math.cos(yaw), math.sin(yaw)          # 车道行驶方向
        nx, ny = -uy, ux                               # 车道法向
        if (x - cx) * nx + (y - cy) * ny < 0.0:
            nx, ny = -nx, -ny
        # 圆弧实际横向位移比几何解多约 0.35m（倒车增益波动导致），
        # 目标中心向车道侧预置同样距离，最终正好落在车位中心。
        bias = (
            cfg.PARK_PARALLEL_TARGET_BIAS if target_bias is None else target_bias
        )
        cx += nx * bias
        cy += ny * bias
        # 纵向补偿：倒车脚本实际转完后会沿车道方向多走/少走一点，
        # 这里把目标沿车道前后挪，把终点拉回车位中心。
        cx += ux * along_bias
        cy += uy * along_bias
        d = (x - cx) * nx + (y - cy) * ny              # 车道到车位的横向距离
        if not (1.8 <= d <= 5.5):
            return None
        # 起点向车道侧多让 0.35m：倒车第一段圆弧后右/左后角会扫向
        # 后方停放车辆，日志合成里最小间隙只有 1cm（擦碰）。
        # 斜坡车位离双黄线近，起点反而要向车位侧收，减小车头摆动。
        clear = (
            cfg.PARK_PARALLEL_CLEARANCE if clearance is None else clearance
        )
        d_geo = d + clear
        R = max(cfg.PARK_PARALLEL_MIN_RADIUS, d_geo)
        if d_geo > 1.8 * R:
            R = d_geo / 1.8
        theta = math.acos(clamp(1.0 - d_geo / (2.0 * R), -1.0, 1.0))
        dy = 2.0 * R * math.sin(theta)
        # 车道线上与车位同纵向的点，再沿行驶方向超前 dy 得到倒车起点 S
        lx, ly = cx + nx * d_geo, cy + ny * d_geo
        sx_, sy_ = lx + ux * dy, ly + uy * dy
        if (sx_ - x) * ux + (sy_ - y) * uy < -2.0:
            return None                                # 已经开过 S

        pts: list[tuple[float, float]] = [(x, y)]
        self._append_straight(pts, (x, y), (sx_, sy_), 0.7)
        # 倒车段运动方向 m0 = -u：第一段左转 theta，第二段右转 theta
        m0x, m0y = -ux, -uy
        o1x = sx_ - m0y * R
        o1y = sy_ + m0x * R
        a0 = math.atan2(sy_ - o1y, sx_ - o1x)
        n = max(10, int(theta * R / 0.25))
        for i in range(1, n + 1):
            a = a0 + theta * i / n
            pts.append((o1x + R * math.cos(a), o1y + R * math.sin(a)))
        p1 = pts[-1]
        a1 = a0 + theta
        o2x = p1[0] + R * math.cos(a1)
        o2y = p1[1] + R * math.sin(a1)
        a2 = math.atan2(p1[1] - o2y, p1[0] - o2x)
        for i in range(1, n + 1):
            a = a2 - theta * i / n
            pts.append((o2x + R * math.cos(a), o2y + R * math.sin(a)))
        if math.hypot(pts[-1][0] - cx, pts[-1][1] - cy) > 0.05:
            self._append_straight(pts, pts[-1], (cx, cy), 0.3)
        # 车位中心后再沿倒车方向延伸 2m：路径在 C 处到头时纯追踪会把
        # 车带着绕 C 打转（日志里车头从 -90 转到 -46 还没停）。
        self._append_straight(pts, (cx, cy), (cx - ux * 2.0, cy - uy * 2.0), 0.4)
        path = Path(dedupe_points(pts, 0.05))
        if path.is_empty:
            return None
        self._park_target = (cx, cy)
        self._park_overshoot = True
        self._park_reverse_start = (sx_, sy_)
        self._park_final_yaw = yaw
        print(
            f"[泊车] 平行进场路径 R={R:.2f}m 横向距离={d:.2f}m "
            f"倒车起点=({sx_:.2f},{sy_:.2f}) 路径长={path.length:.1f}m"
        )
        return path

    def _slope_park_path(self, msg, goal_point):
        """斜坡泊车：车位与坡道平行，前进式贝塞尔直插入位。

        仅当倒车平行泊车几何不满足时的兜底。车位夹在前车 (-9.78,3.79)
        和后车 (-9.78,-8.97) 之间，前后净空约 8.3m。这里在车位前约
        2.1 倍横向距离处开始一条贝塞尔：起点切线=车道方向，终点切线=
        车位轴线，车身最东只到 x≈-5.2（双黄线 x=-4.3），终点即车位中心。
        """
        if goal_point is None:
            return None
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        cx, cy = goal_point
        yaw = ego_yaw(msg)
        ux, uy = math.cos(yaw), math.sin(yaw)       # 坡道行驶方向
        nx, ny = -uy, ux                            # 左正法向
        s_c = (cx - x) * ux + (cy - y) * uy         # 车位中心纵向距离
        d = (cx - x) * nx + (cy - y) * ny           # 需要的横向偏移
        if s_c > 45.0:
            return None

        # 起点 P0：车道线上、车位中心后方 L0 处。L0≈2.1*|d| 时曲线从
        # 前车车头前方开始内切，与前车留约 0.5m、与后车留约 1.6m。
        if abs(d) < 0.05:
            L0 = 0.0
            pts = [(x, y)]
        else:
            if abs(d) > 6.0:
                return None
            L0 = clamp(2.1 * abs(d), 6.0, 10.0)
            if s_c < L0 + 2.0:
                return None
            pts = [(x, y)]
            self._append_straight(
                pts, (x, y), (x + ux * (s_c - L0), y + uy * (s_c - L0)), 0.7
            )
        p0 = (x + ux * (s_c - L0), y + uy * (s_c - L0))
        p3 = (cx, cy)
        if L0 > 0.0:
            d1 = 0.77 * L0                          # 起点切线沿车道
            d2 = clamp(0.8 * abs(d), 2.0, 4.0)      # 终点切线沿车位轴线
            p1 = (p0[0] + ux * d1, p0[1] + uy * d1)
            p2 = (p3[0] - ux * d2, p3[1] - uy * d2)
            count = max(12, int(math.ceil((L0 + abs(d)) / 0.4)))
            for i in range(1, count + 1):
                t = i / count
                a = (1.0 - t) ** 3
                b = 3.0 * (1.0 - t) ** 2 * t
                c = 3.0 * (1.0 - t) * t * t
                e = t ** 3
                pts.append((
                    a * p0[0] + b * p1[0] + c * p2[0] + e * p3[0],
                    a * p0[1] + b * p1[1] + c * p2[1] + e * p3[1],
                ))
        else:
            self._append_straight(pts, p0, p3, 0.5)
        # 车位中心后再沿车道方向延伸 4m：路径在终点到头时纯追踪会把车
        # 带着绕终点打转，到点前车头回不正（日志 094717 倒车版同样问题）。
        self._append_straight(
            pts, (cx, cy), (cx + ux * 4.0, cy + uy * 4.0), 0.5
        )
        path = Path(pts)
        if path.is_empty:
            return None
        self._park_target = (cx, cy)
        print(
            f"[泊车] 斜坡前进进场 横向={d:+.2f}m 纵向={s_c:.1f}m "
            f"起弯纵向={L0:.1f}m 路径长={path.length:.1f}m"
        )
        return path

    def _angled_park_path(self, msg, goal_point):
        """异形/斜列车位：沿车道开过车位，再倒车斜着入位。

        日志 210216 实测车位/停放车辆 ori=21.3°，即约 69° 的斜列车位，
        从南向车道前进进入需要右转约 111°；4.3m 最小转弯半径要求约
        5.9m 横向空间，车道内做不到。旁边车辆也是倒车入位（车头朝
        ESE），所以这里用「前进到倒车起点 S → 单段圆弧倒车 → 沿车位
        轴向直行到中心」的方式。
        """
        cfg = self.cfg
        if goal_point is None:
            return None
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        yaw = ego_yaw(msg)
        vx, vy = math.cos(yaw), math.sin(yaw)          # 车道方向

        slot = None
        best = float("inf")
        for ob in getattr(msg, "obstacles", []):
            if ob.type != ObstacleType.PARKING_SLOT:
                continue
            d = math.hypot(
                float(ob.pos_x) - goal_point[0],
                float(ob.pos_y) - goal_point[1],
            )
            if d < 3.0 and d < best:
                best = d
                slot = ob
        if slot is None:
            return None
        cx = float(slot.pos_x)
        cy = float(slot.pos_y)
        rad = -math.radians(float(getattr(slot, "ori_z", 0.0) or 0.0))
        ex, ey = math.cos(rad), math.sin(rad)

        nx, ny = -vy, vx                               # 车道法向（指向自车侧）
        if (x - cx) * nx + (y - cy) * ny < 0.0:
            nx, ny = -nx, -ny
        if ex * nx + ey * ny > 0.0:
            ex, ey = -ex, -ey                          # 进场方向背离车道
        if abs(ex * vx + ey * vy) > 0.8:
            return None                                # 与车道平行，交给平行规划

        # 倒车运动方向：起点为 -v（倒车），终点为 e（沿车位轴向入位）；
        # 车辆最终车头朝向 = e 的反方向（与斜列的停放车辆一致）。
        h1 = wrap_angle(math.atan2(ey, ex) + math.pi)
        phi = wrap_angle(math.atan2(ey, ex) - math.atan2(-vy, -vx))
        m = _norm((-vx + ex), (-vy + ey))
        if m is None or abs(phi) < math.radians(15.0) or abs(phi) > math.radians(150.0):
            return None
        R = max(cfg.PARK_ANGLED_RADIUS, cfg.PARK_MIN_RADIUS)
        chord = 2.0 * R * math.sin(abs(phi) / 2.0)
        # 圆弧终点提前到车位中心前 lead，最后一段沿车位轴向纯倒车。
        # 日志 210824 圆弧在车位中心才结束时，车尾左角扫到左侧车辆车头
        # （角点距离仅 0.34m）；日志 214028 倒车起点比 S 靠前，圆弧整体
        # 向停车排平移，左后角直接蹭上左侧车辆（实算只剩 0.006m）。
        # 加大提前量让车在离停车排 3~4m 处就完成转向，再沿车位轴线
        # 直倒入位；配合 _start_angled_script 按实际位姿重算半径。
        lead = cfg.PARK_ANGLED_LEAD
        px_ = cx - ex * lead
        py_ = cy - ey * lead
        sx_ = px_ - chord * m[0]
        sy_ = py_ - chord * m[1]
        # 倒车起点沿车道再往前移一点：圆弧整体前移，纠正倒车时车尾
        # 往左（东）外漂、最终停位偏左（日志 233734 停 (-8.24,-1.94)，
        # 车位中心 (-8.48,-2.04) 偏东 0.24m）。
        sx_ += vx * cfg.PARK_ANGLED_FORWARD_EXTRA
        sy_ += vy * cfg.PARK_ANGLED_FORWARD_EXTRA
        lat_s = (sx_ - cx) * nx + (sy_ - cy) * ny
        if not (0.2 <= lat_s <= 7.5):
            return None
        if (sx_ - x) * vx + (sy_ - y) * vy < 2.0:
            return None                                # 起点在车后

        pts: list[tuple[float, float]] = [(x, y)]
        self._append_straight(pts, (x, y), (sx_, sy_), 0.7)
        path = Path(dedupe_points(pts, 0.05))
        if path.is_empty:
            return None
        self._park_target = (cx, cy)
        self._park_entry = (px_, py_)   # 圆弧终点（车位轴线上），换倒档时按实际位姿重算半径
        self._park_overshoot = True
        self._park_angled = True
        self._park_reverse_start = (sx_, sy_)
        self._park_final_yaw = h1
        # 倒车目标路径：S → 单段圆弧 → 车位轴线 → 车位中心（再沿轴线
        # 延长 2m 供前视点取点）。倒车阶段按这条路径做闭环跟踪，实车
        # 舵角/轮胎响应有滞后，开环固定舵角会逐米跑偏累积到 1m 以上。
        self._park_rev_path = Path(
            dedupe_points(
                self._angled_rev_points(sx_, sy_, -vx, -vy, phi, R, cx, cy, ex, ey),
                0.05,
            )
        )
        self._park_rev_hint = None
        mag = clamp(cfg.PARK_REVERSE_STEER_GAIN / R, 0.2, 0.95)
        if wrap_angle(h1 - yaw) < 0.0:
            mag = -mag
        self._park_axis = (ex, ey)
        self._park_script = [h1, mag, 0.0, 0]          # [目标车头, 舵角, 0, 阶段]
        print(
            f"[泊车] 异形倒车入位 车位=({cx:.2f},{cy:.2f}) "
            f"倒车起点=({sx_:.2f},{sy_:.2f}) 终向={math.degrees(h1):.0f}° "
            f"转弯={math.degrees(phi):.0f}° R={R:.1f}m"
        )
        return path

    def _angled_rev_points(
        self,
        sx_: float,
        sy_: float,
        m0x: float,
        m0y: float,
        phi: float,
        R: float,
        cx: float,
        cy: float,
        ex: float,
        ey: float,
    ) -> list[tuple[float, float]]:
        """异形倒车目标路径点：S 起步，左/右转 |phi| 的圆弧到车位轴线，再直行到中心。"""
        # 转向方向：phi 为正左转、为负右转（约定以行进方向为准）
        sgn = 1.0 if phi > 0.0 else -1.0
        # 圆弧圆心：从起点沿“垂直行进方向”偏移 R 得到（(-m0y, m0x) 是 m0 逆时针转 90°）
        ox = sx_ + sgn * (-m0y) * R
        oy = sy_ + sgn * (m0x) * R
        # 圆弧起点在圆上的极角（圆心指向起点的方向）
        a0 = math.atan2(sy_ - oy, sx_ - ox)
        # 弧长按 0.25m 步长离散，至少取 10 个点
        n = max(10, int(abs(phi) * R / 0.25))
        pts: list[tuple[float, float]] = [(sx_, sy_)]
        # 沿圆弧插值 n 个点，从 a0 转到 a0+phi
        for i in range(1, n + 1):
            a = a0 + phi * i / n
            pts.append((ox + R * math.cos(a), oy + R * math.sin(a)))
        pts.append((cx, cy))
        # 越过车位中心再向前延长 2m，供前视点取点
        pts.append((cx + ex * 2.0, cy + ey * 2.0))
        return pts

    def _park_bezier(self, msg, goal_point, u):
        """迟到场的兜底：固定三次贝塞尔，末端切线沿车位轴向。"""
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        yaw = ego_yaw(msg)
        cx, cy = goal_point
        ex, ey = -u[0], -u[1]                           # 进入车位的方向
        dist = max(math.hypot(cx - x, cy - y), 0.1)
        d = clamp(0.55 * dist, 3.0, 9.0)
        p0 = (x, y)
        p1 = (x + math.cos(yaw) * d, y + math.sin(yaw) * d)
        p2 = (cx - ex * d, cy - ey * d)
        p3 = (cx, cy)
        pts: list[tuple[float, float]] = []
        for i in range(41):
            t = i / 40.0
            mt = 1.0 - t
            bx = (
                mt ** 3 * p0[0] + 3 * mt ** 2 * t * p1[0]
                + 3 * mt * t ** 2 * p2[0] + t ** 3 * p3[0]
            )
            by = (
                mt ** 3 * p0[1] + 3 * mt ** 2 * t * p1[1]
                + 3 * mt * t ** 2 * p2[1] + t ** 3 * p3[1]
            )
            pts.append((bx, by))
        path = Path(dedupe_points(pts, 0.05))
        if path.is_empty:
            return None
        print(f"[泊车] 兜底贝塞尔进场路径 长={path.length:.1f}m")
        self._park_target = (cx, cy)
        return path

    def _start_park_script(self, msg) -> None:
        """倒车开始时按当前位姿两段等半径圆弧的舵角脚本。

        日志 201014 反算倒车转向增益 K≈3.4m，4.2m 圆弧对应舵角 0.81；
        纯追踪会因增益不匹配打满舵绕圈。这里直接用航向阈值切换两段
        圆弧，几何上保证两段转完后正好从当前起点平移到车位中心。
        """
        if self._park_target is None:
            return
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        yaw = ego_yaw(msg)
        cx, cy = self._park_target
        ux, uy = math.cos(yaw), math.sin(yaw)
        nx, ny = -uy, ux
        if (x - cx) * nx + (y - cy) * ny < 0.0:
            nx, ny = -nx, -ny
        d0 = (x - cx) * nx + (y - cy) * ny
        dy0 = -((cx - x) * ux + (cy - y) * uy)
        if d0 < 0.5 or dy0 < 2.5:
            return
        theta = 2.0 * math.atan2(d0, dy0)
        denom = 2.0 * (1.0 - math.cos(theta))
        if denom < 1e-3:
            return
        radius = d0 / denom
        mag = clamp(self.cfg.PARK_REVERSE_STEER_GAIN / radius, 0.2, 0.95)
        cross = ux * (cy - y) - uy * (cx - x)
        sign = 1.0 if cross < 0.0 else -1.0
        # 回正目标用泊车开始时的车道航向，而不是倒车瞬间的航向：
        # 前进段会把车带偏几度（日志 203443：倒车起始 -82.3°、车道 -90°），
        # 回正到起始航向会留下 1~2° 的“车头偏左”。
        ref_yaw = (
            self._park_final_yaw if self._park_final_yaw is not None else yaw
        )
        self._park_script = [ref_yaw, sign * theta, sign * mag, 0]
        print(
            f"[泊车] 倒车脚本 θ={math.degrees(theta):.1f}° R={radius:.2f}m "
            f"舵角={sign * mag:.2f}"
        )

    def _start_angled_script(self, msg) -> None:
        """换倒档瞬间按实际位姿重建倒车路径和舵角脚本。

        规划圆弧用的是锁存时（出生点）的航向 -90°，实车开到 S 点时航向
        已经是 -84° 左右，圆弧起点切向差 6~7°。若仍沿旧路径跟踪，控制器
        会先「走直」回路径再猛切，车被带到圆弧外侧、又切过头，最后在
        (-4.9,-2.24) 撞上左侧车（日志 215913）。

        重建时用三次贝塞尔（起点切向=实际倒车方向，终点切向=车位轴线）
        而不是单段圆弧：实际起点和规划入口点通常不满足单圆弧的几何关系，
        圆弧末端会多出一小段反向折线，Path.heading_at 在该处会跳变
        ~120°（日志 221608 在 (-4.8,-2.15) 突然打满反舵、车头一秒从
        -21° 转到 -58°，就是撞左侧车车头的瞬间）。贝塞尔两端切向连续，
        跟踪航向不会跳。
        """
        entry = self._park_entry
        h1 = self._park_final_yaw
        axis = self._park_axis
        target = self._park_target
        if entry is None or h1 is None or axis is None or target is None:
            return
        cfg = self.cfg
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        yaw = ego_yaw(msg)
        chord = math.hypot(entry[0] - x, entry[1] - y)
        delta = wrap_angle(h1 - yaw)
        if chord < 0.5 or abs(delta) < math.radians(5.0):
            return
        ex, ey = axis
        cx, cy = target
        # 起点切向 = 倒车运动方向；终点切向 = 车位轴线入位方向。
        # 控制点距离按圆弧近似取 (4/3)·R·tan(Δ/4)，让贝塞尔曲率接近
        # 规划圆弧；取太大（如 0.55 弦长）中段会收紧到 R<3m，车会切内角。
        m0x, m0y = math.cos(yaw + math.pi), math.sin(yaw + math.pi)
        radius = chord / max(2.0 * abs(math.sin(delta / 2.0)), 1e-3)
        radius = max(radius, cfg.PARK_MIN_RADIUS)
        d = clamp(
            (4.0 / 3.0) * radius * math.tan(abs(delta) / 4.0), 1.5, 8.0
        )
        p0 = (x, y)
        p1 = (x + m0x * d, y + m0y * d)
        p2 = (entry[0] - ex * d, entry[1] - ey * d)
        p3 = entry
        n = max(16, int(chord / 0.25))
        pts: list[tuple[float, float]] = [p0]
        for i in range(1, n + 1):
            t = i / n
            mt = 1.0 - t
            bx = (
                mt**3 * p0[0]
                + 3.0 * mt**2 * t * p1[0]
                + 3.0 * mt * t**2 * p2[0]
                + t**3 * p3[0]
            )
            by = (
                mt**3 * p0[1]
                + 3.0 * mt**2 * t * p1[1]
                + 3.0 * mt * t**2 * p2[1]
                + t**3 * p3[1]
            )
            pts.append((bx, by))
        pts.append((cx + ex * 2.0, cy + ey * 2.0))
        self._park_rev_path = Path(dedupe_points(pts, 0.05))
        self._park_rev_hint = None
        # 兜底脚本同步更新（路径不可用时才会用到），半径按转角折算
        radius = max(cfg.PARK_MIN_RADIUS, chord / max(2.0 * abs(math.sin(delta / 2.0)), 1e-3))
        mag = clamp(cfg.PARK_REVERSE_STEER_GAIN / radius, 0.2, 0.95)
        self._park_script = [h1, mag, 0.0, 0]
        print(
            f"[泊车] 异形倒车路径重建 贝塞尔弦长={chord:.2f}m "
            f"转角={math.degrees(delta):.1f}° 控制点={d:.2f}m R≈{radius:.2f}m"
        )

    def _script_steer(self, msg) -> float:
        if not self._park_script:
            return 0.0
        yaw0, dtheta, mag, stage = self._park_script
        dyaw = wrap_angle(ego_yaw(msg) - yaw0)
        if stage == 0:
            if abs(dyaw) >= abs(dtheta) * 0.99:
                self._park_script[3] = 1
            else:
                return mag
        if stage == 1:
            if dyaw * dtheta <= 0.0 or abs(dyaw) <= math.radians(0.5):
                self._park_script[3] = 2
                return 0.0
            return -mag
        return 0.0

    def _parking_direction(self, msg, path, ego_s, speed):
        if path.length < 1.0:
            self._park_switch_brake = False
            return not self.reverse
        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        yaw = ego_yaw(msg)
        if self._park_angled and self._park_reverse_start is not None:
            # 异形斜列：前进到 S，倒车单段圆弧转到车位轴向，再直行到中心
            if not self.reverse:
                sx, sy = self._park_reverse_start
                d_s = math.hypot(sx - x, sy - y)
                # 按“当前速度能刹住的距离”提前刹：实车减速度约 3m/s²，
                # 固定 0.4m 才刹的话倒车起点会冲过 S 约 1m（日志 212618
                # 倒车起点比规划靠前 1.02m），圆弧整体平移后车尾正好扫到
                # 左侧车辆。提前刹住后低速贴到 S，倒车圆弧才从规划点开始。
                stop_dist = speed * speed / (2.0 * 2.4) + 0.4
                # 倒车方向盘提前打到位：实车转向执行有滞后，等换上倒档再
                # 打会先直倒 0.5~1m（日志 220406 首秒只转 8.6°，等效 R≈10m），
                # 圆弧起点被拉平，车偏到圆弧外侧后只能猛切，最后蹭到左车。
                # 低速贴近 S 时先把舵角打向倒车圆弧方向，挂上倒挡立即转向。
                pres = None
                if speed < 1.5 and self._park_script:
                    h1 = self._park_script[0]
                    pres = clamp(
                        math.copysign(
                            min(abs(self._park_script[1]), 0.95),
                            wrap_angle(h1 - yaw),
                        ),
                        -1.0,
                        1.0,
                    )
                if d_s < stop_dist and speed > 0.2:
                    self._park_switch_brake = True
                    if pres is not None:
                        self._park_steer = pres
                    return True
                if d_s < 0.25:
                    # 必须低速换倒档：日志 214028 在 v=2.27m/s 时换倒档，
                    # 车带着前冲惯性越过 S 约 0.35m 才开始倒车，圆弧整体
                    # 错过规划起点，转向晚到车尾角只剩 0.26m 就蹭到左车。
                    if speed >= 0.35:
                        self._park_switch_brake = True
                        if pres is not None:
                            self._park_steer = pres
                        return True
                    self.reverse = True
                    self._start_angled_script(msg)
                elif speed < 0.35:
                    # 刹车稍晚、已经越过 S：停稳后直接倒车，不再往前爬
                    along = (
                        (x - sx) * math.cos(yaw) + (y - sy) * math.sin(yaw)
                    )
                    if along > 0.05:          # 自车已在 S 点前方（越过 S）
                        self.reverse = True
                        self._start_angled_script(msg)
            if self.reverse:
                rev_path = self._park_rev_path
                if rev_path is not None and not rev_path.is_empty:
                    # 倒车路径跟踪：用「路径横向误差 + 航向误差」反馈，
                    # 而不是纯追踪前视点。实车转向响应有滞后，开环固定舵角
                    # 会一路偏离规划线；纯追踪在车偏到圆弧外侧且已转过头时
                    # 还会继续同向打舵，日志 215244 就这样原地绕圈倒到路边。
                    # 这里横向项把车压回路径，航向项把车头对正路径切线，
                    # 转过头时两项都反向，天然收敛。
                    if self._park_rev_hint is None:
                        s_rev, d_rev, hint = rev_path.project(x, y)
                    else:
                        s_rev, d_rev, hint = rev_path.project(
                            x, y, hint=self._park_rev_hint
                        )
                    self._park_rev_hint = hint
                    s_ref = clamp(s_rev, 0.0, rev_path.length)
                    theta_p = rev_path.heading_at(s_ref)
                    herr = wrap_angle(theta_p - math.pi - yaw)
                    # 路径曲率前馈：圆弧段直接按规划曲率打舵。只靠反馈
                    # 跟踪时实车转向滞后会稳定在「航向差 6~7°、横向偏 0.5m」
                    # 的平衡点（日志 215244），到入口车头还没转正，左后角
                    # 就贴到左侧车。前馈把圆弧本身的转量先打出去。
                    span = 1.0
                    lo = clamp(s_ref - span / 2.0, 0.0, rev_path.length)
                    hi = clamp(s_ref + span / 2.0, 0.0, rev_path.length)
                    d_span = max(hi - lo, 1e-3)
                    kappa_path = wrap_angle(
                        rev_path.smooth_heading(hi)
                        - rev_path.smooth_heading(lo)
                    ) / d_span
                    curv = (
                        self.cfg.PARK_ANGLED_STEER_BOOST * kappa_path
                        + self.cfg.PARK_REV_HEADING_GAIN * herr
                        - self.cfg.PARK_REV_LATERAL_GAIN
                        * clamp(d_rev, -0.4, 0.4)
                    )
                    # 起步强转：重建贝塞尔路径起点曲率≈0，前馈不足，倒车
                    # 第一秒会直倒 1.5m+ 把车带出圆弧（日志 232556 第一秒
                    # v=1.88 直倒 1.79m，最终停在车位正东 3.7m）。剩余转角
                    # 还大时把曲率抬到至少 0.23（R≈4.3m），让车起步就转。
                    remain = wrap_angle(self._park_script[0] - yaw)
                    if abs(remain) > math.radians(10.0):
                        curv = math.copysign(max(abs(curv), 0.23), remain)
                    # 终点航向对齐：接近车位中心但车头还没对正时，给一个
                    # 最小曲率让车头继续往目标航向转。否则到点判定
                    # (goal_dist<0.35) 会提前刹停，车头停在北偏 ~4°（日志
                    # 233037 圆弧末端车头过头到 -13.7° 后回正来不及，停在
                    # -17.1°，目标 -21.3°）。
                    elif (
                        self._goal_dist is not None
                        and abs(self._goal_dist) < 2.5
                        and abs(remain) > math.radians(2.0)
                    ):
                        curv = math.copysign(max(abs(curv), 0.10), remain)
                    self._park_steer = clamp(
                        self.cfg.PARK_REVERSE_STEER_GAIN * curv, -0.95, 0.95
                    )
                    if self._goal_dist is not None and abs(self._goal_dist) < 0.35:
                        self._park_script[3] = 2
                else:
                    h1 = self._park_script[0]
                    herr = wrap_angle(h1 - yaw)
                    arc_mag = abs(self._park_script[1])
                    if abs(herr) > math.radians(2.0):
                        # 倒车时舵角方向必须跟着航向误差走：误差大时满舵
                        # 转向，接近目标航向时逐渐收舵。旧版固定用规划时的
                        # 方向，一旦转过头还会继续加转（日志 212618 倒车航向
                        # -21.3° 途中被反向修正拉回 0.54 满舵，车尾扫到左车）。
                        taper = clamp(abs(herr) / math.radians(8.0), 0.35, 1.0)
                        self._park_steer = clamp(
                            math.copysign(arc_mag * taper, herr), -0.95, 0.95
                        )
                    else:
                        # 航向对齐后沿车位轴向直倒，用小舵修正横向偏差。
                        # 倒车时正舵让车尾往 -y 侧偏：lat_err>0 表示车在轴线
                        # 北侧，要往南修，所以横向项取正号；再叠加航向回正项，
                        # 防止车一边倒一边慢慢转过头。
                        ax_, ay_ = self._park_axis or (1.0, 0.0)
                        cx_ = self._park_target[0]
                        cy_ = self._park_target[1]
                        if abs(ax_) > 0.2:
                            y_axis = cy_ + (x - cx_) * (ay_ / ax_)
                            lat_err = y - y_axis
                        else:
                            x_axis = cx_ + (y - cy_) * (ax_ / ay_)
                            lat_err = x - x_axis
                        self._park_steer = clamp(
                            0.8 * lat_err + 4.0 * herr, -0.35, 0.35
                        )
                        if (
                            self._goal_dist is not None
                            and abs(self._goal_dist) < 0.35
                        ):
                            self._park_script[3] = 2
            self._park_switch_brake = False
            return not self.reverse
        if self._park_overshoot and self._park_reverse_start is not None:
            # 平行泊车：路径在 S 点 180° 折返，用“到 S 的距离”切换倒档
            # （投影在折返点附近会来回跳，靠 probe 方向会正/倒档振荡）。
            # 倒档只切换一次，之后一直倒车到车位中心。
            if not self.reverse:
                sx, sy = self._park_reverse_start
                d_s = math.hypot(sx - x, sy - y)
                stop_dist = speed * speed / (2.0 * 2.4) + 0.4
                if d_s < stop_dist and speed > 0.2:
                    self._park_switch_brake = True
                    return True
                if d_s < 0.35:
                    # 斜坡车位的两段圆弧对起始速度敏感：带着 1.5~2m/s
                    # 前冲惯性换倒档，圆弧前段半径被拉大，终点整体偏右。
                    # 先真正刹到低速再换挡，让倒车从规划点附近开始。
                    if (
                        self._park_reverse_speed is not None
                        and speed >= self._park_reverse_speed
                    ):
                        self._park_switch_brake = True
                        return True
                    self.reverse = True
                    self._start_park_script(msg)
                elif (
                    self._park_reverse_speed is not None
                    and speed < self._park_reverse_speed
                ):
                    # 刹车稍晚、已经越过 S：停稳后直接倒车，不再往前爬
                    along = (
                        (x - sx) * math.cos(yaw) + (y - sy) * math.sin(yaw)
                    )
                    if along > 0.05:
                        self.reverse = True
                        self._start_park_script(msg)
            self._park_steer = (
                self._script_steer(msg) if self.reverse and self._park_script else None
            )
            self._park_switch_brake = False
            return not self.reverse
        probe = 3.0
        tx, ty = path.point_at(min(path.length, ego_s + probe))
        dot = (tx - x) * math.cos(yaw) + (ty - y) * math.sin(yaw)
        if self.reverse:
            desired_reverse = dot < -0.2
        else:
            desired_reverse = dot < -0.8
        if desired_reverse != self.reverse:
            if speed > 0.3:
                self._park_switch_brake = True
                return not self.reverse
            self.reverse = desired_reverse
        self._park_switch_brake = False
        return not self.reverse

    def _static_avoid_path(self, msg, path, ego_s, x, y, sim_now):
        """锁存式静态避让：起步时一次性决定向右/向左 1.6m。

        最关键的是 ramp 和终点保持固定，不再随 first_forward 或 side 每帧
        变化；否则车一让开，路径形状又变，就出现左右大幅摆动。
        """
        blockers = find_static_blockers(msg, self.cfg)
        if blockers:
            self._static_avoid_scale = 1.0
        elif self._static_avoid_dir != 0.0:
            # 障碍全部过去：立即开始回正，1s 内淡出。之前保持 2s，
            # 高速下多偏了 20~30m，直接压到右侧路边。
            dt = clamp(sim_now - self._static_avoid_last, 1.0 / 120.0, 0.2)
            self._static_avoid_scale = max(0.0, self._static_avoid_scale - dt / 1.0)
            if self._static_avoid_scale <= 0.01:
                self._static_avoid_dir = 0.0
                self._static_avoid_scale = 0.0
                ego_s, ego_d, _ = path.project(x, y)
                return path, ego_s, ego_d

        self._static_avoid_last = sim_now
        if self._static_avoid_dir == 0.0:
            if not blockers:
                return path, ego_s, 0.0
            first_forward, first_side = blockers[0][1], blockers[0][2]
            if first_forward > 25.0:
                return path, ego_s, 0.0
            # 障碍在左(side>0) -> 向右让(offset 负)；在右 -> 向左让
            self._static_avoid_dir = -1.0 if first_side >= 0.0 else 1.0
            self._static_avoid_scale = 1.0

        offset = self._static_avoid_dir * 1.6 * self._static_avoid_scale
        ramp = 6.0
        start = ego_s + ramp
        end = path.length
        if end - start < 2.0:
            ego_s, ego_d, _ = path.project(x, y)
            return path, ego_s, ego_d
        new_path = path.offset_path(start, end, offset, ramp=ramp)
        new_s, new_d, idx = new_path.project(x, y)
        self._hint = idx
        return new_path, new_s, new_d

    def _blinkers(self, path, ego_s, forward):
        if not forward:
            return False, False
        movement = planned_movement(path, ego_s)
        if movement == LEFT_TURN:
            return True, False
        if movement == RIGHT_TURN:
            return False, True
        return False, False

    # ---------------- 重开/日志 ----------------
    def _update_retry(self, now, speed, waiting):
        cfg = self.cfg
        if not (self.continuous and cfg.AUTO_RETRY_CONTINUOUS and self.retry_cb):
            return
        if waiting or speed > cfg.STUCK_SPEED:
            self._stuck_since = None
            return
        if self._stuck_since is None:
            self._stuck_since = now
            return
        if now - self._stuck_since < cfg.STUCK_SECONDS:
            return
        if now - self._last_retry < cfg.RETRY_COOLDOWN:
            return
        print(f"[重开] 连续场景卡死 {now - self._stuck_since:.1f}s")
        self._last_retry = now
        self._stuck_since = None
        try:
            self.retry_cb()
        except Exception:
            traceback.print_exc()

    def _hill_hold(self, msg) -> tuple[float, float]:
        """坡道驻车位置保持。

        brake=1 在坡道上仍会缓慢下滑，日志里 y 从 -81.84 回到 -81.72、
        v≈0.1~0.3。这里按静态路线弧长误差做一个小油门补偿：
        车往后滑（s 变小）就给油，往前爬就刹车。
        """
        x = float(msg.pose_gnss.pos_x)
        y = float(msg.pose_gnss.pos_y)
        error = None
        # 用停车点相对车头的位置误差（与路线点的排列方向无关）。
        # 旧版用路线弧长差，若路线点是从终点往起点排的，车后滑时 s
        # 反而增大，被误判为“往前爬”，一直不给油（日志里 throttle=0）。
        if self._hold_point is not None:
            yaw = ego_yaw(msg)
            hx, hy = self._hold_point
            dx, dy = hx - x, hy - y
            along = dx * math.cos(yaw) + dy * math.sin(yaw)
            dist = math.hypot(dx, dy)
            if dist > 0.01:
                error = dist if along >= 0.0 else -dist
            else:
                error = 0.0
        if error is None:
            route = self._static_path
            if route is not None and not route.is_empty and self._hold_s is not None:
                rs, rd, ridx = route.project(x, y, hint=self._route_hint)
                if abs(rd) < 8.0:
                    self._route_hint = ridx
                    error = self._hold_s - rs
        if error is None:
            return 0.0, 1.0
        if error > 0.02:
            throttle = clamp(0.10 + 1.2 * error, 0.10, 0.35)
            return throttle, 0.0
        return 0.0, 1.0

    @staticmethod
    def _half_length(msg) -> float:
        length = float(getattr(msg.main_vehicle, "length", 4.5) or 4.5)
        return max(1.0, length * 0.5)

    def _brake(self) -> VehicleControl:
        vc = VehicleControl()
        vc.gear = GearMode.DRIVE
        vc.throttle = 0.0
        vc.brake = 1.0
        vc.steering = 0.0
        return vc

    def _log(self, msg, path, ego_s, ego_d, speed, target, hold, vc):
        now = time.monotonic()
        if now - self._last_log < self.cfg.LOG_INTERVAL:
            return
        self._last_log = now
        goal_text = "None" if self._goal_dist is None else f"{self._goal_dist:.1f}"
        limiting = min(self._dbg, key=self._dbg.get) if self._dbg else "base"
        print(
            f"[{self.kind.value}] {self.scene_name} | "
            f"goal={goal_text} local_s={ego_s:.1f}/{path.length:.1f} d={ego_d:.2f} "
            f"v={speed:.2f}->{target:.2f} limit={limiting} hold={hold} "
            f"path={self._path_source}"
        )

        # 最近 3 辆车/障碍的相对位置，便于定位是哪个约束在限速
        x0 = float(msg.pose_gnss.pos_x)
        y0 = float(msg.pose_gnss.pos_y)
        yaw = ego_yaw(msg)
        cos_y, sin_y = math.cos(yaw), math.sin(yaw)
        nearby = []
        for ob in msg.obstacles:
            dx = float(ob.pos_x) - x0
            dy = float(ob.pos_y) - y0
            forward = dx * cos_y + dy * sin_y
            side = -dx * sin_y + dy * cos_y
            if -2.0 <= forward <= 30.0 and abs(side) <= 8.0:
                nearby.append(
                    {
                        "id": int(getattr(ob, "id", -1)),
                        "type": getattr(getattr(ob, "type", None), "name", "?"),
                        "fwd": round(forward, 2),
                        "side": round(side, 2),
                        "v": round(math.hypot(float(ob.vel_x), float(ob.vel_y)), 2),
                        "ori": round(float(getattr(ob, "ori_z", 0.0)), 1),
                    }
                )
        nearby.sort(key=lambda item: abs(item["fwd"]))
        nearby = nearby[:3]

        end_point = getattr(msg.scene_status, "end_point", None)
        goal_xy = None
        if end_point is not None:
            gx, gy = xy(end_point)
            goal_xy = {"x": round(gx, 2), "y": round(gy, 2)}

        if self._frame_log is not None:
            record = {
                "t": round(now, 3),
                "scene": self.scene_name,
                "kind": self.kind.value,
                "used_time": float(msg.scene_status.used_time),
                "x": round(x0, 2),
                "y": round(y0, 2),
                "yaw": round(math.degrees(yaw), 1),
                "s": round(ego_s, 3),
                "d": round(ego_d, 3),
                "path_len": round(path.length, 3),
                "v": round(speed, 3),
                "target": round(target, 3),
                "limit": limiting,
                "targets": {k: round(v, 2) for k, v in self._dbg.items()},
                "hold": hold,
                "goal_dist": None if self._goal_dist is None else round(self._goal_dist, 3),
                "goal_xy": goal_xy,
                "path_source": self._path_source,
                "avoid_dir": self._static_avoid_dir,
                "avoid_scale": round(self._static_avoid_scale, 3),
                "overtake_active": self._overtake_active,
                "overtake_scale": round(self._overtake_scale, 3),
                "overtake_waiting": self._overtake_waiting,
                "red_commit": self._red_commit,
                "sig_two_stage": self._sig_two_stage,
                "sig_latch_passed": self._sig_latch_passed,
                "sig_zebra_done": self._sig_zebra_done,
                "sig_line_done": self._sig_line_done,
                "sig_line_s": None if self._sig_line_s is None else round(self._sig_line_s, 1),
                "lane": self._lane_debug(x0, y0),
                "route": self._route_debug(x0, y0),
                "middle": self._middle_line_debug(x0, y0),
                "throttle": round(float(vc.throttle), 3),
                "brake": round(float(vc.brake), 3),
                "steering": round(float(vc.steering), 3),
                "gear": int(vc.gear.value),
                "obstacles": nearby,
            }
            signal = self._last_signal
            if signal is not None:
                record["signal"] = {
                    "state": signal.state.name,
                    "movement": signal.movement,
                    "d_stop": round(signal.distance_to_stop, 2),
                    "light_id": signal.light_id,
                    "road_id": signal.road_id,
                    "remaining": round(float(signal.remaining), 1),
                }
            if getattr(self, "_signal_candidates", None):
                record["signal_candidates"] = self._signal_candidates
                record["ego_road"] = getattr(self, "_ego_road_id", None)
            try:
                self._frame_log.write(json.dumps(record, ensure_ascii=False) + "\n")
                self._frame_log.flush()
            except OSError:
                pass

    def close(self):
        if self._frame_log is not None:
            self._frame_log.close()
            self._frame_log = None


# ============================ 入口 ============================
_current_api: SceneAPI | None = None


def _retry_current():
    if _current_api is not None:
        _current_api.retry_level()


def _skip_current():
    if _current_api is not None:
        _current_api.skip_level()


def run_one_scene():
    global _current_api
    api = SceneAPI()
    _current_api = api
    api.connect()
    static = api.get_scene_static_data()

    if getattr(static, "vla_extension", None) is not None:
        print("[提示] 检测到 VLA 多模态场景，本入口只做单车场景元素题，车辆保持制动。")
        try:
            for _msg, _frames in api.main_loop():
                api.set_vehicle_control(VehicleControl(brake=1.0))
        finally:
            _current_api = None
        return

    print(f"[连接] 场景元素={[s.name for s in (static.sub_scenes or [])]}")
    print(f"[连接] 路线点={len(static.route or [])} 道路={len(static.roads or [])}")

    # ---- 调试：打印场景所有停止线/斑马线在全局路线上的投影位置 ----
    if static.route:
        _rp = Path(static.route)
        if not _rp.is_empty:
            _stops: list[tuple[float, str]] = []
            _zebras: list[tuple[float, str]] = []

            def _proj(pt):
                return _rp.project(pt.x, pt.y)[0]

            for _road in static.roads:
                _sl = _road.stop_line or []
                if _sl:
                    _stops.append((_proj(_sl[0]), f"stop[{_road.id}]起"))
                    _stops.append((_proj(_sl[-1]), f"stop[{_road.id}]止"))
                for _lane in (_road.lanes or []):
                    for _b in (_lane.left_border, _lane.right_border):
                        if _b is None:
                            continue
                        _v = getattr(_b.type, "value", None)
                        _is_stop = _b.type == LineType.STOP_LINE or _v == LineType.STOP_LINE.value
                        _is_zebra = _b.type == LineType.ZEBRA_CROSSING or _v == LineType.ZEBRA_CROSSING.value
                        if not (_is_stop or _is_zebra):
                            continue
                        _pts = _b.path_points or []
                        if not _pts:
                            continue
                        _tag = "STOP" if _is_stop else "ZEBRA"
                        _lst = _stops if _is_stop else _zebras
                        _lst.append((_proj(_pts[0]), f"{_tag}[{_road.id}]起"))
                        _lst.append((_proj(_pts[-1]), f"{_tag}[{_road.id}]止"))
            _stops.sort(key=lambda t: t[0])
            _zebras.sort(key=lambda t: t[0])
            print(f"[地图] 停止线 s={[(round(s, 1), k) for s, k in _stops]}")
            print(f"[地图] 斑马线 s={[(round(s, 1), k) for s, k in _zebras]}")

    controller = SingleCarController(static, CONFIG, retry_cb=_retry_current)
    try:
        for msg, _frames in api.main_loop():
            api.set_vehicle_control(controller.step(msg))
    finally:
        controller.close()
        _current_api = None
        print("[结束] 场景结束")


def main():
    if keyboard is not None and CONFIG.AUTO_RETRY_CONTINUOUS:
        try:
            keyboard.add_hotkey("space", _retry_current)  # 重开
            keyboard.add_hotkey("n", _skip_current)       # 跳关
            print("[热键] 空格=重开当前元素，N=跳关")
        except Exception:
            print("[提示] 热键注册失败（可能需要管理员权限），继续运行")

    if not CONFIG.RESIDENT_MODE:
        run_one_scene()
        return

    print("进入常驻模式：场景结束后自动等待下一个场景，Ctrl+C 退出")
    try:
        while True:
            try:
                run_one_scene()
            except KeyboardInterrupt:
                raise
            except Exception:
                print("[异常] 场景运行失败：")
                traceback.print_exc()
                time.sleep(1.0)
    except KeyboardInterrupt:
        print("收到 Ctrl+C，退出")


if __name__ == "__main__":
    main()
