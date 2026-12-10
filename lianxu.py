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

try:
    from vehicle_data_recorder import VehicleDataRecorder
except Exception:  # noqa: BLE001  # 记录器缺失时不阻塞驾驶，仅禁用 --record
    VehicleDataRecorder = None  # type: ignore[assignment]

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
# 紧急停止（附件二 2.4）：后车“以中心点计”停在距前车中心点 5m 处，
# 速度/加速度为 0 并保持 5s。single 的 EMERGENCY_GAP 正是中心点间距，
# 因此取 5.0；蠕行残差约 0.1m，仍在规则 0.2m 容差内。
_OV_EMERGENCY = {"EMERGENCY_GAP": 5.0, "STOP_DECEL": 2.0}
_OV_INTERSECTION = {"INTERSECTION_SPEED": 8.0}
_OV_INTERSECTION_SC3 = {"INTERSECTION_SPEED": 9.0}
# 绿灯禁行（附件二场景5第6项）：出口阻塞时不得驶入，应在路口外等待。
# single 的蠕行速度 4.0 会让车头继续探进路口，改为 0 直接停住等对手车驶离。
_OV_GREEN_BLOCK = {"GREEN_BLOCK_CREEP_SPEED": 0.0}
# 场景5上下坡驻车：规则要求“与前车距离5m，前车停车5s”，按中心距 5m。
# 日志 20261209_132902：元素共 28.2s，前 ~220m 的长直道一直按场景统一
# 的 14.5m/s 跑（约 52km/h），白白浪费限速余量。该元素限时 200s、只有
# 前段能赶时间，巡航提高以赶时间。
# 日志 20261210_111409：巡航目标 15.8m/s 时实际速度在 15.65~16.71 之间
# 抖动，峰值 16.71m/s≈60.2km/h，触发 [限速预警] 超 60km/h（超速扣 10 分）。
# 峰值比目标高约 0.9m/s，因此把目标降到 15.0m/s（约 54km/h），峰值
# 约 15.9m/s≈57km/h，留出约 0.7m/s 余量。
_OV_FOLLOW_SC5 = {
    "FOLLOW_GAP": 5.0,
    "SAFETY_GAP": 4.7,
    "CRUISE_SPEED": 15.0,
}
_OV_OVERTAKE = {"OVERTAKE_SPEED": 8.0}
# 复杂路况超车：从左侧高速车道超越右车道车流。
_OV_OVERTAKE_COMPLEX = {
    # 复杂超车元素包含较长直道：直道允许加速跑完，只有真正的超车动作降速。
    "CRUISE_SPEED": 14.5,
    # 日志 20261210_111409：障碍车进 30m 才触发，车仍在 12~15m/s，用 8m
    # 过渡段横移 3.3m 需要满舵，车左右摆到 x=3003（越过 x=3000 双黄线），
    # 最后停在障碍车后 4.5m 没超过去。改为提前到 38m 触发（super 的
    # nearby 保持范围是前方 40m，留 2m 余量）、过渡段拉到 40m，横移更平缓。
    # 障碍车是同一车道里 8m/s 行驶的车流（原始记录 drive_s5_20261209_184058：
    # 前车 x=2995/2991/2987.5，vel≈8m/s），超车限速必须高于 8m/s。
    # 日志 20261210_161331：12m/s、28m 过渡段时纯追踪进入横向极限环，
    # 方向盘 ±1 来回打、x 冲到 3016 并打转。降速到 9.5m/s、过渡段 40m，
    # 并把前视距离从 5~6m 加到 10~14m（LOOKAHEAD），横向增益显著降低。
    "OVERTAKE_TRIGGER": 38.0,
    "OVERTAKE_SPEED": 9.5,
    "OVERTAKE_RAMP": 40.0,
    "LOOKAHEAD_MIN": 3.0,
    "LOOKAHEAD_GAIN": 0.8,
    "LOOKAHEAD_MAX": 15.0,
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
# 场景5车位左右不等宽（左车 2461、右车 2467.4、车位中心 2464.5），
# 目标向车位右侧（西）平移 0.3m 才能让倒车圆弧同时避开右车；再大
# 会离场景终点 (2464.4) 超过 0.35m 的到点判定阈值。
SC5_PARK_LATERAL_BIAS = 0.3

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
# 场景5垂直车道泊车（s5 地图，车位中心≈(2464.5,-1004.0)，两侧停车
# (2461,-1004.6)/(2467.4,-1003.6)）：
# - PARK_ANGLED_FORWARD_EXTRA=0：原来的 1.4m 会把倒车起点沿车道东移，
#   圆弧终点与车位轴线差 1.4m，路径最后一段斜着切进车位口，右侧车
#   (2467.4) 被蹭。置 0 后圆弧正好收在车位轴线上。
# - LEAD=2.5：倒车圆弧在离车位口 2.5m 处就转正，再沿轴线直倒，避免
#   车尾角扫到两侧停放车（离线矩形碰撞校核净距 >0.7m）。
_OV_PARK_REVERSE_SC5 = {
    **_OV_PARK_REVERSE,
    "PARK_ANGLED_LEAD": 2.5,
    "PARK_ANGLED_FORWARD_EXTRA": 0.0,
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
    # 日志 190543：最终停在车位中心偏西 0.35m（用户看到“车屁股偏左”）。
    # 横向预置 0.35 -> 0.10 让倒车终点向车位中心线靠 0.25m；
    # 剩下的横向/航向误差由 _lianxu_parallel_creep 停车后前移修正。
    "PARK_PARALLEL_TARGET_BIAS": 0.10,
    # 日志 164855：倒车速度到 1.9m/s 时转向迟滞让实际圆弧比规划大，
    # 车头右前角扫进前车左后角约 0.3m（停车后半段）。降到 0.9m/s
    # 减少跟踪滞后；本元素限时 200s，多用几秒不影响得分。
    "PARK_REVERSE_SPEED": 0.9,
}
# 平行泊车倒车起点整体沿车道回退 0.6m：车头不再扫到前方停放车后角。
SC2_PARALLEL_ALONG_BIAS = -0.6
# 场景4平行车位方向与S2相反，且车位在两辆停放车之间只有约 7.9m 空档。
# 日志 164855（frames_20261206_164855）显示：25s 停车过程中，22.3s
# 车头右前角扫进前车左后角约 0.3m（1Hz 帧之间插值估算），就是用户
# 看到的剐蹭。日志 190543 改成 -1.9/0.9m/s 后仍余 -0.11m，因此再把
# 整条 S 弯回退到 -2.4（比上一版再退 0.5m），估算最小间隙 +0.2m 左右。
# 倒车终点会比车位中心偏后约 0.5m，交给 _lianxu_parallel_creep 前移补正。
SC4_PARALLEL_ALONG_BIAS = -2.4
# 车尾段整体前移量：沿用了上一版 1.1，倒车终点落在车位中心后方，
# 由停车后的小幅前移收尾（见 _lianxu_parallel_creep）。
SC4_PARALLEL_TARGET_SHIFT = 1.1
# 圆弧仍按上面的横向偏置（避开前车），只把最终停车点向车位中心回 0.2m。
SC4_PARALLEL_TARGET_LATERAL = 0.2

# ---- 场景5路口长直线：按仿真实测重新标定的纵向参数 ----
# 日志 203259：throttle 0.50 -> +5.3~5.6m/s²，brake 0.19~0.26 ->
# -8.8~10.2m/s²（满油门约 11、满刹车约 45），执行器有明显滞后。
# 用速度 PD（实测加速度阻尼、不留积分）+ 分级横向限速，超速保护
# 只做软兜底，避免“深踩刹车 -> 掉到 0 -> 再冲高”的锯齿。
LX_ACCEL_FULL = 11.0         # m/s² @ throttle=1（实测）
LX_BRAKE_FULL = 45.0         # 巡航 PD 用（保守）
# 停车分支单独标定：日志 132326 的帧位移显示 6.18m/s 到 0 走 8.5m
# （约 2.25m/s²），当时 brk=0.09 —— 满刹车实际约 25。若仍按 45 换算，
# 每次停车刹车只实现一半，斑马线前刹不住、冲过停止线。
LX_STOP_BRAKE_FULL = 22.0    # m/s² @ brake=1（停车分支实测，留余量）
LX_SPEED_KP = 0.40           # 速度误差增益
LX_ACCEL_DAMP = 1.0          # 实测加速度阻尼（PD 的 D 项）
LX_ACCEL_CMD_MAX = 2.5       # 常规期望加速度限幅
LX_RECOVER_ACCEL_CMD_MAX = 4.0
LX_STOP_KP = 1.0             # target=0 时的制动增益
LX_OVER_MARGIN = 2.0         # 超速硬保护死区
LX_MAX_HARD_BRAKE = 0.10     # 超速硬保护最多 0.10（约 4.5m/s²）
LX_STEER_CAP = 0.35          # 直线保持最大舵角
LX_STEER_GAIN = 1.2          # 航向误差增益（每 rad）
LX_CROSS_GAIN = 0.04         # 横向偏差增益（每 m）
LX_STEER_RATE = 0.20         # 每步舵角变化上限
LX_RECOVER_D = 1.2           # |d| 超过即进入 recover
LX_RECOVER_HERR = math.radians(10.0)
LX_RECOVER_LOOKAHEAD = 18.0
LX_RECOVER_STEER_CAP_HI = 0.50    # v > 6
LX_RECOVER_STEER_CAP_MID = 0.65   # 3 < v <= 6
LX_RECOVER_STEER_CAP = 0.80       # v <= 3
LX_RECOVER_STEER_RATE = 0.35
LX_RECOVER_TIMEOUT = 10.0
LX_RECOVER_PROGRESS = 0.5
LX_RECOVER_HERR_PROGRESS = math.radians(5.0)  # 航向误差改善 5° 也算进展
LX_BLOCKER_SIDE = 2.2        # 只把本车道走廊内的静态障碍算挡路
LX_BLOCKER_AHEAD = 25.0

# ---- 场景5绿灯禁行：连续横向控制 + 失效安全（日志 102149） ----
# 旧逻辑在 |d|>1.2m / |herr|>10° 时把前视 14->18m、舵角上限 0.35->0.5/0.65/0.8
# 同时硬切换，纵向目标 8->4->2.5->2->0 也同步跳变，形成阈值极限环；
# recover 10s 无进展又把目标永久置 0，车停住后打舵不产生横摆 -> 自锁。
# 这里改用单一连续律：自适应前视 + 横摆阻尼 + 横摆率/侧向加速度物理限幅
# + 时间型转向速率限制，纵向用连续限速并保留 1m/s 蠕行回正能力。
# 转向->曲率按泊车标定近似 kappa≈steer/4.05（steer=1 对应 R≈4.05m）。
LX_GB_LATERAL_V2 = True          # 总开关，置 False 恢复旧横向逻辑
# 实跑 161856：5~8m/s 时 0.2 舵角就能产生 15~25°/s 横摆，一次修正直接冲过
# 中心线（d 到 ±5.9m）。这里把前视拉长、增益和横摆率上限大幅调低，
# 并把本段速度压到 5m/s；宁可慢一点，也不要再左右冲。
LX_GB_SPEED_CAP = 5.0            # 本元素最高目标速度
LX_GB_LOOK_MIN = 8.0
LX_GB_LOOK_GAIN = 1.2
LX_GB_LOOK_MAX = 20.0
LX_GB_LOOK_RECOVER_MIN = 10.0
LX_GB_LOOK_RECOVER_MAX = 24.0
LX_GB_K_PSI = 0.35               # 航向误差增益（每 rad）
LX_GB_K_D = 0.02                 # 横向偏差增益（每 m，d>0=车在路径左侧）
LX_GB_K_YAW = 0.20               # 横摆阻尼基准
LX_GB_YAW_RATE_MAX = 0.10        # rad/s，约 5.7°/s
LX_GB_LAT_ACCEL_MAX = 1.0        # m/s²
LX_GB_STEER_CAP_MIN = 0.06
LX_GB_STEER_CAP_MAX = 0.60
LX_GB_STEER_RATE_PS = 0.8        # 正常舵角变化上限（每秒）
LX_GB_STEER_RATE_RECOVER_PS = 0.6
LX_GB_RECOVER_D = 1.5            # 带迟滞的 recover 进入阈值
LX_GB_RECOVER_HERR = math.radians(15.0)
LX_GB_EXIT_D = 0.7
LX_GB_EXIT_HERR = math.radians(7.0)
LX_GB_EXIT_HOLD = 0.5
LX_GB_CAP_D_GAIN = 2.0           # 每 m 横向偏差降低的目标速度
LX_GB_CAP_H_GAIN = 0.10          # 每度航向误差降低的目标速度
LX_GB_CAP_MIN = 0.8
LX_GB_CREEP = 1.0                # 横向回正最小蠕行速度（基础目标>0.2 时）
LX_GB_CAP_SLEW_DOWN = 3.0        # 目标速度下降斜率（m/s²）
LX_GB_CAP_SLEW_UP = 1.5          # 目标速度上升斜率（m/s²）
LX_ABORT_CREEP = 1.0             # 旧 abort 路径的安全蠕行目标（不再置 0）
LX_MAX_FALLBACK_BRAKE = 0.10     # 路口限速兜底，约 4.5m/s²（原 0.35 太硬）

# 绿灯禁行（附件二场景5第6项）：第一个绿灯不通行，在停止线前等，红灯后
# 的第二个绿灯再通过，避免驶入被堵塞的路口；第二个绿灯里出口仍阻塞则
# 继续等，畅通即通过。single.downstream_blocked 只看停止线后 18m；实跑里
# 出口约 43m 处停着两辆车，基础逻辑没看到。这里把出口走廊扩到 50m、
# 横向 ±3m。
LX_GB_EXIT_HORIZON = 50.0
LX_GB_EXIT_LATERAL = 3.0
LX_GB_EXIT_SPEED = 0.8       # 障碍速度低于该值视为“阻塞”（对手车驶离后不再拦）
# 信号灯偶发丢帧宽限：日志 190301 在距停止线 5.7m、车速 6m/s 时
# sig=None 单帧，绿灯禁行的目标速度从 0 直接放回 8m/s，车以 7.8m/s
# 冲过停止线，最后堵在路口中间。丢失信号灯时沿用最近一次有效信号，
# 在宽限期内继续按“出口阻塞”拦停；宽限期只需覆盖执行器刹停时间。
LX_GB_SIG_HOLD = 2.0
# 绿灯禁行等待阶段接近：实跑执行器滞后明显（日志 192206：目标 5.3m/s 时
# 0.9s 内车速从 2.6 冲到 8.5，目标 0 后仍冲过停止线），运动学曲线跟不上。
# 等待不赶时间，按距离把目标速度压得很低，末段直接踩死刹车：
# 30m 内 ≤2.0m/s，12m 内 ≤1.2m/s，距停车点 1m 内硬制动。
LX_GB_WAIT_FAR = 30.0
LX_GB_WAIT_FAR_SPEED = 2.0
LX_GB_WAIT_NEAR = 12.0
LX_GB_WAIT_NEAR_SPEED = 1.2
LX_GB_WAIT_STOP_GAP = 1.0
# 上下坡驻车位置保持（日志 194916/200725）：按误差给油，并用有符号
# 前进速度阻尼。上一版用 |speed|>0.15 收油，车后滑时速度也是“大”，
# 结果放空刹车直接溜到坡底。这里用 vel_x/vel_y 投影出的 vfwd：
# 后滑（vfwd<0）时加大油门顶住，前进过快时收油/轻刹。
LX_HILL_STOP_DEADBAND = 0.03
LX_HILL_PUSH_MAX = 0.35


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
            notes=("后车以中心点计停在前车中心点 5m 处；速度/加速度为 0 "
                   "并保持 5s；变道不停车视为失败")),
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
    overrides={
        # 绿灯禁行：出口阻塞时停车等待，不再以 4m/s 蠕行探入路口。
        "INTERSECTION_SPEED": 8.0,
        "GREEN_BLOCK_CREEP_SPEED": 0.0,
        # 场景5连续转弯/环形转弯/环岛路段较长，日志里 109s/181s 偏慢，
        # 统一按场景3的加速参数跑，保证 200s 元素限时内完成。
        "LATERAL_ACCEL": 2.2,
        "CRUISE_SPEED": 14.5,
    },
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
            stop_error_scale=20.0, overrides=_OV_FOLLOW_SC5,
            notes=("上下坡跟随：与前车中心距 5m 停车，速度/加速度 0，"
                   "前车停 5s 后驶离；位置误差 20×max(e-0.2,0)")),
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
             overrides=_OV_PARK_REVERSE_SC5,
             notes="倒车入位（车头朝外），到达后保持5s"),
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


class LianxuStraightLongitudinal:
    """场景5路口长直线的纵向控制（按仿真实测执行器标定）。

    基础环假设满油门 2.5m/s²、满刹车 5m/s²，而日志 203259 实测约
    11/45m/s²，且执行器有明显滞后。这里用速度 PD（实测加速度作阻尼、
    不留积分）+ 分级横向限速；超速保护只做软兜底，避免深刹到 0。
    """

    def __init__(self):
        self.reset()

    def reset(self) -> None:
        self._t_prev: float | None = None
        self._last_speed: float | None = None
        self._thr = 0.0
        self._brk = 0.0
        self.accel_meas = 0.0
        self.eff_target: float | None = None

    def command(
        self,
        speed: float,
        target: float,
        now: float,
        lateral_error: float = 0.0,
        heading_error: float = 0.0,
    ) -> tuple[float, float]:
        v = abs(float(speed))
        target = max(0.0, float(target))
        ad = abs(float(lateral_error))
        ah = abs(float(heading_error))

        # 横向/航向分级限速：先降速再回正，避免贴着路肩蠕行。
        cap = target
        if ad > 10.0 or ah > math.radians(60.0):
            cap = 0.0
        elif ad > 8.0:
            cap = min(cap, 1.0)
        elif ad > 6.0:
            cap = min(cap, 1.5)
        elif ad > 4.0 or ah > math.radians(20.0):
            cap = min(cap, 2.0)
        elif ad > 2.5 or ah > math.radians(10.0):
            cap = min(cap, 2.5)
        elif ad > 1.2:
            cap = min(cap, 4.0)
        target_eff = min(target, cap)
        self.eff_target = target_eff

        # 实测加速度只用可信采样：dt 过小/过大或单帧速度变化 >12m/s 时
        # 视为平台重定位/执行器滞后，不参与求导（日志 102149 元素切换时
        # 速度 13.3->2.76 曾被旧逻辑当成 -10m/s² 并放大成速度锯齿）。
        # 允许 1Hz 采样（测试与实跑日志都有），但限幅 ±6、低通 0.25。
        if self._t_prev is None:
            dt = 1.0 / 30.0
        else:
            dt = float(now) - self._t_prev
        if self._last_speed is None:
            a_raw = 0.0
        elif 1.0 / 120.0 <= dt <= 1.5 and abs(v - self._last_speed) <= 12.0:
            a_raw = max(-8.0, min(8.0, (v - self._last_speed) / dt))
        else:
            a_raw = 0.0
        self.accel_meas += 0.35 * (a_raw - self.accel_meas)
        self._last_speed = v
        self._t_prev = float(now)

        recover = ad > 2.5 or ah > math.radians(10.0)
        if target_eff < 0.15:
            # 红灯/绿灯禁行停车：按加速度限幅刹停，绝不给油。
            # 减速度阻尼只保留“仍在加速”时的那一半：实测已经在减速时
            # 再减去 accel_meas 会削弱刹车，日志 104235 就是这样在停车点
            # 前 3m 只刹到 ~1m/s²，最后冲过斑马线。
            a_des = -LX_STOP_KP * v - max(self.accel_meas, 0.0)
            a_des = max(-LX_RECOVER_ACCEL_CMD_MAX, min(0.0, a_des))
            throttle = 0.0
            brake = -a_des / LX_STOP_BRAKE_FULL
            if v < 0.5:
                brake = 1.0
        else:
            err = target_eff - v
            a_des = LX_SPEED_KP * err - LX_ACCEL_DAMP * self.accel_meas
            if err > 0.0 and target_eff < 2.5:
                # 停车/蠕行阶段实测减速度不能再经阻尼变成额外油门：
                # 目标 0.5m/s 且 accel_meas 仍是 -2.5 时会把车从 0 弹到
                # 2.3m/s，直接冲过斑马线（日志 112921）。正常巡航/扰动
                # 恢复保持原阻尼律。
                a_des = min(a_des, LX_SPEED_KP * err)
            a_cap = (
                LX_RECOVER_ACCEL_CMD_MAX if recover else LX_ACCEL_CMD_MAX
            )
            a_des = max(-a_cap, min(a_cap, a_des))
            if a_des >= 0.0:
                throttle, brake = a_des / LX_ACCEL_FULL, 0.0
            else:
                throttle, brake = 0.0, -a_des / LX_BRAKE_FULL

            # 超速硬保护只做兜底：正常情况下 PD 自己收油。
            over = v - (target_eff + LX_OVER_MARGIN)
            if over > 0.0:
                throttle = 0.0
                brake = max(
                    brake, min(LX_MAX_HARD_BRAKE, 0.02 * over)
                )

        # 执行器速率限幅 + 油门/刹车互斥。
        thr_lo = max(0.0, self._thr - 0.15)
        thr_hi = min(1.0, self._thr + 0.15)
        throttle = max(thr_lo, min(thr_hi, throttle))
        brk_lo = max(0.0, self._brk - 0.20)
        brk_hi = min(1.0, self._brk + 0.20)
        brake = max(brk_lo, min(brk_hi, brake))
        if throttle > 0.02:
            brake = 0.0
        if brake > 0.02:
            throttle = 0.0
        self._thr = throttle
        self._brk = brake
        return throttle, brake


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
        _lianxu_creep_started = None
        _lianxu_creep_logged = False
        _lx_mode = "base"
        _lx_guard = "off"
        _lx_d = 0.0
        _lx_herr = 0.0
        _lx_steer = 0.0
        _lx_recover_since = None
        _lx_recover_d0 = 0.0
        _lx_recover_h0 = 0.0
        _lx_recover_abort = False
        _lx_long_active = False
        _lx_long_scene = ""
        _lx_long_t = None
        _lx_trace_t = -9.0
        _lx_trace_state = None
        # 绿灯禁行专用连续横向控制状态
        _lx_lateral_active = False
        _lx_gb_scene = ""
        _lx_gb_last_t = None
        _lx_gb_last_yaw = None
        _lx_gb_yaw_rate = 0.0
        _lx_gb_recover = False
        _lx_gb_exit_hold = 0.0
        _lx_gb_cap_slew = None
        _lx_gb_warned = False
        _lx_gb_cleared = False
        _lx_gb_d_stop = 0.0
        _lx_gb_blocked = False
        _lx_gb_seen_red = False
        _lx_gb_sig_cache = None
        _lx_gb_sig_scene = ""
        _lx_gb_sig_t = -1.0
        # 本元素锁存的入口停止线 + 是否已越线：不跟随平台中途重选
        # 的灯/停止线，避免 `_sig_latch_passed` 提前置位放行。
        _lx_gb_line_s = None
        _lx_gb_passed = False
        _lx_gb_hard_stop = False

        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self._lx_long = LianxuStraightLongitudinal()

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
                    # 用停车排方向代替自车当前航向再算倒车几何。自车从西侧
                    # 远处进场时航向偏南 17°，车道法向被巨大的 x 距离带反，
                    # 倒车起点会算到停车排南侧 (2468.9,-1008.5)，前进段正好
                    # 压过西侧停放车 (2461,-1004.6)（日志 20261210_161331：
                    # 油门 1.0 卡在 x=2457.8 60s）。换成停车排方向后倒车
                    # 起点落在北侧通道，前进段从停放车北侧绕过。
                    # 场景1/3 已调好，保持原样。
                    row_yaw = None
                    if self.lianxu_scenario_idx == 5:
                        if self._lx_park_slot(msg, goal_point) is None:
                            # 车位还没进感知：先不锁存，否则会锁成车头进入的
                            # 正向前进路径，之后再也切不回倒车。
                            return None
                        row_yaw = self._lx_park_row_yaw(msg, goal_point)
                    if row_yaw is not None:
                        # 用只读代理传入“停车排方向”，不改动真实 msg。
                        proxy = SimpleNamespace(
                            pose_gnss=SimpleNamespace(
                                pos_x=x, pos_y=y,
                                ori_z=-math.degrees(row_yaw),
                            ),
                            obstacles=msg.obstacles,
                        )
                        reverse_path = self._angled_park_path(proxy, goal_point)
                    else:
                        reverse_path = self._angled_park_path(msg, goal_point)
                    if reverse_path is not None:
                        bias = (
                            SC5_PARK_LATERAL_BIAS
                            if self.lianxu_scenario_idx == 5
                            else SC1_PARK_LATERAL_BIAS
                        )
                        self._apply_park_lateral_bias(bias)
                        bias_text = (
                            f"，横向补偿 {bias:+.2f}m" if bias else ""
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

        def _lx_park_slot(self, msg, goal_point):
            """返回离目标点最近（<3m）的 PARKING_SLOT 障碍物，没有则 None。"""
            if goal_point is None:
                return None
            slot = None
            best = float("inf")
            slot_type = getattr(single.ObstacleType, "PARKING_SLOT", None)
            for ob in getattr(msg, "obstacles", []) or []:
                if slot_type is not None and ob.type != slot_type:
                    continue
                d = math.hypot(
                    float(ob.pos_x) - goal_point[0],
                    float(ob.pos_y) - goal_point[1],
                )
                if d < 3.0 and d < best:
                    best = d
                    slot = ob
            return slot

        def _lx_park_row_yaw(self, msg, goal_point):
            """停车排方向（rad）：车位两侧停放车辆中心连线。

            从远处进场时自车航向可能偏 15~20°，用它当车道方向会把
            车道法向判反；停车排方向是固定的，更可靠。样本不足返回 None。
            """
            slot = self._lx_park_slot(msg, goal_point)
            if slot is None:
                return None
            cx, cy = float(slot.pos_x), float(slot.pos_y)
            pts: list[tuple[float, float]] = []
            for ob in getattr(msg, "obstacles", []) or []:
                if not single.is_vehicle(ob):
                    continue
                if math.hypot(float(ob.vel_x), float(ob.vel_y)) > 0.5:
                    continue
                rx, ry = float(ob.pos_x) - cx, float(ob.pos_y) - cy
                if math.hypot(rx, ry) <= 9.0:
                    pts.append((rx, ry))
            if len(pts) < 2:
                return None
            n = float(len(pts))
            mx = sum(p[0] for p in pts) / n
            my = sum(p[1] for p in pts) / n
            sxx = sum((p[0] - mx) ** 2 for p in pts)
            syy = sum((p[1] - my) ** 2 for p in pts)
            sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
            ang = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
            vx, vy = math.cos(ang), math.sin(ang)
            fwd = single.ego_yaw(msg)
            if vx * math.cos(fwd) + vy * math.sin(fwd) < 0.0:
                vx, vy = -vx, -vy
            return math.atan2(vy, vx)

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
            if (
                self.lianxu_scenario_idx == 5
                and "上下坡" in str(self.scene_name)
            ):
                self._lianxu_hill_drop_bad_filter()
            result_target, waiting = super()._follow_constraint(
                msg, path, ego_s, speed, target,
                goal_remaining, ignore_static,
            )
            if (
                self.lianxu_scenario_idx == 4
                and "紧急停止" in str(self.scene_name)
            ):
                # 附件二 2.4：后车以中心点计停在前车中心点 5m 处。
                # 前车停住后以 0.4m/s 匀速靠近；日志里中心距 5.12m 停车时
                # 距平台指定点还剩 0.29m，会扣 0.9 分，故阈值收到 5.03m
                # （goal_dist 约 0.2m），两项都在 0.2m 容差内。
                if self._gap_f is not None:
                    if self._gap_f <= self.cfg.EMERGENCY_GAP + 0.03:
                        return 0.0, True
                    if (self._lead_speed_f or 0.0) < 0.5:
                        return 0.4, False
                return result_target, waiting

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

        def _lianxu_hill_drop_bad_filter(self) -> None:
            """上下坡驻车：丢掉被平台坏样本污染的跟车滤波状态。

            日志 20261209_132902（元素 7/14）：15.5s 帧对手车速度被发成
            4546m/s，single 的 0.25 低通把 `_lead_speed_f` 拉到 -800 多；
            17.5s 时跟车目标 v = lead_v + 0.35·gap_err + 0.5·rel_v 变成
            大负数被 clamp 到 0，车速 1s 内 14.45→7.08，下一帧滤波恢复
            后又放到 11.26 重新加速，停车被拖到 24.6s（元素共 28.2s）。
            这里在进入跟车约束前检查上一帧的滤波值：超出物理范围就清空，
            让基础控制器用本帧原始观测重新初始化，目标不再被带成 0。
            """
            speed_bad = (
                self._lead_speed_f is not None
                and not (-0.5 <= self._lead_speed_f <= 30.0)
            )
            gap_bad = (
                self._gap_f is not None
                and not (0.0 < self._gap_f <= 200.0)
            )
            if speed_bad or gap_bad:
                self._gap_f = None
                self._lead_speed_f = None

        def _signal_constraint(
            self, msg, path, measure_path, measure_s, ego_s, speed, target
        ):
            # 场景4红绿灯路口按“车辆跟随”处理：不再单独按信号灯拦停，
            # 由跟车约束跟随前车通过，避免红灯停车点/出口甩头。
            if self.lianxu_scenario_idx == 4 and "十字路口" in str(self.scene_name):
                self._last_signal = None
                return target, False
            # 绿灯禁行：信号约束完全由 _lx_gb_signal_constraint 接管。
            # 先关掉基础控制器的“首绿蠕行等下一个红灯”行为，改由
            # _lx_gb_signal_constraint 用自己的 _lx_gb_seen_red 状态实现
            # “第一个绿灯不通行、等第二个绿灯再走”；调用 super 只为取到
            # _last_signal / _sig_latch_passed 等状态。
            is_gb = (
                self.lianxu_scenario_idx == 5
                and self.kind == single.SceneKind.INTERSECTION
                and "禁行" in str(self.scene_name)
            )
            if is_gb:
                self._gb_seen_red = True
            result, waiting = super()._signal_constraint(
                msg, path, measure_path, measure_s, ego_s, speed, target
            )
            if is_gb:
                result, waiting = self._lx_gb_signal_constraint(
                    msg, measure_path, measure_s, speed, target
                )
            return result, waiting

        def _lx_gb_signal_constraint(
            self, msg, measure_path, measure_s, speed, target
        ):
            """绿灯禁行：第一个绿灯不通行，等第二个绿灯再通过，避免堵塞。

            规则（附件二 2.25 / 连续场景5 元素6）：
            - 红灯车头需停在停止线 0~3m 内，否则扣 20；
            - 绿灯驶入路口妨碍交通扣 20×v；
            - 对手车辆“短暂停留后驶离或消失，之后选手车辆可继续通行”。

            策略：第一个绿灯（还没见过红灯）一律在停止线前等，等红灯后
            的第二个绿灯再走；第二个绿灯里若出口仍阻塞则继续等，畅通即
            通过。停稳即放行，不再需要“停稳 1s”这类容易卡死的判定。
            停止线以本元素首次见灯时的线为准锁存，不跟随平台中途重选；
            临近路口信号灯短时丢帧也不放行。
            """
            cfg = self.cfg
            self._lx_gb_hard_stop = False
            signal = self._last_signal
            now = float(
                getattr(getattr(msg, "scene_status", None), "used_time", 0.0)
                or 0.0
            )
            scene = str(self.scene_name)
            half = self._half_length(msg)
            if signal is not None:
                self._lx_gb_sig_cache = signal
                self._lx_gb_sig_scene = scene
                self._lx_gb_sig_t = now
                # 首见灯时锁存入口停止线，之后不再跟随平台重选的灯/线。
                # 日志 191536：接近路口时 find_signal 换了一条更近的线，
                # 基础控制器的 _sig_latch_passed 在车头距入口线还有约
                # 7m 时就被置位，绿灯禁行直接放行，车以 8m/s 冲过停止线
                # 后堵在路口中间。这里用自己的锁存线判断是否越线。
                if self._lx_gb_line_s is None:
                    self._lx_gb_line_s = float(signal.s_stop_line)
            else:
                # 停止线前丢灯不能把等待放行（日志 190301）：沿用最近一次
                # 有效信号，在宽限期内继续做出口阻塞判断并刹停。
                cached = self._lx_gb_sig_cache
                if (
                    cached is not None
                    and self._lx_gb_sig_scene == scene
                    and 0.0 <= now - self._lx_gb_sig_t <= LX_GB_SIG_HOLD
                ):
                    signal = cached
            line = self._lx_gb_line_s
            if line is not None and measure_s + half > line:
                # 车头越过本元素锁存的入口线：绿灯驶入后必须清空路口。
                self._lx_gb_passed = True
            if self._lx_gb_passed:
                return target, False
            if signal is None:
                # 丢灯超过宽限期：已见过红灯且尚未越线时，仍按锁存的
                # 停止线判断出口；出口阻塞就继续等，不能因为灯消失就
                # 自动放行（正是“闯绿灯堵路口”的入口）。
                cached = self._lx_gb_sig_cache
                if (
                    line is not None
                    and cached is not None
                    and self._lx_gb_sig_scene == scene
                    and self._lx_gb_seen_red
                ):
                    s_stop = line - cfg.STOP_LINE_MARGIN - half
                    d_stop = s_stop - measure_s
                    self._lx_gb_d_stop = d_stop
                    blocked = self._lx_exit_blocked(
                        msg, measure_path, line + 1.0
                    )
                    self._lx_gb_blocked = blocked
                    cached_state = getattr(cached.state, "name", "")
                    if cached_state in ("RED", "YELLOW") or blocked:
                        self._lx_gb_cleared = False
                        return self._lx_gb_stop_approach(
                            speed, target, d_stop
                        )
                return target, False
            state = getattr(signal.state, "name", "")
            if line is None:
                line = float(signal.s_stop_line)
                self._lx_gb_line_s = line

            # 停车点：车头停在停止线前 STOP_LINE_MARGIN(1.5m)，落在规则
            # 0~3m 内；不再用 ZEBRA_STOP_GAP(3.0m) 贴到边界外。
            s_stop = line - cfg.STOP_LINE_MARGIN - half
            d_stop = s_stop - measure_s
            self._lx_gb_d_stop = d_stop

            if state in ("RED", "YELLOW"):
                # 红灯/黄灯：记录已见过红灯，并在停止线前等待。
                self._lx_gb_seen_red = True
                self._lx_gb_blocked = False
                self._lx_gb_cleared = False
                return self._lx_gb_stop_approach(speed, target, d_stop)

            # 绿灯：第一个绿灯不通行，等第二个绿灯，避免驶入堵塞路口。
            blocked = self._lx_exit_blocked(
                msg, measure_path, line + 1.0
            )
            self._lx_gb_blocked = blocked
            if not self._lx_gb_seen_red:
                if not self._lx_gb_warned:
                    self._lx_gb_warned = True
                    logger.info("[绿灯禁行] 第一个绿灯不通行，等第二个绿灯")
                self._lx_gb_cleared = False
                return self._lx_gb_stop_approach(speed, target, d_stop)

            # 第二个绿灯：出口仍阻塞继续等，畅通则通过。
            if blocked:
                if not self._lx_gb_warned:
                    self._lx_gb_warned = True
                    logger.info(
                        "[绿灯禁行] 出口 %.0fm 内仍阻塞，继续等待",
                        LX_GB_EXIT_HORIZON,
                    )
                self._lx_gb_cleared = False
                return self._lx_gb_stop_approach(speed, target, d_stop)
            self._lx_gb_warned = False
            self._lx_gb_cleared = True
            return target, False

        def _lx_gb_stop_approach(self, speed, target, d_stop):
            """停止线前等待：低速分级接近 + 末段硬制动，车头不越斑马线。

            执行器滞后明显（日志 192206：目标 5.3m/s 时 0.9s 内车速从
            2.6 冲到 8.5，目标 0 后又冲过停止线），按运动学曲线接近
            来不及。等待阶段不赶时间，按距离把目标速度压得很低：
            - 30m 内 ≤2.0m/s，12m 内 ≤1.2m/s；
            - 距停车点 1m 内目标 0，并由纵向控制直接踩死刹车。
            停车点仍是车头距停止线 STOP_LINE_MARGIN(1.5m)，保证红灯
            时仍落在 0~3m 判定范围内。
            """
            self._lx_gb_hard_stop = d_stop <= LX_GB_WAIT_STOP_GAP
            if d_stop <= LX_GB_WAIT_STOP_GAP:
                return 0.0, True
            if d_stop <= LX_GB_WAIT_NEAR:
                allow = LX_GB_WAIT_NEAR_SPEED
            elif d_stop <= LX_GB_WAIT_FAR:
                allow = LX_GB_WAIT_FAR_SPEED
            else:
                allow = LX_GB_SPEED_CAP
            # 已经明显超速时先刹到目标以下，避免电门迟滞继续往上冲。
            if speed > allow + 0.8:
                return 0.0, True
            return min(float(target), allow), True

        def _hill_hold(self, msg):
            """上下坡驻车位置保持：按误差给油 + 有符号前进速度阻尼。

            基础实现后退 >2cm 就给固定油门，坡上会一冲一停；上一版用
            |速度|>0.15 收油，车后滑时速度也是“大”，反而放空刹车溜到
            坡底（日志 200725：x 从 2387 退到 2215）。这里用
            vel_x/vel_y 投影出的有符号前进速度 vfwd：
            - 后滑（vfwd<0）时加大油门，顶住下滑；
            - 前进过快时收油/轻刹，避免冲过停车点；
            - 到点 3cm 内只用刹车。
            """
            if (
                self.lianxu_scenario_idx != 5
                or "上下坡" not in str(self.scene_name)
                or self._hold_point is None
            ):
                return super()._hill_hold(msg)
            x = float(msg.pose_gnss.pos_x)
            y = float(msg.pose_gnss.pos_y)
            yaw = single.ego_yaw(msg)
            hx, hy = self._hold_point
            dx, dy = hx - x, hy - y
            along = dx * math.cos(yaw) + dy * math.sin(yaw)
            dist = math.hypot(dx, dy)
            error = dist if along >= 0.0 else -dist
            vfwd = (
                float(getattr(msg.pose_gnss, "vel_x", 0.0) or 0.0)
                * math.cos(yaw)
                + float(getattr(msg.pose_gnss, "vel_y", 0.0) or 0.0)
                * math.sin(yaw)
            )
            if error <= LX_HILL_STOP_DEADBAND:
                return 0.0, 1.0
            throttle = 0.10 + 1.2 * error - 1.5 * vfwd
            if throttle > 0.0:
                return min(LX_HILL_PUSH_MAX, throttle), 0.0
            # 已经往前冲过头：轻刹，避免在停车点两侧来回摆。
            if vfwd > 0.1:
                return 0.0, min(0.6, 0.2 + 0.4 * vfwd)
            return 0.0, 0.0

        def _second_stop_constraint(
            self, msg, measure_path, measure_s, speed, target
        ):
            """绿灯禁行元素禁用两段式斑马线→停止线停车。

            该元素由 _lx_gb_signal_constraint 直接停在停止线前（0~3m），
            再叠加基础控制器的两段停车会在斑马线处多停一次、并与出口
            阻塞判断打架，导致停点漂到 3m 边界外或迟迟不放行。
            """
            if (
                self.lianxu_scenario_idx == 5
                and self.kind == single.SceneKind.INTERSECTION
                and "禁行" in str(self.scene_name)
            ):
                return target, False
            return super()._second_stop_constraint(
                msg, measure_path, measure_s, speed, target
            )

        def _lx_exit_blocked(self, msg, path, s_from):
            """停止线后 LX_GB_EXIT_HORIZON 内、本车道走廊是否有静止障碍。"""
            ego_id = int(getattr(msg.main_vehicle, "id", -1))
            non_blocking = getattr(single, "NON_BLOCKING_TYPES", set())
            for ob in getattr(msg, "obstacles", []) or []:
                if getattr(ob, "type", None) in non_blocking:
                    continue
                if int(getattr(ob, "id", -1)) == ego_id:
                    continue
                vx = float(getattr(ob, "vel_x", 0.0) or 0.0)
                vy = float(getattr(ob, "vel_y", 0.0) or 0.0)
                if math.hypot(vx, vy) >= LX_GB_EXIT_SPEED:
                    continue
                s, d, _ = path.project(
                    float(ob.pos_x), float(ob.pos_y)
                )
                ds = s - s_from
                if 0.0 <= ds <= LX_GB_EXIT_HORIZON and abs(d) <= LX_GB_EXIT_LATERAL:
                    return True
            return False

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

            # 红灯只在到达停车点后锁死，防止灯光切换瞬间溜线。
            # 旧条件写成 d_stop > 1 就刹停，等于一看到红灯（检测距离
            # 120m）就在原地停住：日志 161137 的场景3因此在 x=1610.8
            # （距灯 116m）和 x=1666（距灯 61m）各停死一次，元素 5~8
            # 全部没跑到。远处红灯交给 _signal_constraint 按刹车距离接近。
            signal = self._last_signal
            gb_passed = (
                self.lianxu_scenario_idx == 5
                and "禁行" in str(self.scene_name)
                and getattr(self, "_lx_gb_passed", False)
            )
            if (
                signal is not None
                and getattr(signal.state, "name", "") == "RED"
                and not gb_passed
            ):
                d_line = float(getattr(signal, "distance_to_stop", 0.0) or 0.0)
                stop_gap = self.cfg.STOP_LINE_MARGIN + self._half_length(msg)
                # 只拦“车头还没越线”的情况：d_line 是车中心到停止线，
                # 车头越线时 d_line < half_length。已经驶入路口后即使
                # 中途转红也必须继续清空路口，不能停在路口中间或第二条
                # 斑马线上（日志 193514：d_line=-33.6 仍被拦停）。
                if self._half_length(msg) - 0.5 < d_line <= stop_gap + 0.8:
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

        def _lx_ov_route_scan(self, msg, x, y):
            """扫描超车目标车道（左侧高速车道）与原车道的前方车辆。

            返回 (blocked, flow_speed, lane_clear)：
                blocked    -- 目标车道前方 45m 内有低速/静止车（如终点前的
                              停驶车，日志 20261210_155221 在 y≈-910）
                flow_speed -- 原车道最近前车速度（无则 None），回正时按它减速
                lane_clear -- 原车道自车附近（±7m）没有并排车辆
            """
            blocked = False
            flow = None
            lane_clear = True
            route = self._static_path
            if route is None or route.is_empty:
                return blocked, flow, lane_clear
            rs, _rd, ridx = route.project(
                x, y, hint=getattr(self, "_route_hint", None)
            )
            self._route_hint = ridx
            best_ds = None
            for ob in msg.obstacles:
                if not single.is_vehicle(ob):
                    continue
                os_, od_, _ = route.project(
                    float(ob.pos_x), float(ob.pos_y), hint=ridx
                )
                ds = os_ - rs
                spd = math.hypot(float(ob.vel_x), float(ob.vel_y))
                if abs(ds) < 7.0 and abs(od_) < 1.8:
                    lane_clear = False
                if 0.0 < ds < 45.0 and abs(od_) < 1.8:
                    if best_ds is None or ds < best_ds:
                        best_ds = ds
                        flow = spd
                if (
                    0.0 < ds < 45.0
                    and abs(od_ - self.cfg.OVERTAKE_OFFSET) < 1.8
                    and spd < 1.0
                ):
                    blocked = True
            return blocked, flow, lane_clear

        def _lx_ov_should_return(self, blocked, lane_clear):
            """终点前或超车道被堵时，提前平顺回到原车道。

            原车道（x≈2994.8）才是终点所在车道；日志 20261210_155221
            在 y≈-883 处，左车道前方 26m 出现停驶车，而偏移路径到
            rs+130 会自动回正，正好并到原车道前车尾部 4.4m，追尾后
            甩头。这里提前（终点 78m 内 / 左车道 45m 内有停驶车）开始
            回正，并降到原车道车流速度。
            """
            gd = self._goal_dist
            if blocked:
                return True
            return gd is not None and gd < 78.0 and lane_clear

        def _overtake_path(self, msg, path, ego_s, x, y, sim_now):
            """复杂路况超车：世界锁定的横向偏移 + 车头附近局部窗口。

            不能用每帧重生成的 19m 局部轨迹做偏移（目标随车头前移，车会
            一路往左漂）；也不能把整条 4.7km 静态路线直接交给纯追踪。
            这里车没摆正前不触发超车，触发后沿用 super 的静态路线偏移段，
            只裁出车头附近约 90m 的窗口参与跟踪。终点前/超车道被堵时
            主动平顺回正，避免偏移路径自动回正时扎进前车尾部。
            """
            if "复杂" not in str(self.scene_name):
                return super()._overtake_path(
                    msg, path, ego_s, x, y, sim_now
                )

            blocked, flow, lane_clear = self._lx_ov_route_scan(msg, x, y)
            should_return = self._lx_ov_should_return(blocked, lane_clear)

            rd = 0.0
            heading_err = 0.0
            if not self._overtake_active:
                if should_return:
                    # 终点前/超车道被堵：不再发起超车，留在原车道。
                    self._lx_ov_hint = None
                    self._lx_ov_returning = False
                    self._lx_ov_ret_scale = 1.0
                    return path, ego_s, 0.0, False
                route = self._static_path
                if route is not None and not route.is_empty:
                    rs, rd, _idx = route.project(
                        x, y, hint=getattr(self, "_route_hint", None)
                    )
                    self._route_hint = _idx
                    route_heading = route.heading_at(rs)
                    heading_err = abs(
                        single.wrap_angle(single.ego_yaw(msg) - route_heading)
                    )
                    # 静止车阵里车会被静态障碍顶偏 2~3m，1.0/20° 太严导致
                    # 永远摆不正、卡死 200s（日志 165552）。放宽到 3.0/35°。
                    if abs(rd) > 3.0 or heading_err > math.radians(35.0):
                        self._lx_ov_diag(msg, ego_s, "pre", rd, heading_err, path)
                        return path, ego_s, 0.0, False

            # 注意 super 返回的是四元组 (path, s, d, overtaking)，
            # 不是 Path 对象；日志 20261210_132307 就是把它当 Path 用，
            # 触发超车瞬间抛 AttributeError，车失控撞上前车。
            res_path, res_s, res_d, res_active = super()._overtake_path(
                msg, path, ego_s, x, y, sim_now
            )
            if not self._overtake_active:
                # 退出后清掉窗口内提示，下次触发重新做全段投影。
                self._lx_ov_hint = None
                self._lx_ov_returning = False
                self._lx_ov_ret_scale = 1.0
                self._lx_ov_diag(msg, ego_s, "super", rd, heading_err, path)
                return res_path, res_s, res_d, res_active

            # 一旦开始回正就锁存到完成：障碍车检测会因目标抖动而时有时无，
            # 若中途撤回“回正”，scale 会 0.57→0.07→1.0 来回跳，路径跟着甩。
            returning_latched = bool(getattr(self, "_lx_ov_returning", False))
            if returning_latched:
                do_return = True
            elif blocked and not lane_clear:
                # 超车道被堵、但原车道正好有并排车：先减速落到它后面，
                # 等 ±7m 让出空当再并线，避免横移时刮到它。
                self._overtake_speed_cap = min(
                    float(self._overtake_speed_cap), 4.0
                )
                do_return = False
            else:
                do_return = should_return

            if do_return:
                # 主动平顺回正：scale 从 1 线性降到 0（约 2.5s），同时按
                # 原车道前车速度减速，保证并入原车道时有足够间距。
                # 注意 super 每帧会把 _overtake_scale 重置为 1，所以回正
                # 进度必须自己记在 _lx_ov_ret_scale 上。
                if not getattr(self, "_lx_ov_returning", False):
                    self._lx_ov_returning = True
                    self._lx_ov_ret_scale = max(float(self._overtake_scale), 0.02)
                    self._lx_ov_ret_last = sim_now
                dt = sim_now - getattr(self, "_lx_ov_ret_last", sim_now)
                dt = min(max(dt, 1.0 / 120.0), 0.25)
                self._lx_ov_ret_last = sim_now
                self._lx_ov_ret_scale = max(
                    0.0, self._lx_ov_ret_scale - dt / 2.5
                )
                cap = 10.0 if flow is None else max(6.0, flow + 1.0)
                self._overtake_speed_cap = min(
                    float(self._overtake_speed_cap), cap
                )
                # 回正后仍按车流速度巡航，避免一退出超车就加速追上原车道
                # 前车（日志里退出后跟车目标从 6 跳到 12.7，又贴上去）。
                self._speed_cap = (
                    cap if self._speed_cap is None
                    else min(float(self._speed_cap), cap)
                )
                self._overtake_scale = self._lx_ov_ret_scale
                if self._lx_ov_ret_scale <= 0.01:
                    self._overtake_scale = 0.0
                    self._overtake_active = False
                    self._lx_ov_returning = False
                    self._lx_ov_hint = None
                    return path, ego_s, 0.0, False
                base = self._static_path
                if (
                    base is not None
                    and not base.is_empty
                    and getattr(self, "_overtake_use_route", False)
                ):
                    off = self.cfg.OVERTAKE_OFFSET * self._lx_ov_ret_scale
                    res_path = base.offset_path(
                        self._overtake_route_start,
                        self._overtake_route_end,
                        off,
                        ramp=self._overtake_ramp_use,
                    )
                    self._lx_ov_hint = None
                    res_s, res_d, _ridx = res_path.project(x, y)
            else:
                self._lx_ov_returning = False
                self._lx_ov_ret_scale = 1.0

            # 不能用每帧从车头重新生成的 19m 局部轨迹做偏移：偏移目标会
            # 跟随车头一起前移，车就一路往左漂。日志 20261210_111409 里
            # 目标只 +3.3m，车却冲到 x=3003（越过中线 x=3000 三米），随后
            # 满舵左右摆，最后停在障碍车后 4.5m 没超过去（距终点还有 64m）。
            # super 的偏移段锁在静态路线的世界坐标上（_overtake_route_start
            # / _overtake_route_end），这里只把它裁成车头附近约 90m 的
            # 局部窗口使用，既保留世界锁定几何，又避免整条 4.7km 路线
            # 参与后续投影而跳段。
            p_s, _p_d, p_idx = res_path.project(
                x, y, hint=getattr(self, "_lx_ov_hint", None)
            )
            self._lx_ov_hint = p_idx
            lo = max(0.0, p_s - 12.0)
            hi = min(res_path.length, p_s + 90.0)
            if hi - lo < 2.0:
                return res_path, res_s, res_d, res_active
            pts = []
            s = lo
            while s < hi:
                pts.append(res_path.point_at(s))
                s += 0.75
            pts.append(res_path.point_at(hi))
            local = single.Path(pts)
            if local.is_empty:
                return res_path, res_s, res_d, res_active
            new_s, new_d, idx = local.project(x, y)
            self._hint = idx
            return local, new_s, new_d, True

        def _lx_ov_diag(self, msg, ego_s, stage, rd, heading_err, path):
            now = float(
                getattr(getattr(msg, "scene_status", None), "used_time", 0.0)
                or 0.0
            )
            if now - getattr(self, "_lx_ov_diag_t", -9.0) < 3.0:
                return
            self._lx_ov_diag_t = now
            find_leads_fn = getattr(single, "find_leads", None)
            leads = (
                find_leads_fn(msg, path, ego_s, self.cfg)
                if find_leads_fn else []
            )
            lead = leads[0] if leads else None
            logger.info(
                "[复杂超车] %s 未触发：rd=%.2f herr=%.1f° 前车=%s gap=%.1f speed=%.1f",
                stage,
                rd,
                math.degrees(heading_err),
                ("#" + str(getattr(lead.obstacle, "id", "?"))) if lead else "无",
                float(lead.gap) if lead else -1.0,
                float(lead.speed) if lead else -1.0,
            )

        def step(self, msg):
            vc = super().step(msg)
            creep = self._lianxu_parallel_creep(msg)
            if creep is not None:
                return creep
            vc = self._lianxu_straight_mode(msg, vc)
            vc = self._lianxu_intersection_long(msg, vc)
            # 路口限速兜底：不要带着巡航速度冲进十字路口，否则绿灯
            # 剩余时间不够时会闯红灯，随后在路口出口左右甩头。
            if (
                self.kind == single.SceneKind.INTERSECTION
                and not self._lx_long_active
            ):
                speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
                cap = float(self.cfg.INTERSECTION_SPEED)
                if speed > cap + 0.8:
                    vc.throttle = 0.0
                    vc.brake = max(float(vc.brake), LX_MAX_FALLBACK_BRAKE)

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
            self._lianxu_trace(msg, vc)
            return vc

        def _lianxu_parallel_creep(self, msg):
            """S4 平行泊车收尾：倒车脚本结束后低速前移，摆正并对准检查点。

            日志 190543：倒车结束时车身在车位中心偏西 0.35m、航向偏 5.4°，
            平台一直不判定到达，视觉上就是“车屁股偏左”。倒车圆弧已整体
            回退用于避开前车，这里用一次低速直行把车拉回检查点并摆正。
            """
            if (
                self.lianxu_scenario_idx != 4
                or self.kind != single.SceneKind.PARK
                or "平行" not in str(self.scene_name)
                or self.hold_start is None
            ):
                return None
            status = getattr(msg, "scene_status", None)
            end = getattr(status, "end_point", None) if status is not None else None
            if end is None:
                return None
            gx, gy = single.xy(end)
            x = float(msg.pose_gnss.pos_x)
            y = float(msg.pose_gnss.pos_y)
            yaw = single.ego_yaw(msg)

            # 车位轴向：优先用 PARKING_SLOT 障碍物的朝向，退化为泊车起始航向。
            axis = self._lianxu_slot_axis(msg, (gx, gy))
            if axis is None:
                axis = self._park_final_yaw
            if axis is None:
                return None
            if math.cos(axis - yaw) < 0.0:
                axis += math.pi

            ex, ey = gx - x, gy - y
            ax, ay = math.cos(axis), math.sin(axis)
            e_along = ex * ax + ey * ay
            e_lat = -ex * ay + ey * ax
            yaw_err = single.wrap_angle(axis - yaw)
            speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
            sim_now = float(getattr(status, "used_time", 0.0) or 0.0)

            # 已经对准：交回原控制器保持 5s。
            if (
                abs(e_lat) < 0.08
                and abs(yaw_err) < math.radians(1.5)
                and -0.10 < e_along < 0.10
                and speed < 0.12
            ):
                return None
            # 只有倒车停在检查点前方 1.8m 内、且还没过点时做收尾。
            if not (-0.25 < e_along <= 1.8) or abs(e_lat) > 0.8:
                return None
            if self._lianxu_creep_started is None:
                self._lianxu_creep_started = sim_now
            if sim_now - self._lianxu_creep_started > 12.0:
                # 兜底：12s 还没摆正就停车，避免一直蠕行错过 5s 保持判定。
                return None
            if not self._lianxu_creep_logged:
                self._lianxu_creep_logged = True
                logger.info(
                    "[泊车] 倒车收尾偏 %.2fm/%.1f°，低速前移对准检查点",
                    math.hypot(e_along, e_lat),
                    math.degrees(yaw_err),
                )

            # 目标航向沿车位轴向：横向偏差向右/左修，航向偏差反向打舵。
            steer = -max(-0.9, min(0.9, 1.6 * e_lat + 2.2 * yaw_err))
            v_target = 0.35 if abs(e_lat) > 0.06 or abs(yaw_err) > math.radians(1.2) else 0.15
            throttle, brake = self.longitudinal.command(speed, v_target, sim_now)
            vc = single.VehicleControl()
            vc.gear = single.GearMode.DRIVE
            vc.throttle = throttle
            vc.brake = brake
            vc.steering = steer
            return vc

        def _lx_green_block_lateral(self, msg, vc, *, road_guard: bool = False):
            """路口连续横向控制（绿灯禁行、十字/丁字路口通行共用）。

            旧 _lianxu_straight_mode 在 |d|>1.2m / |herr|>10° 处把前视
            14->18m、舵角上限 0.35->0.5/0.65/0.8 硬切换，纵向目标
            8->4->2.5->2->0 同步跳变，形成阈值极限环（日志 102149）。
            这里使用单一连续律：自适应前视 + 横摆角速度阻尼 +
            横摆率/侧向加速度物理限幅 + 时间型舵角速率限制。
            recover 只用于日志/限速，不再把目标速度永久置 0。

            road_guard=True 供十字/丁字路口通行复用：元素静态路线基本是
            长直线，额外做 offset/route_end/curve 守卫，弯道仍交回基础控制器。
            """
            self._lx_mode = "base"
            self._lx_guard = "off"
            self._lx_d = 0.0
            self._lx_herr = 0.0
            self._lx_lateral_active = False
            if getattr(self, "_static_avoid_scale", 0.0) > 0.05:
                self._lx_guard = "avoid"
                return vc
            if getattr(self, "_overtake_active", False) or getattr(
                self, "_overtake_waiting", False
            ):
                self._lx_guard = "overtake"
                return vc
            route = self._static_path
            if route is None or route.is_empty:
                self._lx_guard = "no_route"
                return vc
            # 本车道 25m 内有静止障碍时仍交回基础控制器避障。
            blockers = [
                item
                for item in single.find_static_blockers(msg, self.cfg)
                if abs(item[2]) <= LX_BLOCKER_SIDE
                and item[1] <= LX_BLOCKER_AHEAD
            ]
            if blockers:
                self._lx_guard = "blocker"
                return vc

            x = float(msg.pose_gnss.pos_x)
            y = float(msg.pose_gnss.pos_y)
            yaw = single.ego_yaw(msg)
            speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
            status = getattr(msg, "scene_status", None)
            now = float(getattr(status, "used_time", 0.0) or 0.0)
            scene = str(self.scene_name)

            # 元素切换/重开：用基础控制器首帧舵角平滑接续。
            if (
                self._lx_gb_scene != scene
                or self._lx_gb_last_t is None
                or now + 0.5 < self._lx_gb_last_t
            ):
                self._lx_gb_scene = scene
                self._lx_steer = float(getattr(vc, "steering", 0.0) or 0.0)
                self._lx_gb_last_yaw = yaw
                self._lx_gb_last_t = now
                self._lx_gb_yaw_rate = 0.0
                self._lx_gb_recover = False
                self._lx_gb_exit_hold = 0.0
                self._lx_gb_cap_slew = None
                self._lx_gb_warned = False
                self._lx_gb_cleared = False
                self._lx_gb_d_stop = 0.0
                self._lx_gb_blocked = False
                self._lx_gb_seen_red = False
                self._lx_gb_sig_cache = None
                self._lx_gb_sig_scene = ""
                self._lx_gb_sig_t = -1.0
                self._lx_gb_line_s = None
                self._lx_gb_passed = False
                self._lx_gb_hard_stop = False

            s, d, idx = route.project(
                x, y, hint=getattr(self, "_route_hint", None)
            )
            self._route_hint = idx
            h0 = route.smooth_heading(s, half=1.5)
            herr = single.wrap_angle(h0 - yaw)
            self._lx_d = d
            self._lx_herr = herr

            # 横摆角速度（低通），只用于阻尼；采样不可信时保持旧值。
            dt = now - self._lx_gb_last_t
            dt_ok = 1.0 / 120.0 <= dt <= 0.25
            if dt_ok and self._lx_gb_last_yaw is not None:
                raw = single.wrap_angle(yaw - self._lx_gb_last_yaw) / dt
                raw = max(-1.0, min(1.0, raw))
                self._lx_gb_yaw_rate += 0.30 * (raw - self._lx_gb_yaw_rate)
            self._lx_gb_last_yaw = yaw
            self._lx_gb_last_t = now

            curve_ahead = False
            in_curve = False
            if road_guard:
                # 十字路口通行：静态路线基本为直线时才接管横向。
                # 离路线过远、接近路线终点、前方 25m 内有弯，
                # 一律交回基础控制器（弯道不会被这条直线律接管）。
                if abs(d) > 20.0:
                    self._lx_d = abs(d)
                    # 让纵向继续按 |d| 台阶限速（v2 未接管时 lat 会取
                    # _lx_d 的前提是 mode 属于 straight/recover/creep）。
                    self._lx_mode = "recover"
                    self._lx_guard = "offset"
                    return vc
                if route.length - s < 20.0:
                    self._lx_guard = "route_end"
                    return vc
                dev_near = 0.0   # 25m 内：已到弯，交回 base 横向
                dev_far = 0.0    # 40m 内：前方有弯，提前降速
                for k in (1, 2, 3, 4):
                    hk = route.heading_at(
                        min(route.length, s + 25.0 * k / 4.0)
                    )
                    dev_near = max(dev_near, abs(single.wrap_angle(hk - h0)))
                    hk = route.heading_at(
                        min(route.length, s + 40.0 * k / 4.0)
                    )
                    dev_far = max(dev_far, abs(single.wrap_angle(hk - h0)))
                # 路口转弯不再交回 base（base 用 19m 局部轨迹，进弯 4s 航向
                # 就 -51°，日志 164009）；改用静态路线 + 高舵角上限过弯。
                in_curve = dev_near > math.radians(10.0)
                curve_ahead = dev_far > math.radians(4.0) or in_curve

            # recover 迟滞：仅影响前视/限速/日志，不触发停车。
            ad = abs(d)
            ah = abs(herr)
            step_dt = dt if dt_ok else 1.0 / 30.0
            if not self._lx_gb_recover:
                if ad > LX_GB_RECOVER_D or ah > LX_GB_RECOVER_HERR:
                    self._lx_gb_recover = True
                    self._lx_gb_exit_hold = 0.0
            else:
                if ad < LX_GB_EXIT_D and ah < LX_GB_EXIT_HERR:
                    self._lx_gb_exit_hold += step_dt
                    if self._lx_gb_exit_hold >= LX_GB_EXIT_HOLD:
                        self._lx_gb_recover = False
                        self._lx_gb_exit_hold = 0.0
                else:
                    self._lx_gb_exit_hold = 0.0

            # 自适应前视：速度越快看得越远，recover 稍微放宽。
            if self._lx_gb_recover:
                ld = max(
                    LX_GB_LOOK_RECOVER_MIN,
                    min(
                        LX_GB_LOOK_RECOVER_MAX,
                        LX_GB_LOOK_RECOVER_MIN + LX_GB_LOOK_GAIN * speed,
                    ),
                )
            else:
                ld = max(
                    LX_GB_LOOK_MIN,
                    min(
                        LX_GB_LOOK_MAX,
                        LX_GB_LOOK_MIN + LX_GB_LOOK_GAIN * speed,
                    ),
                )
            # 路口转弯段：缩短前视贴紧弯心，避免转弯太晚甩进对向车道
            # （日志 175911：d 到 +7.2m、航向误差 -53°）。
            if in_curve:
                ld = min(ld, 6.0)
            tx, ty = route.point_at(min(route.length, s + ld))
            beta = math.atan2(ty - y, tx - x)
            err = single.wrap_angle(beta - yaw)

            # 连续横向律：航向 P + 横向修剪 + 横摆阻尼。
            k_yaw = max(
                0.12,
                min(0.60, LX_GB_K_YAW * math.sqrt(4.05 / max(speed, 1.0))),
            )
            # 转弯段提高航向增益：弯心 err 接近 90°，0.35 增益只给约
            # 0.55 舵（R≈7.4m 太宽，日志 182609 甩出 6m 冲对向），
            # 0.70 增益能把舵打满到 0.85（R≈4.8m）贴弯。
            k_psi = 0.70 if in_curve else LX_GB_K_PSI
            steer_des = (
                -k_psi * err
                + LX_GB_K_D * d
                + k_yaw * self._lx_gb_yaw_rate
            )
            # 物理限幅：横摆率 <=LX_GB_YAW_RATE_MAX，侧向加速度
            # <=LX_GB_LAT_ACCEL_MAX；steer=1 约等于 R=4.05m 满舵。
            # 转弯段放宽上限：T 字路口是急弯，0.60 舵角对应 R≈6.75m 太宽、
            # 会冲对向车道（日志 181317：航向 -67°、d +8.4m），放宽到
            # 0.85（R≈4.8m）+ 横摆率 0.7rad/s，让车能转更小的弯。
            vv = max(speed, 0.5)
            if in_curve:
                yaw_max = 0.70
                lat_max = 3.0
                steer_cap_max = 0.85
            else:
                yaw_max = LX_GB_YAW_RATE_MAX
                lat_max = LX_GB_LAT_ACCEL_MAX
                steer_cap_max = LX_GB_STEER_CAP_MAX
            cap_yaw = yaw_max * 4.05 / vv
            cap_lat = lat_max * 4.05 / (vv * vv)
            cap = max(
                LX_GB_STEER_CAP_MIN,
                min(steer_cap_max, cap_yaw, cap_lat),
            )
            steer_des = max(-cap, min(cap, steer_des))
            rate = (
                LX_GB_STEER_RATE_RECOVER_PS
                if self._lx_gb_recover
                else LX_GB_STEER_RATE_PS
            )
            max_delta = rate * step_dt
            last_steer = float(getattr(self, "_lx_steer", 0.0) or 0.0)
            steer = max(
                last_steer - max_delta,
                min(last_steer + max_delta, steer_des),
            )
            self._lx_steer = steer
            vc.steering = steer

            # 连续限速：误差越大越慢；基础目标 >0.2 时保留 1m/s 蠕行，
            # 让横向回正始终有运动可用。红灯/停止线/堵塞的 0 目标不覆盖。
            target = float(getattr(self, "_last_target", 0.0) or 0.0)
            # 丁字路口直道较长，按路口限速(8m/s)跑，避免 200s 超时；十字路口
            # 有转弯，8m/s 会触发横向极限环（日志 154916：d/航向 ±13m/±50°），
            # 降回 5m/s 保持稳定。绿灯禁行仍保留「越线前 5m/s 蠕行、越线后
            # 恢复路口限速」的等待逻辑。
            if road_guard:
                if "十字" in scene:
                    pass_cap = LX_GB_SPEED_CAP
                else:
                    pass_cap = getattr(
                        self.cfg, "INTERSECTION_SPEED", LX_GB_SPEED_CAP
                    )
                # 前方 40m 内有弯：提前降到 2m/s，急弯需要更低速度贴弯。
                if curve_ahead:
                    pass_cap = min(pass_cap, 2.0)
            else:
                pass_cap = (
                    getattr(self.cfg, "INTERSECTION_SPEED", LX_GB_SPEED_CAP)
                    if getattr(self, "_lx_gb_passed", False)
                    else LX_GB_SPEED_CAP
                )
            base_cap = min(target, pass_cap)
            cap_d = base_cap - LX_GB_CAP_D_GAIN * max(ad - 0.3, 0.0)
            cap_h = base_cap - LX_GB_CAP_H_GAIN * math.degrees(ah)
            cap_spd = max(LX_GB_CAP_MIN, min(base_cap, cap_d, cap_h))
            if target > 0.2:
                cap_spd = max(cap_spd, min(LX_GB_CREEP, target))
            else:
                cap_spd = 0.0
            cap_spd = min(cap_spd, target)
            prev_cap = self._lx_gb_cap_slew
            if prev_cap is None:
                self._lx_gb_cap_slew = cap_spd
            else:
                self._lx_gb_cap_slew = max(
                    prev_cap - LX_GB_CAP_SLEW_DOWN * step_dt,
                    min(
                        prev_cap + LX_GB_CAP_SLEW_UP * step_dt,
                        cap_spd,
                    ),
                )

            if cap_spd <= 1.05 and target > 0.2:
                self._lx_mode = "creep"
            elif self._lx_gb_recover:
                self._lx_mode = "recover"
            else:
                self._lx_mode = "straight"
            self._lx_guard = "ok"
            self._lx_lateral_active = True
            return vc

        def _lianxu_straight_mode(self, msg, vc):
            """场景5路口前的长直线：改用静态路线做直线保持，避免跟着
            19m 局部轨迹在环弯出口/路口前左右满舵甩出去。

            日志 200013：环形转弯结束后进入绿灯禁行，平台局部轨迹只有
            19m，速度在 0↔18m/s 之间振荡后转向满舵 ±1.0，车偏到路线外
            15m 卡死。这里在航向基本不变的长直线段上，用静态路线前方
            6~14m 的点做纯追踪，舵角限 ±0.35；纵向由
            _lianxu_intersection_long 单独控制。
            """
            self._lx_mode = "base"
            self._lx_guard = "off"
            self._lx_d = 0.0
            self._lx_herr = 0.0
            self._lx_lateral_active = False
            # 绿灯禁行/十字路口通行使用独立的连续横向控制
            # （见 _lx_green_block_lateral）；丁字路口等弯道元素保持原逻辑。
            # 日志 104235：十字路口通行仍走旧律，0.35 舵在 5m/s 就有 20~30°/s
            # 横摆，mode 每 2.6s 翻转一次，最后冲出路面 9.7m、200s 超时重开。
            scene_name = str(self.scene_name)
            use_green_block = "禁行" in scene_name
            # 丁字路口同样用连续横向律：基础控制器跟 19m 局部轨迹时，
            # 日志 194916 在直线段上 d 摆到 ±3.4m、舵角 ±1.0，车左右冲。
            # 该元素静态路线是长直线，交给 _lx_green_block_lateral 稳定。
            use_straight_guard = (
                "十字路口" in scene_name or "丁字路口" in scene_name
            )
            if (
                LX_GB_LATERAL_V2
                and self.lianxu_scenario_idx == 5
                and self.kind == single.SceneKind.INTERSECTION
                and (use_green_block or use_straight_guard)
            ):
                return self._lx_green_block_lateral(
                    msg,
                    vc,
                    road_guard=use_straight_guard and not use_green_block,
                )
            if self.lianxu_scenario_idx != 5:
                return vc
            if self.kind != single.SceneKind.INTERSECTION:
                self._lx_guard = "kind"
                return vc
            if getattr(self, "_static_avoid_scale", 0.0) > 0.05:
                self._lx_guard = "avoid"
                return vc
            if getattr(self, "_overtake_active", False) or getattr(
                self, "_overtake_waiting", False
            ):
                self._lx_guard = "overtake"
                return vc
            route = self._static_path
            if route is None or route.is_empty:
                self._lx_guard = "no_route"
                return vc
            # 只把本车道走廊内的静止障碍算挡路；路侧 4m 外的杆/护栏
            # 不应让直线模式退出（日志 200013 就是这样被挡掉的）。
            blockers = [
                item
                for item in single.find_static_blockers(msg, self.cfg)
                if abs(item[2]) <= LX_BLOCKER_SIDE
                and item[1] <= LX_BLOCKER_AHEAD
            ]
            if blockers:
                self._lx_guard = "blocker"
                return vc

            x = float(msg.pose_gnss.pos_x)
            y = float(msg.pose_gnss.pos_y)
            s, d, idx = route.project(x, y, hint=getattr(self, "_route_hint", None))
            self._route_hint = idx
            # 已经甩出路面较远也要继续用静态路线拉回来；只排除明显
            # 不在本段路线的情况。这里仍交给纵向控制按 |d| 限速/停车。
            if abs(d) > 20.0:
                self._lx_d = abs(d)
                self._lx_herr = 0.0
                self._lx_mode = "recover"
                self._lx_guard = "offset"
                return vc
            remaining = route.length - s
            if remaining < 20.0:
                self._lx_guard = "route_end"
                return vc

            yaw = single.ego_yaw(msg)
            speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
            h0 = route.heading_at(s)
            herr = single.wrap_angle(h0 - yaw)
            self._lx_herr = herr
            self._lx_d = d

            look0 = s + max(6.0, min(14.0, 6.0 + 0.8 * speed))
            span = min(remaining, max(25.0, look0 - s + 12.0))
            if span < 15.0:
                self._lx_guard = "span"
                return vc
            dev = 0.0
            for k in (1, 2, 3, 4):
                hk = route.heading_at(min(route.length, s + span * k / 4.0))
                dev = max(dev, abs(single.wrap_angle(hk - h0)))
            if dev > math.radians(10.0):
                self._lx_guard = "curve"
                return vc

            # 横向/航向偏差大时进入 recover：降速、加大舵角把车拉回路线。
            recover = abs(d) > LX_RECOVER_D or abs(herr) > LX_RECOVER_HERR
            now = float(
                getattr(getattr(msg, "scene_status", None), "used_time", 0.0)
                or 0.0
            )
            if recover:
                look = min(route.length, s + LX_RECOVER_LOOKAHEAD)
                if speed > 6.0:
                    cap = LX_RECOVER_STEER_CAP_HI
                elif speed > 3.0:
                    cap = LX_RECOVER_STEER_CAP_MID
                else:
                    cap = LX_RECOVER_STEER_CAP
                rate = LX_RECOVER_STEER_RATE
                if self._lx_recover_since is None:
                    self._lx_recover_since = now
                    self._lx_recover_d0 = abs(d)
                    self._lx_recover_h0 = abs(herr)
                elif (
                    abs(d) <= self._lx_recover_d0 - LX_RECOVER_PROGRESS
                    or abs(herr)
                    <= self._lx_recover_h0 - LX_RECOVER_HERR_PROGRESS
                ):
                    # 任一方向有实质进展就重新计时，避免 d 回摆但航向
                    # 正在收敛时误判“无进展”把速度压到蠕行。
                    self._lx_recover_since = now
                    self._lx_recover_d0 = abs(d)
                    self._lx_recover_h0 = abs(herr)
                elif now - self._lx_recover_since > LX_RECOVER_TIMEOUT:
                    if not self._lx_recover_abort:
                        logger.warning(
                            "[LX] 横向恢复 %.0fs 无进展（d=%.1f, herr=%+.1f°），"
                            "停车兜底",
                            LX_RECOVER_TIMEOUT,
                            d,
                            math.degrees(herr),
                        )
                    self._lx_recover_abort = True
            else:
                look = look0
                cap = LX_STEER_CAP
                rate = LX_STEER_RATE
                self._lx_recover_since = None
                self._lx_recover_h0 = 0.0
                self._lx_recover_abort = False

            tx, ty = route.point_at(look)
            beta = math.atan2(ty - y, tx - x)
            err = single.wrap_angle(beta - yaw)
            steer = -(LX_STEER_GAIN * err) + LX_CROSS_GAIN * d
            steer = max(-cap, min(cap, steer))
            last = float(getattr(self, "_lx_steer", 0.0) or 0.0)
            steer = max(last - rate, min(last + rate, steer))
            self._lx_steer = steer
            self._lx_mode = "recover" if recover else "straight"
            self._lx_guard = "ok"
            vc.steering = steer
            return vc

        def _lianxu_intersection_long(self, msg, vc):
            """场景5路口元素的纵向控制：替换基础环里偏差 3~6 倍的映射。

            基础 LongitudinalController 假设满油门 2.5m/s²、满刹车 5m/s²，
            实测约 8/~30m/s²；元素6切换时因此出现 0↔18m/s 极限环。
            这里只覆盖 throttle/brake，目标仍用基础控制器算好的
            `_last_target`（包含信号灯/停止线/绿灯禁行等全部约束）。
            """
            self._lx_long_active = False
            if (
                self.lianxu_scenario_idx != 5
                or self.kind != single.SceneKind.INTERSECTION
                or self.hold_start is not None
            ):
                return vc
            target = getattr(self, "_last_target", None)
            if target is None:
                return vc
            status = getattr(msg, "scene_status", None)
            now = float(getattr(status, "used_time", 0.0) or 0.0)
            scene = str(self.scene_name)
            if self._lx_long_scene != scene or (
                self._lx_long_t is not None and now + 0.5 < self._lx_long_t
            ):
                self._lx_long.reset()
                self._lx_long_scene = scene
                # 不要清 _lx_steer：绿灯禁行在 _lx_green_block_lateral 里
                # 已用基础控制器首帧舵角做了 bumpless 初始化。
                self._lx_herr = 0.0
                self._lx_recover_since = None
                self._lx_recover_d0 = 0.0
                self._lx_recover_h0 = 0.0
                self._lx_recover_abort = False
            self._lx_long_t = now
            speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
            active = self._lx_mode in ("straight", "recover", "creep")
            if self._lx_lateral_active:
                # 限速已由 _lx_green_block_lateral 连续算好，不再让
                # LianxuStraightLongitudinal 按 1.2m/2.5m/10°/20° 台阶限速。
                lat = 0.0
                herr = 0.0
            else:
                lat = self._lx_d if active else 0.0
                herr = self._lx_herr if active else 0.0
            if self._lx_lateral_active and self._lx_gb_cap_slew is not None:
                adj_target = float(target)
                if target > 0.2:
                    # 保留 1m/s 蠕行，保证停车后仍能打舵回正。
                    adj_target = min(
                        adj_target,
                        max(
                            self._lx_gb_cap_slew,
                            min(LX_GB_CREEP, target),
                        ),
                    )
                else:
                    adj_target = min(adj_target, self._lx_gb_cap_slew)
            else:
                adj_target = float(target)
                if self._lx_mode == "recover" and self._lx_recover_abort:
                    # 旧路径也不再永久置 0：停车后打舵不产生横摆，会自锁。
                    adj_target = min(adj_target, LX_ABORT_CREEP)
            throttle, brake = self._lx_long.command(
                speed, adj_target, now, lat, herr
            )
            if getattr(self, "_lx_gb_hard_stop", False):
                # 绿灯禁行等待的最后一小段直接踩死刹车：执行器滞后会让
                # 目标速度控制在停车点前多滑 1~2m，靠 PD 刹不住。
                throttle, brake = 0.0, 1.0
                self._lx_long._thr = 0.0
                self._lx_long._brk = 1.0
            vc.throttle = throttle
            vc.brake = brake
            self._lx_long_active = True
            return vc

        def _lianxu_trace(self, msg, vc):
            """场景5路口元素 1Hz 诊断日志：记录覆盖后的实际指令和守卫。"""
            if (
                self.lianxu_scenario_idx != 5
                or self.kind != single.SceneKind.INTERSECTION
            ):
                return
            status = getattr(msg, "scene_status", None)
            now = float(getattr(status, "used_time", 0.0) or 0.0)
            state = (self._lx_mode, self._lx_guard, self._lx_long_active)
            if (
                state == self._lx_trace_state
                and now - self._lx_trace_t < 1.0
            ):
                return
            self._lx_trace_state = state
            self._lx_trace_t = now
            signal = getattr(self, "_last_signal", None)
            sig_text = "None"
            dstop_text = "-"
            if signal is not None:
                sig_text = getattr(getattr(signal, "state", None), "name", "?")
                dstop = getattr(signal, "distance_to_stop", None)
                if dstop is not None:
                    dstop_text = "%.1f" % float(dstop)
            speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
            eff = self._lx_long.eff_target
            logger.info(
                "[LX] el=%s mode=%s guard=%s v=%.2f tgt=%.2f eff=%s "
                "d=%.2f herr=%+.1f thr=%.2f brk=%.2f str=%.2f a~=%.1f "
                "ameas=%+.1f abort=%d sig=%s dstop=%s cap=%s lat=%d "
                "gbd=%.1f gbb=%d gbc=%d gbl=%s gbp=%d gbh=%d",
                self.scene_name,
                self._lx_mode,
                self._lx_guard,
                speed,
                float(getattr(self, "_last_target", 0.0) or 0.0),
                ("%.2f" % eff) if eff is not None else "-",
                self._lx_d,
                math.degrees(self._lx_herr),
                float(vc.throttle),
                float(vc.brake),
                float(vc.steering),
                float(vc.throttle) * LX_ACCEL_FULL
                - float(vc.brake) * LX_BRAKE_FULL,
                self._lx_long.accel_meas,
                int(getattr(self, "_lx_recover_abort", False)),
                sig_text,
                dstop_text,
                (
                    "%.2f" % self._lx_gb_cap_slew
                    if self._lx_gb_cap_slew is not None
                    else "-"
                ),
                int(getattr(self, "_lx_lateral_active", False)),
                float(getattr(self, "_lx_gb_d_stop", 0.0) or 0.0),
                int(getattr(self, "_lx_gb_blocked", False)),
                int(getattr(self, "_lx_gb_cleared", False)),
                (
                    "%.1f" % self._lx_gb_line_s
                    if self._lx_gb_line_s is not None
                    else "-"
                ),
                int(getattr(self, "_lx_gb_passed", False)),
                int(getattr(self, "_lx_gb_hard_stop", False)),
            )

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
                # 尾段再向车位中心横向回 0.2m；圆弧、倒车起点不动，
                # 因此不会重新扫到前方停放车。
                lx = ly = 0.0
                if goal_point is not None:
                    gx, gy = float(goal_point[0]), float(goal_point[1])
                    gd = math.hypot(gx - tx, gy - ty)
                    if gd > 1e-3:
                        lx = (gx - tx) / gd * SC4_PARALLEL_TARGET_LATERAL
                        ly = (gy - ty) / gd * SC4_PARALLEL_TARGET_LATERAL
                moved = False
                points = []
                for px, py in path.points:
                    if not moved and math.hypot(px - tx, py - ty) <= 0.12:
                        moved = True
                    if moved:
                        points.append(
                            (px + fx * shift + lx, py + fy * shift + ly)
                        )
                    else:
                        points.append((px, py))
                if moved:
                    new_path = single.Path(points)
                    if not new_path.is_empty:
                        path = new_path
                        self._park_target = (
                            tx + fx * shift + lx,
                            ty + fy * shift + ly,
                        )
            if self.lianxu_scenario_idx == 4 and path is not None:
                # 倒车脚本的回正航向默认用锁存时的车道航向（此时车还斜着），
                # 日志 190543 因此系统性偏 4°。改用车位自身轴向。
                axis = self._lianxu_slot_axis(msg, goal_point)
                if axis is not None:
                    self._park_final_yaw = axis
            return path

        def _lianxu_slot_axis(self, msg, goal_point):
            """泊车位轴向（ego_yaw 约定）；找不到车位障碍时返回 None。"""
            if goal_point is None:
                return None
            gx, gy = float(goal_point[0]), float(goal_point[1])
            for ob in getattr(msg, "obstacles", []) or []:
                if getattr(ob, "type", None) != single.ObstacleType.PARKING_SLOT:
                    continue
                if math.hypot(float(ob.pos_x) - gx, float(ob.pos_y) - gy) < 3.5:
                    return -math.radians(
                        float(getattr(ob, "ori_z", 0.0) or 0.0)
                    )
            return None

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
        and scenario.idx in (1, 3, 5)
        and any("垂直" in el.name for el in scenario.elements)
    )
    if controller.lianxu_reverse_vertical:
        logger.info(
            "[泊车] 检测到连续场景%d的垂直车位：本次使用倒车入位",
            scenario.idx,
        )

    # 可选：启用跑动数据记录（CSV + JSONL），用于后续分析定位问题元素。
    recorder = None
    if getattr(args, "record", False) and VehicleDataRecorder is not None:
        try:
            tag = f"s{scenario.idx}" if scenario is not None else "s_auto"
            recorder = VehicleDataRecorder(
                output_dir=getattr(args, "record_dir", "data") or "data",
                prefix=f"drive_{tag}",
            )
            recorder.start()
        except Exception:
            logger.exception("[记录] 初始化数据记录器失败，本次不记录")
            recorder = None

    normal_end = False
    # 控制器单帧异常时的兜底：本帧全刹车，避免车带着上一帧油门继续
    # 往前冲撞上前车（日志 20261210_132307 复杂超车越界异常后车就撞了）。
    # 下一帧仍尝试正常控制，恢复后解除。
    drive_error_logged = False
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
            try:
                vc = controller.step(msg)
                drive_error_logged = False
            except Exception:
                if not drive_error_logged:
                    logger.exception("[驾驶] 控制器异常，本帧紧急制动")
                    drive_error_logged = True
                brake_fn = getattr(controller, "_brake", None)
                vc = brake_fn() if callable(brake_fn) else VehicleControl()
                vc.throttle = 0.0
                vc.brake = 1.0
            if recorder is not None:
                try:
                    recorder.record(msg, vc)
                except Exception:
                    logger.exception("[记录] 记录帧失败，继续驾驶")
            api.set_vehicle_control(vc)
        normal_end = True
    finally:
        if recorder is not None:
            recorder.close()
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
    parser.add_argument(
        "--record",
        action="store_true",
        help="启用跑动数据记录（输出到 --record-dir，默认 data/，生成 CSV + JSONL）",
    )
    parser.add_argument(
        "--record-dir",
        default="data",
        help="跑动数据输出目录（配合 --record 使用，默认 data）",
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
