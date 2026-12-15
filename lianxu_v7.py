"""连续场景 V22 | 场景四连续转弯反馈版 | 独立运行版，Python 3.10+，使用原项目的 metacar 环境。
默认按平台元素自动识别，单独测试场景四 python lianxu_v22.py --scenario 4 --once
--self-test 离线回归，--check 对照发布版，--list 查看场景。
搜索 def scene_1() 到 def scene_5()，仅编辑对应区域。
基础算法以用户提供的 V32 为起点，内置在文件尾部。不会查找或加载外部单题脚本。
"""
from __future__ import annotations

# 在 PyCharm 直接运行时，None 为自动识别，改成 1 至 5 可固定场景。命令行优先。
RUN_SCENE = None

# region 00 公共接口、输入输出与配置
import argparse
import bisect
import glob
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

from pathlib import Path as FilePath
from copy import deepcopy
import hashlib

try:
    from metacar import SceneAPI, VehicleControl
except ModuleNotFoundError as exc:
    if exc.name != "metacar":
        raise
    SceneAPI = VehicleControl = None

try:
    from vehicle_data_recorder import VehicleDataRecorder
except Exception:  # noqa: BLE001  # 记录器缺失时不阻塞驾驶，仅禁用 --record
    VehicleDataRecorder = None  # type: ignore[assignment]

# ============================ 常量 ============================
TIME_BONUS_RATE = 0.1        # 附件二：时间附加分 = 0.1 × (基准用时 − 实际用时)
STATUS_INTERVAL = 5.0        # 周期状态日志（秒）
DEFAULT_SPEED_LIMIT = 16.6   # 60 km/h（m/s）
RETRY_REQUEST_COOLDOWN = 1.0 # 重开/跳关请求冷却（秒）
PENDING_TIMEOUT = 3.0        # 请求后多久未观察到生效则告警（秒）

logger = logging.getLogger("lianxu")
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



def check_command(single, cmd):
    """统一检查最终指令，安全制动始终优先。"""
    if not all(math.isfinite(v) for v in (cmd.throttle,cmd.brake,cmd.steering)):
        logger.error("收到非有限控制量，执行制动")
        return single.VehicleControl(brake=1.0)
    cmd.brake = single.clamp(cmd.brake,0.0,1.0)
    cmd.steering = single.clamp(cmd.steering,-1.0,1.0)
    cmd.throttle = 0.0 if cmd.brake>0 or cmd.gear==single.GearMode.PARKING else single.clamp(cmd.throttle,0.0,1.0)
    return cmd

# endregion

# region 连续场景1  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
def scene_1():
    """场景1专用。上半部分调整元素与参数，下半部分调整驾驶方法。"""
    logger = logging.getLogger("lianxu.s1")

    # 本区单独调节起步、巡航、入弯和泊车，不修改基础元素或其他场景。
    _OV_PARK_REVERSE = {
        "PARK_LATCH_DIST": 28.0, "PARK_SPEED": 1.6, "PARK_REVERSE_SPEED": 0.78,
        "PARK_OVERSHOOT_SPEED": 3.0, "PARK_OVERSHOOT_DECEL": 0.9,
        "CRUISE_SPEED": 5.65,

    }

    # ---- 连续场景 1（Level 1，基准 180s，满分 600） ----
    SPEC = ScenarioSpec(
        idx=1,
        level=1,
        base_time=180.0,
        elements=(
            _el(0, "直角转弯", (), 100, 100, line_penalty=10,
                overrides={"STRAIGHT_SPEED":4.35, "CRUISE_SPEED":4.35}),
            _el(1, "车辆变道", (), 200, 100, line_penalty=20,
                notes="到达同车道终点不视为结束"),
            _el(2, "车辆直行", (), 100, 100, line_penalty=10,
                overrides={"CRUISE_SPEED": 6.2, "STRAIGHT_SPEED": 6.2}),
            _el(3, "连续转弯", (), 200, 100, line_penalty=20,
                overrides={"LATERAL_ACCEL": 2.30, "CRUISE_SPEED": 5.65, "STRAIGHT_SPEED": 5.65},
                notes="按前方曲率调整弯速，直段巡航上限 5.65 m/s"),
            _el(4, "垂直泊车", ("垂直",), 200, 200,
                hold_seconds=5.0, line_penalty=20, collision_penalty=True,
                overrides=_OV_PARK_REVERSE,
                notes="倒车入位（车头朝外），到达后保持5s"),
        ),
    )


    def make_controller_class(single: ModuleType, element: type) -> type:
        class FrameMonitor:
            """帧采样、实际挡位、加速度统计与控制输出。"""
            lianxu_reverse_vertical = False
            lianxu_scenario_idx = 1
            # launch_trial 的释放门槛来自文件说明。油门为本地标定，按实测加速度调节。
            RELEASE = 17.0 / 3.6
            MAX_DRIVE = 0.032
            _drive_u = 0.0
            _drive_t = None
            _phase = "待命"
            _gear = None
            _curve = 0.0
            _trip = 0.0

            def step(self, msg):
                ego = single.field(msg, "main_vehicle", "data_main_vehicle")
                self._gear = single.field(ego, "gear")
                return super().step(msg)

            _prev_sample = None
            _last_u = _last_b = _a = 0.0
            _peak_pos = _peak_neg = 0.0
            _above5 = _below5 = 0
            _park_confirmed = False
            _park_since = None
            _report = -1.0
            _park_normal = False
            _mode = ""
            _dt8 = 1/30

            def _step_valid(self, msg):
                ego = msg.main_vehicle
                t = float(msg.scene_status.used_time)
                v = ego.speed
                self._brake_feedback = ego.brake or 0.0
                dt = t - self._prev_sample[0] if self._prev_sample else 0.0
                self._dt8 = min(0.05, dt) if 0 < dt <= 0.25 else 1/30
                self._a = 0.0
                if 0.005 <= dt <= 0.25:
                    self._a = (v - self._prev_sample[1]) / dt
                    self._peak_pos = max(self._peak_pos, self._a)
                    self._peak_neg = min(self._peak_neg, self._a)
                    self._above5 += int(self._a > 5)
                    self._below5 += int(self._a < -5)
                    if abs(self._a) > 5:
                        logger.warning("[加速度越限] %s t=%.3f dt=%.4f v=%.3f a=%+.3f 前帧油门=%.5f 前帧制动=%.5f 实际挡位=%s 回报油门=%s 回报制动=%s",
                                       self.scene_name,t,dt,v,self._a,self._last_u,self._last_b,self._gear,ego.throttle,ego.brake)
                self._prev_sample = (t,v)
                self._park_normal = False
                # 一致使用公共逐帧流程，避免个别版本 Scene21 在第一帧预先生成跨路停车路径。
                vc = (self._slot_step(msg) if self.NUMBER==21
                      else super()._step_valid(msg))
                if self.NUMBER in (1,5,21) and t>=self._trace_at:
                    self._trace_at = t+0.25
                    gnss = math.hypot(getattr(msg.pose_gnss,"vel_x",0) or 0,getattr(msg.pose_gnss,"vel_y",0) or 0)
                    logger.info("[V11] %s t=%.2f 来源=%s 横偏=%.3f 转向=%.3f 车速=%.3f GNSS=%.3f 加速度=%+.3f 油门=%.5f 回报=%s 制动=%.4f 实际挡=%s",
                                self.scene_name,t,self._path_source,self._lane_d,vc.steering,v,gnss,self._a,vc.throttle,ego.throttle,vc.brake,self._gear)
                # 基类在低速零目标时会二次把制动改成 0.45。仅覆盖正常泊车停车，
                # 不改障碍物制动、异常帧、驻车挡或其它紧急命令。
                if self._park_normal and not self._urgent and vc.gear != single.GearMode.PARKING:
                    vc.throttle, vc.brake = self._park_cmd
                if (self.NUMBER != 21 and not self._urgent and not self._guard_limited
                        and self.hold_start is None and self._path_source in ("route","trajectory")
                        and self._last_target is not None and self._last_target > 0.60
                        and self._last_target >= self._dbg.get("base", math.inf)-1e-6
                        and not self.last_fault and vc.gear == single.GearMode.DRIVE):
                    if self._a > 2.0:
                        vc.throttle = 0.0
                    if vc.brake > 0 and v < self._speed_cap:
                        vc.brake = min(vc.brake, 0.065, self._last_b+0.28*self._dt8)
                        if self._a < -2.6:
                            vc.brake = min(vc.brake, self._last_b*0.35)
                if self.NUMBER == 21:
                    if self.hold_start is not None and v <= 0.055 and vc.gear == single.GearMode.PARKING:
                        if self._park_since is None:
                            self._park_since = t
                        if t-self._park_since >= 5.0:
                            self._park_confirmed = True
                    else:
                        self._park_since = None
                    mode = ("驻车" if vc.gear == single.GearMode.PARKING else
                            "倒车" if self.reverse else "等待静止" if self._park_switch_brake else "前进")
                    if mode != self._mode or t >= self._report:
                        self._mode, self._report = mode, t+0.5
                        logger.info("[泊车反馈] %s t=%.2f 实际挡=%s 指令挡=%s 速度=%.3f 目标=%s 油门=%.5f 制动=%.5f 换挡点=%s 车位距离=%s 位置=%s 到位保持=%s",
                                    mode,t,self._gear,vc.gear,v,self._last_target,vc.throttle,vc.brake,
                                    self._park_reverse_start,self._goal_dist,self._prev_position,self._park_confirmed)
                self._last_u,self._last_b = vc.throttle,vc.brake
                self.longitudinal.last_throttle,self.longitudinal.last_brake = vc.throttle,vc.brake
                return vc

            def close(self):
                logger.info("[逐帧统计] %s 速率差分范围 %.3f 至 %.3f m/s²，超过 +5 共 %d 帧，低于 -5 共 %d 帧",
                            self.scene_name,self._peak_neg,self._peak_pos,self._above5,self._below5)
                super().close()

            _guard_limited = False

            def _guard(self,msg,speed,target,forward):
                adjusted, wait = super()._guard(msg,speed,target,forward)
                self._guard_limited = wait or adjusted < target-1e-5 or self._urgent
                return adjusted,wait

        class ParkingControl:
            def _park_control(self,msg,v,target,forward,waiting,u,b):
                # 以最终规划速度为上限，不放宽任何限速、让行或防碰撞约束。
                if (waiting or self._guard_limited or self._urgent or self.hold_start is not None or self._stalled
                        or self._path_source not in ("parking","trajectory","route")
                        or any(self._dbg.get(k, math.inf) < self._dbg.get("goal",0)-1e-5
                               for k in ("signal","yield","follow"))):
                    self._drive_u = 0.0
                    return 0.0 if waiting else u,b
                gear = single.GearMode.DRIVE if forward else single.GearMode.REVERSE
                ready = self._gear is None or single.as_enum(single.GearMode,self._gear,None)==gear
                if forward and self._park_overshoot and self._park_reverse_start:
                    sx,sy = self._park_reverse_start
                    x,y = self._prev_position
                    yaw = single.ego_yaw(msg)
                    along = (sx-x)*math.cos(yaw)+(sy-y)*math.sin(yaw)
                    target = min(target,math.sqrt(2*0.55*max(0,along-0.24)))
                if not ready or self._park_switch_brake:
                    target = 0.0
                self._park_normal = True
                a = self._a
                af = self.longitudinal.filtered_accel
                gap = target-v
                if target <= 0.001 or gap < -0.035:
                    self._drive_u = 0.0
                    # 接近零速时按实测速率衰减制动，避免 D 挡来回抖动。
                    decel = min(1.45, max(0.0,-gap)*2.2)
                    if target <= 0.001:
                        decel = min(1.15, 4.2*v)
                    pressure = min(0.050, max(0.0, (decel + 0.23*(decel+af))/32.0))
                    if target <= 0.001 and v < 0.18:
                        pressure = min(pressure, 0.12*v)
                    if min(a,af) < -2.4:
                        pressure = 0.0
                    self._park_cmd = 0.0,min(pressure,self._last_b+0.28*self._dt8)
                elif (msg.main_vehicle.brake or 0)>0.001 or gap<0.008 or max(a,af)>1.65:
                    self._drive_u = 0.0
                    self._park_cmd = 0.0,0.0
                else:
                    desired = min(0.62 if not forward else 0.90,1.5*max(0,gap-0.025))
                    rate = single.clamp(0.028*(desired-af),-0.06,0.012)
                    cap = 0.012 if not forward else 0.023 if v<4.5 else 0.040
                    self._drive_u = single.clamp(self._drive_u+rate*self._dt8,0.0,cap)
                    self._park_cmd = self._drive_u,0.0
                return self._park_cmd

            _lane_d = 0.0
            _approach = False
            _flat_time = 0.0
            _saturation_logged = False
            _trace_at = 0.0
            _start_motion = False

            _slot_active = False

            def _slot_step(self,msg):
                # 更新版 内置控制器 的 Scene21 只适用于已进入停车直道的车辆。
                if not self._slot_active and self._park_path is None:
                    _, goal = self._goal(msg)
                    if goal is not None:
                        dx = goal[0]-float(msg.pose_gnss.pos_x)
                        dy = goal[1]-float(msg.pose_gnss.pos_y)
                        yaw = single.ego_yaw(msg)
                        along = dx*math.cos(yaw)+dy*math.sin(yaw)
                        side = abs(dy*math.cos(yaw)-dx*math.sin(yaw))
                        if (math.hypot(dx,dy) <= 19.0 and along >= 2.0 and 2.2 <= side <= 7.5
                                and abs(self.pursuit.last_steering) <= 0.12 and abs(self._lane_d)<0.45
                                and msg.main_vehicle.speed <= 3.45):
                            self._slot_active = True
                            self._approach = False
                            self._drive_u = 0.0
                            logger.info("[近场接管] 使用 内置控制器 Scene21，前方 %.2fm，侧距 %.2fm",along,side)
                if self._slot_active:
                    return super()._step_valid(msg)
                return single.SceneBase._step_valid(self,msg)

            _last_block_log = -1.0
            _last_clearance = math.inf

            def _record_blocker(self, msg, ob, clearance, cap):
                t = float(msg.scene_status.used_time)
                if t-self._last_block_log < 0.5 and not (cap<=0 and self._last_clearance>0.14):
                    return
                self._last_block_log, self._last_clearance = t, clearance
                logger.warning("[泊车限速] t=%.2f 物体=%s id=%s 坐标=(%.2f,%.2f) 长宽=(%.2f,%.2f) 朝向=%.1f 间距=%.3fm 限速=%.3f 车头角=%.1f",
                               t, ob.type,ob.id,ob.pos_x,ob.pos_y,ob.length,ob.width,ob.ori_z,
                               clearance,cap,math.degrees(single.ego_yaw(msg)))

            def _parking_margin(self,msg,nearby,start,bias):
                """在局部坐标中试算倒车轨迹，按两车矩形的分离轴估计最小余量。"""
                probe = single.copy(self)
                probe.sample = None
                probe.switch_x = start-0.07
                probe.depth = self.depth-bias
                x,y,phi = probe.switch_x,-probe.depth,0.0
                worst = 3.0
                hl,hw = msg.main_vehicle.length/2,msg.main_vehicle.width/2
                for i in range(78):
                    c,s = math.cos(phi),math.sin(phi)
                    if i%2==0:
                        for ox,oy,co,si,ol,ow in nearby:
                            dx,dy=ox-x,oy-y
                            ca,sa=abs(c*co-s*si),abs(c*si+s*co)
                            free=max(abs(dx*c-dy*s)-hl-ol*ca-ow*sa,
                                     abs(dx*s+dy*c)-hw-ol*sa-ow*ca,
                                     abs(dx*co+dy*si)-ol-hl*ca-hw*sa,
                                     abs(dy*co-dx*si)-ow-hl*sa-hw*ca)
                            worst=min(worst,free)
                    if y>=-0.09:
                        break
                    angle=probe._reverse_angle(x,y,phi)
                    probe.last_angle=angle
                    dphi=-self.side*angle*0.14/4.0
                    h=phi+0.5*dphi
                    x-=0.14*math.cos(h)+1.44*math.sin(h)*dphi
                    y+=0.14*math.sin(h)-1.44*math.cos(h)*dphi
                    phi+=dphi
                error=abs(x)+abs(y)+abs(phi-math.pi/2)
                return worst,error

            def _plan_parking(self,msg,goal):
                if not self._slot_active:
                    return
                super()._plan_parking(msg,goal)
                # 只在本车道内预留侧向空间。实际行驶仍逐帧经过避障和制动判断。
                lane=self._lane_at(*self._prev_position,self.heading)
                width=lane.width if lane else 3.5
                room=max(0.0,min(0.65,(width-msg.main_vehicle.width)/2-0.22-abs(self._lane_d)))
                nearby=[]
                for ob in msg.obstacles:
                    if not single.is_vehicle(ob) or math.hypot(ob.vel_x,ob.vel_y)>0.25:
                        continue
                    dx,dy=ob.pos_x-goal[0],ob.pos_y-goal[1]
                    if math.hypot(dx,dy)>11:
                        continue
                    h=-math.radians(ob.ori_z)-self.heading
                    nearby.append((dx*self.u[0]+dy*self.u[1],dx*self.n[0]+dy*self.n[1],
                                   math.cos(h),self.side*math.sin(h),(ob.length or 4.5)/2,(ob.width or 1.85)/2))
                preferred=-min(room,max(0.0,4.45-self.depth))
                candidates=[]
                for bias in sorted({0.0,preferred,-room/2,-room}):
                    for start in (self.start,self.start-0.32,self.start-0.58,self.start+0.32):
                        margin,error=self._parking_margin(msg,nearby,start,bias)
                        cost=4*max(0,0.32-margin)+error+0.24*abs(preferred-bias)+0.16*abs(start-self.start)
                        candidates.append((cost,start,bias,margin))
                _,self.start,self.approach_bias,margin=min(candidates)
                self._park_reverse_start=self._world(self.start,-self.depth+self.approach_bias)
                self._park_path=single.Path([self._prev_position,self._park_reverse_start])
                logger.info("[泊车规划] 邻车=%d 侧距=%.2f 进场横移=%.2f 起倒点=%.2f 估计车间余量=%s",
                            len(nearby),self.depth,self.approach_bias,self.start,
                            round(margin,3) if nearby else "未检测到邻车")

            def _parking_approach(self, msg, path, ego_s, cap):
                self._approach = self._park_path is None
                if not self._approach:
                    return cap
                _, self._lane_d, _ = path.project(*self._prev_position, hint=self._hint)
                curve = path.max_curvature_ahead(ego_s, 12, step=1.0)
                cap = min(cap, 4.75, math.sqrt(1.50/max(0.001,curve)))
                d = abs(self._lane_d)
                if d > 0.35:
                    cap = min(cap,max(0.0,3.0*(1.0-d)))
                if self._goal_dist is not None:
                    left = abs(self._goal_dist)
                    cap = min(cap,math.sqrt(9+1.8*max(0,left-29)))
                    # 近端无解则停车。
                    cap = min(cap, math.sqrt(1.6**2 + 1.5*max(0,left-19)))
                    if left<12:
                        cap = min(cap,max(0.0,0.55*(left-4)))
                return cap

            # Scene21 仍决定几何、转向、换挡、避障和停车。只在确认倒挡后补偿低响应。
            _reverse_u = 0.0
            _still_r = 0.0
            _reverse_pause = 0.0
            _reverse_attempts = 0
            _brake_feedback = 0.0
            _conflict_wait = False

            def _conflict_constraint(self, msg, ref, rs, speed, target):
                cap, wait = super()._conflict_constraint(msg, ref, rs, speed, target)
                self._conflict_wait = wait or cap < target - 1e-6
                return cap, wait

            def _control(self, v, target, now, dt):
                u,b = super()._control(v,target,now,dt)
                if self.NUMBER != 21 or not self.reverse or self.phase != "reverse":
                    self._reverse_u = self._still_r = 0.0
                    return u,b
                if (self._urgent or self._guard_limited or self._conflict_wait or b>0
                        or target<=0.12 or self._brake_feedback>0.001
                        or single.as_enum(single.GearMode,self._gear,None)!=single.GearMode.REVERSE):
                    self._reverse_u = self._still_r = 0.0
                    if self._urgent or self._conflict_wait or self._brake_feedback>0.001 or self._gear!=single.GearMode.REVERSE:
                        return 0.0,b
                    return u,b
                dt = min(dt,0.05)
                af = self.longitudinal.filtered_accel
                peak = max(af,self._a)
                if v >= target-0.025 or v+max(0,peak)*0.18 >= target or peak>1.05:
                    self._reverse_u = self._still_r = 0.0
                    return 0.0,b
                if now<self._reverse_pause:
                    return 0.0,b
                if v<0.035:
                    self._still_r+=dt
                else:
                    self._still_r=0.0
                    self._reverse_attempts=0
                if self._still_r>=6.5:
                    self._reverse_attempts+=1
                    self._reverse_u=self._still_r=0.0
                    self._reverse_pause=now+0.6
                    logger.warning("[倒车] 长时间无位移，停止补油，检查挡位、制动和车尾空间，次数=%d", self._reverse_attempts)
                    return 0.0,b
                if self._reverse_attempts>=2:
                    return u,b
                if self._reverse_u<=0.0:
                    self._reverse_u=min(u,0.0036)
                if v<0.035 and self._still_r<0.38:
                    return min(u,0.0036),b
                # 0.004 是原算法静止上限。每秒仅增加约 0.23 个百分点。
                desired=min(0.34,1.25*(target-v-0.025))
                rate=single.clamp(0.016*(desired-af),-0.040,0.0023 if v<0.10 else 0.005)
                if peak>0.65:
                    rate=min(rate,-0.020)
                self._reverse_u=single.clamp(self._reverse_u+rate*dt,0.0,0.015)
                return self._reverse_u,0.0

        class LongitudinalControl:
            def _straight_response(self,msg,speed,gap,dt,ceiling,rate):
                # SDK 的 DRIVE 是前进模式，没有可指定的机械挡号。
                # 用实测速率变化调节踏板，不在固定车速反复切断动力。
                c=self.longitudinal
                clear=(self._curve<=0.015 and abs(self.pursuit.last_steering)<0.08
                       and abs(self._lane_d)<0.30 and self._goal_dist is not None
                       and self._goal_dist>18 and speed>4.25 and gap>0.10)
                if not clear:
                    self._flat_time=0.0
                    return ceiling,rate
                measured=max(self._a,c.filtered_accel)
                if abs(c.filtered_accel)<0.12 and gap>0.60:
                    self._flat_time+=dt
                else:
                    self._flat_time=0.0
                if self._flat_time > (3.0 if speed >= 4.55 else 9.0):
                    if not self._saturation_logged:
                        logger.warning("[直行] 增油后仍无提速，停止累加。请核对仿真车辆动力配置。")
                        self._saturation_logged=True
                    return 0.085,-0.012 if self._drive_u>0.018 else 0.0
                if measured>1.5:
                    return min(ceiling,0.012),-0.065
                desired=min(0.85,1.3*(gap-0.05))
                rate=single.clamp(0.026*(desired-c.filtered_accel),-0.070,0.010)
                if measured>0.95:
                    rate=min(rate,-0.025)
                return min(self.cfg.MAX_THROTTLE,0.085),rate

        class SpeedPlan:
            def _base_speed(self, msg, path, ego_s, sim_now):
                if self.NUMBER == 21:
                    cap = single.SceneBase._base_speed(self,msg,path,ego_s,sim_now)
                    return self._parking_approach(msg,path,ego_s,cap)
                if self.NUMBER == 5:
                    # 提前 18 米检查弯道。只提高平直段速度，弯前按制动距离收油。
                    cap=super()._base_speed(msg,path,ego_s,sim_now)
                    for ref,rs in ((path,ego_s),(self._measure_path,self._measure_s)):
                        for d in range(0,19):
                            if rs+d>=ref.length: break
                            if ref.curvature_at(rs+d)>0.026:
                                cap=min(cap,math.sqrt(2.05**2+2*0.85*max(0,d-4)))
                                break
                    if self.longitudinal.bending:
                        cap=min(cap,2.05)
                    if self._goal_dist is not None:
                        cap=min(cap,math.sqrt(2.4**2+1.7*max(0,self._goal_dist-3)))
                    return cap
                if self.NUMBER == 1:
                    self._curve = path.max_curvature_ahead(ego_s,15.0,step=1.0)
                    _, self._lane_d, _ = path.project(*self._prev_position,hint=self._hint)
                if self.NUMBER != 7:
                    cap=super()._base_speed(msg, path, ego_s, sim_now)
                    if self.NUMBER==1 and self._goal_dist is not None:
                        cap=min(cap,math.sqrt(4.65**2+1.8*max(0,self._goal_dist-5)))
                    return cap
                # 调用公共规划器保留标志限速、静态障碍及制动距离，
                # 仅替换 Scene07 单项训练中持续锁存的 2.25 m/s 弯速。
                cap = single.SceneBase._base_speed(self, msg, path, ego_s, sim_now)
                k, reverse = self._preview(path, ego_s)
                if self._measure_path is not path:
                    k2, reverse2 = self._preview(self._measure_path, self._measure_s)
                    k, reverse = max(k, k2), reverse or reverse2
                self._curve = k
                bending = k > 0.020 or abs(self.pursuit.last_steering) > 0.095
                self.longitudinal.bending = bending
                # V7 只对连续场景一的第四项生效。平缓弯中提速，急弯恢复原横向加速度。
                if bending:
                    severity = single.clamp((k - 0.11) / 0.045, 0.0, 1.0)
                    lateral = min(self.cfg.LATERAL_ACCEL, 2.30 - 0.50 * severity)
                    limit = min(4.20 if reverse else 4.65,
                                math.sqrt(lateral / max(k, 0.001)))
                    # 方向盘大幅转动或横向偏差增大时优先回到中心。
                    _, offset, _ = path.project(float(msg.pose_gnss.pos_x),
                                                float(msg.pose_gnss.pos_y), hint=self._hint)
                    if abs(offset) > 0.48 or abs(self.pursuit.last_steering) > 0.65:
                        limit = min(limit, 3.45 if reverse else 3.90)
                    cap = min(cap, limit)
                # 立即接受降速要求，缓升出弯速度，避免换向点突然冲油。
                old = getattr(self, "_exit_cap", cap)
                self._exit_cap = min(cap, old + 1.05 * min(0.1, self._frame_dt))
                return self._exit_cap

        class PedalControl:
            def _pedals(self, msg, speed, target, now, forward, waiting):
                u, b = super()._pedals(msg, speed, target, now, forward, waiting)
                if self.NUMBER == 21:
                    return self._park_control(msg,speed,target,forward,waiting,u,b)
                if self.NUMBER not in (1, 5, 7):
                    return u, b
                c = self.longitudinal
                ego = msg.main_vehicle
                dt = now - self._drive_t if self._drive_t is not None else 0.0
                if dt < 0 or dt > 0.25:
                    self._drive_u, self._phase, dt = 0.0, "待命", 0.0
                self._drive_t = now
                self._trip += speed * dt
                if self.NUMBER == 7:
                    self._dbg["曲率"] = round(self._curve, 4)
                    self._dbg["转向"] = round(self.pursuit.last_steering, 3)
                    if self._goal_dist is not None:
                        left = max(0.1, 200.0 - float(msg.scene_status.used_time))
                        self._dbg["最低所需均速"] = round(max(0.0, self._goal_dist) / left, 2)
                dt = min(dt, 0.067)
                limit = min(target, self._speed_cap, self.cfg.MAX_SPEED,
                            self.cfg.RULE_LIMIT, self.cfg.STRAIGHT_SPEED)
                gear_ok = (self._gear is None or self._gear == single.GearMode.DRIVE
                           or getattr(self._gear, "name", "") == "DRIVE")
                constrained = target < self._dbg.get("base", target) - 1e-5
                a = max(c.filtered_accel, c._accel)
                if (not forward or waiting or self._urgent or self.hold_start is not None
                        or self._path_source not in ("trajectory", "route")
                        or not gear_ok or constrained or limit < 0.60 or b > 0
                        or (ego.brake or 0.0) > 0.001):
                    self._flat_time = 0.0
                    self._phase, self._drive_u = "基础控制", 0.0
                    if waiting or self._urgent or not forward or not gear_ok or (ego.brake or 0.0) > 0.001:
                        return 0.0, b
                    return u, b
                gap = limit - speed
                if gap <= 0 or a >= 2.2 or speed + 0.18 * max(0.0, a) >= limit:
                    self._flat_time = 0.0
                    self._phase, self._drive_u = "收油", 0.0
                    return 0.0, b
                release = min(self.RELEASE, limit - 0.20)
                boost = speed < release and (self._phase == "持续给油" or gap > 0.55)
                self._phase = "持续给油" if boost else "巡航"
                desired = min(1.05 if boost else 0.50, max(0.0, 1.55 * (gap - 0.035)))
                if getattr(self.longitudinal,"bending",False):
                    desired = min(desired, 0.72)
                # 以反馈加速度限制油门变化。接近目标后由小油门维持速度。
                if self._drive_u == 0:
                    self._drive_u = min(u, 0.004)
                rate = max(-0.09, min(0.018, 0.035 * (desired - c.filtered_accel)))
                if a > 1.45:
                    rate = min(rate, -0.045)
                # 17 km/h 仅作起步阶段切换点，直道持续有速度差时不锁死在 0.012。
                ceiling = min(self.cfg.MAX_THROTTLE, self.MAX_DRIVE if boost else 0.012)
                if (self.NUMBER in (1,7) and not getattr(c,"bending",False)
                        and limit > self.RELEASE and speed > 4.25 and gap > 0.08):
                    ceiling = min(self.cfg.MAX_THROTTLE,0.042)
                    if speed > 4.65:
                        rate = min(rate,0.012)
                if speed < 1.0:
                    rate = min(rate, 0.010)
                if self.NUMBER==1:
                    ceiling,rate=self._straight_response(msg,speed,gap,dt,ceiling,rate)
                if self.NUMBER==5 and not self._start_motion:
                    # 起步存在执行延迟。出现初动后提前收油，控制残余扭矩。
                    if speed>0.012 or self._a>0.30:
                        self._start_motion=True
                        self._drive_u=0.0
                        return 0.0,0.0
                    rate=min(rate,0.0035)
                    ceiling=min(ceiling,0.0085+0.002*max(0.0,min(5.0,now-1.7)))
                if self.NUMBER==5 and self._start_motion and speed<2.55:
                    # 低速驱动存在滞后，限制再次给油的增长速度，过渡到正常速度时平滑放宽。
                    ceiling=min(ceiling,0.008+0.002*max(0.0,speed-1.0))
                    rate=min(rate,0.005 if speed<1.8 else 0.007)
                    if a>0.65 or c.filtered_accel>0.45:
                        rate=min(rate,-0.022)
                    if a>1.15:
                        self._drive_u=0.0
                        return 0.0,0.0
                if self._a > 1.75:
                    self._drive_u = 0.0
                    return 0.0,0.0
                self._drive_u = max(0.0, min(ceiling, self._drive_u + dt * rate))
                return self._drive_u, 0.0

            def _parking_direction(self, msg, path, ego_s, speed):
                # 近场泊车拥有独立换挡流程，远端仍应沿车道前进。
                if self.NUMBER == 21 and not self._slot_active:
                    return True
                return super()._parking_direction(msg,path,ego_s,speed)

        class LianxuController(FrameMonitor, ParkingControl, LongitudinalControl, SpeedPlan, PedalControl, element):
            """场景一独立控制器，每次切题重建状态。"""

        return LianxuController

    return SimpleNamespace(SPEC=SPEC, reverse_vertical=True,
                           make_controller_class=make_controller_class)
# endregion


# region 连续场景2  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
def scene_2():
    """场景2专用。上半部分调整元素与参数，下半部分调整驾驶方法。"""
    logger = logging.getLogger("lianxu.s2")
    _OV_FOLLOW_SC2 = {"FOLLOW_GAP": 10.5, "SAFETY_GAP": 9.7}
    _OV_OVERTAKE_SC2 = {
        "OVERTAKE_SPEED": 8.0,
        "OVERTAKE_OFFSET": 2.9,
        "OVERTAKE_RAMP": 16.0,
    }
    LANE_CHANGE_MIDDLE_TRIGGER = 1.45   # m
    LANE_CHANGE_MIDDLE_OFFSET = 0.0     # m（0 = 不做额外横向闪避）
    _OV_LANE_CHANGE_SC2 = {"STATIC_OBSTACLE_RANGE": 0.0}
    _OV_RING_SC2 = {"STATIC_OBSTACLE_RANGE": 0.0}
    _OV_PARK_SC2 = {
        "PARK_SPEED": 2.0,
        "FOLLOW_GAP": 10.5,
        "SAFETY_GAP": 8.0,
        # 横向预置从 0.28 降到 0.15：终点更居中，同时配合下面回退仍能避开前车。
        "PARK_PARALLEL_TARGET_BIAS": 0.15,
    }
    SC2_PARALLEL_ALONG_BIAS = -0.6


    # ---- 连续场景 2（Level 1，基准 210s，满分 800） ----
    SPEC = ScenarioSpec(
        idx=2,
        level=1,
        base_time=210.0,
        overrides={"FOLLOW_GAP": 6.0},
        elements=(
            _el(0, "连续转弯", (), 200, 100, line_penalty=20,
                overrides={"LATERAL_ACCEL":2.30, "CRUISE_SPEED":5.65, "STRAIGHT_SPEED":5.65}),
            _el(1, "车辆直行", (), 100, 100, line_penalty=10,
                overrides={"CRUISE_SPEED":6.2,"STRAIGHT_SPEED":6.2}),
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


    def make_controller_class(single: ModuleType, element: type) -> type:
        class LongitudinalControl:
            def _straight_response(self,msg,speed,gap,dt,ceiling,rate):
                # SDK 的 DRIVE 是前进模式，没有可指定的机械挡号。
                # 用实测速率变化调节踏板，不在固定车速反复切断动力。
                c=self.longitudinal
                clear=(self._curve<=0.015 and abs(self.pursuit.last_steering)<0.08
                       and abs(self._lane_d)<0.30 and self._goal_dist is not None
                       and self._goal_dist>18 and speed>4.25 and gap>0.10)
                if not clear:
                    self._flat_time=0.0
                    return ceiling,rate
                measured=max(self._a,c.filtered_accel)
                if abs(c.filtered_accel)<0.12 and gap>0.60:
                    self._flat_time+=dt
                else:
                    self._flat_time=0.0
                if self._flat_time > (3.0 if speed >= 4.55 else 9.0):
                    if not self._saturation_logged:
                        logger.warning("[直行] 增油后仍无提速，停止累加。请核对仿真车辆动力配置。")
                        self._saturation_logged=True
                    return 0.085,-0.012 if self._drive_u>0.018 else 0.0
                if measured>1.5:
                    return min(ceiling,0.012),-0.065
                desired=min(0.85,1.3*(gap-0.05))
                rate=single.clamp(0.026*(desired-c.filtered_accel),-0.070,0.010)
                if measured>0.95:
                    rate=min(rate,-0.025)
                return min(self.cfg.MAX_THROTTLE,0.085),rate
        class LaneEntry:
            """只在场景二变道未获准时沿原车道寻找窗口，每帧重新检查。"""
            _search_cap = None
            _gap_reason = ""
            _log_gap_at = -1.
            _gap_state = None
            _initial_axis = None

            def _permitted(self, lane, side):
                allowed = super()._permitted(lane, side)
                if self.NUMBER == 11 and not allowed:
                    border = lane.left_border if side > 0 else lane.right_border
                    self._gap_reason = f"车道{lane.id} 边界={border.type}"
                return allowed

            def _entry_clear(self, msg, axis, start, shift, length):
                ok = super()._entry_clear(msg, axis, start, shift, length)
                if not ok:
                    self._gap_reason = "目标车道间距不足"
                return ok

            def _drive_path(self, msg, path, ego_s, x, y, goal):
                if self.NUMBER != 11:
                    return super()._drive_path(msg,path,ego_s,x,y,goal)
                self._search_cap = None
                self._gap_reason = ""
                result = super()._drive_path(msg,path,ego_s,x,y,goal)
                if not self._waiting_for_gap or goal is None:
                    if self._gap_state:
                        logger.info("[变道] 结束等待 t=%.2f 已规划=%s",msg.scene_status.used_time,self._drive_plan is not None)
                        self._gap_state = None
                    return result

                # 不沿未获准的斜向路线行驶。撤回尚未起步的旧并线计划。
                if self._drive_plan is not None:
                    self._drive_plan = self._merge = None
                    self._static_avoid_dir = 0.
                yaw = single.ego_yaw(msg)
                lane = self._lane_at(x,y,yaw)
                ref = next((r for obj,r in self._lane_index if obj is lane),None)
                if ref is None and not self._lane_index:
                    # 无地图时固定首次等待时的直线轴，避免每帧按车头方向漂移。
                    if self._initial_axis is None:
                        self._initial_axis = result[0]
                    ref = self._initial_axis
                cap, room = 0., 0.
                if ref is not None and not ref.is_empty:
                    at,d,_ = ref.project(x,y)
                    heading = ref.smooth_heading(at)
                    along = (goal[0]-x)*math.cos(heading)+(goal[1]-y)*math.sin(heading)
                    # 给实际并线预留距离。短车道段末端仅在有对齐的后续车道时继续。
                    runway = ref.length-at
                    if runway < 6.:
                        ex,ey = ref.point_at(ref.length)
                        h = ref.smooth_heading(ref.length)
                        for obj,r in self._lane_index:
                            if obj is lane or math.dist((ex,ey),r.point_at(0)) > .45:
                                continue
                            if abs(single.wrap_angle(r.smooth_heading(0)-h)) < .12:
                                ref = single.Path(ref.points+r.points)
                                runway = ref.length-at
                                break
                    room = min(along-15.,runway-self._half_length(msg)-.6)
                    if abs(d) < .68 and abs(single.wrap_angle(heading-yaw)) < .40:
                        result = ref,at,d
                        # 先用本车道实际障碍净距限速，后续仍执行让行、跟车和车身保护。
                        for ob in msg.obstacles:
                            if ob.type in single.NON_BLOCKING_TYPES:
                                continue
                            ds,side = ref.nearby(ob.pos_x,ob.pos_y,at)
                            width = ob.width or (1.9 if single.is_vehicle(ob) else .7)
                            if ds > 0 and abs(side) < (msg.main_vehicle.width+width)/2+.32:
                                half = (ob.length or (4.5 if single.is_vehicle(ob) else .7))/2
                                room = min(room,ds-self._half_length(msg)-half-1.2)
                        cap = min(1.65,single.stopping_speed(max(0.,room),1.25,.35))
                        if cap < .20:
                            cap = 0.
                self._search_cap = cap
                t = float(msg.scene_status.used_time)
                state = (self._gap_reason or "可用并线长度不足", cap>0)
                if state != self._gap_state or t >= self._log_gap_at:
                    self._gap_state,self._log_gap_at = state,t+1.
                    obs = [(o.id,str(o.type),round(o.pos_x,2),round(o.pos_y,2))
                           for o in msg.obstacles if math.hypot(o.pos_x-x,o.pos_y-y)<30][:12]
                    logger.info("[变道等待] t=%.2f 原因=%s 终点=%s 车道=%s 原车道余量=%.2f 速度上限=%.2f 附近对象=%s",
                                t,state[0],goal,getattr(lane,"id",None),room,cap,obs)
                return result

        class SpeedPlan:
            def _base_speed(self, msg, path, ego_s, sim_now):
                _, self._lane_d, _ = path.project(*self._prev_position,hint=self._hint)
                if self.NUMBER == 11 and self._search_cap is not None:
                    cap = single.SceneBase._base_speed(self,msg,path,ego_s,sim_now)
                    return min(cap,self._search_cap)
                if self.NUMBER != 7:
                    cap=super()._base_speed(msg, path, ego_s, sim_now)
                    if self.NUMBER==1 and self._goal_dist is not None:
                        cap=min(cap,math.sqrt(4.65**2+1.8*max(0,self._goal_dist-5)))
                    return cap
                # 调用公共规划器保留标志限速、静态障碍及制动距离，
                # 仅替换 Scene07 单项训练中持续锁存的 2.25 m/s 弯速。
                cap = single.SceneBase._base_speed(self, msg, path, ego_s, sim_now)
                k, reverse = self._preview(path, ego_s)
                if self._measure_path is not path:
                    k2, reverse2 = self._preview(self._measure_path, self._measure_s)
                    k, reverse = max(k, k2), reverse or reverse2
                self._curve = k
                bending = k > 0.020 or abs(self.pursuit.last_steering) > 0.095
                self.longitudinal.bending = bending
                # 连续场景二起始连续转弯。平缓弯中提速，急弯恢复原横向加速度。
                if bending:
                    severity = single.clamp((k - 0.11) / 0.045, 0.0, 1.0)
                    lateral = min(self.cfg.LATERAL_ACCEL, 2.30 - 0.50 * severity)
                    limit = min(4.20 if reverse else 4.65,
                                math.sqrt(lateral / max(k, 0.001)))
                    # 方向盘大幅转动或横向偏差增大时优先回到中心。
                    _, offset, _ = path.project(float(msg.pose_gnss.pos_x),
                                                float(msg.pose_gnss.pos_y), hint=self._hint)
                    if abs(offset) > 0.48 or abs(self.pursuit.last_steering) > 0.65:
                        limit = min(limit, 3.45 if reverse else 3.90)
                    cap = min(cap, limit)
                # 立即接受降速要求，缓升出弯速度，避免换向点突然冲油。
                old = getattr(self, "_exit_cap", cap)
                self._exit_cap = min(cap, old + 1.05 * min(0.1, self._frame_dt))
                return self._exit_cap

        class ParallelParking:
            """场景二平行泊车。沿原路线接近换挡点，静止确认后再按实际位姿倒车。"""
            _park_confirmed = False
            _park_since = None
            _park_log_time = -1.
            _park_phase = ""
            _park_u = _park_b = 0.
            _park_local = False
            _shift_time = None
            _shift_point = None
            _park_accel = 0.
            _park_guard = False

            def _goal_constraint(self,msg,ego_s,speed,goal_dist,target,sim_now):
                cap, state = super()._goal_constraint(msg,ego_s,speed,goal_dist,target,sim_now)
                if self.NUMBER == 22 and not self._park_overshoot and goal_dist is not None:
                    # 按车位距离预减速，避免锁定路径当帧目标从 8 突降至 3.5。
                    remaining = max(0.,goal_dist-self.cfg.PARK_LATCH_DIST-1.8)
                    cap = min(cap,4.8,math.sqrt(self.cfg.PARK_OVERSHOOT_SPEED**2+1.6*remaining))
                if self.NUMBER != 22 or not self._park_overshoot:
                    return cap,state
                if not self.reverse and self._park_reverse_start is not None:
                    sx,sy = self._park_reverse_start
                    x,y = self._prev_position
                    h = single.ego_yaw(msg)
                    self._to_shift = (sx-x)*math.cos(h)+(sy-y)*math.sin(h)
                    cap = min(cap, single.stopping_speed(max(0.,self._to_shift-.16),.83,.28))
                elif self.reverse:
                    along,_ = self._slot_error()
                    cap = min(cap,.82,max(.16,.68*along))
                return cap,state

            def _parking_direction(self,msg,path,ego_s,speed):
                if self.NUMBER != 22 or not self._park_overshoot or self.reverse:
                    return super()._parking_direction(msg,path,ego_s,speed)
                # 接近时仅由距离速度曲线减速，避免反复切换到强制刹停。
                if self._to_shift > .36:
                    self._park_switch_brake = False
                    self._reverse_wait = self._shift_point = None
                    return True
                now = float(msg.scene_status.used_time)
                self._park_switch_brake = True
                if (speed > .045 or self._shift_point is None
                        or math.dist(self._prev_position,self._shift_point) > .025):
                    self._shift_point = self._prev_position
                    self._reverse_wait = None
                # 保留基础算法的连续静止 0.20 秒检查及两段圆弧规划。
                forward = super()._parking_direction(msg,path,ego_s,speed)
                if self.reverse:
                    self._shift_time = now
                    self._park_u = 0.
                return forward

            def _guard(self,msg,speed,target,forward):
                cap,wait = super()._guard(msg,speed,target,forward)
                if self.NUMBER == 22:
                    self._park_guard = wait or self._urgent or cap < target-1e-6
                return cap,wait

            def _parking_pedals(self,msg,v,goal,t,forward,wait):
                dt = single.clamp(self._frame_dt,.005,.067)
                self._park_accel += min(1.,dt/.12)*(self._a-self._park_accel)
                expected = single.GearMode.DRIVE if forward else single.GearMode.REVERSE
                ready = self._gear is None or self._gear == expected
                if not forward and (self._shift_time is None or t-self._shift_time < .25):
                    ready = False
                if not ready or self._park_switch_brake:
                    goal = 0.
                err = goal-v
                if goal <= .001 or err < -.055:
                    self._park_u = 0.
                    # 换挡点静止保持用小制动力，避免低速时反复满刹导致速度回报震荡。
                    demand = min(.069,max(.0,-err*.053))
                    if goal <= .001:
                        demand = max(.012 if v < .12 else .021,demand)
                    if self._a < -2.2:
                        demand *= .38
                    self._park_b = min(demand,self._park_b+.24*dt)
                elif err <= .025 or (msg.main_vehicle.brake or 0.) > .002:
                    self._park_u = self._park_b = 0.
                else:
                    self._park_b = 0.
                    a = max(self._a, self._park_accel)
                    desired = min(.65 if forward else .52,1.2*err)
                    rate = single.clamp(.018*(desired-self._park_accel),-.05,.0045)
                    if a > .8 or v+.20*max(0.,a) >= goal:
                        rate = min(rate,-.011)
                    if self._park_u == 0. and a < .3:
                        self._park_u = min(.0035,.004*err+.001)
                    ceiling = min(self.cfg.MAX_THROTTLE,.016 if forward else .013)
                    self._park_u = single.clamp(self._park_u+rate*dt,0.,ceiling)
                    if a > 1.65:
                        self._park_u = 0.
                self._park_local = True
                return self._park_u,self._park_b

            def _parking_feedback(self,msg,cmd,t,v):
                if self._park_local and not self._urgent and not self._park_guard and self.hold_start is None:
                    # 覆盖引擎低速零目标时附加的 0.45 制动，仅限正常调速。
                    cmd.throttle,cmd.brake = self._park_u,self._park_b
                parked = (self.reverse and self.hold_start is not None and v <= .055
                          and cmd.gear == single.GearMode.PARKING and self._gear == cmd.gear)
                if parked:
                    if self._park_since is None:
                        self._park_since = t
                    if t-self._park_since >= 5.:
                        self._park_confirmed = True
                else:
                    self._park_since = None
                    self._park_confirmed = False
                mode = ("已保持5秒" if self._park_confirmed else "驻车" if self.hold_start is not None
                        else "避障" if self._park_guard else "倒车" if self.reverse
                        else "换挡停车" if self._park_switch_brake else "接近")
                if t >= self._park_log_time or mode != self._park_phase:
                    self._park_phase,self._park_log_time = mode,t+.5
                    logger.info("[平行泊车] t=%.2f %s 目标点=%s 换挡点=%s 至换挡点=%s 车位纵横误差=%s 实际挡=%s 指令挡=%s 速度=%.3f 静止计时=%s",
                        t,mode,self._park_target,self._park_reverse_start,
                        getattr(self,"_to_shift",None) if not self.reverse else None,
                        self._slot_error() if self._park_overshoot else None,self._gear,cmd.gear,v,self._reverse_wait)

            _axis_sample = None
            _axis_offset = 0.
            _rear_tracking = False

            def _slot_error(self):
                along,side = super()._slot_error()
                if self.NUMBER == 22 and self._rear_tracking:
                    # 圆弧几何基于后轴，停车判定仍使用原始车身参考点。
                    yaw = self._axis_sample_yaw
                    delta = single.wrap_angle(yaw-self._park_final_yaw)
                    along += self._axis_offset*(1.-math.cos(delta))
                    side -= self._axis_offset*math.sin(delta)
                return along,side

            def _script_steer(self,msg):
                if self.NUMBER != 22:
                    return super()._script_steer(msg)
                yaw = self._axis_sample_yaw = single.ego_yaw(msg)
                x,y = self._prev_position
                if self._axis_sample is None:
                    self._axis_sample = (x,y,yaw)
                x0,y0,h0 = self._axis_sample
                dh = single.wrap_angle(yaw-h0)
                if abs(dh) > .085:
                    mid = h0 + .5*dh
                    offset = ((y-y0)*math.cos(mid)-(x-x0)*math.sin(mid))/(2*math.sin(.5*dh))
                    if -.35 <= offset <= 2.1:
                        self._axis_offset = .25*self._axis_offset+.75*max(0.,offset)
                    self._axis_sample = (x,y,yaw)
                self._rear_tracking = True
                try:
                    return super()._script_steer(msg)
                finally:
                    self._rear_tracking = False

        class PedalControl:
            # 仅用于场景二的连续转弯。每次切题都会创建新实例。
            _s2_soft_done = False
            _s2_drive_seconds = 0.0
            _s2_soft_end = 0.0

            def _pedals(self, msg, speed, target, now, forward, waiting):
                if (self.NUMBER == 22 and not self._park_guard
                        and not self._urgent and not waiting and not self._stalled
                        and self._dbg.get("follow",self._dbg.get("yield",0.)) >= self._dbg.get("goal",math.inf)-1e-6):
                    return self._parking_pedals(msg,speed,target,now,forward,waiting)
                u, b = super()._pedals(msg, speed, target, now, forward, waiting)
                if self.NUMBER not in (1, 7):
                    return u, b
                c = self.longitudinal
                ego = msg.main_vehicle
                dt = now - self._drive_t if self._drive_t is not None else 0.0
                if dt < 0 or dt > 0.25:
                    self._drive_u, self._phase, dt = 0.0, "待命", 0.0
                self._drive_t = now
                self._trip += speed * dt
                if self.NUMBER == 7:
                    self._dbg["曲率"] = round(self._curve, 4)
                    self._dbg["转向"] = round(self.pursuit.last_steering, 3)
                    if self._goal_dist is not None:
                        left = max(0.1, 200.0 - float(msg.scene_status.used_time))
                        self._dbg["最低所需均速"] = round(max(0.0, self._goal_dist) / left, 2)
                dt = min(dt, 0.067)
                limit = min(target, self._speed_cap, self.cfg.MAX_SPEED,
                            self.cfg.RULE_LIMIT, self.cfg.STRAIGHT_SPEED)
                gear_ok = (self._gear is None or self._gear == single.GearMode.DRIVE
                           or getattr(self._gear, "name", "") == "DRIVE")
                constrained = target < self._dbg.get("base", target) - 1e-5
                a = max(c.filtered_accel, c._accel)
                if (not forward or waiting or self._urgent or self.hold_start is not None
                        or self._path_source not in ("trajectory", "route")
                        or not gear_ok or constrained or limit < 0.60 or b > 0
                        or (ego.brake or 0.0) > 0.001):
                    self._flat_time = 0.0
                    self._phase, self._drive_u = "基础控制", 0.0
                    if waiting or self._urgent or not forward or not gear_ok or (ego.brake or 0.0) > 0.001:
                        return 0.0, b
                    return u, b
                gap = limit - speed
                if gap <= 0 or a >= 2.2 or speed + 0.18 * max(0.0, a) >= limit:
                    self._flat_time = 0.0
                    self._phase, self._drive_u = "收油", 0.0
                    return 0.0, b
                release = min(self.RELEASE, limit - 0.20)
                boost = speed < release and (self._phase == "持续给油" or gap > 0.55)
                self._phase = "持续给油" if boost else "巡航"
                desired = min(1.05 if boost else 0.50, max(0.0, 1.55 * (gap - 0.035)))
                if getattr(self.longitudinal,"bending",False):
                    desired = min(desired, 0.72)
                # 以反馈加速度限制油门变化。接近目标后由小油门维持速度。
                if self._drive_u == 0:
                    self._drive_u = min(u, 0.004)
                rate = max(-0.09, min(0.018, 0.035 * (desired - c.filtered_accel)))
                if a > 1.45:
                    rate = min(rate, -0.045)
                # 17 km/h 仅作起步阶段切换点，直道持续有速度差时不锁死在 0.012。
                ceiling = min(self.cfg.MAX_THROTTLE, self.MAX_DRIVE if boost else 0.012)
                if (self.NUMBER in (1,7) and not getattr(c,"bending",False)
                        and limit > self.RELEASE and speed > 4.25 and gap > 0.08):
                    ceiling = min(self.cfg.MAX_THROTTLE,0.042)
                    if speed > 4.65:
                        rate = min(rate,0.012)
                if self.NUMBER == 7:
                    # 进入这里前已检查挡位、制动、等待、限速和避障约束。
                    # 按允许驱动的时间结束缓起步，不依赖行驶里程。
                    self._s2_drive_seconds += dt
                    if not self._s2_soft_done:
                        moved = speed >= .12 or (speed >= .06 and self._a > .55)
                        if moved or self._s2_drive_seconds >= 2.2:
                            self._s2_soft_done = True
                            self._s2_soft_end = self._s2_drive_seconds
                            logger.info("[场景二起步] t=%.3f 速度=%.3f 结束缓起步 原因=%s",
                                        now, speed, "已移动" if moved else "达到时限")
                            # 首次初动只减一次油门，随后恢复正常加速反馈。
                            if moved and self._a > .55:
                                self._drive_u = min(self._drive_u,.002)
                        else:
                            ceiling = min(ceiling,.008)
                            rate = min(rate,.003)
                    if self._s2_soft_done and speed < 1.5:
                        # 低速过渡限幅逐渐放开，避免执行延迟导致瞬时扭矩过高。
                        elapsed = self._s2_drive_seconds - self._s2_soft_end
                        ceiling = min(ceiling, .0095 + .0025*elapsed)
                        if 1.0 <= speed < 1.5 and elapsed < 4.:
                            rate = min(rate,.010)
                            ceiling = min(ceiling,.0105)
                if speed < 1.0:
                    rate = min(rate, 0.010)
                if self.NUMBER==1:
                    ceiling,rate=self._straight_response(msg,speed,gap,dt,ceiling,rate)
                if self._a > 1.75:
                    self._drive_u = 0.0
                    return 0.0,0.0
                self._drive_u = max(0.0, min(ceiling, self._drive_u + dt * rate))
                return self._drive_u, 0.0


        class LianxuController(ParallelParking, LaneEntry, LongitudinalControl, SpeedPlan, PedalControl, element):
            """每次切换元素时直接继承 内置控制器 内对应的基础类。"""
            lianxu_reverse_vertical = False
            lianxu_scenario_idx = 2
            _lianxu_park_pass_logged = False
            _lianxu_lane_bias_logged = False
            _lianxu_lane_bias_scene = ""
            _lianxu_lane_bias_active = False
            _lianxu_park_front_hold = False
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

            RELEASE = 17.0 / 3.6
            MAX_DRIVE = 0.032
            _drive_u = _trip = _curve = _lane_d = _flat_time = 0.0
            _drive_t = _prev_sample = _gear = None
            _phase = "待命"
            _a = _peak_pos = _peak_neg = _trace_at = 0.0
            _violations = 0
            _saturation_logged = False
            _min_clear = math.inf
            _clear = None
            _last_mode = None
            _prev_drive = 0.0
            _lane_brake = 0.

            def _follow_constraint(self, msg, path, ego_s, speed, target,
                                   goal_remaining=None, ignore_static=False):
                cap, wait = super()._follow_constraint(
                    msg, path, ego_s, speed, target, goal_remaining, ignore_static)
                self._clear = None
                if self.NUMBER != 3 or self._gap_f is None or self._lead_last is None:
                    return cap, wait
                # 基础算法报告中心距。根据前车长度估算两车保险杠间的余量。
                lead = next((o for o in msg.obstacles if o.id == self._lead_id), None)
                if lead is None:
                    return cap, wait
                gap = min(self._gap_f, self._lead_last[1])
                self._clear = gap - self._half_length(msg) - (lead.length or 4.5) / 2
                self._min_clear = min(self._min_clear, self._clear)
                if self._clear <= 5.25 or gap < self.cfg.SAFETY_GAP:
                    return 0.0, True
                # 相对速度越大，越早收油。保留基础跟车与急刹约束。
                lead_v = min(self._lead_last[2], self._lead_speed_f)
                room = max(0., self._clear - 6.0 - .35 * max(0., speed - lead_v))
                return min(cap, lead_v + math.sqrt(2 * 1.45 * room)), wait

            def step(self, msg):
                self._gear = single.field(single.field(msg,"main_vehicle","data_main_vehicle"),"gear")
                return super().step(msg)

            def _step_valid(self, msg):
                t, v = float(msg.scene_status.used_time), msg.main_vehicle.speed
                dt = t - self._prev_sample[0] if self._prev_sample else 0.
                self._a = (v-self._prev_sample[1])/dt if .005 <= dt <= .25 else 0.
                self._prev_sample = (t,v)
                self._peak_pos = max(self._peak_pos, self._a)
                self._peak_neg = min(self._peak_neg, self._a)
                if abs(self._a) > 5:
                    self._violations += 1
                    logger.warning("[场景二加速度越限] %s t=%.3f a=%+.3f", self.scene_name,t,self._a)
                self._park_local = self._park_guard = False
                cmd = super()._step_valid(msg)
                if self.NUMBER == 22:
                    self._parking_feedback(msg,cmd,t,v)
                if self.NUMBER == 14 and t < 1.15 and not cmd.brake:
                    cmd.throttle = min(cmd.throttle,.0055+max(0.,t-.80)*.009)
                    self.longitudinal.last_throttle = cmd.throttle
                if self.NUMBER == 11:
                    # 正常等待的原地制动会造成车速抖动。仅平顺空旷车道下的常规制动。
                    open_front = all(o.type in single.NON_BLOCKING_TYPES or
                                     math.hypot(o.pos_x-msg.pose_gnss.pos_x,o.pos_y-msg.pose_gnss.pos_y)>8.
                                     for o in msg.obstacles)
                    if (self._search_cap is not None and open_front and not self._urgent
                            and cmd.gear == single.GearMode.DRIVE and cmd.brake > 0
                            and self.hold_start is None and self._path_source in ("trajectory","route")
                            and self._last_target >= self._dbg.get("base",math.inf)-1e-6):
                        cmd.brake = min(cmd.brake, .022 if v < .10 else .066,
                                        self._lane_brake+.30*min(.067,dt if dt>0 else 1/30))
                        if self._a < -2.6:
                            cmd.brake = min(cmd.brake,self._lane_brake*.45)
                        self.longitudinal.last_brake = cmd.brake
                    self._lane_brake = cmd.brake
                front = None
                if self.NUMBER == 22 and cmd.gear == single.GearMode.DRIVE and not self.reverse:
                    front = self._lianxu_moving_front_gap(msg)
                    if front < 11.0:
                        self._lianxu_park_front_hold = True
                    elif front > 13.5:
                        self._lianxu_park_front_hold = False
                    if self._lianxu_park_front_hold:
                        cmd.throttle = 0.
                        cmd.brake = max(cmd.brake, 1.0 if front < 7 + .4*v + v*v/6 else .10)
                    elif v > 1.2 and front < 13.5 + .4 * v:
                        cmd.throttle = 0.
                if self.NUMBER in (1,7) and self._a > 1.75:
                    cmd.throttle = 0.
                # 跟车和泊车等待解除后平缓恢复动力，不干预倒挡及紧急制动。
                if self.NUMBER in (3,22):
                    if cmd.gear == single.GearMode.DRIVE and not self.reverse and not cmd.brake:
                        limit = max(.004, self._prev_drive + .018 * min(.067,max(0.,dt)))
                        if self._a > 1.75:
                            limit = 0.
                        elif self._a > 1.05:
                            limit = self._prev_drive * .85
                        cmd.throttle = min(cmd.throttle, limit)
                        self._prev_drive = cmd.throttle
                    else:
                        self._prev_drive = 0.
                    self.longitudinal.last_throttle = cmd.throttle
                    self.longitudinal.last_brake = cmd.brake
                mode = (cmd.gear, self._lianxu_park_front_hold, getattr(self,"_overtake_active",False))
                if t >= self._trace_at or mode != self._last_mode:
                    self._last_mode, self._trace_at = mode, t+.30
                    logger.info("[V15场景二] %s t=%.2f 位置=(%.2f,%.2f) 车速=%.3f 加速度=%+.3f 目标=%s 油门=%.5f 制动=%.4f 转向=%.3f 横偏=%.3f 实际挡=%s 指令挡=%s 跟车净距估计=%s 超车=%s 泊车前距=%s 等前车=%s 规划=%s",
                        self.scene_name,t,msg.pose_gnss.pos_x,msg.pose_gnss.pos_y,v,self._a,
                        getattr(self,"_last_target",None),cmd.throttle,cmd.brake,cmd.steering,
                        self._lane_d,self._gear,cmd.gear,self._clear,mode[2],front,mode[1],getattr(self,"_dbg",{}))
                return cmd

            def close(self):
                logger.info("[场景二统计] %s 加速度范围 %.3f 至 %.3f 越限帧=%d 最小跟车净距估计=%s",
                    self.scene_name,self._peak_neg,self._peak_pos,self._violations,
                    round(self._min_clear,3) if math.isfinite(self._min_clear) else "无")
                super().close()

            def _parallel_path(self, msg, goal_point, *args, **kwargs):
                # 前车还没拉开距离时先不锁存平行泊车路径，避免忽略前车。
                if self.NUMBER == 22:
                    if self._lianxu_moving_front_gap(msg) <= 13.5:
                        return None
                    # 倒车起点整体回退：车头不再扫到前方停放车后角。
                    kwargs.setdefault("along_bias", SC2_PARALLEL_ALONG_BIAS)
                path = super()._parallel_path(msg, goal_point, *args, **kwargs)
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


        return LianxuController

    return SimpleNamespace(SPEC=SPEC, reverse_vertical=False,
                           make_controller_class=make_controller_class)
# endregion


# region 连续场景3  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
def scene_3():
    """场景3专用。上半部分调整元素与参数，下半部分调整驾驶方法。"""
    logger = logging.getLogger("lianxu.s3")
    _OV_FOLLOW = {"FOLLOW_GAP": 6.0, "SAFETY_GAP": 5.2}   # 原参数：其他连续场景不动
    _OV_INTERSECTION_SC3 = {"INTERSECTION_SPEED": 9.0}
    _OV_PARK_REVERSE_SC3 = {
        "CRUISE_SPEED": 3.0, "PARK_SPEED": 1.55, "PARK_REVERSE_SPEED": .80,
        "LATERAL_ACCEL": 1.25,
    }
    LX_MAX_FALLBACK_BRAKE = 0.10     # 路口限速兜底，约 4.5m/s²（原 0.35 太硬）

    # ---- 连续场景 3（Level 2，基准 285s，满分 1000） ----
    SPEC = ScenarioSpec(
        idx=3,
        level=2,
        base_time=285.0,
        overrides={
            "INTERSECTION_SPEED": 9.0,
            "LATERAL_ACCEL": 2.2,
            "CRUISE_SPEED": 14.5,
        },
        elements=(
            _el(0, "车辆直行", (), 100, 100, line_penalty=10,
                overrides={"CRUISE_SPEED":6.2,"STRAIGHT_SPEED":6.2}),
            _el(1, "环岛驶入、驶出", ("环岛", "环岛驶入驶出"), 200, 100,
                line_penalty=20, overrides={"CRUISE_SPEED":3.35,"STRAIGHT_SPEED":3.35,"LATERAL_ACCEL":1.15}),
            _el(2, "连续转弯", (), 200, 100, line_penalty=20,
                overrides={"CRUISE_SPEED":6.20,"STRAIGHT_SPEED":6.20,"LATERAL_ACCEL":2.30}),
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
                overrides={"CRUISE_SPEED":2.40,"STRAIGHT_SPEED":2.40,"LATERAL_ACCEL":1.50},
                notes="到达同车道终点不视为结束"),
            _el(7, "垂直车道泊车", ("垂直", "垂直泊车"), 200, 200,
                hold_seconds=5.0, line_penalty=20, collision_penalty=True,
                overrides=_OV_PARK_REVERSE_SC3,
                notes="倒车入位（车头朝外），到达后保持5s"),
        ),
    )


    def make_controller_class(single: ModuleType, element: type) -> type:
        if element.NUMBER == 21:
            class FrameMonitor:
                """帧采样、实际挡位、加速度统计与控制输出。"""
                lianxu_reverse_vertical = False
                lianxu_scenario_idx = 3
                _drive_u = 0.0
                _drive_t = None
                _phase = "待命"
                _gear = None
                _curve = 0.0
                _trip = 0.0

                def step(self, msg):
                    ego = single.field(msg, "main_vehicle", "data_main_vehicle")
                    self._gear = single.field(ego, "gear")
                    return super().step(msg)

                _prev_sample = None
                _last_u = _last_b = _a = 0.0
                _peak_pos = _peak_neg = 0.0
                _above5 = _below5 = 0
                _park_confirmed = False
                _park_since = None
                _report = -1.0
                _park_normal = False
                _mode = ""
                _dt8 = 1/30

                def _step_valid(self, msg):
                    ego = msg.main_vehicle
                    t = float(msg.scene_status.used_time)
                    v = ego.speed
                    self._brake_feedback = ego.brake or 0.0
                    dt = t - self._prev_sample[0] if self._prev_sample else 0.0
                    self._dt8 = min(0.05, dt) if 0 < dt <= 0.25 else 1/30
                    self._a = 0.0
                    if 0.005 <= dt <= 0.25:
                        self._a = (v - self._prev_sample[1]) / dt
                        self._peak_pos = max(self._peak_pos, self._a)
                        self._peak_neg = min(self._peak_neg, self._a)
                        self._above5 += int(self._a > 5)
                        self._below5 += int(self._a < -5)
                        if abs(self._a) > 5:
                            logger.warning("[加速度越限] %s t=%.3f dt=%.4f v=%.3f a=%+.3f 前帧油门=%.5f 前帧制动=%.5f 实际挡位=%s 回报油门=%s 回报制动=%s",
                                           self.scene_name,t,dt,v,self._a,self._last_u,self._last_b,self._gear,ego.throttle,ego.brake)
                    self._prev_sample = (t,v)
                    self._park_normal = False
                    # 一致使用公共逐帧流程，避免个别版本 Scene21 在第一帧预先生成跨路停车路径。
                    vc = (self._slot_step(msg) if self.NUMBER==21
                          else super()._step_valid(msg))
                    if self.NUMBER in (1,5,21) and t>=self._trace_at:
                        self._trace_at = t+0.25
                        gnss = math.hypot(getattr(msg.pose_gnss,"vel_x",0) or 0,getattr(msg.pose_gnss,"vel_y",0) or 0)
                        logger.info("[V19泊车] %s t=%.2f 来源=%s 横偏=%.3f 转向=%.3f 车速=%.3f GNSS=%.3f 加速度=%+.3f 油门=%.5f 回报=%s 制动=%.4f 实际挡=%s",
                                    self.scene_name,t,self._path_source,self._lane_d,vc.steering,v,gnss,self._a,vc.throttle,ego.throttle,vc.brake,self._gear)
                    # 基类在低速零目标时会二次把制动改成 0.45。仅覆盖正常泊车停车，
                    # 不改障碍物制动、异常帧、驻车挡或其它紧急命令。
                    if self._park_normal and not self._urgent and vc.gear != single.GearMode.PARKING:
                        vc.throttle, vc.brake = self._park_cmd
                    if self.NUMBER == 21:
                        if self.hold_start is not None and v <= 0.055 and vc.gear == single.GearMode.PARKING:
                            if self._park_since is None:
                                self._park_since = t
                            if t-self._park_since >= 5.0:
                                self._park_confirmed = True
                        else:
                            self._park_since = None
                        mode = ("驻车" if vc.gear == single.GearMode.PARKING else
                                "倒车" if self.reverse else "等待静止" if self._park_switch_brake else "前进")
                        if mode != self._mode or t >= self._report:
                            self._mode, self._report = mode, t+0.5
                            logger.info("[泊车反馈] %s t=%.2f 实际挡=%s 指令挡=%s 速度=%.3f 目标=%s 油门=%.5f 制动=%.5f 换挡点=%s 车位距离=%s 位置=%s 到位保持=%s",
                                        mode,t,self._gear,vc.gear,v,self._last_target,vc.throttle,vc.brake,
                                        self._park_reverse_start,self._goal_dist,self._prev_position,self._park_confirmed)
                    self._last_u,self._last_b = vc.throttle,vc.brake
                    self.longitudinal.last_throttle,self.longitudinal.last_brake = vc.throttle,vc.brake
                    return vc

                def close(self):
                    logger.info("[逐帧统计] %s 速率差分范围 %.3f 至 %.3f m/s²，超过 +5 共 %d 帧，低于 -5 共 %d 帧",
                                self.scene_name,self._peak_neg,self._peak_pos,self._above5,self._below5)
                    super().close()

                _guard_limited = False

                def _guard(self,msg,speed,target,forward):
                    adjusted, wait = super()._guard(msg,speed,target,forward)
                    self._guard_limited = wait or adjusted < target-1e-5 or self._urgent
                    return adjusted,wait

            class ParkingControl:
                def _park_control(self,msg,v,target,forward,waiting,u,b):
                    # 以最终规划速度为上限，不放宽任何限速、让行或防碰撞约束。
                    if (waiting or self._guard_limited or self._urgent or self.hold_start is not None or self._stalled
                            or self._path_source not in ("parking","trajectory","route")
                            or any(self._dbg.get(k, math.inf) < self._dbg.get("goal",0)-1e-5
                                   for k in ("signal","yield","follow"))):
                        self._drive_u = 0.0
                        return 0.0 if waiting else u,b
                    gear = single.GearMode.DRIVE if forward else single.GearMode.REVERSE
                    ready = self._gear is None or single.as_enum(single.GearMode,self._gear,None)==gear
                    if forward and self._park_overshoot and self._park_reverse_start:
                        sx,sy = self._park_reverse_start
                        x,y = self._prev_position
                        yaw = single.ego_yaw(msg)
                        along = (sx-x)*math.cos(yaw)+(sy-y)*math.sin(yaw)
                        target = min(target,math.sqrt(2*0.55*max(0,along-0.24)))
                    if not ready or self._park_switch_brake:
                        target = 0.0
                    self._park_normal = True
                    a = self._a
                    af = self.longitudinal.filtered_accel
                    gap = target-v
                    if target <= 0.001 or gap < -0.035:
                        self._drive_u = 0.0
                        # 接近零速时按实测速率衰减制动，避免 D 挡来回抖动。
                        decel = min(1.45, max(0.0,-gap)*2.2)
                        if target <= 0.001:
                            decel = min(1.15, 4.2*v)
                        pressure = min(0.050, max(0.0, (decel + 0.23*(decel+af))/32.0))
                        if target <= 0.001 and v < 0.18:
                            pressure = min(pressure, 0.12*v)
                        if min(a,af) < -2.4:
                            pressure = 0.0
                        self._park_cmd = 0.0,min(pressure,self._last_b+0.28*self._dt8)
                    elif (msg.main_vehicle.brake or 0)>0.001 or gap<0.008 or max(a,af)>1.65:
                        self._drive_u = 0.0
                        self._park_cmd = 0.0,0.0
                    else:
                        desired = min(0.62 if not forward else 0.90,1.5*max(0,gap-0.025))
                        rate = single.clamp(0.028*(desired-af),-0.06,0.012)
                        cap = 0.012 if not forward else 0.023 if v<4.5 else 0.040
                        self._drive_u = single.clamp(self._drive_u+rate*self._dt8,0.0,cap)
                        self._park_cmd = self._drive_u,0.0
                    return self._park_cmd

                _lane_d = 0.0
                _approach = False
                _flat_time = 0.0
                _saturation_logged = False
                _trace_at = 0.0
                _start_motion = False

                _slot_active = False

                def _slot_step(self,msg):
                    # 更新版 内置控制器 的 Scene21 只适用于已进入停车直道的车辆。
                    if not self._slot_active and self._park_path is None:
                        _, goal = self._goal(msg)
                        if goal is not None:
                            dx = goal[0]-float(msg.pose_gnss.pos_x)
                            dy = goal[1]-float(msg.pose_gnss.pos_y)
                            yaw = single.ego_yaw(msg)
                            along = dx*math.cos(yaw)+dy*math.sin(yaw)
                            side = abs(dy*math.cos(yaw)-dx*math.sin(yaw))
                            if (math.hypot(dx,dy) <= 19.0 and along >= 2.0 and 2.2 <= side <= 7.5
                                    and abs(self.pursuit.last_steering) <= 0.12 and abs(self._lane_d)<0.45
                                    and msg.main_vehicle.speed <= 3.45):
                                self._slot_active = True
                                self._approach = False
                                self._drive_u = 0.0
                                logger.info("[近场接管] 使用 内置控制器 Scene21，前方 %.2fm，侧距 %.2fm",along,side)
                            elif math.hypot(dx,dy) < 8 and along < 2:
                                self._missed = True
                        else:
                            return self._brake()
                    if self._slot_active:
                        return super()._step_valid(msg)
                    return single.SceneBase._step_valid(self,msg)

                _last_block_log = -1.0
                _last_clearance = math.inf

                def _record_blocker(self, msg, ob, clearance, cap):
                    t = float(msg.scene_status.used_time)
                    if t-self._last_block_log < 0.5 and not (cap<=0 and self._last_clearance>0.14):
                        return
                    self._last_block_log, self._last_clearance = t, clearance
                    logger.warning("[泊车限速] t=%.2f 物体=%s id=%s 坐标=(%.2f,%.2f) 长宽=(%.2f,%.2f) 朝向=%.1f 间距=%.3fm 限速=%.3f 车头角=%.1f",
                                   t, ob.type,ob.id,ob.pos_x,ob.pos_y,ob.length,ob.width,ob.ori_z,
                                   clearance,cap,math.degrees(single.ego_yaw(msg)))

                def _parking_margin(self,msg,nearby,start,bias):
                    """在局部坐标中试算倒车轨迹，按两车矩形的分离轴估计最小余量。"""
                    probe = single.copy(self)
                    probe.sample = None
                    probe.switch_x = start-0.07
                    probe.depth = self.depth-bias
                    x,y,phi = probe.switch_x,-probe.depth,0.0
                    worst = 3.0
                    hl,hw = msg.main_vehicle.length/2,msg.main_vehicle.width/2
                    for i in range(78):
                        c,s = math.cos(phi),math.sin(phi)
                        if i%2==0:
                            for ox,oy,co,si,ol,ow in nearby:
                                dx,dy=ox-x,oy-y
                                ca,sa=abs(c*co-s*si),abs(c*si+s*co)
                                free=max(abs(dx*c-dy*s)-hl-ol*ca-ow*sa,
                                         abs(dx*s+dy*c)-hw-ol*sa-ow*ca,
                                         abs(dx*co+dy*si)-ol-hl*ca-hw*sa,
                                         abs(dy*co-dx*si)-ow-hl*sa-hw*ca)
                                worst=min(worst,free)
                        if y>=-0.09:
                            break
                        angle=probe._reverse_angle(x,y,phi)
                        probe.last_angle=angle
                        dphi=-self.side*angle*0.14/4.0
                        h=phi+0.5*dphi
                        x-=0.14*math.cos(h)+1.44*math.sin(h)*dphi
                        y+=0.14*math.sin(h)-1.44*math.cos(h)*dphi
                        phi+=dphi
                    error=abs(x)+abs(y)+abs(phi-math.pi/2)
                    return worst,error

                def _plan_parking(self,msg,goal):
                    if not self._slot_active:
                        return
                    super()._plan_parking(msg,goal)
                    # 只在本车道内预留侧向空间。实际行驶仍逐帧经过避障和制动判断。
                    lane=self._lane_at(*self._prev_position,self.heading)
                    width=lane.width if lane else 3.5
                    room=max(0.0,min(0.65,(width-msg.main_vehicle.width)/2-0.22-abs(self._lane_d)))
                    nearby=[]
                    for ob in msg.obstacles:
                        if not single.is_vehicle(ob) or math.hypot(ob.vel_x,ob.vel_y)>0.25:
                            continue
                        dx,dy=ob.pos_x-goal[0],ob.pos_y-goal[1]
                        if math.hypot(dx,dy)>11:
                            continue
                        h=-math.radians(ob.ori_z)-self.heading
                        nearby.append((dx*self.u[0]+dy*self.u[1],dx*self.n[0]+dy*self.n[1],
                                       math.cos(h),self.side*math.sin(h),(ob.length or 4.5)/2,(ob.width or 1.85)/2))
                    preferred=-min(room,max(0.0,4.45-self.depth))
                    candidates=[]
                    for bias in sorted({0.0,preferred,-room/2,-room}):
                        for start in (self.start,self.start-0.32,self.start-0.58,self.start+0.32):
                            margin,error=self._parking_margin(msg,nearby,start,bias)
                            cost=4*max(0,0.32-margin)+error+0.24*abs(preferred-bias)+0.16*abs(start-self.start)
                            candidates.append((cost,start,bias,margin))
                    _,self.start,self.approach_bias,margin=min(candidates)
                    self._park_reverse_start=self._world(self.start,-self.depth+self.approach_bias)
                    self._park_path=single.Path([self._prev_position,self._park_reverse_start])
                    logger.info("[泊车规划] 邻车=%d 侧距=%.2f 进场横移=%.2f 起倒点=%.2f 估计车间余量=%s",
                                len(nearby),self.depth,self.approach_bias,self.start,
                                round(margin,3) if nearby else "未检测到邻车")

                def _parking_approach(self, msg, path, ego_s, cap):
                    self._approach = self._park_path is None
                    if not self._approach:
                        return cap
                    _, self._lane_d, _ = path.project(*self._prev_position, hint=self._hint)
                    curve = path.max_curvature_ahead(ego_s, 12, step=1.0)
                    cap = min(cap, 3.0, math.sqrt(1.25/max(0.001,curve)))
                    d = abs(self._lane_d)
                    if d > 0.35:
                        cap = min(cap,max(0.0,3.0*(1.0-d)))
                    if self._goal_dist is not None:
                        left = abs(self._goal_dist)
                        cap = min(cap,math.sqrt(9+1.8*max(0,left-29)))
                        # 近端无解则停车。
                        cap = min(cap, math.sqrt(1.6**2 + 1.5*max(0,left-19)))
                        if left<12:
                            cap = min(cap,max(0.0,0.55*(left-4)))
                    return cap

                # Scene21 仍决定几何、转向、换挡、避障和停车。只在确认倒挡后补偿低响应。
                _reverse_u = 0.0
                _still_r = 0.0
                _reverse_pause = 0.0
                _reverse_attempts = 0
                _brake_feedback = 0.0
                _conflict_wait = False

                def _conflict_constraint(self, msg, ref, rs, speed, target):
                    cap, wait = super()._conflict_constraint(msg, ref, rs, speed, target)
                    self._conflict_wait = wait or cap < target - 1e-6
                    return cap, wait

                def _control(self, v, target, now, dt):
                    u,b = super()._control(v,target,now,dt)
                    if self.NUMBER != 21 or not self.reverse or self.phase != "reverse":
                        self._reverse_u = self._still_r = 0.0
                        return u,b
                    if (self._urgent or self._guard_limited or self._conflict_wait or b>0
                            or target<=0.12 or self._brake_feedback>0.001
                            or single.as_enum(single.GearMode,self._gear,None)!=single.GearMode.REVERSE):
                        self._reverse_u = self._still_r = 0.0
                        if self._urgent or self._conflict_wait or self._brake_feedback>0.001 or self._gear!=single.GearMode.REVERSE:
                            return 0.0,b
                        return u,b
                    dt = min(dt,0.05)
                    af = self.longitudinal.filtered_accel
                    peak = max(af,self._a)
                    if v >= target-0.025 or v+max(0,peak)*0.18 >= target or peak>1.05:
                        self._reverse_u = self._still_r = 0.0
                        return 0.0,b
                    if now<self._reverse_pause:
                        return 0.0,b
                    if v<0.035:
                        self._still_r+=dt
                    else:
                        self._still_r=0.0
                        self._reverse_attempts=0
                    if self._still_r>=6.5:
                        self._reverse_attempts+=1
                        self._reverse_u=self._still_r=0.0
                        self._reverse_pause=now+0.6
                        logger.warning("[倒车] 长时间无位移，停止补油，检查挡位、制动和车尾空间，次数=%d", self._reverse_attempts)
                        return 0.0,b
                    if self._reverse_attempts>=2:
                        return u,b
                    if self._reverse_u<=0.0:
                        self._reverse_u=min(u,0.0036)
                    if v<0.035 and self._still_r<0.38:
                        return min(u,0.0036),b
                    # 0.004 是原算法静止上限。每秒仅增加约 0.23 个百分点。
                    desired=min(0.34,1.25*(target-v-0.025))
                    rate=single.clamp(0.016*(desired-af),-0.040,0.0023 if v<0.10 else 0.005)
                    if peak>0.65:
                        rate=min(rate,-0.020)
                    self._reverse_u=single.clamp(self._reverse_u+rate*dt,0.0,0.015)
                    return self._reverse_u,0.0


            class VerticalParking(FrameMonitor, ParkingControl, element):
                """仅第八元素使用。进场按路线走，近场才允许生成车位局部坐标系。"""
                _missed = False

                def _select_path(self,msg):
                    path = super()._select_path(msg)
                    if self._slot_active:
                        return path
                    x,y = self._prev_position
                    for candidate in (path,self._static_path):
                        if candidate is None or candidate.is_empty:
                            continue
                        at,_,_ = candidate.project(x,y)
                        err = abs(single.wrap_angle(candidate.smooth_heading(at)-single.ego_yaw(msg)))
                        if (err < .85 and candidate.close_to(x,y,at,1.8)
                                and candidate.length-at > .35):
                            if candidate is self._static_path:
                                self._path_source = "route"
                            return candidate
                    self._path_source = "无可用进场路线"
                    return single.Path([])

                def _base_speed(self,msg,path,ego_s,sim_now):
                    cap = single.SceneBase._base_speed(self,msg,path,ego_s,sim_now)
                    if self._missed:
                        return 0.
                    left = max(0.,path.length-ego_s-.4)
                    cap = min(cap,single.stopping_speed(left,1.25,.28))
                    return self._parking_approach(msg,path,ego_s,cap)

                def _parking_direction(self,msg,path,ego_s,speed):
                    if not self._slot_active:
                        return True
                    return super()._parking_direction(msg,path,ego_s,speed)

                def _pedals(self,msg,speed,target,now,forward,waiting):
                    u,b = super()._pedals(msg,speed,target,now,forward,waiting)
                    return self._park_control(msg,speed,target,forward,waiting,u,b)

            return VerticalParking

        class RouteSpeed:
            """连续场景三专用。保持驾驶约束，按曲率和剩余制动距离选择车速。"""
            _gear = _drive_t = _sample = None
            _drive_u = _a = _trip = _flat_time = _curve = _lane_d = 0.
            _phase = "准备"
            _next_report = 0.
            _peak = _above_time = _abovemax = 0.
            _plateau = False
            _last_brake = 0.

            def _base_speed(self,msg,path,ego_s,sim_now):
                if self.NUMBER not in (1,7):
                    return super()._base_speed(msg,path,ego_s,sim_now)
                # 直接用公共限速牌、障碍物、曲率制动规划，绕开单题的固定弯速。
                cap = single.SceneBase._base_speed(self,msg,path,ego_s,sim_now)
                _,self._lane_d,_ = path.project(*self._prev_position,hint=self._hint)
                if self.NUMBER == 1:
                    if self._goal_dist is not None:
                        cap = min(cap, math.sqrt(3.35**2+2.4*max(0., self._goal_dist-3.)))
                    return cap
                k, reverse = self._preview(path,ego_s)
                if self._measure_path is not path:
                    other,turn = self._preview(self._measure_path,self._measure_s)
                    k,reverse = max(k,other), reverse or turn
                self._curve = k
                steer = abs(self.pursuit.last_steering)
                self.longitudinal.bending = k > .020 or steer > .095
                lateral = min(self.cfg.LATERAL_ACCEL, 2.30-.50*single.clamp((k-.11)/.045,0.,1.))
                # 平缓弯不再统一限到 4.65。换向弯和明显偏离车道时单独降速。
                cap = min(cap,math.sqrt(lateral/max(.001,k)))
                if self.longitudinal.bending:
                    cap = min(cap,4.65 if reverse else 5.35)
                if abs(self._lane_d) > .40 or steer > .50:
                    cap = min(cap,3.85)
                elif abs(self._lane_d) > .30 or steer > .32:
                    cap = min(cap,4.55)
                self._exit_cap = min(cap,getattr(self,"_exit_cap",cap)+1.15*min(.1,self._frame_dt))
                return self._exit_cap

            def _step_valid(self,msg):
                if self.NUMBER not in (1,7):
                    return super()._step_valid(msg)
                t,v = float(msg.scene_status.used_time),msg.main_vehicle.speed
                dt = t-self._sample[0] if self._sample else 0.
                self._a = (v-self._sample[1])/dt if .005<=dt<=.25 else 0.
                self._sample = (t,v)
                self._peak = max(self._peak,v)
                self._above_time = self._above_time+dt if v*3.6>17 and 0<dt<.25 else 0.
                self._abovemax = max(self._abovemax,self._above_time)
                cmd = super()._step_valid(msg)
                # 重开可能带入 30 km/h。仅在无障碍的开阔直段缓降至巡航速度。
                if (self.NUMBER==7 and t<3. and v>self._last_target and self._last_target>=5.5
                        and self._curve<.015 and not self._urgent and self._lead_last is None
                        and self._last_target>=self._dbg.get("base",math.inf)-1e-6
                        and v<self._speed_cap and not msg.obstacles and not msg.lights):
                    cmd.brake = min(cmd.brake,.07,self._last_brake+.38*max(.01,min(dt,.067)))
                    self.longitudinal.last_brake = cmd.brake
                self._last_brake = cmd.brake
                if t>=self._next_report or abs(self._a)>5:
                    self._next_report = t+.30
                    logger.info("[V19场景三] %s t=%.2f 位置=(%.2f,%.2f) 车速=%.3f km/h=%.2f 加速度=%+.3f 目标=%s 油门=%.5f 回报=%s 制动=%.4f 挡位=%s 转向=%.3f 横偏=%.3f 曲率=%.4f 连续超过17秒数=%.2f 距终点直线=%s 规划=%s",
                        self.scene_name,t,*self._prev_position,v,v*3.6,self._a,self._last_target,
                        cmd.throttle,msg.main_vehicle.throttle,cmd.brake,self._gear,cmd.steering,
                        self._lane_d,self._curve,self._above_time,self._goal_dist,self._dbg)
                return cmd

            def close(self):
                if self.NUMBER in (1,7):
                    logger.info("[场景三统计] %s 峰值含入场=%.2f km/h 持续超过17最长=%.2fs 估算里程=%.1fm",
                                self.scene_name,self._peak*3.6,self._abovemax,self._trip)
                super().close()

        class PedalControl:
            # 仅用于场景三的直行和连续转弯。每次切题都会创建新实例。
            _s3_soft_done = False
            _s3_drive_seconds = 0.0
            _s3_soft_end = 0.0

            def _pedals(self, msg, speed, target, now, forward, waiting):
                u, b = super()._pedals(msg, speed, target, now, forward, waiting)
                if self.NUMBER not in (1, 7):
                    return u, b
                c = self.longitudinal
                ego = msg.main_vehicle
                dt = now - self._drive_t if self._drive_t is not None else 0.0
                if dt < 0 or dt > 0.25:
                    self._drive_u, self._phase, dt = 0.0, "待命", 0.0
                self._drive_t = now
                self._trip += speed * dt
                if self.NUMBER == 7:
                    self._dbg["曲率"] = round(self._curve, 4)
                    self._dbg["转向"] = round(self.pursuit.last_steering, 3)
                    if self._goal_dist is not None:
                        left = max(0.1, 200.0 - float(msg.scene_status.used_time))
                        self._dbg["最低所需均速"] = round(max(0.0, self._goal_dist) / left, 2)
                dt = min(dt, 0.067)
                limit = min(target, self._speed_cap, self.cfg.MAX_SPEED,
                            self.cfg.RULE_LIMIT, self.cfg.STRAIGHT_SPEED)
                gear_ok = (self._gear is None or self._gear == single.GearMode.DRIVE
                           or getattr(self._gear, "name", "") == "DRIVE")
                constrained = target < self._dbg.get("base", target) - 1e-5
                a = max(c.filtered_accel, c._accel)
                if (not forward or waiting or self._urgent or self.hold_start is not None
                        or self._path_source not in ("trajectory", "route")
                        or not gear_ok or constrained or limit < 0.60 or b > 0
                        or (ego.brake or 0.0) > 0.001):
                    self._flat_time = 0.0
                    self._phase, self._drive_u = "基础控制", 0.0
                    if waiting or self._urgent or not forward or not gear_ok or (ego.brake or 0.0) > 0.001:
                        return 0.0, b
                    return u, b
                gap = limit - speed
                if gap <= 0 or a >= 2.2 or speed + 0.18 * max(0.0, a) >= limit:
                    self._flat_time = 0.0
                    self._phase, self._drive_u = "收油", 0.0
                    return 0.0, b
                # 按速度差调节，不用 17 km/h 作为退出加速的阈值。
                self._phase = "加速" if gap>.30 else "巡航"
                desired = min(.75 if getattr(c,"bending",False) else 1.05, max(0.,1.5*(gap-.025)))
                if self._drive_u==0.:
                    self._drive_u = min(u,.004)
                rate = single.clamp(.035*(desired-c.filtered_accel),-.09,.018)
                ceiling = min(self.cfg.MAX_THROTTLE,.032 if gap>.30 else .012)
                if a>1.25:
                    rate = min(rate,-.05)
                open_road = (speed>4.45 and gap>.35 and self._curve<.018
                             and abs(self.pursuit.last_steering)<.075 and abs(self._lane_d)<.24
                             and self._goal_dist is not None and self._goal_dist>18.)
                if open_road:
                    ceiling = min(self.cfg.MAX_THROTTLE,.095)
                    rate = min(rate,.014)
                    flat = abs(c.filtered_accel)<.12 and self._drive_u>.020
                    self._flat_time = self._flat_time+dt if flat else 0.
                    if self._flat_time>4.:
                        if not self._plateau:
                            logger.warning("[速度平台] 实速=%.3f m/s 目标=%.3f 回报油门=%s 实际挡=%s 连续增油未提速，停止累加",
                                           speed,limit,ego.throttle,self._gear)
                        self._plateau = True
                    if self._plateau:
                        rate = min(rate,-.028 if self._drive_u>.014 else 0.)
                        if abs(c.filtered_accel)>.25 or speed<4.60:
                            self._plateau = False
                    if a>.75:
                        ceiling = min(ceiling,.016)
                else:
                    self._flat_time = 0.
                    self._plateau = False
                    if speed>4.40:
                        ceiling = min(ceiling,.016)
                if self.NUMBER in (1,7):
                    # 进入这里前已检查挡位、制动、等待、限速和避障约束。
                    # 按允许驱动的时间结束缓起步，不依赖行驶里程。
                    self._s3_drive_seconds += dt
                    if not self._s3_soft_done:
                        moved = speed >= .12 or (speed >= .06 and self._a > .55)
                        if moved or self._s3_drive_seconds >= 2.2:
                            self._s3_soft_done = True
                            self._s3_soft_end = self._s3_drive_seconds
                            logger.info("[场景三起步] t=%.3f 速度=%.3f 结束缓起步 原因=%s",
                                        now, speed, "已移动" if moved else "达到时限")
                            # 首次初动只减一次油门，随后恢复正常加速反馈。
                            if moved and self._a > .55:
                                self._drive_u = min(self._drive_u,.002)
                        else:
                            ceiling = min(ceiling,.008)
                            rate = min(rate,.003)
                    if self._s3_soft_done and speed < 1.5:
                        # 低速过渡限幅逐渐放开，避免执行延迟导致瞬时扭矩过高。
                        elapsed = self._s3_drive_seconds - self._s3_soft_end
                        ceiling = min(ceiling, .0095 + .0025*elapsed)
                        if 1.0 <= speed < 1.5 and elapsed < 4.:
                            rate = min(rate,.010)
                            ceiling = min(ceiling,.0105)
                if speed < 1.0:
                    rate = min(rate, 0.010)
                if self.NUMBER == 1 and 1.15 <= speed < 2.65:
                    # 直行低速区的油门响应有延迟，1.5 m/s 后不再突然放开限幅。
                    blend = single.clamp((speed-1.85)/.80,0.,1.)
                    ceiling = min(ceiling,.0095+.0045*blend)
                    rate = min(rate,.009+.005*blend)
                    if self._a>1.10 or c.filtered_accel>.90:
                        rate = min(rate,-.012)
                    if self._a>1.55:
                        self._drive_u = 0.
                        return 0.,0.
                if self._a > 1.75:
                    self._drive_u = 0.0
                    return 0.0,0.0
                self._drive_u = max(0.0, min(ceiling, self._drive_u + dt * rate))
                return self._drive_u, 0.0


        class JunctionRelease:
            """仅用于第三场景的十字路口。灯组按入口匹配，颜色按当前帧读取。"""
            _signed_sample = None
            _hold_report = -1.

            def _conflict_constraint(self,msg,ref,rs,speed,target):
                cap,wait = super()._conflict_constraint(msg,ref,rs,speed,target)
                self._cross_busy = wait or cap < target-1e-6
                return cap,wait

            def _step_valid(self,msg):
                if self.NUMBER != 18:
                    return super()._step_valid(msg)
                self._cross_busy = True
                self._soft_stop = False
                cmd = super()._step_valid(msg)
                if self._soft_stop and cmd.gear == single.GearMode.DRIVE:
                    # 仅在车头尚未到线、刹停余量足够的正常等灯帧覆盖低速补刹。
                    v = msg.main_vehicle.speed
                    cmd.throttle = 0.
                    cmd.brake = min(.044,.009+.10*v)
                    self.longitudinal.last_throttle = 0.
                    self.longitudinal.last_brake = cmd.brake
                    t = float(msg.scene_status.used_time)
                    if t >= self._hold_report:
                        self._hold_report = t+.5
                        logger.info("[V19等灯] t=%.3f 速度=%.3f 制动=%.4f",t,v,cmd.brake)
                return cmd

            _light_report = -1.
            _light_status = None
            _green_key = _green_since = None
            _go_time = _go_u = 0.
            _waited_at_line = False
            _go_active = False

            def _signal_constraint(self,msg,path,ref,rs,ego_s,speed,target):
                if self.NUMBER != 18:
                    return super()._signal_constraint(msg,path,ref,rs,ego_s,speed,target)
                now = float(msg.scene_status.used_time)
                mem = self._signal_memory
                half = self._half_length(msg)
                lines = single.line_candidates(self.static,ref,rs,self.cfg.SIGNAL_LIGHT_HORIZON)
                road = single._nearest_road_id(self.static,*ref.point_at(rs))
                entries = [(d,r) for d,r,zebra in lines if not zebra and d >= half-.15]
                entry = min(entries,key=lambda p:p[0],default=None)
                # 只在停止线前重新核对。已进入路口后仍按基础算法登记通过。
                near = mem is not None and half-.1 <= mem.gap <= half+6.
                approach = entry[1] if entry and entry[0] <= half+6. else road
                direction = single.planned_movement(ref,rs)
                if mem and mem.gap < 20:
                    direction = mem.movement
                if near and speed < .45 and ref.length-rs >= 18:
                    # 停车时按本路口前后的路线方向复核，排除入口前弯道留下的旧方向。
                    stop_s = rs+mem.gap
                    turn = single.wrap_angle(ref.smooth_heading(stop_s+14.)-
                                             ref.smooth_heading(max(0.,stop_s-3.)))
                    if abs(turn)<.18:
                        direction = single.STRAIGHT
                    elif abs(turn)>.55:
                        direction = single.LEFT_TURN if turn>0 else single.RIGHT_TURN
                    mem.movement = direction

                def key(lamp):
                    return (str(single.field(lamp,"id",default="")),
                            str(single.field(lamp,"road_id",default="")))

                lamps = list(msg.lights)
                selection = "常规"
                if near:
                    # 不按颜色择灯。优先保留原灯，若 ID 变化，仅接受同一入口、位置可信的灯。
                    matching = []
                    for lamp in lamps:
                        k = key(lamp)
                        if k in self._passed_lights:
                            continue
                        ds,side = ref.nearby(*single.xy(lamp.position),rs,ahead=self.cfg.SIGNAL_LIGHT_HORIZON)
                        if -1 <= ds <= mem.gap+55 and abs(side) <= self.cfg.SIGNAL_LATERAL:
                            matching.append(lamp)
                    same = [l for l in matching if key(l)==mem.key]
                    group = [l for l in matching if approach and key(l)[1]==str(approach)]
                    if not group and mem.key[1] and (not approach or str(approach)==mem.key[1]):
                        group = [l for l in matching if key(l)[1]==mem.key[1]]
                    if group and (str(approach)==mem.key[1] or
                                  (entry and abs(entry[0]-mem.gap)<1.2 and str(approach)==str(road))):
                        lamps = group
                        selection = "入口匹配"
                    else:
                        lamps = same
                        selection = "原灯复核"
                    colors = {single._state_for_movement(l,direction)[0] for l in lamps}
                    if len(colors)>1:
                        lamps = []
                        selection = "同入口灯色冲突"
                    elif lamps:
                        chosen = next((l for l in lamps if key(l)==mem.key),None)
                        if chosen is None and len(lamps)==1:
                            chosen = lamps[0]
                        if chosen is None:
                            lamps = []
                            selection = "灯组不唯一"
                        else:
                            lamps = [chosen]
                            if key(chosen)!=mem.key:
                                logger.info("[灯组更新] 原灯=%s 新灯=%s 方向=%s",mem.key,key(chosen),direction)
                                mem.key = key(chosen)
                view = single.copy(msg)
                view.lights = lamps
                self._last_signal = None
                cap,wait = super()._signal_constraint(view,path,ref,rs,ego_s,speed,target)
                signal = self._last_signal
                mem = self._signal_memory
                fresh = signal is not None and mem is not None and (signal.light_id,signal.road_id)==mem.key
                green = fresh and signal.state==single.TrafficLightState.GREEN
                exit_block = False
                if green and mem.gap >= half and mem.gap < half+10.:
                    exit_block = single.downstream_blocked(msg,ref,rs+mem.gap,self.cfg)
                    if exit_block:
                        self._blocked_until = now+self.cfg.CLEAR_SECONDS
                        mem.blocked = True
                        cap = min(cap,single.stopping_speed(mem.gap-half-self.cfg.STOP_LINE_MARGIN,
                                                            self.cfg.DECEL,self.cfg.REACTION_TIME))
                        self._stop_distance = mem.gap-half-self.cfg.STOP_LINE_MARGIN
                        wait = True
                if wait and mem and mem.gap > half + self.cfg.STOP_LINE_MARGIN:
                    room = mem.gap-half-self.cfg.STOP_LINE_MARGIN
                    cap = min(cap,single.stopping_speed(room,1.05,.38))
                if wait and speed<.28 and cap<.35:
                    self._waited_at_line = True
                if not green or wait:
                    self._green_key = self._green_since = None
                    self._go_active = False
                elif self._waited_at_line:
                    identity = (mem.key,signal.movement)
                    if identity != self._green_key:
                        self._green_key,self._green_since = identity,now
                    if now-self._green_since < .10 and speed<.28:
                        cap,wait = 0.,True
                        self._stop_distance = mem.gap-half-self.cfg.STOP_LINE_MARGIN
                        selection = "确认绿灯"
                    elif speed<.28:
                        self._go_active = True
                if speed>.45 or mem is None:
                    self._waited_at_line = self._go_active = False
                self._go_allowed = bool(green and not wait and self._go_active)
                self._signal_cap = cap
                status = (mem.key if mem else None,signal.movement if fresh else direction,
                          signal.state.name if fresh else "未匹配",selection,exit_block,wait)
                if status!=self._light_status or now>=self._light_report:
                    self._light_status,self._light_report = status,now+1.
                    raw = [(key(l),*[single._state_for_movement(l,d)[0].name
                                      for d in (single.LEFT_TURN,single.STRAIGHT,single.RIGHT_TURN)])
                           for l in msg.lights[:10]]
                    logger.info("[V19路口] t=%.2f 道路=%s 入口=%s 灯组=%s 方向=%s 灯色=%s 匹配=%s 出口堵塞=%s 等待=%s 线距=%s 信号限速=%.2f 灯组列表(左直右)=%s",
                                now,road,approach,*status,mem.gap if mem else None,cap,raw)
                return cap,wait

            def _pedals(self,msg,speed,target,now,forward,waiting):
                u,b = super()._pedals(msg,speed,target,now,forward,waiting)
                if self.NUMBER != 18:
                    return u,b
                mem = self._signal_memory
                room = mem.gap-self._half_length(msg) if mem else -1.
                self._soft_stop = bool(forward and speed<.36 and target<=.001
                    and self._light_status and self._light_status[-1]
                    and self._stop_distance is not None and self._signal_cap<=.001
                    and .04+.22*speed+speed**2/1.6 < room < 3.
                    and not self._urgent and not self._edge_busy and not self._cross_busy
                    and self._lead_last is None and self.hold_start is None
                    and not self._light_status[-2] and not self._stalled)
                if self._soft_stop:
                    return 0., min(.044,.009+.10*speed)
                # 让行、前车、车身防碰撞和制动反馈均有优先权。
                clear = (getattr(self,"_go_allowed",False) and forward and not waiting
                         and not self._urgent and self.hold_start is None and not b
                         and target>=1.5 and target>=self._dbg.get("base",math.inf)-1e-5
                         and self._path_source in ("trajectory","route")
                         and self._gear in (None,single.GearMode.DRIVE))
                if not clear or speed>=.28:
                    self._go_time = self._go_u = 0.
                    return u,b
                if (msg.main_vehicle.brake or 0.)>.002:
                    return 0.,0.
                dt = single.clamp(self._frame_dt,.005,.067)
                self._go_time += dt
                if self._go_time < .4 or speed>.045:
                    self._go_u = min(u,.004)
                    return u,b
                c = self.longitudinal
                if max(c._accel,c.filtered_accel)>.5:
                    self._go_u = 0.
                    return 0.,0.
                self._go_u = min(.012,self.cfg.MAX_THROTTLE,max(u,self._go_u+.0025*dt))
                return self._go_u,0.

        class LaneEntry:
            """只在场景三变道未获准时沿原车道寻找窗口，每帧重新检查。"""
            _search_cap = None
            _gap_reason = ""
            _log_gap_at = -1.
            _gap_state = None
            _initial_axis = None

            def _permitted(self, lane, side):
                allowed = super()._permitted(lane, side)
                if self.NUMBER == 11 and not allowed:
                    border = lane.left_border if side > 0 else lane.right_border
                    self._gap_reason = f"车道{lane.id} 边界={border.type}"
                return allowed

            def _entry_clear(self, msg, axis, start, shift, length):
                ok = super()._entry_clear(msg, axis, start, shift, length)
                if not ok:
                    self._gap_reason = "目标车道间距不足"
                return ok

            def _drive_path(self, msg, path, ego_s, x, y, goal):
                if self.NUMBER != 11:
                    return super()._drive_path(msg,path,ego_s,x,y,goal)
                self._search_cap = None
                self._gap_reason = ""
                result = super()._drive_path(msg,path,ego_s,x,y,goal)
                if not self._waiting_for_gap or goal is None:
                    if self._gap_state:
                        logger.info("[变道] 结束等待 t=%.2f 已规划=%s",msg.scene_status.used_time,self._drive_plan is not None)
                        self._gap_state = None
                    return result

                # 不沿未获准的斜向路线行驶。撤回尚未起步的旧并线计划。
                fallback_axis = result[0]
                if self._drive_plan is not None:
                    fallback_axis = self._entry[0]
                    self._drive_plan = self._merge = None
                    self._static_avoid_dir = 0.
                yaw = single.ego_yaw(msg)
                lane = self._lane_at(x,y,yaw)
                ref = next((r for obj,r in self._lane_index if obj is lane),None)
                if ref is None and not self._lane_index:
                    # 无地图时固定首次等待时的直线轴，避免每帧按车头方向漂移。
                    if self._initial_axis is None:
                        self._initial_axis = fallback_axis
                    ref = self._initial_axis
                cap, room = 0., 0.
                if ref is not None and not ref.is_empty:
                    at,d,_ = ref.project(x,y)
                    heading = ref.smooth_heading(at)
                    along = (goal[0]-x)*math.cos(heading)+(goal[1]-y)*math.sin(heading)
                    # 给实际并线预留距离。短车道段末端仅在有对齐的后续车道时继续。
                    runway = ref.length-at
                    if runway < 6.:
                        ex,ey = ref.point_at(ref.length)
                        h = ref.smooth_heading(ref.length)
                        for obj,r in self._lane_index:
                            if obj is lane or math.dist((ex,ey),r.point_at(0)) > .45:
                                continue
                            if abs(single.wrap_angle(r.smooth_heading(0)-h)) < .12:
                                ref = single.Path(ref.points+r.points)
                                runway = ref.length-at
                                break
                    lateral = abs((goal[1]-y)*math.cos(heading)-(goal[0]-x)*math.sin(heading))
                    reserve = max(12.,min(17.,3.7*lateral))
                    room = min(along-reserve,runway-self._half_length(msg)-.6)
                    if abs(d) < .68 and abs(single.wrap_angle(heading-yaw)) < .40:
                        result = ref,at,d
                        # 先用本车道实际障碍净距限速，后续仍执行让行、跟车和车身保护。
                        for ob in msg.obstacles:
                            if ob.type in single.NON_BLOCKING_TYPES:
                                continue
                            ds,side = ref.nearby(ob.pos_x,ob.pos_y,at)
                            width = ob.width or (1.9 if single.is_vehicle(ob) else .7)
                            if ds > 0 and abs(side) < (msg.main_vehicle.width+width)/2+.32:
                                half = (ob.length or (4.5 if single.is_vehicle(ob) else .7))/2
                                room = min(room,ds-self._half_length(msg)-half-1.2)
                        cap = min(1.65,single.stopping_speed(max(0.,room),1.25,.35))
                        if cap < .20:
                            cap = 0.
                self._merge_room = room
                self._search_cap = cap
                t = float(msg.scene_status.used_time)
                state = (self._gap_reason or "可用并线长度不足", cap>0)
                if state != self._gap_state or t >= self._log_gap_at:
                    self._gap_state,self._log_gap_at = state,t+1.
                    obs = [(o.id,str(o.type),round(o.pos_x,2),round(o.pos_y,2))
                           for o in msg.obstacles if math.hypot(o.pos_x-x,o.pos_y-y)<30][:12]
                    logger.info("[变道等待] t=%.2f 原因=%s 终点=%s 车道=%s 原车道余量=%.2f 速度上限=%.2f 附近对象=%s",
                                t,state[0],goal,getattr(lane,"id",None),room,cap,obs)
                return result

            _merge_room = 0.
            _edge_u = _edge_b = 0.
            _edge_a = 0.
            _edge_sample = None
            _edge_log = -1.
            _edge_busy = False
            _edge_count = 0
            _edge_peak = _edge_min = 0.

            def _base_speed(self,msg,path,ego_s,sim_now):
                if self.NUMBER == 11 and self._search_cap is not None:
                    base = single.SceneBase._base_speed(self,msg,path,ego_s,sim_now)
                    return min(base,self._search_cap)
                base = super()._base_speed(msg,path,ego_s,sim_now)
                if self.NUMBER == 3 and self._goal_dist is not None:
                    # 跟随末段提前收油，给后续并线留出减速距离。
                    left = max(0.,self._goal_dist-3.)
                    base = min(base,4.90,math.sqrt(2.25**2+2.*1.10*left))
                return base

            def _guard(self,msg,speed,target,forward):
                cap,wait = super()._guard(msg,speed,target,forward)
                self._edge_busy = wait or cap<target-1e-6 or self._urgent
                return cap,wait

            def _step_valid(self,msg):
                now,v = float(msg.scene_status.used_time),msg.main_vehicle.speed
                dt = now-self._edge_sample[0] if self._edge_sample else 0.
                valid = .005<=dt<=.25
                a = (v-self._edge_sample[1])/dt if valid else 0.
                self._edge_sample = (now,v)
                self._edge_a = a
                self._edge_busy = False
                cmd = super()._step_valid(msg)
                self._edge_peak = max(self._edge_peak,a)
                self._edge_min = min(self._edge_min,a)
                if abs(a)>5:
                    self._edge_count += 1
                    logger.warning("[场景三越限] %s t=%.3f v=%.3f a=%+.3f 回报油门=%s 回报制动=%s",
                                   self.scene_name,now,v,a,msg.main_vehicle.throttle,msg.main_vehicle.brake)
                if self.NUMBER not in (3,11):
                    return cmd
                step = min(dt,.067) if valid else 1/30
                goal = self._last_target
                clear = (cmd.gear==single.GearMode.DRIVE and not self._urgent
                         and not self._edge_busy and self.hold_start is None
                         and self._path_source in ("trajectory","route")
                         and goal is not None and goal>=self._dbg.get("base",math.inf)-1e-6
                         and self._lead_last is None and not msg.lights)
                if cmd.throttle>0 and not cmd.brake:
                    # 防止跟车控制器在高速平台持续累加油门，切换任务前不带大油门。
                    bound = min(.032 if v>2.4 else .010, self._edge_u+.009*step)
                    if a>.85:
                        bound = min(bound,self._edge_u*.70)
                    if a>1.55:
                        bound = 0.
                    cmd.throttle = min(cmd.throttle,bound)
                # 原变道启动器在弱动力车上可能停在 0.0048，已获通行速度时按反馈补偿。
                if (self.NUMBER==11 and clear and goal>=.65 and goal-v>.24
                        and self._gear in (None,single.GearMode.DRIVE) and not cmd.brake
                        and (msg.main_vehicle.brake or 0.)<=.001 and v<2.1
                        and a<1.35):
                    feedback = max(.65*a,self.longitudinal.filtered_accel)
                    rate = single.clamp(.010*(min(.60,goal-v-.15)-feedback),-.018,.004)
                    assist = min(.0095,self.cfg.MAX_THROTTLE,self._edge_u+rate*step)
                    cmd.throttle = max(cmd.throttle,assist)
                if clear and cmd.brake>0:
                    # 仅对本车道有余量的常规减速限幅，不削弱避障、让行或急停。
                    room = self._merge_room if self.NUMBER==11 and self._search_cap is not None else math.inf
                    if goal>0 and room > .30*v+v*v/4.+.3 and v <= self._speed_cap:
                        cmd.brake = min(cmd.brake,.065,self._edge_b+.24*step)
                        if a < -2.3:
                            cmd.brake = min(cmd.brake,self._edge_b*.4)
                    elif self.NUMBER==11 and goal==0 and v<.08 and not msg.obstacles:
                        cmd.brake = min(cmd.brake,.016)
                self._edge_u,self._edge_b = cmd.throttle,cmd.brake
                self.longitudinal.last_throttle,self.longitudinal.last_brake = cmd.throttle,cmd.brake
                if now>=self._edge_log:
                    self._edge_log = now+.35
                    logger.info("[V19衔接] %s t=%.2f 位置=%s v=%.3f a=%+.3f 油门=%.5f 制动=%.4f 目标=%s 终点距离=%s 等待=%s 并线规划=%s 约束=%s",
                        self.scene_name,now,self._prev_position,v,a,cmd.throttle,cmd.brake,goal,
                        self._goal_dist,self._gap_reason or "无",self._drive_plan is not None,self._dbg)
                return cmd

            def close(self):
                logger.info("[V19逐帧统计] %s 速率差分范围 %.3f 到 %.3f m/s²，超过±5共 %d 帧",
                            self.scene_name,self._edge_min,self._edge_peak,self._edge_count)
                super().close()

        class LianxuController(LaneEntry, JunctionRelease, RouteSpeed, PedalControl, element):
            """每次切换元素时直接继承 内置控制器 内对应的基础类。"""
            lianxu_reverse_vertical = False
            lianxu_scenario_idx = 3
            def step(self, msg):
                self._gear = single.field(single.field(msg,"main_vehicle","data_main_vehicle"),"gear")
                if self.NUMBER == 18:
                    v = single.field(single.field(msg,"main_vehicle","data_main_vehicle"),"speed")
                    t = single.field(single.field(msg,"scene_status"),"used_time")
                    if isinstance(t,(int,float)) and isinstance(v,(int,float)):
                        if self._signed_sample and .005 <= t-self._signed_sample[0] <= .25:
                            a = (v-self._signed_sample[1])/(t-self._signed_sample[0])
                            if abs(a)>5:
                                logger.warning("[路口有符号速度差分] t=%.3f v=%.3f a=%+.3f",t,v,a)
                        self._signed_sample = (t,v)
                vc = super().step(msg)
                # 路口限速兜底：不要带着巡航速度冲进十字路口，否则绿灯
                # 剩余时间不够时会闯红灯，随后在路口出口左右甩头。
                if (
                    self.kind == single.SceneKind.INTERSECTION
                ):
                    speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
                    cap = float(self.cfg.INTERSECTION_SPEED)
                    if speed > cap + 0.8:
                        vc.throttle = 0.0
                        vc.brake = max(float(vc.brake), LX_MAX_FALLBACK_BRAKE)

                return vc


        return LianxuController

    return SimpleNamespace(SPEC=SPEC, reverse_vertical=True,
                           make_controller_class=make_controller_class)
# endregion


# region 连续场景4  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
def scene_4():
    """场景4专用。上半部分调整元素与参数，下半部分调整驾驶方法。"""
    logger = logging.getLogger("lianxu.s4")
    _OV_FOLLOW = {"FOLLOW_GAP": 6.0, "SAFETY_GAP": 5.2}   # 原参数：其他连续场景不动
    _OV_EMERGENCY = {"EMERGENCY_GAP": 5.0}
    _OV_INTERSECTION_SC3 = {"INTERSECTION_SPEED": 9.0}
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
    _OV_PARK_SC2 = {
        "PARK_SPEED": 2.0,
        "FOLLOW_GAP": 10.5,
        "SAFETY_GAP": 8.0,
        # 横向预置从 0.28 降到 0.15：终点更居中，同时配合下面回退仍能避开前车。
        "PARK_PARALLEL_TARGET_BIAS": 0.15,
    }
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
    SC4_PARALLEL_ALONG_BIAS = -2.4
    SC4_PARALLEL_TARGET_SHIFT = 1.1
    SC4_PARALLEL_TARGET_LATERAL = 0.2
    LX_MAX_FALLBACK_BRAKE = 0.10     # 路口限速兜底，约 4.5m/s²（原 0.35 太硬）

    # ---- 连续场景 4（Level 2，基准 480s，满分 1500） ----
    SPEC = ScenarioSpec(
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
            _el(0, "车辆直行", (), 100, 100, line_penalty=10,
                overrides={"CRUISE_SPEED":5.8,"STRAIGHT_SPEED":5.8}),
            _el(1, "连续转弯", (), 200, 100, line_penalty=20,
                overrides={"CRUISE_SPEED":7.2,"STRAIGHT_SPEED":7.2,"LATERAL_ACCEL":2.2}),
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


    def make_controller_class(single: ModuleType, element: type) -> type:
        # 前两项分别保留 Scene01、Scene07 的转向和避障。每次切题重新创建控制器。
        if element.NUMBER in (1,7):
            class S4Bends(element):
                lianxu_scenario_idx = 4
                _gear = _previous = _exit_limit = None
                _pedal = _next_report = _trip = _peak = _max_a = 0.
                _curve = _offset = _dt = 0.
                _flat = _cooldown = _acc = _previous_b = 0.
                _over = 0
                _boost = False

                def _clear_push(self):
                    self._pedal = self._flat = 0.
                    self._boost = False

                def step(self,msg):
                    self._gear = single.field(single.field(msg,"main_vehicle","data_main_vehicle"),"gear")
                    return super().step(msg)

                def _base_speed(self,msg,path,ego_s,sim_now):
                    cap = single.SceneBase._base_speed(self,msg,path,ego_s,sim_now)
                    _,self._offset,_ = path.project(*self._prev_position,hint=self._hint)
                    if self.NUMBER == 1:
                        self._curve = path.max_curvature_ahead(ego_s,15.,step=1.)
                        self.longitudinal.bending = self._curve>.020
                        return min(cap,self.cfg.STRAIGHT_SPEED)
                    k,change = self._preview(path,ego_s)
                    refs = [(path,ego_s)]
                    if self._measure_path is not path:
                        refs.append((self._measure_path,self._measure_s))
                        other,turn = self._preview(*refs[-1])
                        k,change = max(k,other),change or turn
                    self._curve = k
                    steer = abs(self.pursuit.last_steering)
                    self.longitudinal.bending = k>.020 or steer>.095
                    lat = min(self.cfg.LATERAL_ACCEL,2.2-.45*single.clamp((k-.10)/.05,0.,1.))
                    for ref,at in refs:
                        cap = ref.speed_limit_ahead(at,32.,lat,1.05,cap)
                    cap = min(cap,self.cfg.STRAIGHT_SPEED,math.sqrt(lat/max(k,.001)))
                    if self.longitudinal.bending:
                        cap = min(cap,4.55 if change else 5.85)
                    if abs(self._offset)>.40 or steer>.50:
                        cap = min(cap,3.6)
                    elif abs(self._offset)>.28 or steer>.30:
                        cap = min(cap,4.35)
                    if self._exit_limit is not None:
                        cap = min(cap,self._exit_limit+1.1*min(.1,self._frame_dt))
                    self._exit_limit = cap
                    return cap

                _reason = "初始化"
                _boost_seconds = _best_drive = 0.
                _last_reason = None

                def _road_risk(self,msg,speed):
                    # 基类已处理红灯、前车、路牌、交叉让行和近距离保护。
                    # 额外禁止在入口或前方行驶走廊有潜在冲突时提高驱动力。
                    ref,rs = self._measure_path,self._measure_s
                    horizon = max(24.,speed*3.5+speed*speed/4.)
                    mem = self._signal_memory
                    if mem is not None and -.2 <= mem.gap <= horizon+6.:
                        return "信控入口"
                    for lamp in msg.lights:
                        ds,d = ref.nearby(*single.xy(lamp.position),rs,ahead=horizon+15.)
                        if -1.<=ds<=horizon+12. and abs(d)<5.:
                            return "前方灯组"
                    for ob in msg.obstacles:
                        if ob.type in single.NON_BLOCKING_TYPES:
                            continue
                        r = .5*math.hypot(ob.width or 1.9,ob.length or 4.5)
                        for dt in (0.,.8,1.6):
                            ds,d = ref.nearby(ob.pos_x+dt*(ob.vel_x or 0.),
                                              ob.pos_y+dt*(ob.vel_y or 0.),rs,ahead=horizon+6.)
                            if -r<=ds<=horizon+r and abs(d)<=r+1.45:
                                return "前方冲突"
                    return ""

                def _pedals(self,msg,speed,target,now,forward,waiting):
                    u,b = super()._pedals(msg,speed,target,now,forward,waiting)
                    c = self.longitudinal
                    limit = min(target,self._speed_cap,self.cfg.MAX_SPEED,self.cfg.RULE_LIMIT,
                                self.cfg.STRAIGHT_SPEED)
                    gear_ok = self._gear in (None,single.GearMode.DRIVE)
                    # 安全约束始终先于提速和舒适制动。不得把控制器上限当作路牌限速。
                    safe = (forward and gear_ok and not waiting and not self._urgent
                            and self.hold_start is None and self._lead_last is None
                            and self._path_source in ("trajectory","route")
                            and target >= self._dbg.get("base",target)-1e-5 and limit>.60
                            and speed < min(self.cfg.RULE_LIMIT,self._speed_cap))
                    self._reason = "常规"
                    if not safe:
                        self._reason = "基础约束"
                        was_boosting = self._boost
                        self._clear_push()
                        if was_boosting or waiting or not gear_ok or not forward or self._urgent:
                            return 0.,b
                        return u,b
                    dt = min(.06,self._dt)
                    gap = limit-speed
                    acc = max(c._accel,c.filtered_accel,self._acc)
                    steer = abs(self.pursuit.last_steering)
                    if self.NUMBER==7:
                        risk = self._road_risk(msg,speed)
                    else:
                        risk = "环境" if msg.lights or any(ob.type not in single.NON_BLOCKING_TYPES for ob in msg.obstacles) else ""
                    clear = self._curve<.025 and abs(self._offset)<.25 and steer<.10 and not risk
                    # 重置以 8.33 m/s 入场。只处理开阔直路的普通超巡航速度，
                    # 第一帧滑行，随后渐进制动。保留障碍、急弯和真实限速制动。
                    if b>0 or gap<=0:
                        self._clear_push()
                        self._reason = risk or "滑行减速"
                        if clear and limit>=5.5:
                            b = min(b,.055,self._previous_b+.18*dt)
                            if min(self._acc,c.filtered_accel)<-2.3:
                                b = 0.
                        return 0.,b
                    if ((msg.main_vehicle.brake or 0.)>.001 or gap<=.23*max(0.,acc)
                            or acc>1.65 or self._acc < -3.5):
                        self._clear_push()
                        return 0.,0.
                    # 仅 Scene07。速度窗口与低响应时间共同确认，单帧噪声只扣减累计时间。
                    if self.NUMBER==7:
                        if risk:
                            self._reason = risk
                        elif now<self._cooldown:
                            self._reason = "冷却"
                        elif self._goal_dist is None or self._goal_dist<15:
                            self._reason = "接近终点或无定位"
                        elif self._curve>.070 or abs(self._offset)>.23 or steer>.29:
                            self._reason = "弯道或横偏"
                        elif gap<.48:
                            self._reason = "接近目标"
                        elif not 4.72<=speed<=4.88:
                            self._reason = "常规速度区"
                        else:
                            self._reason = "确认低响应"
                        eligible = self._reason=="确认低响应"
                        if self._boost and (not eligible or acc>.42 or self._acc<-.55):
                            self._clear_push()
                            self._cooldown = now+.65
                            if eligible:
                                self._reason = "加速度反馈收油"
                            return 0.,0.
                        if not eligible:
                            self._flat = 0.
                        elif abs(c.filtered_accel)<.17 and abs(self._acc)<.5:
                            self._flat += dt
                        else:
                            self._flat = max(0.,self._flat-.5*dt)
                        if self._flat>=.45 and not self._boost:
                            self._boost = True
                            self._push_start = now
                        if self._boost:
                            self._reason = "渐进补油"
                            self._boost_seconds += dt
                            if now-self._push_start>9.:
                                self._clear_push()
                                self._cooldown = now+5.
                                self._reason = "未响应回退"
                                return 0.,0.
                            feedback = msg.main_vehicle.throttle
                            bound = .54 if feedback is None else min(.54,max(0.,feedback)+.022)
                            self._pedal = min(self.cfg.MAX_THROTTLE,bound,self._pedal+.068*dt)
                            return self._pedal,0.
                    desired = min(.78 if c.bending else 1.20,max(0.,1.5*(gap-.025)))
                    rate = single.clamp(.024*(desired-c.filtered_accel),-.09,.012)
                    if acc>1.25:
                        rate = min(rate,-.05)
                    ceiling = .016 if c.bending else .026
                    if speed<1.5:
                        ceiling = .009
                        rate = min(rate,.005)
                    if gap<.3:
                        ceiling = min(ceiling,.012)
                    self._pedal = single.clamp(self._pedal+rate*dt,0.,min(ceiling,self.cfg.MAX_THROTTLE))
                    return self._pedal,0.

                def _step_valid(self,msg):
                    t,v = float(msg.scene_status.used_time),msg.main_vehicle.speed
                    dt = t-self._previous[0] if self._previous else 0.
                    self._dt = dt if .005<=dt<=.25 else 0.
                    acc = (v-self._previous[1])/dt if self._dt else 0.
                    self._acc = acc
                    self._over += int(abs(acc)>5)
                    self._previous = (t,v)
                    self._trip += self._dt*v
                    self._peak = max(self._peak,v)
                    self._max_a = max(self._max_a,abs(acc))
                    cmd = super()._step_valid(msg)
                    if self.NUMBER==7:
                        if t>3.:
                            self._best_drive = max(self._best_drive,v)
                        if self._reason!=self._last_reason or t>=self._next_report:
                            logger.info("[V22提速] t=%.3f 状态=%s 确认=%.2f 累计补油=%.2f 灯数=%d 物体数=%d 约束=%s",
                                        t,self._reason,self._flat,self._boost_seconds,len(msg.lights),len(msg.obstacles),self._dbg)
                            self._last_reason = self._reason
                    self._previous_b = cmd.brake
                    if t>=self._next_report or abs(acc)>5 or t<.4:
                        logger.info("[V22反馈] %s t=%.3f 平台提速=%s 回报油门=%s 回报制动=%s 挡位=%s",
                                    self.scene_name,t,self._boost,msg.main_vehicle.throttle,msg.main_vehicle.brake,self._gear)
                        self._next_report = t+.40
                        logger.info("[V22场景四] t=%.2f 速度=%.3f km/h=%.2f 加速度=%+.3f 目标=%s 油门=%.5f 制动=%.4f 横偏=%.3f 曲率=%.4f 里程=%.1f 终点直线距离=%s",
                                    t,v,v*3.6,acc,self._last_target,cmd.throttle,cmd.brake,
                                    self._offset,self._curve,self._trip,self._goal_dist)
                    return cmd

                def close(self):
                    if self.NUMBER==7:
                        logger.info("[V22转弯统计] 累计补油=%.2fs 入场3秒后峰值=%.2fkm/h",self._boost_seconds,self._best_drive*3.6)
                    logger.info("[场景四统计] %s 超过±5帧数=%d 里程≈%.1fm 峰值含入场=%.2fkm/h 最大速率差分=%.3fm/s²",
                                self.scene_name,self._over,self._trip,self._peak*3.6,self._max_a)
                    super().close()
            return S4Bends

        class LianxuController(element):
            """每次切换元素时直接继承 内置控制器 内对应的基础类。"""
            lianxu_reverse_vertical = False
            lianxu_scenario_idx = 4
            _lianxu_park_pass_logged = False
            _lianxu_yield_since = None
            _lianxu_creep_started = None
            _lianxu_creep_logged = False
            def _follow_constraint(
                self, msg, path, ego_s, speed, target,
                goal_remaining=None, ignore_static=False,
            ):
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
                # 路口限速兜底：不要带着巡航速度冲进十字路口，否则绿灯
                # 剩余时间不够时会闯红灯，随后在路口出口左右甩头。
                if (
                    self.kind == single.SceneKind.INTERSECTION
                ):
                    speed = abs(float(getattr(msg.main_vehicle, "speed", 0.0) or 0.0))
                    cap = float(self.cfg.INTERSECTION_SPEED)
                    if speed > cap + 0.8:
                        vc.throttle = 0.0
                        vc.brake = max(float(vc.brake), LX_MAX_FALLBACK_BRAKE)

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

            def _parallel_path(self, msg, goal_point, *args, **kwargs):
                # 前车还没拉开距离时先不锁存平行泊车路径，避免忽略前车。
                if self.lianxu_scenario_idx in (2, 4) and "平行" in str(self.scene_name):
                    if self._lianxu_moving_front_gap(msg) < 12.0:
                        return None
                    # 倒车起点整体回退：车头不再扫到前方停放车后角。
                    kwargs.setdefault("along_bias", SC4_PARALLEL_ALONG_BIAS)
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


        return LianxuController

    return SimpleNamespace(SPEC=SPEC, reverse_vertical=False,
                           make_controller_class=make_controller_class)
# endregion


# region 连续场景5  ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
def scene_5():
    """场景5专用。上半部分调整元素与参数，下半部分调整驾驶方法。"""
    logger = logging.getLogger("lianxu.s5")
    _OV_INTERSECTION = {"INTERSECTION_SPEED": 8.0}
    _OV_GREEN_BLOCK = {"GREEN_BLOCK_CREEP_SPEED": 0.0}
    _OV_FOLLOW_SC5 = {
        "FOLLOW_GAP": 5.0,
        "SAFETY_GAP": 4.7,
        "CRUISE_SPEED": 12.0,
    }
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
    _OV_PARK_REVERSE = {
        "PARK_SPEED": 2.0,
        "PARK_ANGLED_LEAD": 0.0,
        "PARK_ANGLED_RADIUS": 4.3,
        # 倒车起点再多开过车位 1.05m：车停在车位中心线西侧约 0.45m 时，
        # 减少 0.45m 提前量会让倒车圆弧整体东移，正好停到车位正中。
        "PARK_ANGLED_FORWARD_EXTRA": 1.05,
    }
    _OV_PARK_REVERSE_SC5 = {
        **_OV_PARK_REVERSE,
        "PARK_SPEED": 1.35,
        "PARK_REVERSE_SPEED": 0.85,
        "PARK_ANGLED_LEAD": 2.5,
        "PARK_ANGLED_FORWARD_EXTRA": 0.0,
    }
    LX_ACCEL_FULL = 11.0         # m/s² @ throttle=1（实测）
    LX_BRAKE_FULL = 45.0         # 巡航 PD 用（保守）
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
    LX_GB_LATERAL_V2 = True          # 总开关，置 False 恢复旧横向逻辑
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
    LX_GB_EXIT_HORIZON = 50.0
    LX_GB_EXIT_LATERAL = 3.0
    LX_GB_EXIT_SPEED = 0.8       # 障碍速度低于该值视为“阻塞”（对手车驶离后不再拦）
    LX_GB_SIG_HOLD = 2.0
    LX_GB_WAIT_FAR = 30.0
    LX_GB_WAIT_FAR_SPEED = 2.0
    LX_GB_WAIT_NEAR = 12.0
    LX_GB_WAIT_NEAR_SPEED = 1.2
    LX_GB_WAIT_STOP_GAP = 1.0
    LX_HILL_STOP_DEADBAND = 0.03
    LX_HILL_PUSH_MAX = 0.35

    # ---- 连续场景 5（Level 3，基准 810s，满分 2000） ----
    SPEC = ScenarioSpec(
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
            *,
            speed_gain: float = LX_SPEED_KP,
            accel_damping: float = LX_ACCEL_DAMP,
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
                a_des = speed_gain * err - accel_damping * self.accel_meas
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

            # 制动请求优先撤油，不能让上一帧油门经速率限幅保留并清掉刹车。
            braking = brake > 0.0 or target_eff < 0.15
            # 执行器速率限幅 + 油门/刹车互斥。
            thr_lo = max(0.0, self._thr - 0.15)
            thr_hi = min(1.0, self._thr + 0.15)
            throttle = max(thr_lo, min(thr_hi, throttle))
            brk_lo = max(0.0, self._brk - 0.20)
            brk_hi = min(1.0, self._brk + 0.20)
            brake = max(brk_lo, min(brk_hi, brake))
            if braking:
                throttle = 0.0
            if throttle > 0.02:
                brake = 0.0
            if brake > 0.02:
                throttle = 0.0
            self._thr = throttle
            self._brk = brake
            return throttle, brake


    def make_controller_class(single: ModuleType, element: type) -> type:
        class LianxuController(element):
            """每次切换元素时直接继承 内置控制器 内对应的基础类。"""
            lianxu_reverse_vertical = False
            lianxu_scenario_idx = 5
            _lianxu_park_pass_logged = False
            _lianxu_yield_since = None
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
                        if self.lianxu_scenario_idx == 5:
                            slot = self._lx_park_slot(msg, goal_point)
                            if slot is None:
                                return None
                            return self._lx5_park_path(msg, goal_point, slot)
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
                    threshold = 0.08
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


            def _lx5_hill_control(self, msg, vc):
                """坡道沿静态路线平滑跟踪，停车与前车约束由基础控制器计算。"""
                now = float(msg.scene_status.used_time)
                speed = abs(float(msg.main_vehicle.speed))
                yaw = single.ego_yaw(msg)
                route = self._static_path
                state = getattr(self, "_lx5_hill_state", None)
                if state is None or state["route"] is not route or now < state["time"]:
                    state = {
                        "route": route, "time": now, "yaw": yaw, "yaw_rate": 0.0,
                        "steer": 0.0, "hint": None, "log_time": -9.0,
                    }
                    self._lx5_hill_state = state
                elapsed = now - state["time"]
                dt = max(0.0, min(elapsed, 0.5))
                if 0.001 <= elapsed <= 1.5:
                    measured = single.wrap_angle(yaw - state["yaw"]) / elapsed
                    alpha = 1.0 - math.exp(-elapsed / 0.30)
                    state["yaw_rate"] += alpha * (
                        max(-1.0, min(1.0, measured)) - state["yaw_rate"]
                    )
                state["time"], state["yaw"] = now, yaw
                holding = getattr(self, "hold_start", None) is not None
                mode, lateral, error = "base", 0.0, 0.0
                cap = min(12.0, float(self.cfg.CRUISE_SPEED))
                if holding:
                    # 制动保持时缓慢回正，不再根据厘米级定位变化来回打舵。
                    step = 0.25 * dt
                    vc.steering = state["steer"] + max(-step, min(step, -state["steer"]))
                    mode = "hold"
                elif (
                    route is not None and not route.is_empty
                    and getattr(self, "_static_avoid_scale", 0.0) <= 0.05
                    and not getattr(self, "_overtake_active", False)
                ):
                    x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
                    rs, _, idx = route.project(x, y, hint=state["hint"])
                    state["hint"] = idx
                    px, py = route.point_at(rs)
                    heading = route.smooth_heading(rs, half=1.5)
                    lateral = -(x - px) * math.sin(heading) + (y - py) * math.cos(heading)
                    error = single.wrap_angle(heading - yaw)
                    look = max(5.0, min(12.0, 5.0 + 0.55 * speed))
                    tx, ty = route.point_at(min(route.length, rs + look))
                    dx, dy = tx - x, ty - y
                    side = -math.sin(yaw) * dx + math.cos(yaw) * dy
                    curvature = 2.0 * side / max(dx * dx + dy * dy, 1.0)
                    ahead_curve = abs(self._lx5_sample_curve(route, min(route.length, rs + look)))
                    desired = -4.05 * curvature + 0.18 * state["yaw_rate"]
                    # 只在直线已对准时设置死区，弯道保留必要的转向。
                    if abs(lateral) < 0.07 and abs(error) < math.radians(0.7) and ahead_curve < 0.003:
                        desired = 0.0
                    steer_cap = min(0.60, max(0.10, 1.8 * 4.05 / max(speed * speed, 1.0)))
                    desired = max(-steer_cap, min(steer_cap, desired))
                    alpha = 1.0 - math.exp(-dt / 0.22)
                    delta = alpha * (desired - state["steer"])
                    vc.steering = max(-steer_cap, min(steer_cap, state["steer"] + max(
                        -0.60 * dt, min(0.60 * dt, delta)
                    )))
                    for distance in range(0, 41, 4):
                        k = abs(self._lx5_sample_curve(route, min(route.length, rs + distance)))
                        if k > 0.001:
                            cap = min(cap, math.sqrt(1.5 / k + 2.6 * distance))
                    cap /= 1.0 + 0.4 * max(abs(lateral) - 0.25, 0.0) + abs(error)
                    self._lx5_limit_speed(vc, speed, cap)
                    mode = "track"
                else:
                    # 避障接管时从其实际输出续接，避免恢复跟踪时跳舵。
                    state["hint"] = None
                state["steer"] = float(vc.steering)
                if now - state["log_time"] >= 1.0:
                    state["log_time"] = now
                    logger.info(
                        "[坡道控制] mode=%s t=%.2f v=%.2f cap=%.2f "
                        "d=%+.2f herr=%+.1f steer=%+.3f thr=%.3f brake=%.3f",
                        mode, now, speed, cap, lateral, math.degrees(error),
                        float(vc.steering), float(vc.throttle), float(vc.brake),
                    )
                return vc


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


            def _lx5_line_segments(self, yellow_only=False):
                static = self.static
                cached = getattr(self, "_lx5_lines", None)
                if cached is None or cached[0] is not static:
                    segments = {}
                    for road in getattr(static, "roads", ()) or ():
                        for lane in getattr(road, "lanes", ()) or ():
                            for border in (getattr(lane, "left_border", None),
                                           getattr(lane, "right_border", None)):
                                kind = getattr(border, "type", None)
                                label = str(getattr(kind, "name", kind)).upper()
                                yellow = "MIDDLE" in label or "YELLOW" in label
                                if not yellow and not any(
                                    tag in label for tag in ("SOLID", "EDGE", "CURB", "BOUNDARY")
                                ):
                                    continue
                                points = [single.xy(p) for p in getattr(border, "path_points", ()) or ()]
                                for a, b in zip(points, points[1:]):
                                    segment = tuple(sorted((tuple(a), tuple(b))))
                                    segments[segment] = segments.get(segment, False) or yellow
                    cached = (static, tuple(segments), tuple(seg for seg in segments if segments[seg]))
                    self._lx5_lines = cached
                return cached[2] if yellow_only else cached[1]

            def _lx5_lane_bounds(self, x, y, heading):
                """找参考线两侧与车辆横截面相交的最近实线或边线。"""
                c, sn = math.cos(heading), math.sin(heading)
                right, left = -math.inf, math.inf
                for a, b in self._lx5_line_segments():
                    if (min(a[0], b[0]) > x + 4.5 or max(a[0], b[0]) < x - 4.5
                        or min(a[1], b[1]) > y + 4.5 or max(a[1], b[1]) < y - 4.5):
                        continue
                    ax, ay = a[0] - x, a[1] - y
                    bx, by = b[0] - x, b[1] - y
                    af, bf = ax * c + ay * sn, bx * c + by * sn
                    if af * bf > 0.0 or abs(af - bf) < 1e-5:
                        continue
                    u = af / (af - bf)
                    side = -(ax + u * (bx - ax)) * sn + (ay + u * (by - ay)) * c
                    if -4.5 < side < 0.0:
                        right = max(right, side)
                    elif 0.0 < side < 4.5:
                        left = min(left, side)
                return right, left

            def _lx5_yellow_clearance(self, x, y, heading, segments):
                """用车身包络上的圆覆盖前后角，返回与双黄线的最小净距。"""
                clearance = math.inf
                for along in (-1.65, -0.8, 0.0, 0.8, 1.65):
                    px = x + along * math.cos(heading)
                    py = y + along * math.sin(heading)
                    for a, b in segments:
                        if (min(a[0], b[0]) > px + 3.0 or max(a[0], b[0]) < px - 3.0
                            or min(a[1], b[1]) > py + 3.0 or max(a[1], b[1]) < py - 3.0):
                            continue
                        distance, _, _ = self._point_segment(px, py, *a, *b)
                        clearance = min(clearance, distance - 1.22)
                return clearance

            def _lx5_park_path(self, msg, goal_point, slot):
                """候选倒车轨迹按车位中心线收尾，并校验前后两段的双黄线余量。"""
                row_yaw = self._lx_park_row_yaw(msg, goal_point)
                if row_yaw is None:
                    axis = self._lianxu_slot_axis(msg, goal_point)
                    if axis is None:
                        return None
                    row_yaw = axis + math.pi / 2
                    if math.cos(row_yaw - single.ego_yaw(msg)) < 0.0:
                        row_yaw += math.pi
                rx, ry = math.cos(row_yaw), math.sin(row_yaw)
                dx = float(slot.pos_x) - goal_point[0]
                dy = float(slot.pos_y) - goal_point[1]
                shift = dx * rx + dy * ry
                center = (goal_point[0] + shift * rx, goal_point[1] + shift * ry)
                proxy = SimpleNamespace(
                    pose_gnss=SimpleNamespace(pos_x=float(msg.pose_gnss.pos_x),
                                              pos_y=float(msg.pose_gnss.pos_y),
                                              ori_z=-math.degrees(row_yaw)),
                    obstacles=msg.obstacles,
                )
                yellow = self._lx5_line_segments(yellow_only=True)
                original = {k: v for k, v in vars(self).items() if k.startswith("_park_")}
                if isinstance(original.get("_park_script"), list):
                    original["_park_script"] = original["_park_script"].copy()
                radius, lead = self.cfg.PARK_ANGLED_RADIUS, self.cfg.PARK_ANGLED_LEAD
                try:
                    for test_radius, test_lead in ((radius, lead), (4.15, 2.2), (4.05, 1.8)):
                        self.cfg.PARK_ANGLED_RADIUS, self.cfg.PARK_ANGLED_LEAD = test_radius, test_lead
                        path = self._angled_park_path(proxy, center)
                        reverse_path = getattr(self, "_park_rev_path", None)
                        if path is not None and reverse_path is not None and not reverse_path.is_empty:
                            if all(self._lx5_parking_clear(p, yellow) for p in (path, reverse_path)):
                                logger.info("[场景5泊车] 车位中心线目标 %s，圆弧半径 %.2fm", center, test_radius)
                                return path
                        for attr in tuple(vars(self)):
                            if attr.startswith("_park_") and attr not in original:
                                delattr(self, attr)
                        vars(self).update(original)
                        if isinstance(original.get("_park_script"), list):
                            self._park_script = original["_park_script"].copy()
                finally:
                    self.cfg.PARK_ANGLED_RADIUS, self.cfg.PARK_ANGLED_LEAD = radius, lead
                return None

            def _lx5_parking_clear(self, path, yellow):
                for i in range(math.ceil(path.length / 0.4) + 1):
                    s = min(path.length, 0.4 * i)
                    x, y = path.point_at(s)
                    heading = path.smooth_heading(s, half=0.5)
                    if self._lx5_yellow_clearance(x, y, heading, yellow) < 0.08:
                        return False
                return True

            def _lx5_parking_control(self, msg, vc):
                x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
                yaw = single.ego_yaw(msg)
                speed = abs(float(msg.main_vehicle.speed))
                reverse = bool(getattr(self, "reverse", False))
                target = getattr(self, "_park_target", None)
                axis = getattr(self, "_park_axis", None)
                if reverse and target is not None and axis is not None:
                    # 用倒车方向计算轴线误差，低速修正最后的直倒段。
                    travel = yaw + math.pi
                    heading = math.atan2(axis[1], axis[0])
                    if math.cos(heading - travel) < 0.0:
                        heading += math.pi
                    dx, dy = x - target[0], y - target[1]
                    remaining = -dx * math.cos(heading) - dy * math.sin(heading)
                    lateral = -dx * math.sin(heading) + dy * math.cos(heading)
                    error = single.wrap_angle(heading - travel)
                    if 0.08 < remaining < 2.6 and abs(error) < math.radians(18):
                        weight = min(1.0, (2.6 - remaining) / 0.9)
                        aim = error - math.atan2(lateral, max(0.85, remaining))
                        trim = max(-0.52, min(0.52, 1.2 * aim))
                        vc.steering = (1.0 - weight) * float(vc.steering) + weight * trim
                        self._lx5_limit_speed(vc, speed, min(0.65, 0.24 + 0.30 * remaining))
                yellow = self._lx5_line_segments(yellow_only=True)
                if yellow:
                    current = self._lx5_yellow_clearance(x, y, yaw, yellow)
                    signed = (-1.0 if reverse else 1.0) * max(0.32, 0.45 * speed)
                    delta = -float(vc.steering) * signed / 4.05
                    mid = yaw + 0.5 * delta
                    predicted = self._lx5_yellow_clearance(
                        x + signed * math.cos(mid), y + signed * math.sin(mid),
                        yaw + delta, yellow,
                    )
                    if predicted < 0.08 and predicted < current - 0.01:
                        self._lx5_limit_speed(vc, speed, 0.0)
                    elif min(current, predicted) < 0.38:
                        self._lx5_limit_speed(vc, speed, 0.55)
                return vc

            def _lx5_sample_curve(self, route, s):
                lo = max(0.0, s - 2.0)
                hi = min(route.length, s + 2.0)
                if hi - lo < 0.1:
                    return 0.0
                turn = route.smooth_heading(hi, half=1.0) - route.smooth_heading(lo, half=1.0)
                return single.wrap_angle(turn) / (hi - lo)

            def _lx5_drive_path(self, msg, vc, route, key, speed_cap):
                """曲率前馈配合横向、航向误差反馈。舵角符号与路口控制一致。"""
                x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
                yaw = single.ego_yaw(msg)
                speed = abs(float(msg.main_vehicle.speed))
                now = float(msg.scene_status.used_time)
                prev = getattr(self, "_lx5_lateral_state", None)
                reset = prev is None or prev[0] != key or now < prev[1]
                if reset:
                    prev = (key, now, float(vc.steering), None)
                    self._lx5_lane_offset = 0.0
                    self._lx5_curve_long = LianxuStraightLongitudinal()
                frame_dt = max(0.0, min(now - prev[1], 0.5))
                _, last_t, last_steer, hint = prev
                s, _, idx = route.project(x, y, hint=hint)
                px, py = route.point_at(s)
                heading = route.smooth_heading(s, half=1.5)
                d = -(x - px) * math.sin(heading) + (y - py) * math.cos(heading)
                heading_error = single.wrap_angle(heading - yaw)
                edge_clearance = math.inf
                offset = 0.0
                continuous = "连续转弯" in key
                if continuous:
                    right, left = self._lx5_lane_bounds(px, py, heading)
                    # 只在参考线接近已知边界时内移，避免追逐不连续的车道中心。
                    margin = 1.35
                    desired = 0.0
                    if left - right >= 2.0 * margin:
                        desired = max(right + margin, min(left - margin, 0.0))
                        desired = max(-0.65, min(0.65, desired))
                    old = self._lx5_lane_offset
                    offset = old + max(-0.35 * frame_dt, min(0.35 * frame_dt, desired - old))
                    self._lx5_lane_offset = offset
                    envelope = 1.05 + 2.15 * abs(math.sin(heading_error))
                    predicted_d = d - min(2.5, 0.55 * speed) * math.sin(heading_error)
                    edge_clearance = min(d - right, left - d,
                                         predicted_d - right, left - predicted_d) - envelope
                    d -= offset
                ahead = min(route.length, s + min(3.5, 0.48 * speed))
                curvature = self._lx5_sample_curve(route, ahead)
                correction = math.atan2(0.85 * d, max(3.5, speed + 1.0))
                steer_goal = -4.05 * curvature - 0.85 * heading_error + 0.65 * correction
                if continuous:
                    # 直接跟踪弯道上的目标点，曲率由目标几何决定，消除固定前馈误差。
                    look = max(2.8, min(5.0, 2.4 + 0.35 * speed))
                    look_s = min(route.length, s + look)
                    tx, ty = route.point_at(look_s)
                    th = route.smooth_heading(look_s, half=1.0)
                    tx -= math.sin(th) * offset
                    ty += math.cos(th) * offset
                    dx, dy = tx - x, ty - y
                    side = -math.sin(yaw) * dx + math.cos(yaw) * dy
                    steer_goal = -8.10 * side / max(dx * dx + dy * dy, 1.0)
                steer_goal = max(-0.95, min(0.95, steer_goal))
                dt = frame_dt
                alpha = 1.0 - math.exp(-dt / 0.16)
                delta = alpha * (steer_goal - last_steer)
                vc.steering = last_steer + max(-1.6 * dt, min(1.6 * dt, delta))
                self._lx5_lateral_state = (key, now, float(vc.steering), idx)

                # 在到达弯道前按 1.5 m/s² 的减速度预算提前收油。
                for distance in range(0, 49, 3):
                    k = abs(self._lx5_sample_curve(route, min(route.length, s + distance)))
                    if k > 0.001:
                        speed_cap = min(speed_cap, math.sqrt(1.45 / k + 3.0 * distance))
                speed_cap /= 1.0 + 0.35 * max(0.0, abs(d) - 0.25) + abs(heading_error)
                if edge_clearance < 0.55:
                    speed_cap = min(speed_cap, max(1.0, 2.7 + 2.5 * edge_clearance))
                if continuous:
                    speed_cap = min(speed_cap, 8.0, float(getattr(self, "_last_target", 0.0) or 0.0))
                    # 用同一速度目标调节油门和制动，消除基础油门与限速刹车相互切换。
                    vc.throttle, vc.brake = self._lx5_curve_long.command(
                        speed, speed_cap, now, speed_gain=0.55, accel_damping=0.35
                    )
                    if reset or now - getattr(self, "_lx5_curve_log_t", -9.0) >= 1.0:
                        self._lx5_curve_log_t = now
                        logger.info(
                            "[连续转弯控制] t=%.2f s=%.2f d=%+.2f herr=%+.1f "
                            "edge=%.2f offset=%+.2f v=%.2f cap=%.2f steer=%+.3f",
                            now, s, d, math.degrees(heading_error), edge_clearance,
                            offset, speed, speed_cap, float(vc.steering),
                        )
                else:
                    self._lx5_limit_speed(vc, speed, speed_cap)
                return vc

            def _lx5_limit_speed(self, vc, speed, cap):
                if cap <= 0.05:
                    vc.throttle = 0.0
                    vc.brake = max(float(vc.brake), 0.55)
                elif speed >= cap:
                    vc.throttle = 0.0
                    if speed > cap + 0.15:
                        vc.brake = max(float(vc.brake), min(0.55, 0.10 * (speed - cap)))

            def _lx5_traffic(self, msg, route, rs, ridx):
                """以参考线弧长和左向横距表达障碍物，速度保留行驶方向。"""
                traffic = []
                for ob in msg.obstacles:
                    ox, oy = float(ob.pos_x), float(ob.pos_y)
                    os_, _, _ = route.project(ox, oy, hint=ridx)
                    gap = os_ - rs
                    if not -65.0 < gap < 100.0:
                        continue
                    px, py = route.point_at(os_)
                    heading = route.smooth_heading(os_, half=1.5)
                    lateral = -(ox - px) * math.sin(heading) + (oy - py) * math.cos(heading)
                    velocity = float(ob.vel_x) * math.cos(heading) + float(ob.vel_y) * math.sin(heading)
                    traffic.append((gap, lateral, velocity, single.is_vehicle(ob)))
                return traffic

            def _lx5_merge_clear(self, traffic, offset, speed, length):
                horizon = min(8.0, max(3.0, length / max(speed, 3.5)))
                for gap, lateral, velocity, _ in traffic:
                    if abs(lateral - offset) > 2.2:
                        continue
                    future_gap = gap + (velocity - speed) * horizon
                    rear = 8.0 + 0.45 * max(velocity, 0.0)
                    front = 9.0 + 0.65 * speed
                    if min(gap, future_gap) < front and max(gap, future_gap) > -rear:
                        return False
                return True

            def _lx5_crossing_allowed(self, route, rs, length, offset):
                """有地图线型时，拒绝横跨实线或在目标车道压边线。"""
                start = route.point_at(rs)
                finish = route.point_at(min(rs + length, route.length))
                bounds = (
                    min(start[0], finish[0]) - length,
                    max(start[0], finish[0]) + length,
                    min(start[1], finish[1]) - length,
                    max(start[1], finish[1]) + length,
                )
                stations = []
                for distance in range(0, int(length) + 1, 2):
                    s = min(rs + distance, route.length)
                    px, py = route.point_at(s)
                    heading = route.smooth_heading(s, half=1.5)
                    stations.append((px, py, math.cos(heading), math.sin(heading)))
                for road in getattr(self.static, "roads", ()) or ():
                    for lane in getattr(road, "lanes", ()) or ():
                        for border in (getattr(lane, "left_border", None),
                                       getattr(lane, "right_border", None)):
                            line_type = getattr(border, "type", None)
                            label = str(getattr(line_type, "name", line_type)).upper()
                            if not any(token in label for token in ("MIDDLE", "SOLID", "EDGE", "CURB")):
                                continue
                            points = [single.xy(p) for p in (getattr(border, "path_points", ()) or ())]
                            for a, b in zip(points, points[1:]):
                                if (max(a[0], b[0]) < bounds[0] or min(a[0], b[0]) > bounds[1]
                                    or max(a[1], b[1]) < bounds[2] or min(a[1], b[1]) > bounds[3]):
                                    continue
                                for px, py, c, sn in stations:
                                    ax, ay = a[0] - px, a[1] - py
                                    bx, by = b[0] - px, b[1] - py
                                    along_a, along_b = ax * c + ay * sn, bx * c + by * sn
                                    if along_a * along_b > 0.0 or abs(along_a - along_b) < 1e-6:
                                        continue
                                    fraction = along_a / (along_a - along_b)
                                    side_a, side_b = -ax * sn + ay * c, -bx * sn + by * c
                                    side = side_a + fraction * (side_b - side_a)
                                    if -1.1 < side < offset + 1.1:
                                        return False
                return True

            def _lx5_overtake(self, msg, path, ego_s, x, y, sim_now):
                route = self._static_path
                if route is None or route.is_empty:
                    return path, ego_s, 0.0, False
                state = getattr(self, "_lx5_pass_state", None)
                if state is None or state[0] is not route or sim_now < state[1]:
                    state = (route, sim_now, "follow", 0.0, None)
                _, _, phase, start, hint = state
                rs, _, ridx = route.project(x, y, hint=hint)
                speed = abs(float(msg.main_vehicle.speed))
                heading = route.smooth_heading(rs, half=1.5)
                px, py = route.point_at(rs)
                d = -(x - px) * math.sin(heading) + (y - py) * math.cos(heading)
                heading_error = abs(single.wrap_angle(heading - single.ego_yaw(msg)))
                traffic = self._lx5_traffic(msg, route, rs, ridx)
                offset = float(self.cfg.OVERTAKE_OFFSET)
                pass_speed = float(self.cfg.OVERTAKE_SPEED)
                length = 30.0
                remaining = route.length - rs
                if self._goal_dist is not None:
                    remaining = min(remaining, float(self._goal_dist))
                leads = [
                    (gap, velocity) for gap, lateral, velocity, vehicle in traffic
                    if gap > 0.0 and abs(lateral) < 1.85 and vehicle
                ]
                lead = min(leads, default=None)
                left_blocked = any(
                    0.0 < gap < 45.0 and abs(lateral - offset) < 2.0
                    and velocity < pass_speed - 1.5
                    for gap, lateral, velocity, _ in traffic
                )
                if phase == "out" and rs >= start + length and abs(d - offset) < 0.55:
                    phase = "pass"
                if phase == "back" and rs >= start + length and abs(d) < 0.45:
                    phase = "follow"
                if phase == "follow":
                    if remaining < 76.0:
                        phase = "finish"
                    elif (
                        offset > 2.4 and lead is not None and not left_blocked
                        and 12.0 < lead[0] < 56.0
                        and lead[1] < pass_speed - 0.6
                        and abs(d) < 0.85 and heading_error < math.radians(12.0)
                        and self._lx5_merge_clear(traffic, offset, max(speed, pass_speed), length)
                        and self._lx5_crossing_allowed(route, rs, length, offset)
                    ):
                        phase, start = "out", rs
                elif phase == "pass":
                    # 超过一组慢车后找回道空当。左道堵塞时允许安全回到前车后方。
                    passed_group = lead is None or lead[0] > 42.0
                    if (left_blocked or remaining < 80.0 or passed_group) and (
                        self._lx5_merge_clear(traffic, 0.0, speed, length)
                        and self._lx5_crossing_allowed(route, rs, length, offset)
                    ):
                        phase, start = "back", rs

                active = phase in ("out", "pass", "back")
                cap = pass_speed if active else float(self.cfg.CRUISE_SPEED)
                for gap, lateral, velocity, _ in traffic:
                    # 当前车身所在车道 + 横移将要扫过的范围都纳入跟车约束。
                    low, high = d - 2.05, d + 2.05
                    if phase == "out":
                        high = max(high, offset + 1.95)
                    elif phase == "back":
                        low = min(low, -1.95)
                    if low <= lateral <= high:
                        if -5.4 < gap <= 0.0 and phase in ("out", "back"):
                            cap = 0.0
                        elif 0.0 < gap:
                            margin = gap - 6.5
                            if margin <= 0.0:
                                cap = 0.0
                            else:
                                lead_speed = max(0.0, velocity)
                                braking_cap = math.sqrt(lead_speed ** 2 + 3.0 * margin)
                                headway_cap = lead_speed + (margin - 1.15 * speed) / 2.8
                                cap = min(cap, braking_cap, max(0.0, headway_cap))
                if phase == "pass" and remaining < 42.0:
                    cap = min(cap, max(0.0, (remaining - 12.0) / 4.0))
                if phase != state[2]:
                    logger.info("[场景5超车] %s → %s，距终点 %.1fm", state[2], phase, remaining)
                self._lx5_pass_state = (route, sim_now, phase, start, ridx)
                self._overtake_active = active
                self._overtake_speed_cap = cap
                self._speed_cap = cap if self._speed_cap is None else min(self._speed_cap, cap)

                lo, hi = max(0.0, rs - 12.0), min(route.length, rs + 85.0)
                points = []
                for index in range(math.ceil((hi - lo) / 0.75) + 1):
                    s = min(hi, lo + 0.75 * index)
                    blend = max(0.0, min(1.0, (s - start) / length))
                    blend = blend ** 3 * (10.0 + blend * (-15.0 + 6.0 * blend))
                    scale = {"out": blend, "pass": 1.0, "back": 1.0 - blend}.get(phase, 0.0)
                    px, py = route.point_at(s)
                    heading = route.smooth_heading(s, half=1.5)
                    points.append((px - math.sin(heading) * offset * scale,
                                   py + math.cos(heading) * offset * scale))
                local = single.Path(points)
                if local.is_empty:
                    return path, ego_s, 0.0, active
                self._lx5_pass_command = (local, cap)
                local_s, local_d, self._hint = local.project(x, y)
                return local, local_s, local_d, active

            def _overtake_path(self, msg, path, ego_s, x, y, sim_now):
                if "复杂" not in str(self.scene_name):
                    return super()._overtake_path(
                        msg, path, ego_s, x, y, sim_now
                    )

                if self.lianxu_scenario_idx == 5:
                    return self._lx5_overtake(msg, path, ego_s, x, y, sim_now)
            def step(self, msg):
                self._lx5_pass_command = None
                vc = super().step(msg)
                if self.lianxu_scenario_idx == 5:
                    scene = str(self.scene_name)
                    if "上下坡" in scene:
                        return self._lx5_hill_control(msg, vc)
                    self._lx5_hill_state = None
                    if self._lx5_pass_command is not None:
                        route, cap = self._lx5_pass_command
                        return self._lx5_drive_path(msg, vc, route, scene, cap)
                    if "垂直" in scene and self.kind == single.SceneKind.PARK:
                        return self._lx5_parking_control(msg, vc)
                    if any(name in scene for name in ("连续转弯", "环形", "环岛", "匝道")):
                        route = self._static_path
                        if route is not None and not route.is_empty and (
                            getattr(self, "_static_avoid_scale", 0.0) <= 0.05
                        ):
                            return self._lx5_drive_path(
                                msg, vc, route, scene, float(self.cfg.CRUISE_SPEED)
                            )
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

                self._lianxu_trace(msg, vc)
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
                dt_ok = 1.0 / 120.0 <= dt <= 1.5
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
                step_dt = min(dt, 0.5) if dt_ok else (0.0 if dt <= 0.0 else 1.0 / 30.0)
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
                if road_guard and "丁字" in scene:
                    # 航向前视已包含横向误差，避免再次叠加 d 项造成大幅打舵。
                    ld = max(4.5, min(7.0, 3.5 + 0.55 * speed))
                    tx, ty = route.point_at(min(route.length, s + ld))
                    dx, dy = tx - x, ty - y
                    lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
                    pursuit_curvature = 2.0 * lateral / max(dx * dx + dy * dy, 1.0)
                    steer_des = -4.05 * pursuit_curvature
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
                if road_guard and "丁字" in scene:
                    steer_cap_max = 0.55
                    yaw_max = 0.50
                    lat_max = 1.8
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
                if road_guard and "丁字" in scene:
                    rate = 0.65
                max_delta = rate * step_dt
                last_steer = float(getattr(self, "_lx_steer", 0.0) or 0.0)
                steer = max(
                    last_steer - max_delta,
                    min(last_steer + max_delta, steer_des),
                )
                if road_guard and "丁字" in scene:
                    steer = max(-0.55, min(0.55, steer))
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
                    if "丁字" in scene and curve_ahead:
                        # 按剩余距离提前制动。普通转弯上限 3.8m/s，急弯降至约 2m/s。
                        for distance in range(0, 41, 2):
                            k = abs(self._lx5_sample_curve(route, min(route.length, s + distance)))
                            if k > 0.008:
                                corner = max(1.8, min(3.8, math.sqrt(1.35 / k)))
                                pass_cap = min(pass_cap, math.sqrt(corner ** 2 + 2.8 * distance))
                    elif curve_ahead:
                        pass_cap = min(pass_cap, 2.0)
                else:
                    pass_cap = (
                        getattr(self.cfg, "INTERSECTION_SPEED", LX_GB_SPEED_CAP)
                        if (getattr(self, "_lx_gb_passed", False)
                            or (self._lx_gb_cleared and not self._lx_gb_blocked))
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
                            prev_cap + (
                                2.0 if not road_guard and self._lx_gb_cleared
                                and not self._lx_gb_blocked else LX_GB_CAP_SLEW_UP
                            ) * step_dt,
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
                released = (
                    "绿灯禁行" in scene and self._lx_gb_cleared
                    and not self._lx_gb_blocked and not self._lx_gb_hard_stop
                    and adj_target > 0.2
                )
                throttle, brake = self._lx_long.command(
                    speed, adj_target, now, lat, herr,
                    speed_gain=0.65 if released else LX_SPEED_KP,
                    accel_damping=0.35 if released else LX_ACCEL_DAMP,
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


        return LianxuController

    return SimpleNamespace(SPEC=SPEC, reverse_vertical=True,
                           make_controller_class=make_controller_class)
# endregion

# region 06 场景识别、连接与记录
FACTORIES = {1: scene_1, 2: scene_2, 3: scene_3, 4: scene_4, 5: scene_5}
SCENARIOS = {}
PLUGINS = {}
HERE = FilePath(__file__).resolve().parent

def register(fixed=None):
    SCENARIOS.clear()
    PLUGINS.clear()
    for idx in ([fixed] if fixed else range(1, 6)):
        try:
            plug = FACTORIES[idx]()
            if plug.SPEC.idx != idx:
                raise ValueError(f"scene_{idx} 的场景编号不一致")
            SCENARIOS[idx] = plug.SPEC
            PLUGINS[idx] = plug
        except Exception:
            if fixed:
                raise
            logger.exception("无法加载场景 %d，仍可单独运行其他场景", idx)
    if not SCENARIOS:
        raise RuntimeError("未能加载任何连续场景")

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
        str(getattr(sub, "name", "") or getattr(sub, "sub_scene_name", ""))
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


# 公共调度只依赖内置工厂；每次创建全新的元素类和配置。
def build_controller(single, static, scenario, retry_cb=None):
    if not scenario or scenario.idx not in PLUGINS:
        return single.SingleCarController(static, single.Config(), retry_cb=retry_cb)
    plugin = PLUGINS[scenario.idx]

    class Dispatcher(single.SingleCarController):
        def _switch(self, name):
            if self._active is not None:
                self._errors += self._active.fault_count
                self._active.close()
            pos = match_element_position(name, scenario.elements) if name else None
            el = scenario.elements[pos] if pos is not None else None
            element = single.resolve_scene(name)
            if el is not None and element is single.SceneBase:
                element = single.resolve_scene(el.name)
            cfg = deepcopy(self._defaults)
            # 先取基础题配置，再用连续场景、当前元素参数覆盖，不重写其他题的默认值。
            for settings in (element.SETTINGS, scenario.overrides, el.overrides if el else {}):
                for key, value in settings.items():
                    setattr(cfg, key, deepcopy(value))
            impl = plugin.make_controller_class(single, element)
            self._active = impl(self._raw_static, cfg, retry_cb=self._retry)
            self._active.lianxu_reverse_vertical = plugin.reverse_vertical and element.NUMBER == 21
            self._name = name
            self._clock = None
            logger.info("[切题] 连续场景%d / %s -> Scene%02d %s", scenario.idx,
                        name, element.NUMBER, element.TITLE)

        def step(self, msg):
            status = single.field(msg, "scene_status")
            if not self._name and not single.compact_name(single.field(status, "sub_scene_name", default="")):
                self._switch(scenario.elements[0].name)
            cmd = super().step(msg)
            return check_command(single, cmd)

    return Dispatcher(static, single.Config(), retry_cb=retry_cb)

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
            elif normal_end and self.scenario and self.current_index < len(self.scenario.elements)-1:
                logger.warning("仿真流提前结束，未观察到进入下一项，本项不计入已完成")
                reason = "interrupt"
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
        str(getattr(sub, "name", "") or getattr(sub, "sub_scene_name", ""))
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

    single = build_elements()
    tracker = ElementTracker(static, scenario)
    hub.tracker = tracker

    retry_cb: Callable[[], None] | None = None
    if not args.no_retry:
        retry_cb = lambda: hub.request_retry("stuck")


    controller = build_controller(single, static, scenario, retry_cb)
    next_report = 0.0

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

            now = time.monotonic()
            if now >= next_report:
                active = getattr(controller, "_active", None)
                logger.info("[诊断] 元素=%s 速度=%s 目标=%s 路径=%s 挡位=%s 油门=%.5f 制动=%.4f 约束=%s 异常=%s",
                    getattr(active,"scene_name",""), single.field(single.field(msg,"main_vehicle","data_main_vehicle"),"speed"),
                    getattr(active,"_last_target",None),getattr(active,"_path_source",""),
                    getattr(vc,"gear",None),vc.throttle,vc.brake,getattr(active,"_dbg",{}),getattr(active,"last_fault",""))
                if getattr(active, "NUMBER", None) in (5, 7) and hasattr(active, "_phase"):
                    ego = single.field(msg,"main_vehicle","data_main_vehicle")
                    logger.info("[给油] %s 实际挡位=%s 回报油门=%s 回报制动=%s 加速度=%.3f 弯道=%s 估算行程=%.1fm 剩余距离=%s",
                                active._phase, active._gear, single.field(ego,"throttle"), single.field(ego,"brake"),
                                active.longitudinal.filtered_accel, active.longitudinal.bending, active._trip, active._goal_dist)
                next_report = now + 1.0
        normal_end = True
    finally:
        if recorder is not None:
            recorder.close()
        active = getattr(controller,"_active",None)
        if (normal_end and hasattr(active,"_park_confirmed") and not active._park_confirmed
                and (getattr(active,"NUMBER",None)==21 or
                     (getattr(active,"NUMBER",None)==22 and getattr(active,"lianxu_scenario_idx",None)==2))):
            logger.warning("未观察到车位内连续驻车 5 秒，泊车结果待平台确认")
            if tracker.current_index is not None and not tracker._attempt_finalized:
                tracker._finalize_attempt("unconfirmed", tracker._attempt_max_used)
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


def _configure_stdout() -> None:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass


def setup_logging() -> None:
    _configure_stdout()
    (HERE/"logs").mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    logfile = HERE/"logs"/f"lianxu_{stamp}.log"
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
        description="AIC 附件二 连续场景入口（使用内置元素）"
    )
    parser.add_argument(
        "--scenario",
        type=int,
        choices=range(1,6),
        help="强制指定连续场景编号 1~5；不填则按元素序列自动识别",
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
    parser.add_argument("--check",action="store_true",help="检查哪些场景分区发生改动")
    return parser



def main(argv=None, fixed=None):
    _configure_stdout()
    args = build_parser().parse_args(argv)
    if fixed and args.scenario not in (None, fixed):
        raise SystemExit(f"该入口只运行连续场景 {fixed}")
    if args.check:
        return check_regions()
    if not (args.list or args.self_test):
        args.scenario = fixed or args.scenario or RUN_SCENE
        if args.scenario is not None and args.scenario not in FACTORIES:
            raise ValueError("RUN_SCENE 只接受 None 或 1 至 5")
    register(args.scenario)
    if args.list:
        print_scenarios()
        return 0
    if args.self_test:
        if not args.scenario and len(PLUGINS)!=5: return 1
        return offline_test(sys.modules[__name__])
    setup_logging()
    if SceneAPI is None:
        logger.error("缺少 metacar，请使用原项目的 Python 环境。")
        return 1
    if args.record and VehicleDataRecorder is None:
        logger.warning("未找到 vehicle_data_recorder，仍记录基础诊断日志。")
    hub = HotkeyHub()
    if not args.no_keyboard:
        install_hotkeys(hub)

    if args.once:
        try:
            run_one_scene(args, hub, args.scenario)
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
                run_one_scene(args, hub, args.scenario)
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

# endregion

# region 内置基础算法（独立副本，常规调参请在上方相应场景操作）
def build_elements():
    """每次启动新场景创建独立作用域，不与其他场景共享可变对象。"""
    import itertools
    import json
    import math
    import os
    import re
    import time
    import traceback
    from bisect import bisect_left, bisect_right
    from collections.abc import Callable
    from dataclasses import dataclass
    from enum import Enum
    from types import SimpleNamespace
    from typing import Any
    from metacar import (
        GearMode,
        LineType,
        ObstacleType,
        SceneStaticData,
        SimCarMsg,
        TrafficLightState,
        VehicleControl,
    )
    from typing import ClassVar
    from copy import copy
    from copy import deepcopy
    from metacar import SceneAPI


    # ================= 共享的 SDK 适配、几何、感知、安全约束和控制工具  [engine.py] =================
    # ============================ 配置 ============================
    class Config:
        # 纵向
        RULE_LIMIT = 60.0 / 3.6  # 无特别限速时的规则上限
        CRUISE_SPEED = 8.0  # 仿真巡航标定，可按车辆性能调低
        INTERSECTION_SPEED = 6.5
        MAX_SPEED = 8.2  # 控制上限，另受限速牌和曲率约束
        FRAME_TTL = 0.45  # 滚动路径和跟车短时丢帧的最长使用时间
        REACTION_TIME = 0.28
        STOP_TOLERANCE = 0.11  # 预留滑行距离，目标误差 0.2m 内
        CLEAR_SECONDS = 0.45
        PREDICT_SECONDS = 3.5
        SPEED_LIMIT_MARGIN = 0.8  # 限速牌速度留 0.8m/s 余量
        LIMIT_SCENE_STARTUP = 5.0  # 限速场景未见牌前的起步限速（<20km/h）
        ACCEL = 4.0  # 规划加速度
        DECEL = 3.0  # 停车线规划减速度
        GOAL_DECEL = 3.0  # 终点接近：先匀速巡航，再按 3m/s² 匀减速（|a|<5）
        LATERAL_ACCEL = 1.5  # 过弯横向加速度上限（急弯更慢、不切内角）
        MAX_ACCEL_FEEDBACK = 3.2  # 实测加速度超过该值抑制油门
        MAX_DECEL_FEEDBACK = 4.5  # 实测减速度超过该值抑制刹车（原5.5已超限）
        MAX_THROTTLE = 1.00  # 油门硬上限
        MAX_THROTTLE_START = 0.04  # 起步油门上限（低速饱和：6%油门就能≈5.7m/s²，必须压到0.04）
        STRAIGHT_TRIAL = True  # 仅在直行且无降速约束时启用，False 可作同场对照
        LAUNCH_PEDAL = 0.006  # 初始油门试验值，实际效果须结合新日志验证
        STRAIGHT_SPEED = 3.5  # 直行题留出余量，避开日志中约 4.8 m/s 的不稳定区间
        STRAIGHT_ACCEL = 1.15  # 无约束直行的参考加速度，实际值由平台动力学决定
        CRAWL_PEDAL = 0.0085  # 延迟响应车辆低速时的常规油门上限
        STALL_TIME = 3.2  # 持续小油门仍未起步时，才允许尝试克服死区
        MAX_BRAKE = 0.45  # 正常刹车硬上限（约对应≤5m/s²）

        # 横向
        LOOKAHEAD_MIN = 1.2
        LOOKAHEAD_GAIN = 0.40
        LOOKAHEAD_MAX = 8.0
        REVERSE_LOOKAHEAD = 3.0
        STEERING_GAIN = 2.0  # 与官方示例一致：°/45 * 2
        STEERING_RATE = 0.35  # 每帧最大转向变化量

        # 跟车
        FOLLOW_GAP = 6.0  # 跟车目标中心点间距（规则要求 >=5m）
        EMERGENCY_GAP = 5.0  # 紧急停止目标间距
        FOLLOW_LATERAL = 2.2  # 同车道前车横向容差
        FOLLOW_HORIZON = 50.0
        SAFETY_GAP = 5.2  # 任意场景防撞硬间距（4.5m 车身留 1m 余量）
        STATIC_OBSTACLE_RANGE = 30.0  # 静态障碍（锥桶/水马/施工物）观察距离
        STATIC_OBSTACLE_SIDE = 4.5  # 进入该横向范围内才视为挡路
        STATIC_OBSTACLE_SPEED = 6.0  # 变道/绕障区限速，留出横向移动时间

        # 交通灯
        # 灯可能装在路口远侧、离停止线约 40m（十字路口地图：停止线 y=20，
        # 灯 y≈-20）。若按“灯到自车”卡 45m，看到灯时距停止线只剩约 5m，
        # 8m/s 下刹停要 12m，车头必然冲过停止线/斑马线。灯用更大的发现距离，
        # 制动仍按停止线距离计算。
        SIGNAL_LIGHT_HORIZON = 120.0
        STOP_LINE_MARGIN = 1.5  # 车头停在停止线前 1.5m（规则 0~3m）
        SIGNAL_LATERAL = 13.0
        YELLOW_EXTRA_DIST = 1.0
        DOWNSTREAM_BLOCK_DIST = 20.0
        PEDESTRIAN_HORIZON = 28.0
        GREEN_BLOCK_CREEP_SPEED = 4.0

        # 超车
        OVERTAKE_OFFSET = 3.3  # 左侧超车横向偏移；3.8 会太靠左、回正时蹭右边线
        OVERTAKE_TRIGGER = 30.0  # 提前触发，避免贴近前车才开始变道
        OVERTAKE_RAMP = 12.0
        OVERTAKE_SPEED = 8.0  # 超车过程限速，横向动作更稳定

        # 泊车
        PARK_SPEED = 2.0
        PARK_APPROACH_DECEL = 1.2  # 泊车进场减速：v=sqrt(2*a*d)，提前平滑降到 2m/s
        PARK_LATCH_DIST = 35.0  # 距车位多远时锁存固定泊车路径（出生即锁存）
        PARK_MIN_RADIUS = 4.3  # 进场最小转弯半径，按满舵能力取，避免圆弧跟不上
        PARK_PARALLEL_MIN_RADIUS = 4.95  # 平行泊车 S 弯半径：越大起点越靠后，转弯时后角会扫到后车
        PARK_OVERSHOOT_SPEED = 3.5  # 平行泊车：开过车位到倒车起点的速度
        PARK_REVERSE_SPEED = 1.2  # 平行泊车倒车速度
        PARK_SLOPE_REVERSE_SPEED = 0.35
        PARK_OVERSHOOT_DECEL = 1.2  # 倒车起点前的减速
        PARK_PARALLEL_ARRIVE = 0.55  # 平行泊车倒车到点判定半径（<0.2 会因跟踪误差永远到不了）
        PARK_PARALLEL_CLEARANCE = 0.15  # 无邻车时略留余量
        PARK_PARALLEL_TARGET_BIAS = 0.0
        PARK_REVERSE_STEER_GAIN = 4.05  # 倒车等效轴距/舵角增益
        PARK_REV_HEADING_GAIN = 1.5  # 倒车路径跟踪：航向误差 -> 曲率（1/rad）
        PARK_REV_LATERAL_GAIN = 0.3  # 倒车路径跟踪：横向误差 -> 曲率（1/m）
        PARK_ANGLED_STEER_BOOST = 1.30  # 异形倒车圆弧曲率放大系数（>1 倒车角度更大，车更快转到位）
        # 1.15 时倒车第一秒实际 R≈7.1m（规划 5m），轨迹持续外漂 0.87m 蹭左车
        PARK_ANGLED_RADIUS = 5.0  # 异形斜列倒车圆弧半径：R 越小转向越早、圆弧越早贴近车位轴线，
        # 车尾不会再一直贴着停车排横移（7.5m 时左后角扫到左侧车）
        PARK_ANGLED_FORWARD_EXTRA = 0.3  # 异形倒车：倒车起点沿车道再前移量（m）
        PARK_ANGLED_LEAD = 3.3  # 倒车圆弧终点距车位中心的提前量（沿车位轴线朝车道侧）：
        # 越大转向完成得越早，随后沿车位轴线直倒入位，远离邻车
        PARK_DEPTH = 5.5  # 未拿到车位尺寸时的默认车位深度

        # 行为
        HOLD_SECONDS = 5.2
        STUCK_SPEED = 0.15
        STUCK_SECONDS = 12.0
        RETRY_COOLDOWN = 20.0
        AUTO_RETRY_CONTINUOUS = False
        MANUAL_RETRY_HOTKEY = False

        # 调试
        LOG_INTERVAL = 0.10  # 日志按仿真时间采样，直行全程逐帧记录
        RECORD_FRAMES = False  # 库模式默认关闭。命令行试跑时由入口开启。
        RESIDENT_MODE = True  # 场景结束后等待下一个场景


    CONFIG = Config()


    # ============================ 枚举与分类 ============================
    class SceneKind(Enum):
        DRIVE = "drive"  # 直行/转弯/变道/环岛/匝道/汇入切出
        STOP = "stop"  # 车辆停止/上下坡驻车
        FOLLOW = "follow"  # 车辆跟随/紧急停止
        OVERTAKE = "overtake"  # 左侧超车/复杂路况超车
        INTERSECTION = "intersection"  # 丁字/十字/无保护左转/有行人右转/绿灯禁行
        PARK = "park"  # 垂直/平行/异形/斜坡泊车


    # 关键词按优先级排列，越靠前越具体。
    _SCENE_RULES = [
        (("紧急停", "紧急制动", "跟随", "跟车"), SceneKind.FOLLOW),
        (("泊车", "车位停车", "倒车入库", "侧方停车"), SceneKind.PARK),
        (("超车",), SceneKind.OVERTAKE),
        (("路口", "左转", "右转", "禁行"), SceneKind.INTERSECTION),
        (("停止", "驻车", "停车"), SceneKind.STOP),
        # 其余：直行、直角转弯、U 型弯、连续转弯、环形转弯、限速、匝道、
        # 变道、辅路、环岛、汇入、切出 → 按推荐轨迹巡航。
    ]


    def compact_name(name):
        return (
            re.sub(r"[\s_·-]+", "", str(name or ""))
            .replace("侧方停车", "平行泊车")
            .replace("倒车入库", "垂直泊车")
        )


    def field(obj, *names, default=None):
        for name in names:
            value = getattr(obj, name, None)
            if value is not None:
                return value
        return default


    def number(value, fallback=0.0):
        try:
            value = float(value)
            if math.isfinite(value):
                return value
        except (ValueError, TypeError, OverflowError):
            pass
        return fallback


    def as_enum(cls, value, fallback):
        raw = getattr(value, "value", value)
        try:
            return cls[raw.upper()] if isinstance(raw, str) and not raw.isdigit() else cls(int(raw))
        except (ValueError, TypeError, KeyError, OverflowError):
            return fallback


    def normal_static(data):
        """静态数据只转换一次。附件五和 SDK 用了不同的字段名。"""

        def border(b):
            if b is None:
                return None
            return SimpleNamespace(
                type=as_enum(LineType, field(b, "type", "border_type"), None),
                path_points=dedupe_points(field(b, "path_points", "path_point")),
            )

        roads = []
        for road in field(data, "roads", "road_lines", default=[]):
            lanes = []
            for lane in field(road, "lanes", "lane_data", default=[]):
                lanes.append(
                    SimpleNamespace(
                        id=str(field(lane, "id", default="")),
                        width=number(field(lane, "width"), 3.5),
                        left_border=border(field(lane, "left_border")),
                        right_border=border(field(lane, "right_border")),
                        left_lane_id=field(lane, "left_lane_id", "left_lane"),
                        right_lane_id=field(lane, "right_lane_id", "right_lane"),
                        path_points=dedupe_points(field(lane, "path_points", "path_point")),
                    )
                )
            roads.append(
                SimpleNamespace(
                    id=str(field(road, "id", default="")),
                    lanes=lanes,
                    begin_pos=field(road, "begin_pos"),
                    end_pos=field(road, "end_pos"),
                    stop_line=dedupe_points(field(road, "stop_line")),
                    predecessor_ids=field(road, "predecessor_ids", "predecessor", default=[]),
                    successor_ids=field(road, "successor_ids", "successor", default=[]),
                )
            )
        return SimpleNamespace(
            roads=roads,
            route=field(data, "route", default=[]),
            sub_scenes=field(data, "sub_scenes", default=[]),
            vla_extension=field(data, "vla_extension"),
        )


    def normal_frame(raw):
        """建立本帧的只读视图，必需量缺失时交给入口执行制动。"""
        pose, state = raw.pose_gnss, raw.scene_status
        vehicle = field(raw, "main_vehicle", "data_main_vehicle")
        values = (pose.pos_x, pose.pos_y, pose.ori_z, vehicle.speed, state.used_time)
        if not all(math.isfinite(float(v)) for v in values):
            raise ValueError("无效位姿、速度或计时")
        ego = SimpleNamespace(
            id=field(vehicle, "id", "main_vehicle_id"),
            speed=abs(float(vehicle.speed)),
            length=number(field(vehicle, "length"), 4.5) or 4.5,
            width=number(field(vehicle, "width"), 1.85) or 1.85,
            throttle=number(field(vehicle, "throttle"), None),
            brake=number(field(vehicle, "brake"), None),
        )
        obs = []
        objects = field(raw, "obstacles", "obstacle_entry_list")
        if objects is None:
            raise ValueError("缺少障碍物列表")
        for ob in objects:
            typ = as_enum(ObstacleType, field(ob, "type"), ObstacleType.UNKNOWN)
            oid = field(ob, "id")
            px, py = number(field(ob, "pos_x"), None), number(field(ob, "pos_y"), None)
            if None in (px, py):
                if typ in NON_BLOCKING_TYPES:
                    continue
                raise ValueError("障碍物位置无效")
            if (
                oid is not None
                and oid == ego.id
                and typ in VEHICLE_TYPES
                and math.hypot(px - float(pose.pos_x), py - float(pose.pos_y)) < 0.5
            ):
                continue
            obs.append(
                SimpleNamespace(
                    type=typ,
                    id=oid,
                    pos_x=px,
                    pos_y=py,
                    vel_x=number(field(ob, "vel_x")),
                    vel_y=number(field(ob, "vel_y")),
                    length=number(field(ob, "length")),
                    width=number(field(ob, "width")),
                    ori_z=number(field(ob, "ori_z")),
                    extra_info=field(ob, "extra_info"),
                )
            )
        lights = []
        for group in field(raw, "traffic_light_groups", "traffic_light_state_lists", default=[]):
            for light in field(group, "traffic_lights", "traffic_light_state", default=[]):
                pos = field(light, "position")
                if pos is None or not all(math.isfinite(v) for v in xy(pos)):
                    continue
                lights.append(light)
        return SimpleNamespace(
            main_vehicle=ego,
            pose_gnss=pose,
            scene_status=state,
            trajectory=field(raw, "trajectory", default=[]),
            obstacles=obs,
            lights=lights,
        )


    def classify_scene(name: str) -> SceneKind:
        name = compact_name(name)
        for keywords, kind in _SCENE_RULES:
            for keyword in keywords:
                if keyword in name:
                    return kind
        return SceneKind.DRIVE


    # ============================ 几何工具 ============================
    def clamp(value: float, lower: float, upper: float) -> float:
        return lower if value < lower else min(value, upper)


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
        for point in points or ():
            try:
                x, y = xy(point)
            except (ValueError, TypeError, IndexError, KeyError, OverflowError):
                continue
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
            for (x0, y0), (x1, y1) in itertools.pairwise(pts):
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
            if n == 0:
                return 0.0, math.inf, 0
            if n < 2:
                return 0.0, math.hypot(x - self.points[0][0], y - self.points[0][1]), 0
            if hint is None or not 0 <= hint < n - 1:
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
                    best_d = 0.0 if seg_len < 1e-9 else (vx * (y - ay) - vy * (x - ax)) / seg_len
            if hint is not None and math.sqrt(best_d2) > 8.0:
                return self.project(x, y, hint=None)
            return best_s, best_d, best_i

        def close_to(self, x, y, s, radius):
            return math.dist((x, y), self.point_at(s)) <= radius

        def nearby(self, x, y, origin, back=12.0, ahead=60.0):
            """限定在当前路线弧长窗口，避免环形路线和相邻平行路段跳段。"""
            lo = max(0, bisect_left(self.s, origin - back) - 1)
            hi = min(len(self.seg_len), bisect_right(self.s, origin + ahead))
            best = math.inf
            result = (0.0, math.inf)
            for i in range(lo, hi):
                ax, ay = self.points[i]
                bx, by = self.points[i + 1]
                length = self.seg_len[i]
                if length < 1e-6:
                    continue
                ux, uy = (bx - ax) / length, (by - ay) / length
                along = (x - ax) * ux + (y - ay) * uy
                d = (y - ay) * ux - (x - ax) * uy
                t = clamp(along, 0.0, length)
                err = (along - t) ** 2 + d * d
                if err < best:
                    best = err
                    # 局部轨迹两端沿切向延伸，避免把远处的车/灯投到轨迹端点。
                    if (i == 0 and along < 0) or (i + 1 == len(self.seg_len) and along > length):
                        t = along
                    result = (self.s[i] + t - origin, d)
            return result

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
            return abs(wrap_angle(self.smooth_heading(hi) - self.smooth_heading(lo))) / arc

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
                d += 1.5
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
            for s, point in zip(self.s, self.points, strict=False):
                if s < start - 1e-6 or s > end + 1e-6:
                    samples.append((s, point))
            count = max(1, math.ceil((end - start) / 0.75))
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


    def find_leads(msg, path, ego_s, cfg, lateral=None, include_pedestrians=False):
        """弯道按参考线选车，纵向车速按切线投影。间距始终使用真实中心距。"""
        lateral = cfg.FOLLOW_LATERAL if lateral is None else lateral
        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        yaw = ego_yaw(msg)
        out = []
        for ob in msg.obstacles:
            if not is_vehicle(ob) and not (include_pedestrians and is_pedestrian(ob)):
                continue
            dx, dy = ob.pos_x - x, ob.pos_y - y
            gap = math.hypot(dx, dy)
            if gap > cfg.FOLLOW_HORIZON + 3:
                continue
            fx, fy = math.cos(yaw), math.sin(yaw)
            ahead, side = dx * fx + dy * fy, dy * fx - dx * fy
            ds, d = path.nearby(ob.pos_x, ob.pos_y, ego_s)
            if abs(d) > lateral and is_vehicle(ob) and abs(side) > lateral:
                continue
            heading = path.smooth_heading(ego_s + ds)
            if ds <= 0.1 or ds > cfg.FOLLOW_HORIZON or abs(d) > lateral:
                if not (0.1 < ahead < 10 and abs(side) < 1.85):
                    continue
                ds, d, heading = ahead, side, yaw
            along = ob.vel_x * math.cos(heading) + ob.vel_y * math.sin(heading)
            out.append(Lead(ob, ego_s + ds, d, ds, gap, max(0.0, along)))
        return sorted(out, key=lambda lead: lead.ds)


    def predict_conflict(msg, path, ego_s, speed, cfg, crossing):
        """沿弯曲参考线预测行人、骑手和横穿车的占用时间，忽略已离开的目标。"""
        nearest = math.inf
        width = msg.main_vehicle.width / 2
        x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
        for ob in msg.obstacles:
            vulnerable = is_pedestrian(ob)
            if not vulnerable and not (crossing and is_vehicle(ob)):
                continue
            velocity = math.hypot(ob.vel_x, ob.vel_y)
            if (
                math.hypot(ob.pos_x - x, ob.pos_y - y)
                > cfg.PEDESTRIAN_HORIZON + velocity * cfg.PREDICT_SECONDS
            ):
                continue
            ds, d = path.nearby(ob.pos_x, ob.pos_y, ego_s)
            theta = path.smooth_heading(ego_s + ds)
            tangential = ob.vel_x * math.cos(theta) + ob.vel_y * math.sin(theta)
            lateral = ob.vel_y * math.cos(theta) - ob.vel_x * math.sin(theta)
            if not vulnerable and abs(lateral) < 0.7 and tangential >= -0.5:
                continue
            radius = width + (
                0.85
                if vulnerable
                else max(1.05, 0.5 * (ob.length or 4.5) * abs(lateral) / max(velocity, 0.1))
            )
            if abs(d) > radius + velocity * cfg.PREDICT_SECONDS:
                continue
            for k in range(int(cfg.PREDICT_SECONDS / 0.25) + 1):
                t = k * 0.25
                at, side = path.nearby(ob.pos_x + ob.vel_x * t, ob.pos_y + ob.vel_y * t, ego_s)
                if not (-0.2 <= at <= cfg.PEDESTRIAN_HORIZON and abs(side) <= radius):
                    continue
                # 能在目标进入前驶离，或目标早已离开冲突点时，无须停车。
                earliest = (math.sqrt(speed**2 + 2 * cfg.ACCEL * max(0.0, at - 4)) - speed) / cfg.ACCEL
                if t + 1.0 < earliest and velocity > 0.3:
                    continue
                if speed > 2 and t > (at + 4.0) / speed + 1.0:
                    continue
                nearest = min(nearest, at)
                break
        return nearest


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


    def _state_for_movement(light, movement):
        key = {LEFT_TURN: "left", RIGHT_TURN: "right"}.get(movement, "straight")
        alias = key if key == "straight" else "turn_" + key
        state = field(light, key + "_state", alias + "_state")
        # 转向灯缺失时只使用同一方向可确认的信号。未知状态不按绿灯处理。
        remaining = number(field(light, key + "_remaining_time", alias + "_remainder"))
        return as_enum(TrafficLightState, state, TrafficLightState.RED), remaining


    def markings(static):
        for road in static.roads:
            if road.stop_line:
                yield road.id, road.stop_line, False
            for lane in road.lanes:
                for edge in (lane.left_border, lane.right_border):
                    if (
                        edge
                        and edge.type in (LineType.STOP_LINE, LineType.ZEBRA_CROSSING)
                        and edge.path_points
                    ):
                        yield road.id, edge.path_points, edge.type == LineType.ZEBRA_CROSSING


    def line_candidates(static, path, origin, horizon):
        """取实际横穿本路线的标线交点，用斑马线作为缺失停止线的后备。"""
        result = []
        ex, ey = path.point_at(origin)
        for rid, pts, zebra in markings(static):
            ax, ay = pts[0]
            bx, by = pts[-1]
            if math.hypot(ax - ex, ay - ey) > horizon + math.dist(pts[0], pts[-1]) + 10:
                continue
            da, la = path.nearby(ax, ay, origin, ahead=horizon)
            db, lb = path.nearby(bx, by, origin, ahead=horizon)
            if len(pts) > 1:
                if abs(la - lb) < abs(da - db) * 0.9 or min(la, lb) > 0.75 or max(la, lb) < -0.75:
                    continue
            elif abs(la) > 3.5:
                continue
            weight = clamp(la / (la - lb), 0, 1) if abs(la - lb) > 1e-4 else 0.5
            ds = da + (db - da) * weight
            if -1 <= ds <= horizon:
                result.append((ds, rid, zebra))
        return result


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
            t = 0.0 if length2 < 1e-9 else max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / length2))
            d = math.hypot(x - (ax + t * vx), y - (ay + t * vy))
            if d < best_d:
                best_d = d
                best_id = road.id
        return best_id


    def find_signal(msg, static, path, ego_s, cfg, movement, passed=()):
        if not msg.lights:
            return None
        road_id = _nearest_road_id(static, *path.point_at(ego_s))
        lines = line_candidates(static, path, ego_s, cfg.SIGNAL_LIGHT_HORIZON)
        best = None
        best_cost = math.inf
        for light in msg.lights:
            rid = str(field(light, "road_id", default=""))
            if (str(field(light, "id", default="")), rid) in passed:
                continue
            lx, ly = xy(light.position)
            ds, d = path.nearby(lx, ly, ego_s, ahead=cfg.SIGNAL_LIGHT_HORIZON)
            if ds < -1 or ds > cfg.SIGNAL_LIGHT_HORIZON:
                continue
            if abs(d) > cfg.SIGNAL_LATERAL and (not rid or rid != road_id):
                continue
            options = [(s, r, z) for s, r, z in lines if -5 <= ds - s <= 55]
            if not options and road_id and rid and rid != road_id:
                continue
            if options:
                # 当前入口的停止线优于远侧出口及斑马线。
                dist, _, _ = min(
                    options, key=lambda p: p[0] + (8 if p[2] else 0) + (0 if p[1] == road_id else 3)
                )
            else:
                dist = ds - 6.0
            state, remaining = _state_for_movement(light, movement)
            cost = dist + abs(d) * 0.4 + (35 if road_id and road_id != rid else 0)
            if cost < best_cost:
                best_cost = cost
                best = SignalDecision(
                    str(field(light, "id", default="")),
                    rid,
                    state,
                    remaining,
                    movement,
                    ego_s + ds,
                    ego_s + dist,
                    dist,
                )
        return best


    @dataclass
    class SignalMemory:
        key: tuple
        gap: float
        x: float
        y: float
        yaw: float
        movement: str
        blocked: bool = False


    def downstream_blocked(msg, path, s_from, cfg):
        for ob in msg.obstacles:
            if ob.type in NON_BLOCKING_TYPES or math.hypot(ob.vel_x, ob.vel_y) > 1.0:
                continue
            # 路线末端延拓时 origin 仍用有效路径内的点。
            base = clamp(s_from, 0, path.length)
            ds, d = path.nearby(ob.pos_x, ob.pos_y, base)
            ds += base - s_from
            if 0 <= ds <= cfg.DOWNSTREAM_BLOCK_DIST and abs(d) <= 2.15:
                return True
        return False


    _LIMIT_PATTERN = re.compile(r"(?:speed\s*limit|限速)\s*[|:=：]?\s*(\d+(?:\.\d+)?)", re.IGNORECASE)


    def read_sign(info):
        text = str(info or "").strip()
        match = _LIMIT_PATTERN.search(text) or re.fullmatch(
            r"(\d+(?:\.\d+)?)\s*(?:km/h)?", text, re.IGNORECASE
        )
        value = number(match.group(1)) if match else 0.0
        return value / 3.6 if 0 < value <= 150 else None


    def stopping_speed(distance, decel, delay):
        """满足 v·delay + v²/(2a) ≤ distance 的速度上界。"""
        k = max(0.0, decel * delay)
        return math.sqrt(k * k + 2 * decel * max(distance, 0.0)) - k


    def lane_index(static):
        index = []
        for road in static.roads:
            for lane in road.lanes:
                path = Path(lane.path_points)
                if not path.is_empty:
                    index.append((lane, path))
        return index


    def box_clearance(msg, ob, yaw, half_length, half_width):
        """将车身沿行驶方向平移，用分离轴法求首次接触距离。"""
        u = (math.cos(yaw), math.sin(yaw))
        v = (-u[1], u[0])
        angle = -math.radians(ob.ori_z)
        f = (math.cos(angle), math.sin(angle))
        n = (-f[1], f[0])
        delta = (ob.pos_x - float(msg.pose_gnss.pos_x), ob.pos_y - float(msg.pose_gnss.pos_y))

        def dot(a, b):
            return a[0] * b[0] + a[1] * b[1]

        start, end = 0.0, math.inf
        for axis in (u, v, f, n):
            shift = dot(axis, u)
            reach = 0.5 * msg.main_vehicle.length * abs(shift) + 0.5 * msg.main_vehicle.width * abs(
                dot(axis, v)
            )
            reach += half_length * abs(dot(axis, f)) + half_width * abs(dot(axis, n)) + 0.035
            center = dot(axis, delta)
            if abs(shift) < 1e-6:
                if abs(center) > reach:
                    return math.inf
                continue
            a, b = (center - reach) / shift, (center + reach) / shift
            start, end = max(start, min(a, b)), min(end, max(a, b))
            if end < start:
                return math.inf
        return start


    class BaseLongitudinal:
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
            self.reset()

        def reset(self):
            self.last_throttle = 0.0
            self.last_brake = 0.0
            self.integral = 0.0
            self.brake_gain = 8.0
            self._v_filter = None
            self._last_speed = None
            self._last_time = None
            self._last_target = None
            self._target_slope = 0.0
            self._accel = 0.0
            self.max_abs_accel = 0.0

            self.sample_accel = None
            self.sample_dt = None
            self.filtered_accel = 0.0
            self.drive_mode = "base"
            self._reset_straight()

        def _reset_straight(self):
            self._pedal_model = "base"
            self._still_time = 0.0
            self._assist = False

        def _straight_command(self, v, target, dt):
            raise NotImplementedError("此题未启用直行专用踏板控制")

        def command(
            self, speed: float, target: float, now: float, *, straight=False
        ) -> tuple[float, float]:
            cfg = self.cfg
            v = abs(speed)
            target = clamp(target, 0.0, cfg.MAX_SPEED)

            # 速度低通，抑制传感器/仿真步长带来的抖动
            elapsed = now - self._last_time if self._last_time is not None else 1 / 30
            dt = clamp(elapsed, 1 / 120, 0.2)
            self.sample_accel = None
            self.sample_dt = None
            self.drive_mode = "base"
            if self._v_filter is None or elapsed > 0.4:
                self.filtered_accel = 0.0
                self._reset_straight()
                if straight:
                    self.last_throttle = self.last_brake = 0.0
                self._v_filter = v
                self._target_slope = self.integral = self._accel = 0.0
                self._last_target = None
            elif elapsed > 0:
                self._v_filter += (1 - math.exp(-dt / 0.065)) * (v - self._v_filter)
                # 诊断保留原始差分，不截断峰值。限幅仅用于控制反馈。
                self.sample_dt = elapsed
                self.sample_accel = (v - self._last_speed) / elapsed
                self._accel = clamp(self.sample_accel, -12.0, 12.0)
                self.max_abs_accel = max(self.max_abs_accel, abs(self.sample_accel))
                self.filtered_accel += (1.0 - math.exp(-elapsed / 0.13)) * (
                    self._accel - self.filtered_accel
                )

            if straight and target > 0:
                target = min(cfg.STRAIGHT_SPEED, target)
                self._last_target = target
                self._target_slope = self.integral = 0.0
                throttle, brake = self._straight_command(v, target, clamp(elapsed, 0.0, 0.10))
                if v >= min(cfg.RULE_LIMIT, cfg.MAX_SPEED):
                    throttle = 0.0
                    brake = max(brake, min(cfg.MAX_BRAKE, 0.1 + 0.15 * max(0.0, v - target)))
                self.last_throttle, self.last_brake = throttle, brake
                self._last_speed, self._last_time = v, now
                return throttle, brake
            self._reset_straight()

            if self._last_target is None:
                raw_slope = 0.0
            else:
                raw_slope = (target - self._last_target) / dt
            self._target_slope += (1 - math.exp(-dt / 0.06)) * (
                clamp(raw_slope, -6.0, 6.0) - self._target_slope
            )
            self._last_target = target

            err = target - self._v_filter
            saturated = (self.last_throttle > 0.98 and err > 0.0) or (
                self.last_brake >= cfg.MAX_BRAKE - 0.01 and err < 0.0
            )
            if target < 0.1 or err * self.integral < 0:
                self.integral *= math.exp(-dt / 0.15)
            elif not saturated:
                self.integral = clamp(self.integral + err * dt, -3.0, 3.0)

            # 期望加速度（m/s²）
            # 目标斜率前馈只取负值（减速规划）。加速时如果也前馈，
            # 会在解除限速后与速度误差叠加，导致 14→17m/s 的冲速。
            a_des = min(self._target_slope, 0.0) + 0.90 * err + 0.20 * self.integral
            feedforward = clamp(0.06 + 0.011 * target, 0.05, 0.22) * min(1.0, target / 1.4)

            if target < 0.12:
                # 近零速切至制动，避免起停振荡。
                throttle = 0.0
                if v < 1.0:
                    brake = cfg.MAX_BRAKE
                else:
                    brake = clamp(0.28 + 0.15 * min(v, 2.0), 0.28, cfg.MAX_BRAKE)
            elif a_des >= 0.0:
                # 低速起步限油门：速度起来后逐步放宽，避免起步加速度冲过 5
                cap = cfg.MAX_THROTTLE_START + (cfg.MAX_THROTTLE - cfg.MAX_THROTTLE_START) * clamp(
                    v / 13.0, 0.0, 1.0
                )
                throttle, brake = clamp(feedforward + a_des / 4.0, 0.0, cap), 0.0
            else:
                throttle = 0.0
                brake = clamp(-a_des / max(self.brake_gain, 2.0), 0.0, cfg.MAX_BRAKE)

            # 用实测减速度在线估计“满刹车能减多少”，适配不同车辆/路面
            if self.last_brake > 0.2 and v > 1.0 and self._accel < -0.5:
                observed = clamp(-self._accel / self.last_brake, 2.0, 12.0)
                self.brake_gain += 0.08 * (observed - self.brake_gain)

            # 加速度反馈：过猛时抑制，保持连续
            if throttle > 0.0 and self._accel > cfg.MAX_ACCEL_FEEDBACK:
                throttle = max(0.02, throttle - (self._accel - cfg.MAX_ACCEL_FEEDBACK) * 0.30)
            if brake > 0.0 and self._accel < -cfg.MAX_DECEL_FEEDBACK:
                brake = max(0.02, brake - (-self._accel - cfg.MAX_DECEL_FEEDBACK) * 0.30)
            # 硬限幅：实测加速度接近 ±5 时强压，紧急制动另行处理
            if self._accel > 4.8:
                throttle = min(throttle, 0.05)
            if self._accel < -4.8:
                brake = min(brake, 0.10)

            # 以仿真时间限制输出增幅。制动优先，切换方向时清空对侧踏板。
            if brake > 0 or target <= 0.0:
                throttle = 0.0
                # 预留滑行阻力，抑制高速度时的首刹尖峰。紧急保护由上层独立裁决。
                comfort = clamp(
                    (cfg.MAX_DECEL_FEEDBACK - 0.22 * v) / max(11.0, self.brake_gain),
                    0.14,
                    cfg.MAX_BRAKE,
                )
                brake = min(brake, comfort, self.last_brake + 2.4 * dt)
            else:
                brake = 0.0
                throttle = min(throttle, cfg.MAX_THROTTLE, self.last_throttle + 1.3 * dt)
                if v < 1.5:
                    throttle = min(throttle, cfg.MAX_THROTTLE_START + 0.045 * v)
                if v > target + 0.08:
                    throttle = 0.0
            if v >= min(cfg.RULE_LIMIT, cfg.MAX_SPEED):
                throttle = 0.0
                brake = max(brake, min(cfg.MAX_BRAKE, 0.1 + 0.15 * max(0.0, v - target)))

            self.last_throttle = throttle
            self.last_brake = brake
            self._last_speed = v
            self._last_time = now
            return throttle, brake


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
            dt: float = 1.0 / 30,
        ) -> float:
            if path.is_empty:
                self.last_steering *= 0.8
                return self.last_steering
            x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
            yaw = ego_yaw(msg)
            ld = self.lookahead(speed, forward, tight)
            bend = path.max_curvature_ahead(ego_s, max(6.0, ld * 1.6), step=1.5)
            if not tight and bend > 0.015:
                ld = max(self.cfg.LOOKAHEAD_MIN, ld / (1.0 + min(0.55, 2.4 * bend)))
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
                    steering += -weight * 1.8 * math.degrees(herr) / 45.0 * self.cfg.STEERING_GAIN
            # 倒车时转向几何反向：同样想让车尾向左偏，方向盘要往右打。
            # 旧版正/倒车用同一个符号，倒车会越修正越偏，最后原地打转。
            if not forward:
                steering = -steering
                if tight:
                    steering = clamp(steering, -0.85, 0.85)
            steering = clamp(steering, -1.0, 1.0)
            # 低速时限转向：末端/低速满舵会让车辆左右甩动、横向加速度超限；
            # 泊车（tight）需要满舵，不在此列
            if not tight and abs(speed) < 3.0 and bend < 0.06 and abs(err) < 0.16:
                steer_limit = 0.18 + 0.12 * (abs(speed) / 3.0)
                steering = clamp(steering, -steer_limit, steer_limit)
            delta = clamp(
                steering - self.last_steering,
                -self.cfg.STEERING_RATE * 30 * dt,
                self.cfg.STEERING_RATE * 30 * dt,
            )
            steering = clamp(self.last_steering + delta, -1.0, 1.0)
            self.last_steering = steering
            return steering


    class SceneBase:
        """每次进入题目时创建独立实例。未匹配的扩展题沿用原关键词分派。"""

        NUMBER = 0
        TITLE = "扩展场景"
        KIND = None
        SETTINGS = {}
        PEDALS = BaseLongitudinal
        STRAIGHT = False
        CROSSING = None
        CHANGE_LANE = None
        PRECISION_FOLLOW = None
        SIGNAL_DIRECTION = None
        CHECK_EXIT = None
        SPEED_SIGN = None
        LOG_ALL = False

        def _pedals(self, msg, speed, target, now, forward, waiting):
            return self.longitudinal.command(speed, target, now)

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            return self.pursuit.command(
                msg,
                path,
                ego_s,
                speed,
                forward=forward,
                cross_track=ego_d,
                dt=self._frame_dt,
                tight=parking,
                cross_gain=(0.8 if (parking and self.reverse) else 0.30 if parking else 0.10),
            )

        def __init__(
            self,
            static: SceneStaticData,
            cfg: Config | None = None,
            retry_cb: Callable[[], None] | None = None,
        ):
            self.static = normal_static(static)
            self.cfg = cfg or CONFIG
            self.retry_cb = retry_cb
            self.continuous = len(getattr(static, "sub_scenes", []) or []) > 1

            self.longitudinal = self.PEDALS(self.cfg)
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
            self._park_script: list[float] | None = None
            self._park_still_since: float | None = None
            self._park_steer: float | None = None
            self._park_reverse_speed: float | None = None
            self._path_source = ""
            self._route_hint: int | None = None

            self._initialized = False
            self.fault_count = 0
            self.last_fault = ""
            self.scene_name = ""
            self.kind = SceneKind.DRIVE
            self.hold_start: float | None = None
            self.reverse = False
            self._park_switch_brake = False
            self._last_signal: SignalDecision | None = None
            self._speed_cap: float | None = None

            self._stuck_since: float | None = None
            self._last_retry = -math.inf
            self._last_used_time = 0.0

            # 跟车量测低通，避免前车速度/间距噪声导致目标速度抖动
            self._gap_f: float | None = None
            self._lead_speed_f: float | None = None
            # 基础速度低通（曲率/限速变化时平滑加减速）
            self._base_target: float | None = None
            self._base_time: float | None = None

            self._hint: int | None = None
            self._last_log = 0.0
            self._last_target = 0.0
            self._goal_dist: float | None = None
            self._measure_s: float | None = None
            self._prev_position = None
            self._signal_memory = None
            self._last_raw_path = None
            self._lane_index = lane_index(self.static)
            self._hold_point: tuple[float, float] | None = None
            self._dbg: dict[str, float] = {}
            self._frame_log = None
            if self.cfg.RECORD_FRAMES:
                try:
                    os.makedirs("logs", exist_ok=True)
                    stamp = time.strftime("%Y%m%d_%H%M%S") + f"_{time.time_ns() % 1_000_000_000:09d}"
                    self._frame_log = open(  # noqa: SIM115 - closed in controller.close()
                        os.path.join("logs", f"frames_{stamp}.jsonl"),
                        "w",
                        encoding="utf-8",
                    )
                except OSError as exc:
                    self._frame_log = None
                    print(f"[日志] 文件创建失败 {exc}")

        # ---------------- 每帧入口 ----------------
        def step(self, msg: SimCarMsg) -> VehicleControl:
            """单帧错误触发制动并留下诊断。后续帧可继续，不依赖重开关卡。"""
            try:
                msg = normal_frame(msg)
                vc = self._step_valid(msg)
                if not all(math.isfinite(v) for v in (vc.throttle, vc.brake, vc.steering)):
                    raise ValueError("控制输出含无效值")
                vc.brake = clamp(vc.brake, 0.0, 1.0)
                vc.throttle = 0.0 if vc.brake > 0 else clamp(vc.throttle, 0.0, 1.0)
                vc.steering = clamp(vc.steering, -1.0, 1.0)
                self.last_fault = ""
                return vc
            except (ValueError, TypeError, AttributeError, ArithmeticError, LookupError) as exc:
                self.fault_count += 1
                fault = f"{type(exc).__name__} {exc}"
                if fault != self.last_fault:
                    print(f"[无效帧] {fault}，本帧制动")
                self.last_fault = fault
                self.longitudinal.reset()
                self.pursuit.reset()
                return self._brake()

        def _plan_parking(self, msg, goal_point):
            if "垂直" in self.scene_name:
                self._park_path = self._parking_path(msg, goal_point)
            elif "平行" in self.scene_name:
                self._park_path = self._parallel_path(msg, goal_point)
            elif "异形" in self.scene_name:
                self._park_path = self._angled_park_path(msg, goal_point)
                if self._park_path is None:
                    self._park_path = self._parallel_path(msg, goal_point)
            elif "斜坡" in self.scene_name:
                # 斜坡车位靠近车道边界，以较低倒车速度减小转向迟滞。
                self._park_reverse_speed = self.cfg.PARK_SLOPE_REVERSE_SPEED
                self._park_path = self._parallel_path(
                    msg,
                    goal_point,
                    max_dist=45.0,
                    clearance=-0.5,
                    target_bias=0.0,
                )
                if self._park_path is None:
                    self._park_path = self._slope_park_path(msg, goal_point)

        def _step_valid(self, msg):
            self._refresh_scene(msg)
            x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
            speed = msg.main_vehicle.speed
            sim_now = float(msg.scene_status.used_time)
            now = sim_now
            self._urgent = False
            self._prev_position = (x, y)
            if self.static.vla_extension is not None:
                return self._brake()

            path = self._select_path(msg)
            if path.is_empty:
                self.longitudinal.reset()
                self.pursuit.reset()
                if self.hold_start is not None and speed < 0.05:
                    return VehicleControl(gear=GearMode.PARKING, brake=1.0)
                return self._brake()
            hint = self._hint if path is self._last_path else None
            ego_s, ego_d, self._hint = path.project(x, y, hint=hint)
            self._last_path = path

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
                    self._plan_parking(msg, goal_point)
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

            if self.kind == SceneKind.DRIVE:
                path, ego_s, ego_d = self._drive_path(msg, path, ego_s, x, y, goal_point)
                self._last_path = path

            # 信号灯/停止线/绿灯堵塞用静态全局路线，避免 19m 局部轨迹
            # 把远处的停止线截断成固定距离（红灯不减速、绿灯误判堵塞）。
            measure_path = path
            measure_s = ego_s
            if self._static_path is not None and not self._static_path.is_empty:
                rs, _, ridx = self._static_path.project(x, y, hint=self._route_hint)
                if self._static_path.close_to(x, y, rs, 8.0):
                    self._route_hint = ridx
                    measure_path = self._static_path
                    measure_s = rs
            self._measure_s = measure_s
            self._measure_path = measure_path

            target = self._base_speed(msg, path, ego_s, sim_now)
            hold = False
            legitimate_wait = False
            self._dbg = {"base": target}

            target, stop_info = self._goal_constraint(msg, ego_s, speed, goal_dist, target, sim_now)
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
                target, yield_wait = self._conflict_constraint(
                    msg, measure_path, measure_s, speed, target
                )
                self._dbg["yield"] = target
                legitimate_wait |= yield_wait

            if not hold and self.kind == SceneKind.OVERTAKE:
                path, ego_s, ego_d, overtaking = self._overtake_path(msg, path, ego_s, x, y, sim_now)
                self._last_path = path
                if overtaking:
                    target = min(
                        target,
                        self._overtake_speed_cap,
                        path.speed_limit_ahead(ego_s, 22.0, self.cfg.LATERAL_ACCEL, 2.5, target),
                    )

            if not hold and (self.kind != SceneKind.PARK or self._park_path is None):
                target, follow_wait = self._follow_constraint(
                    msg,
                    path,
                    ego_s,
                    speed,
                    target,
                    goal_remaining,
                    ignore_static=(self.kind == SceneKind.PARK),
                )
                self._dbg["follow"] = target
                legitimate_wait = legitimate_wait or follow_wait
            else:
                follow_wait = False

            forward = not self.reverse
            if self.kind == SceneKind.PARK and not hold:
                old_reverse = self.reverse
                forward = self._parking_direction(msg, path, ego_s, speed)
                if self.reverse != old_reverse:
                    self.pursuit.reset()
                    self.longitudinal.reset()
                    target = 0.0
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
            if not hold:
                target, guard_wait = self._guard(msg, speed, target, forward)
                legitimate_wait |= guard_wait
                self._dbg["safety"] = target
            if self.kind == SceneKind.PARK and speed < 0.04 and target > 0.25 and not legitimate_wait:
                if self._park_still_since is None:
                    self._park_still_since = sim_now
                elif sim_now - self._park_still_since > 4.0:
                    self._stalled = True
            else:
                self._park_still_since = None
            if self._stalled:
                # 保持制动一段时间后以受限油门重试，阻塞时保护逻辑始终优先。
                if self._resume_at is None:
                    self._resume_at = sim_now + 1.5
                if sim_now < self._resume_at:
                    target = 0.0
                else:
                    self._stalled = False
                    self._resume_at = self._park_still_since = None
            # 全局路径耗尽后不再加速。
            if (
                self._path_source == "route"
                and self.kind == SceneKind.DRIVE
                and path is self._static_path
                and ego_s >= path.length - 0.05
            ):
                target = 0.0
            if self._path_source == "recent":
                target = min(target, speed, 2.0)
            if self._urgent:
                target = 0.0

            self._last_target = target

            if hold:
                vc = VehicleControl(
                    gear=GearMode.PARKING
                    if speed < 0.05
                    else (GearMode.DRIVE if forward else GearMode.REVERSE),
                    brake=1.0 if speed < 0.05 else self.cfg.MAX_BRAKE,
                )
                self.longitudinal.reset()
            else:
                vc = VehicleControl()
                vc.gear = GearMode.DRIVE if forward else GearMode.REVERSE
                vc.throttle, vc.brake = self._pedals(
                    msg, speed, target, sim_now, forward, legitimate_wait or follow_wait
                )
                if self._urgent:
                    vc.throttle = 0.0
                    vc.brake = 1.0
                elif target == 0 and speed < 0.08:
                    vc.throttle = 0.0
                    vc.brake = max(vc.brake, self.cfg.MAX_BRAKE)
                self.longitudinal.last_throttle = vc.throttle
                self.longitudinal.last_brake = vc.brake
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
                if self._park_switch_brake and self._park_angled and self._park_steer is not None:
                    # 挂倒挡前预打方向：实车转向执行有滞后，提前把方向盘
                    # 打向倒车圆弧方向，换挡后第一米就能按规划曲率转。
                    vc.steering = clamp(self._park_steer, -1.0, 1.0)
                elif straight_to_start:
                    # 接近倒车起点时路径前方就是反向圆弧，纯追踪会提前把车
                    # 带偏（日志里倒车起始航向偏了 6°）。这一段保持直行。
                    vc.steering = 0.0
                elif parking and not forward and self._park_steer is not None:
                    # 平行泊车倒车：按实时航向和剩余距离回正
                    vc.steering = clamp(self._park_steer, -1.0, 1.0)
                else:
                    vc.steering = self._steer(msg, path, ego_s, speed, forward, ego_d, parking)
                vc.left_blinker_on, vc.right_blinker_on = self._blinkers(path, ego_s, forward)

            self._update_retry(now, speed, hold or legitimate_wait or follow_wait)
            if self.cfg.LOG_INTERVAL > 0:
                self._log(msg, path, ego_s, ego_d, speed, target, hold, vc)
            return vc

        # ---------------- 场景/路径 ----------------
        def _refresh_scene(self, msg: SimCarMsg):
            name = compact_name(msg.scene_status.sub_scene_name)
            if not name and self._initialized and self.scene_name:
                # 防止单帧空名称清空等灯、驻车和限速状态。
                name = self.scene_name
            if not name and len(self.static.sub_scenes) == 1:
                name = compact_name(field(self.static.sub_scenes[0], "name", "sub_scene_name"))
            used = float(msg.scene_status.used_time)
            moved = self._prev_position is not None and math.dist(
                self._prev_position, (float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y))
            ) > max(12.0, 22.0 * max(0.0, used - self._last_used_time))
            if (
                not self._initialized
                or name != self.scene_name
                or used + 0.25 < self._last_used_time
                or moved
            ):
                if self.scene_name:
                    print(f"[场景切换] {self.scene_name} -> {name}")
                self.scene_name = name
                self.kind = self.KIND or classify_scene(name)
                self._straight_scene = self.STRAIGHT
                self._min_accel = self._max_accel = None
                self._above = self._below = 0
                self._log_sim = -math.inf
                self._last_log = -math.inf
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
                self._overtake_active = False
                self._overtake_last = 0.0
                self._overtake_waiting = False
                self._overtake_ramp_use = 12.0
                self._overtake_speed_cap = 8.0
                self._base_target = None
                self._base_time = None
                self._goal_dist = None
                self._measure_s = None
                self._initialized = True
                self._last_raw_path = self._last_path = None
                self._last_used_time = used
                self._last_target = 0.0
                self._signal_memory = self._last_signal = None
                self._passed_lights = set()
                self._blocked_until = self._yield_until = -1.0
                self._lead_id = self._lead_last = None
                self._follow_hold = None
                self._speed_signs = {}
                self._active_limit = None
                self._drive_plan = None
                self._stalled = False
                self._reverse_wait = None
                self._resume_at = None
                self._overtake_return = None
                self._hold_point = None
                self.longitudinal.reset()
                self.pursuit.reset()
                print(
                    f"[新场景] {name} | 类别={self.kind.value} | "
                    f"限时={number(field(msg.scene_status, 'time_limit')):.0f}s"
                )
            self._frame_dt = (
                clamp(used - self._last_used_time, 1 / 120.0, 0.15)
                if used > self._last_used_time
                else 1 / 30.0
            )
            self._last_used_time = used

        def _select_path(self, msg: SimCarMsg) -> Path:
            x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
            stamp = float(msg.scene_status.used_time)
            if self._park_path is not None and not self._park_path.is_empty:
                self._path_source = "parking"
                return self._park_path
            if len(msg.trajectory) >= 2:
                candidate = Path(msg.trajectory)
                if not candidate.is_empty:
                    at, _, _ = candidate.project(x, y)
                    head = abs(wrap_angle(candidate.smooth_heading(at) - ego_yaw(msg)))
                    if (
                        candidate.close_to(x, y, at, 6.0)
                        and max(candidate.seg_len) < 80
                        and (self.kind == SceneKind.PARK or head < 2.0)
                        and (
                            at < candidate.length - 0.12
                            or self.kind in (SceneKind.PARK, SceneKind.STOP)
                        )
                    ):
                        self._path_source = "trajectory"
                        self._last_raw_path = (stamp, candidate)
                        return candidate
            route = self._static_path
            if route is not None and not route.is_empty:
                at, _, i = route.project(x, y, hint=self._route_hint)
                if route.close_to(x, y, at, 7.0) and (
                    self.kind == SceneKind.PARK
                    or abs(wrap_angle(route.smooth_heading(at) - ego_yaw(msg))) < 2.0
                ):
                    self._route_hint = i
                    self._path_source = "route"
                    return route
            if self._last_raw_path:
                t, prior = self._last_raw_path
                at, _, _ = prior.project(x, y)
                if (
                    0 <= stamp - t <= self.cfg.FRAME_TTL
                    and prior.close_to(x, y, at, 4.0)
                    and prior.length - at > 0.2
                ):
                    self._path_source = "recent"
                    return prior
            self._path_source = "missing"
            return Path([])

        def _goal(self, msg: SimCarMsg):
            """返回 (自车到终点的有符号直线距离, 终点坐标)；负值表示已越过。

            不能用 msg.trajectory 的弧长：它是每帧从车头重新生成的局部轨迹，
            长度会随车前进而缩短，用它算终点距离会让车误以为一直快到终点，
            反复刹车，产生顿挫且走不完全程。
            """
            end_point = getattr(msg.scene_status, "end_point", None)
            if end_point is None:
                for scene in self.static.sub_scenes:
                    if compact_name(field(scene, "name", "sub_scene_name")) == self.scene_name:
                        end_point = field(scene, "end_point")
                        break
            if end_point is None:
                return None, None
            ex, ey = xy(end_point)
            if not math.isfinite(ex + ey):
                raise ValueError("终点无效")
            x = float(msg.pose_gnss.pos_x)
            y = float(msg.pose_gnss.pos_y)
            dx, dy = ex - x, ey - y
            dist = math.hypot(dx, dy)
            yaw = ego_yaw(msg)
            along = dx * math.cos(yaw) + dy * math.sin(yaw)
            if along < -0.02 and (self.kind == SceneKind.STOP or dist < 0.5):
                dist = -dist
            return dist, (ex, ey)

        def _base_speed(self, msg: SimCarMsg, path: Path, ego_s: float, sim_now: float) -> float:
            cfg = self.cfg
            cruise = cfg.INTERSECTION_SPEED if self.kind == SceneKind.INTERSECTION else cfg.CRUISE_SPEED
            if cfg.STRAIGHT_TRIAL and self._straight_scene:
                cruise = min(cruise, cfg.STRAIGHT_SPEED)
            target = min(cruise, cfg.MAX_SPEED)

            # 保存限速标志的地图坐标。提前按制动距离减速，驶过新牌才切换限速。
            ref, rs = self._measure_path, self._measure_s
            x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
            for ob in msg.obstacles:
                if ob.type != ObstacleType.SPEED_LIMIT_SIGN:
                    continue
                value = read_sign(ob.extra_info)
                if value is None:
                    continue
                ds, side = ref.nearby(ob.pos_x, ob.pos_y, rs, ahead=120)
                if -2.5 <= ds <= 120 and abs(side) <= 8.0:
                    key = (ob.id, round(ob.pos_x), round(ob.pos_y))
                    self._speed_signs[key] = (ob.pos_x, ob.pos_y, value)
            limits = []
            for key, (sx, sy, limit) in list(self._speed_signs.items()):
                ds, side = ref.nearby(sx, sy, rs, ahead=120)
                if ds < -6.0 or math.hypot(x - sx, y - sy) > 140.0:
                    del self._speed_signs[key]
                    continue
                if abs(side) < 9:
                    limits.append((ds, max(0.1, limit - min(0.15 * limit, cfg.SPEED_LIMIT_MARGIN))))
            limits.sort()
            for ds, cap in limits:
                if ds <= 0:
                    self._active_limit = cap
            self._speed_cap = self._active_limit if self._active_limit is not None else cfg.RULE_LIMIT
            if (
                self.SPEED_SIGN if self.NUMBER else "限速" in self.scene_name
            ) and self._active_limit is None:
                self._speed_cap = min(self._speed_cap, cfg.LIMIT_SCENE_STARTUP)
            for ds, cap in limits:
                if ds > 0:
                    # 提前为车头、感知延迟和控制跟踪留出距离。
                    remaining = max(
                        0.0,
                        ds - self._half_length(msg) - msg.main_vehicle.speed * cfg.REACTION_TIME - 1.0,
                    )
                    self._speed_cap = min(
                        self._speed_cap, math.sqrt(cap**2 + 2 * cfg.DECEL * remaining)
                    )
            target = min(target, self._speed_cap)

            curv_path = path
            s_curv = ego_s
            if (
                self._park_path is None
                and self._static_path is not None
                and not self._static_path.is_empty
            ):
                x0 = float(msg.pose_gnss.pos_x)
                y0 = float(msg.pose_gnss.pos_y)
                rs, _, ridx = self._static_path.project(x0, y0, hint=self._route_hint)
                if self._static_path.close_to(x0, y0, rs, 8.0):
                    self._route_hint = ridx
                    curv_path = self._static_path
                    s_curv = rs
            if self._park_path is None and curv_path is not path:
                target = path.speed_limit_ahead(ego_s, 22.0, self.cfg.LATERAL_ACCEL, 2.5, target)
            if curv_path.length > s_curv + 2.0:
                # 带制动距离的弯道限速：直道维持巡航，接近弯口再平滑减速
                target = curv_path.speed_limit_ahead(
                    s_curv + 1.0,
                    45.0,
                    cfg.LATERAL_ACCEL,
                    2.5,
                    target,
                )

            blockers = find_static_blockers(msg, cfg) if self.kind == SceneKind.DRIVE else []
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
            # 降低限速时不受基础速度平滑器的下限约束。
            return max(0.0, min(target, self._speed_cap, cfg.MAX_SPEED, cfg.RULE_LIMIT))

        def _goal_constraint(self, msg, _ego_s, speed, goal_dist, target, sim_now):
            cfg = self.cfg
            if self.kind not in (SceneKind.STOP, SceneKind.PARK):
                return target, None
            if goal_dist is None:
                return 0.0, None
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
                allow = math.sqrt(2.0 * cfg.PARK_OVERSHOOT_DECEL * max(d_start - 0.2, 0.0))
                return min(target, cfg.PARK_OVERSHOOT_SPEED, allow), None

            # 只有在车位附近且车身方向合适时才承认倒车完成。
            if self.hold_start is not None:
                if speed > 0.08 or math.dist(self._hold_point, self._prev_position) > 0.12:
                    self.hold_start = None
                else:
                    return 0.0, "hold"
            if d_goal < 0:
                if abs(d_goal) <= 0.2 and speed < 0.055:
                    self.hold_start = sim_now
                    self._hold_point = self._prev_position
                    return 0.0, "hold"
                return 0.0, None
            if self.kind == SceneKind.PARK:
                aligned = self._park_final_yaw is None or abs(
                    wrap_angle(ego_yaw(msg) - self._park_final_yaw)
                ) < math.radians(7)
                parked = (
                    d_goal <= (cfg.PARK_PARALLEL_ARRIVE if self._park_overshoot else 0.2) and aligned
                )
                if self.reverse and self._park_overshoot and self._park_final_yaw is not None:
                    along, side = self._slot_error()
                    # 超过车位中心必须停止，即使最终姿态不合格也不能持续后退。
                    if along <= 0.08:
                        if abs(side) > cfg.PARK_PARALLEL_ARRIVE or along < -0.4 or not aligned:
                            return 0.0, None
                        parked = True
                    else:
                        parked = False
                        if along < 2.0:
                            target = min(target, max(0.18, 0.8 * along))
                target = min(
                    target,
                    max(cfg.PARK_SPEED, stopping_speed(d_goal - 0.3, cfg.PARK_APPROACH_DECEL, 0.35)),
                )
                if d_goal < 3:
                    target = min(target, max(0.2, 0.72 * (d_goal - 0.06)))
            else:
                parked = d_goal <= cfg.STOP_TOLERANCE
                target = min(target, stopping_speed(d_goal - 0.05, cfg.GOAL_DECEL, 0.32))
                if d_goal < 2.5 and not parked:
                    target = min(target, max(0.2, 1.05 * (d_goal - 0.04)))
            if parked:
                if speed <= 0.055:
                    self.hold_start = sim_now
                    self._hold_point = self._prev_position
                    return 0.0, "hold"
                return 0.0, None
            return target, None

        def _signal_constraint(self, msg, path, measure_path, measure_s, ego_s, speed, target):
            if self.kind != SceneKind.INTERSECTION and not (
                self.kind == SceneKind.DRIVE and (msg.lights or self._signal_memory)
            ):
                return target, False
            cfg = self.cfg
            now = float(msg.scene_status.used_time)
            x, y = self._prev_position
            memory = self._signal_memory
            half = self._half_length(msg)
            if memory:
                # 锁存入口线到车心的距离，不能假定滚动轨迹的弧长原点固定。
                memory.gap -= (x - memory.x) * math.cos(memory.yaw) + (y - memory.y) * math.sin(
                    memory.yaw
                )
                memory.x, memory.y, memory.yaw = x, y, ego_yaw(msg)
                if memory.gap < half - 0.10 and not memory.blocked:
                    self._passed_lights.add(memory.key)
                    self._signal_memory = memory = None
            movement = planned_movement(measure_path, measure_s)
            if self.SIGNAL_DIRECTION is not None:
                movement = self.SIGNAL_DIRECTION
            elif "无保护左转" in self.scene_name:
                movement = STRAIGHT  # 圆形信号控制，另对冲突来车让行
            elif "右转" in self.scene_name:
                movement = RIGHT_TURN
            elif "左转" in self.scene_name:
                movement = LEFT_TURN
            if memory and memory.gap < 20:
                movement = memory.movement
            signal = find_signal(
                msg, self.static, measure_path, measure_s, cfg, movement, self._passed_lights
            )
            if signal:
                key = (signal.light_id, signal.road_id)
                if (
                    key in self._passed_lights
                    or memory
                    and memory.key != key
                    and memory.gap < signal.distance_to_stop + 2
                ):
                    signal = None
                elif not memory or key != memory.key:
                    memory = SignalMemory(key, signal.distance_to_stop, x, y, ego_yaw(msg), movement)
                    self._signal_memory = memory
                elif abs(signal.distance_to_stop - memory.gap) < 3 or memory.gap > 25:
                    memory.gap = signal.distance_to_stop
            if memory is None:
                self._last_signal = None
                # 已知是信控入口，但灯组尚未加载。无信号的丁字路口按冲突让行。
                if not self._passed_lights and "丁字" not in self.scene_name:
                    lines = line_candidates(
                        self.static, measure_path, measure_s, cfg.SIGNAL_LIGHT_HORIZON
                    )
                    if lines:
                        dist = min(lines)[0] - half - cfg.STOP_LINE_MARGIN
                        return min(target, stopping_speed(dist, cfg.DECEL, cfg.REACTION_TIME)), True
                return target, False
            gap = memory.gap - half
            if signal is not None:
                self._last_signal = signal
                signal.distance_to_stop = memory.gap
                signal.s_stop_line = measure_s + memory.gap
                must_stop = signal.state != TrafficLightState.GREEN
                if signal.state == TrafficLightState.YELLOW and not memory.blocked:
                    # 黄灯若已来不及在入口前安全停车，保持通过意图。
                    must_stop = (
                        gap >= speed * speed / (2 * cfg.DECEL) + cfg.YELLOW_EXTRA_DIST or speed < 0.3
                    )
                if (
                    self.CHECK_EXIT if self.NUMBER else "禁行" in self.scene_name
                ) and downstream_blocked(msg, measure_path, signal.s_stop_line, cfg):
                    self._blocked_until = now + cfg.CLEAR_SECONDS
                memory.blocked = must_stop or now < self._blocked_until
            elif gap > 0:
                # 丢灯不解除停车，必须看到有效允许信号。
                memory.blocked = True
            if not memory.blocked:
                return target, False
            if (self.CHECK_EXIT if self.NUMBER else "禁行" in self.scene_name):
                target = min(target, cfg.GREEN_BLOCK_CREEP_SPEED)
            stop = gap - cfg.STOP_LINE_MARGIN
            if speed > 0.8 and speed**2 / 8.6 + 0.10 * speed > max(gap - 0.12, 0):
                self._urgent = True
            if stop < 0.22:
                return 0.0, True
            return min(
                target, stopping_speed(stop, cfg.DECEL, cfg.REACTION_TIME), 1.1 * stop + 0.2
            ), True

        def _conflict_constraint(self, msg, ref, rs, speed, target):
            if self.kind == SceneKind.PARK:
                return target, False
            crossing = self.kind == SceneKind.INTERSECTION or any(
                k in self.scene_name for k in ("汇入", "匝道", "环岛", "变道", "切出")
            )
            if self.CROSSING is not None:
                crossing = self.CROSSING
            distance = predict_conflict(msg, ref, rs, speed, self.cfg, crossing)
            stamp = float(msg.scene_status.used_time)
            if math.isfinite(distance):
                stop = distance - self._half_length(msg) - 1.75
                if stop <= 0.3:
                    self._yield_until = stamp + self.cfg.CLEAR_SECONDS
                if speed > 0.6 and speed * speed / 8.6 + speed * 0.12 > stop + 0.6:
                    self._urgent = True
                target = min(target, stopping_speed(stop, self.cfg.DECEL, self.cfg.REACTION_TIME))
            if stamp < self._yield_until:
                return 0.0, True
            return target, math.isfinite(distance)

        def _follow_constraint(
            self, msg, path, ego_s, speed, target, goal_remaining=None, ignore_static=False
        ):
            cfg = self.cfg
            now = float(msg.scene_status.used_time)
            precision = self.kind == SceneKind.FOLLOW and (
                "紧急" in self.scene_name or "坡" in self.scene_name
            )
            if self.PRECISION_FOLLOW is not None:
                precision = self.PRECISION_FOLLOW
            if self._follow_hold is not None:
                if speed > 0.1:
                    self._follow_hold = None
                elif now - self._follow_hold < cfg.HOLD_SECONDS:
                    return 0.0, True
            leads = find_leads(msg, path, ego_s, cfg)
            if ignore_static:
                leads = [lead for lead in leads if lead.speed > 0.4]
            if not leads:
                if self._lead_last is not None:
                    t, gap, _ = self._lead_last
                    elapsed = now - t
                    if 0 <= elapsed < cfg.FRAME_TTL and gap < 28:
                        # 短时丢车按最坏静止车约束，不立即恢复巡航。
                        gap -= elapsed * speed
                        safe = stopping_speed(gap - cfg.EMERGENCY_GAP, cfg.DECEL, cfg.REACTION_TIME)
                        return min(target, self._last_target, safe), True
                self._lead_id = self._lead_last = self._gap_f = self._lead_speed_f = None
                return target, False
            lead = leads[0]
            last = self._lead_last
            if last is None or self._lead_id != lead.obstacle.id or abs(lead.gap - last[1]) > 3.0:
                self._gap_f, self._lead_speed_f = lead.gap, lead.speed
            else:
                alpha = 1.0 - math.exp(-clamp(now - last[0], 0.005, 0.3) / 0.11)
                self._gap_f += alpha * (lead.gap - self._gap_f)
                self._lead_speed_f += alpha * (lead.speed - self._lead_speed_f)
            self._lead_id = lead.obstacle.id
            self._lead_last = (now, lead.gap, lead.speed)
            # 对距离骤降或前车急刹直接用原始量，不让滤波拖延制动。
            gap = min(lead.gap, self._gap_f)
            v = min(lead.speed, self._lead_speed_f)
            center = max(
                cfg.EMERGENCY_GAP, self._half_length(msg) + 0.5 * (lead.obstacle.length or 4.5) + 0.12
            )
            if (
                self.kind == SceneKind.STOP
                and goal_remaining is not None
                and lead.ds >= goal_remaining + center
            ):
                return target, False
            if self.kind == SceneKind.OVERTAKE and self._overtake_active and abs(lead.d) > 1.95:
                return target, False
            if precision and v < 0.12:
                error = gap - center
                if error <= 0.13:
                    if speed < 0.055 and self._follow_hold is None:
                        self._follow_hold = now
                    return 0.0, True
                target = min(target, max(0.19, 0.95 * (error - 0.045)))
            elif self.kind in (SceneKind.FOLLOW, SceneKind.OVERTAKE):
                goal = max(cfg.FOLLOW_GAP, center + 0.45) + 0.38 * speed
                target = min(target, max(0.0, v + 0.68 * (gap - goal) + 0.15 * (v - speed)))
            elif gap < max(center, cfg.SAFETY_GAP) and speed >= v:
                return 0.0, True
            available = max(0.0, gap - center - 0.04)
            # 前车按可能急刹处理，保留感知及踏板响应时间。
            reserve = 0.5 * v * v / 6.0
            safe = stopping_speed(available + reserve, cfg.DECEL, cfg.REACTION_TIME)
            if speed > 1 and speed * speed / 8.6 > available + reserve + 0.45:
                self._urgent = True
            return min(target, safe), v < 0.25 or safe < 0.2

        def _guard(self, msg, speed, target, forward):
            """车身短距离保护。倒车按车尾检查，泊车阶段同样检查行人和邻车。"""
            x, y = self._prev_position
            yaw = ego_yaw(msg) + (0 if forward else math.pi)
            ux, uy = math.cos(yaw), math.sin(yaw)
            parking = self.kind == SceneKind.PARK
            nearest = math.inf
            for ob in msg.obstacles:
                if ob.type in NON_BLOCKING_TYPES:
                    continue
                dx, dy = ob.pos_x - x, ob.pos_y - y
                ahead = dx * ux + dy * uy
                if ahead < 0 or ahead > max(10.0, speed**2 / 5.0 + 7.0):
                    continue
                side = abs(dy * ux - dx * uy)
                is_car = is_vehicle(ob)
                fh = 0.5 * (ob.length or (4.5 if is_car else 0.7))
                fw = 0.5 * (ob.width or (1.8 if is_car else 0.7))
                if parking and is_car:
                    # 两个带方向的矩形在四条轴都重叠才碰撞。对角邻车不能用外接圆。
                    clearance = box_clearance(msg, ob, yaw, fh, fw)
                    if not math.isfinite(clearance):
                        continue
                else:
                    if side > 0.5 * msg.main_vehicle.width + fw + 0.06:
                        continue
                    clearance = ahead - self._half_length(msg) - fh
                v = ob.vel_x * ux + ob.vel_y * uy
                closing = max(0.0, speed - v)
                if not parking and is_car and v > 0.2 and closing < 0.15:
                    continue
                if not parking and is_car and self.kind == SceneKind.FOLLOW:
                    if clearance < 0.1 or (
                        closing > 0.8 and clearance < closing**2 / 9.5 + 0.08 * closing
                    ):
                        self._urgent = True
                    continue
                if not parking and clearance > max(1.1, closing * 0.24 + closing**2 / 6.0 + 0.4):
                    continue
                if closing > 0.65 and clearance < closing * 0.1 + closing**2 / 8.6 + 0.08:
                    self._urgent = True
                margin = 0.14 if parking else 0.35
                nearest = min(nearest, clearance)
                cap = stopping_speed(clearance - margin, 2.5, 0.22)
                if parking and cap+max(0.0,v)<target and hasattr(self,"_record_blocker"):
                    self._record_blocker(msg,ob,clearance,cap+max(0.0,v))
                target = min(target, cap + max(0.0, v))
            return target, nearest < 0.6

        @staticmethod
        def _append_straight(
            pts: list[tuple[float, float]],
            a: tuple[float, float],
            b: tuple[float, float],
            step: float = 0.5,
        ) -> None:
            dist = math.hypot(b[0] - a[0], b[1] - a[1])
            if dist < 1e-6:
                return
            n = max(1, math.ceil(dist / step))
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
                    2.0,
                    3.5,
                )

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
                vx, vy = math.cos(ang), math.sin(ang)  # 车位排 / 车道方向
                if vx * fwd_x + vy * fwd_y < 0.0:
                    vx, vy = -vx, -vy
                ux, uy = -vy, vx  # 车位轴向（进场方向）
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
                if abs(off) < 0.45 and len(row_pts) >= 2:
                    cx += ux * off
                    cy += uy * off

            h = (x - cx) * ux + (y - cy) * uy  # 自车到车位的横向距离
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
            cross = vx * (-uy) - vy * (-ux)  # v × e，e=-u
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
                f"[泊车] 锁存进场路径 R={R:.2f}m 车位深度={2 * half_depth:.1f}m "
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
                    for point in getattr(lane, "path_points", []) or []:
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

            前进到 S 后先停车，再根据倒车时的实际位姿重算转向量。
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
            slots = [ob for ob in msg.obstacles if ob.type == ObstacleType.PARKING_SLOT]
            if slots:
                slot = min(slots, key=lambda ob: math.hypot(ob.pos_x - cx, ob.pos_y - cy))
                if math.hypot(slot.pos_x - cx, slot.pos_y - cy) < 3.0:
                    cx, cy = slot.pos_x, slot.pos_y

            yaw = ego_yaw(msg)
            ux, uy = math.cos(yaw), math.sin(yaw)  # 车道行驶方向
            nx, ny = -uy, ux  # 车道法向
            if (x - cx) * nx + (y - cy) * ny < 0.0:
                nx, ny = -nx, -ny
            bias = cfg.PARK_PARALLEL_TARGET_BIAS if target_bias is None else target_bias
            cx += nx * bias
            cy += ny * bias
            # 纵向补偿：倒车脚本实际转完后会沿车道方向多走/少走一点，
            # 这里把目标沿车道前后挪，把终点拉回车位中心。
            cx += ux * along_bias
            cy += uy * along_bias
            d = (x - cx) * nx + (y - cy) * ny  # 车道到车位的横向距离
            if not (1.8 <= d <= 5.5):
                return None
            # 邻车在车位前端时限制横摆，避免倒车后半段扫到前车。
            clear = cfg.PARK_PARALLEL_CLEARANCE if clearance is None else clearance
            for car in msg.obstacles:
                if not is_vehicle(car) or math.hypot(car.vel_x, car.vel_y) > 0.5:
                    continue
                dx, dy = car.pos_x - cx, car.pos_y - cy
                if abs(nx * dx + ny * dy) < 1.4 and 0.0 < ux * dx + uy * dy < 8.0:
                    extra = ux * dx + uy * dy - 0.5 * (car.length or 4.5) - self._half_length(msg)
                    clear = min(clear, clamp(0.5 * (extra - 2.2), -0.55, 0.15))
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
                return None  # 已经开过 S

            pts: list[tuple[float, float]] = [(x, y)]
            self._append_straight(pts, (x, y), (sx_, sy_), 0.7)
            # 倒车段运动方向 m0 = -u：第一段左转 theta，第二段右转 theta
            m0x, m0y = -ux, -uy
            # 对左右车位镜像构造，不能假定车位始终在右侧。
            turn = 1.0 if m0x * (cy - sy_) - m0y * (cx - sx_) > 0 else -1.0
            theta *= turn
            o1x = sx_ - turn * m0y * R
            o1y = sy_ + turn * m0x * R
            a0 = math.atan2(sy_ - o1y, sx_ - o1x)
            n = max(10, int(abs(theta) * R / 0.25))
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
            ux, uy = math.cos(yaw), math.sin(yaw)  # 坡道行驶方向
            nx, ny = -uy, ux  # 左正法向
            s_c = (cx - x) * ux + (cy - y) * uy  # 车位中心纵向距离
            d = (cx - x) * nx + (cy - y) * ny  # 需要的横向偏移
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
                self._append_straight(pts, (x, y), (x + ux * (s_c - L0), y + uy * (s_c - L0)), 0.7)
            p0 = (x + ux * (s_c - L0), y + uy * (s_c - L0))
            p3 = (cx, cy)
            if L0 > 0.0:
                d1 = 0.77 * L0  # 起点切线沿车道
                d2 = clamp(0.8 * abs(d), 2.0, 4.0)  # 终点切线沿车位轴线
                p1 = (p0[0] + ux * d1, p0[1] + uy * d1)
                p2 = (p3[0] - ux * d2, p3[1] - uy * d2)
                count = max(12, math.ceil((L0 + abs(d)) / 0.4))
                for i in range(1, count + 1):
                    t = i / count
                    a = (1.0 - t) ** 3
                    b = 3.0 * (1.0 - t) ** 2 * t
                    c = 3.0 * (1.0 - t) * t * t
                    e = t**3
                    pts.append(
                        (
                            a * p0[0] + b * p1[0] + c * p2[0] + e * p3[0],
                            a * p0[1] + b * p1[1] + c * p2[1] + e * p3[1],
                        )
                    )
            else:
                self._append_straight(pts, p0, p3, 0.5)
            self._append_straight(pts, (cx, cy), (cx + ux * 4.0, cy + uy * 4.0), 0.5)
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
            vx, vy = math.cos(yaw), math.sin(yaw)  # 车道方向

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

            nx, ny = -vy, vx  # 车道法向（指向自车侧）
            if (x - cx) * nx + (y - cy) * ny < 0.0:
                nx, ny = -nx, -ny
            if ex * nx + ey * ny > 0.0:
                ex, ey = -ex, -ey  # 进场方向背离车道
            if abs(ex * vx + ey * vy) > 0.8:
                return None  # 与车道平行，交给平行规划

            # 倒车运动方向：起点为 -v（倒车），终点为 e（沿车位轴向入位）；
            # 车辆最终车头朝向 = e 的反方向（与斜列的停放车辆一致）。
            h1 = wrap_angle(math.atan2(ey, ex) + math.pi)
            phi = wrap_angle(math.atan2(ey, ex) - math.atan2(-vy, -vx))
            m = _norm((-vx + ex), (-vy + ey))
            if m is None or abs(phi) < math.radians(15.0) or abs(phi) > math.radians(150.0):
                return None
            R = max(cfg.PARK_ANGLED_RADIUS, cfg.PARK_MIN_RADIUS)
            chord = 2.0 * R * math.sin(abs(phi) / 2.0)
            lead = cfg.PARK_ANGLED_LEAD
            px_ = cx - ex * lead
            py_ = cy - ey * lead
            sx_ = px_ - chord * m[0]
            sy_ = py_ - chord * m[1]
            sx_ += vx * cfg.PARK_ANGLED_FORWARD_EXTRA
            sy_ += vy * cfg.PARK_ANGLED_FORWARD_EXTRA
            lat_s = (sx_ - cx) * nx + (sy_ - cy) * ny
            if not (0.2 <= lat_s <= 7.5):
                return None
            if (sx_ - x) * vx + (sy_ - y) * vy < 2.0:
                return None  # 起点在车后

            pts: list[tuple[float, float]] = [(x, y)]
            self._append_straight(pts, (x, y), (sx_, sy_), 0.7)
            path = Path(dedupe_points(pts, 0.05))
            if path.is_empty:
                return None
            self._park_target = (cx, cy)
            self._park_entry = (px_, py_)  # 圆弧终点（车位轴线上），换倒档时按实际位姿重算半径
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
            self._park_script = [h1, mag, 0.0, 0]  # [目标车头, 舵角, 0, 阶段]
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
            ex, ey = -u[0], -u[1]  # 进入车位的方向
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
                bx = mt**3 * p0[0] + 3 * mt**2 * t * p1[0] + 3 * mt * t**2 * p2[0] + t**3 * p3[0]
                by = mt**3 * p0[1] + 3 * mt**2 * t * p1[1] + 3 * mt * t**2 * p2[1] + t**3 * p3[1]
                pts.append((bx, by))
            path = Path(dedupe_points(pts, 0.05))
            if path.is_empty:
                return None
            print(f"[泊车] 兜底贝塞尔进场路径 长={path.length:.1f}m")
            self._park_target = (cx, cy)
            return path

        def _slot_error(self):
            """在最终车身坐标系测量剩余纵向、横向偏差，倒车时纵向应从正值收敛到零。"""
            angle = self._park_final_yaw
            ux, uy = math.cos(angle), math.sin(angle)
            x, y = self._prev_position
            cx, cy = self._park_target
            return (x - cx) * ux + (y - cy) * uy, (y - cy) * ux - (x - cx) * uy

        def _start_park_script(self, msg):
            """换挡时用真实位置和航向计算两段等半径圆弧，包含起点航向误差。"""
            along, side = self._slot_error()
            sign = math.copysign(1.0, side)
            alpha = sign * wrap_angle(ego_yaw(msg) - self._park_final_yaw)
            lateral = abs(side)
            q = along**2 + lateral**2
            b = lateral * (1 + math.cos(alpha)) - along * math.sin(alpha)
            radius = q / max(0.001, b + math.sqrt(b * b + 2 * q * (1 - math.cos(alpha))))
            radius = clamp(radius, 3.5, 15.0)
            theta = math.atan2(along / radius + math.sin(alpha), 1 + math.cos(alpha) - lateral / radius)
            self._park_script = [self._park_final_yaw, sign * theta, radius, 0]
            self._park_gain = self.cfg.PARK_REVERSE_STEER_GAIN
            self._park_sample = None

        def _start_angled_script(self, msg) -> None:
            """换倒档瞬间按实际位姿重建倒车路径和舵角脚本。

            贝塞尔曲线的两端切线分别沿当前倒车方向和车位轴线。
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
            d = clamp((4.0 / 3.0) * radius * math.tan(abs(delta) / 4.0), 1.5, 8.0)
            p0 = (x, y)
            p1 = (x + m0x * d, y + m0y * d)
            p2 = (entry[0] - ex * d, entry[1] - ey * d)
            p3 = entry
            n = max(16, int(chord / 0.25))
            pts: list[tuple[float, float]] = [p0]
            for i in range(1, n + 1):
                t = i / n
                mt = 1.0 - t
                bx = mt**3 * p0[0] + 3.0 * mt**2 * t * p1[0] + 3.0 * mt * t**2 * p2[0] + t**3 * p3[0]
                by = mt**3 * p0[1] + 3.0 * mt**2 * t * p1[1] + 3.0 * mt * t**2 * p2[1] + t**3 * p3[1]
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

        def _script_steer(self, msg):
            """按实际倒车距离和航向变化修正舵角增益，后半程按剩余距离回正。"""
            heading, peak, radius, stage = self._park_script
            yaw = ego_yaw(msg)
            err = wrap_angle(yaw - heading)
            sign = math.copysign(1.0, peak)
            along, side = self._slot_error()
            if stage == 0:
                if self._park_sample is None:
                    self._park_sample = (self._prev_position, yaw)
                point, old = self._park_sample
                distance = math.dist(point, self._prev_position)
                if distance >= 0.4:
                    angle = abs(wrap_angle(yaw - old))
                    if 0.035 < angle < 0.32 and self._park_steer is not None:
                        estimate = clamp(abs(self._park_steer) * distance / angle, 3.0, 5.4)
                        self._park_gain += 0.55 * (estimate - self._park_gain)
                    self._park_sample = (self._prev_position, yaw)
                # 当前方向直接转回平行时，能否恰好横移到车位轴线。
                predicted = along * math.tan(0.5 * err)
                if sign * (side - predicted) > 0.025 and sign * err < abs(peak) + 0.12 and along > 0.5:
                    return clamp(sign * self._park_gain / radius, -0.98, 0.98)
                self._park_script[3] = 1
            if along < 0.09 or (abs(err) < 0.012 and abs(side) < 0.1):
                self._park_script[3] = 2
                return 0.0
            curvature = -math.sin(err) / max(0.30, along)
            # 消除两段圆弧之间由于执行器迟滞而积累的横向误差。
            correction = (side - along * math.tan(0.5 * err)) / max(1.0, along * along)
            return clamp(self._park_gain * (curvature + 1.2 * correction), -0.98, 0.98)

        def _parking_direction(self, msg, path, ego_s, speed):
            if path.length < 1.0:
                self._park_switch_brake = False
                return not self.reverse
            x, y = float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y)
            yaw = ego_yaw(msg)
            if self._park_overshoot and not self.reverse and self._park_reverse_start is not None:
                sx, sy = self._park_reverse_start
                along = (sx - x) * math.cos(yaw) + (sy - y) * math.sin(yaw)
                # 换挡前至少静止 0.20 秒，避免带速挂倒挡。
                if along <= 0.36:
                    now = float(msg.scene_status.used_time)
                    if speed > 0.045:
                        self._reverse_wait = None
                    elif self._reverse_wait is None:
                        self._reverse_wait = now
                    if self._reverse_wait is None or now - self._reverse_wait < 0.2:
                        self._park_switch_brake = True
                        return True
                    self.reverse = True
                    if self._park_angled:
                        self._start_angled_script(msg)
                    else:
                        self._start_park_script(msg)
            if self._park_angled and self._park_reverse_start is not None:
                # 异形斜列：前进到 S，倒车单段圆弧转到车位轴向，再直行到中心
                if not self.reverse:
                    sx, sy = self._park_reverse_start
                    d_s = math.hypot(sx - x, sy - y)
                    stop_dist = speed * speed / (2.0 * 2.4) + 0.4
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
                if self.reverse:
                    rev_path = self._park_rev_path
                    if rev_path is not None and not rev_path.is_empty:
                        if self._park_rev_hint is None:
                            s_rev, d_rev, hint = rev_path.project(x, y)
                        else:
                            s_rev, d_rev, hint = rev_path.project(x, y, hint=self._park_rev_hint)
                        self._park_rev_hint = hint
                        s_ref = clamp(s_rev, 0.0, rev_path.length)
                        theta_p = rev_path.heading_at(s_ref)
                        herr = wrap_angle(theta_p - math.pi - yaw)
                        span = 1.0
                        lo = clamp(s_ref - span / 2.0, 0.0, rev_path.length)
                        hi = clamp(s_ref + span / 2.0, 0.0, rev_path.length)
                        d_span = max(hi - lo, 1e-3)
                        kappa_path = (
                            wrap_angle(rev_path.smooth_heading(hi) - rev_path.smooth_heading(lo))
                            / d_span
                        )
                        curv = (
                            self.cfg.PARK_ANGLED_STEER_BOOST * kappa_path
                            + self.cfg.PARK_REV_HEADING_GAIN * herr
                            - self.cfg.PARK_REV_LATERAL_GAIN * clamp(d_rev, -0.4, 0.4)
                        )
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
                        self._park_steer = clamp(self.cfg.PARK_REVERSE_STEER_GAIN * curv, -0.95, 0.95)
                        if self._goal_dist is not None and abs(self._goal_dist) < 0.35:
                            self._park_script[3] = 2
                    else:
                        h1 = self._park_script[0]
                        herr = wrap_angle(h1 - yaw)
                        arc_mag = abs(self._park_script[1])
                        if abs(herr) > math.radians(2.0):
                            taper = clamp(abs(herr) / math.radians(8.0), 0.35, 1.0)
                            self._park_steer = clamp(math.copysign(arc_mag * taper, herr), -0.95, 0.95)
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
                            self._park_steer = clamp(0.8 * lat_err + 4.0 * herr, -0.35, 0.35)
                            if self._goal_dist is not None and abs(self._goal_dist) < 0.35:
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
                if speed > 0.045:
                    self._park_switch_brake = True
                    return not self.reverse
                self.reverse = desired_reverse
            self._park_switch_brake = False
            return not self.reverse

        def _lane_at(self, x, y, heading):
            best = None
            best_dist = 3.0
            for lane, ref in self._lane_index:
                s, _, _ = ref.project(x, y)
                dist = math.dist((x, y), ref.point_at(s))
                if dist < best_dist and abs(wrap_angle(heading - ref.smooth_heading(s))) < 0.72:
                    best = lane
                    best_dist = dist
            return best

        def _permitted(self, lane, side):
            if lane is None:
                return True
            border = lane.left_border if side > 0 else lane.right_border
            return not (
                border
                and border.type in (LineType.MIDDLE_LINE, LineType.SOLID_LINE, LineType.SIDE_LINE)
            )

        def _free_gap(self, msg, route, rs, offset, seconds=2.6):
            """检查并线期间后方追近车、目标车道前车和静态障碍。"""
            speed = msg.main_vehicle.speed
            for ob in msg.obstacles:
                if ob.type in NON_BLOCKING_TYPES:
                    continue
                ds, d = route.nearby(ob.pos_x, ob.pos_y, rs, back=55, ahead=65)
                if not (-55 < ds < 65):
                    continue
                h = route.smooth_heading(rs + ds)
                v = ob.vel_x * math.cos(h) + ob.vel_y * math.sin(h)
                lateral = ob.vel_y * math.cos(h) - ob.vel_x * math.sin(h)
                for k in range(7):
                    t = seconds * k / 6
                    if abs(d + lateral * t - offset) > 2.0:
                        continue
                    gap = ds + (v - speed) * t
                    if -6.0 < gap < max(7.0, 1.3 * speed):
                        return False
            return True

        def _drive_path(self, msg, path, ego_s, x, y, goal):
            ego_d = path.nearby(x, y, ego_s, back=3.0, ahead=3.0)[1]
            if self._drive_plan is not None:
                plan, end = self._drive_plan
                at, d, _ = plan.project(x, y)
                if at < end and plan.close_to(x, y, at, 5.0):
                    return plan, at, d
                self._drive_plan = None
                self._static_avoid_dir = 0.0
            # 优先跟随已经绕障或已经通往目标车道的推荐轨迹。
            change = "变道" in self.scene_name or "切出" in self.scene_name
            if self.CHANGE_LANE is not None:
                change = self.CHANGE_LANE
            objects = find_static_blockers(msg, self.cfg)
            if not change and not objects:
                return path, ego_s, ego_d
            ref = self._static_path
            if ref is None or ref.is_empty:
                ref = path
            rs, _, _ = ref.project(x, y, hint=self._route_hint)
            if not ref.close_to(x, y, rs, 3.0):
                return path, ego_s, ego_d
            blockers = []
            for ob, _, _ in objects:
                ds, d = path.nearby(ob.pos_x, ob.pos_y, ego_s)
                rds, off = ref.nearby(ob.pos_x, ob.pos_y, rs)
                if 0 < ds <= 26 and abs(d) < 1.55 and 0 < rds < 28 and abs(off) < 1.6:
                    blockers.append((rds, off))
            if not change and not blockers:
                return path, ego_s, ego_d
            lane = self._lane_at(x, y, ref.smooth_heading(rs))
            width = clamp(lane.width, 2.8, 4.3) if lane else self.cfg.OVERTAKE_OFFSET
            offset = None
            goal_delta = math.inf
            if change and goal is not None:
                goal_delta, dev = ref.nearby(*goal, rs)
                _, local_dev = path.nearby(*goal, ego_s)
                if 8 < goal_delta < 36 and 2.0 < abs(dev) < 5.3 and abs(local_dev) > 1.8:
                    offset = dev
            if blockers:
                blockers.sort()
                if offset is None:
                    sign = 1 if blockers[0][1] < 0 else -1
                    choices = [sign * width, -sign * width]
                    offset = next(
                        (
                            a
                            for a in choices
                            if self._permitted(lane, a) and self._free_gap(msg, ref, rs, a)
                        ),
                        None,
                    )
                ramp = clamp(blockers[0][0] - 2.5, 5.0, 13.0)
                end = rs + max(ramp + 2.0, blockers[-1][0] + 4.0)
            elif offset is not None:
                ramp = clamp(0.7 * goal_delta, 7.0, 17.0)
                end = rs + goal_delta + 2.0
            else:
                return path, ego_s, ego_d
            if (
                offset is None
                or not self._permitted(lane, offset)
                or not self._free_gap(msg, ref, rs, offset)
            ):
                return path, ego_s, ego_d
            if change and goal_delta < 36 and goal is not None:
                _, gd = ref.nearby(*goal, rs)
                if abs(gd - offset) < 1.5:
                    end = max(end, rs + goal_delta + 2.0)
            if ref.length - rs < ramp + 0.5:
                return path, ego_s, ego_d
            plan = ref.offset_path(rs + ramp, min(end, ref.length), offset, ramp)
            at, d, _ = plan.project(x, y)
            self._static_avoid_dir = math.copysign(1.0, offset)
            self._drive_plan = (plan, min(plan.length - 0.25, at + end - rs + ramp + 1))
            return plan, at, d

        def _overtake_path(self, msg, path, ego_s, x, y, sim_now):
            cfg = self.cfg
            route = self._static_path
            _, ego_d, _ = path.project(x, y)
            unchanged = (path, ego_s, ego_d, False)
            if route is None or route.is_empty:
                return unchanged
            rs, rd, self._route_hint = route.project(x, y, hint=self._route_hint)
            if not route.close_to(x, y, rs, 6.5):
                return unchanged
            self._overtake_waiting = False
            if not self._overtake_active:
                leads = find_leads(msg, route, rs, cfg)
                if not leads or leads[0].ds > cfg.OVERTAKE_TRIGGER:
                    return unchanged
                lead = leads[0]
                if lead.speed > cfg.CRUISE_SPEED - 0.6 or lead.gap < 6.5:
                    return unchanged
                lane = self._lane_at(x, y, route.smooth_heading(rs))
                offset = clamp(lane.width, 2.8, 4.3) if lane else cfg.OVERTAKE_OFFSET
                ramp = clamp(lead.ds - 4.0, 6.0, max(cfg.OVERTAKE_RAMP, 2.0 * msg.main_vehicle.speed))
                if (
                    not self._permitted(lane, 1)
                    or not self._free_gap(msg, route, rs, offset)
                    or route.length - rs < 2 * ramp + 8.0
                ):
                    self._overtake_waiting = True
                    return unchanged
                self._overtake_active = True
                self._overtake_offset = offset
                self._overtake_ramp_use = ramp
                self._overtake_route_start = rs + ramp
                self._overtake_return = None
                self._overtake_last = sim_now
                self._overtake_plan = route.offset_path(rs + ramp, route.length, offset, ramp)
                self._overtake_speed_cap = min(cfg.OVERTAKE_SPEED, max(3.0, 0.45 * ramp))
            ramp = self._overtake_ramp_use
            if self._overtake_return is None:
                if rs > self._overtake_route_start:
                    self._overtake_speed_cap = cfg.OVERTAKE_SPEED
                # 整车超过慢车，且原车道在回程期间有足够空隙后再回位。
                nearby = False
                for ob in msg.obstacles:
                    if not is_vehicle(ob):
                        continue
                    ds, d = route.nearby(ob.pos_x, ob.pos_y, rs)
                    if -7.0 < ds < 23.0 and abs(d) < 2.0:
                        nearby = True
                        break
                if nearby:
                    self._overtake_last = sim_now
                if (
                    rs > self._overtake_route_start
                    and sim_now - self._overtake_last > 0.35
                    and self._free_gap(msg, route, rs, 0.0)
                ):
                    lane = self._lane_at(x, y, route.smooth_heading(rs))
                    if self._permitted(lane, -1):
                        self._overtake_return = rs
                        self._overtake_plan = route.offset_path(
                            self._overtake_route_start, rs, self._overtake_offset, ramp
                        )
            elif rs > self._overtake_return + ramp - 0.2 and abs(rd) < 0.65:
                self._overtake_active = False
                self._overtake_return = None
                return unchanged
            plan = self._overtake_plan
            s, d, _ = plan.project(x, y, hint=self._route_hint)
            return plan, s, d, True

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
            except (RuntimeError, OSError):
                traceback.print_exc()

        @staticmethod
        def _half_length(msg) -> float:
            length = float(getattr(msg.main_vehicle, "length", 4.5) or 4.5)
            return max(1.0, length * 0.5)

        def _brake(self) -> VehicleControl:
            vc = VehicleControl()
            vc.gear = GearMode.REVERSE if self.reverse else GearMode.DRIVE
            vc.throttle = 0.0
            vc.brake = 1.0
            vc.steering = 0.0
            return vc

        def _log(self, msg, path, ego_s, ego_d, speed, target, hold, vc):
            now = time.monotonic()
            sim = float(msg.scene_status.used_time)
            raw = self.longitudinal.sample_accel
            if raw is not None and sim > self._log_sim:
                self._min_accel = raw if self._min_accel is None else min(self._min_accel, raw)
                self._max_accel = raw if self._max_accel is None else max(self._max_accel, raw)
                self._above += int(raw > 5.0)
                self._below += int(raw < -5.0)
            detailed = (
                self.LOG_ALL or self._straight_scene or abs(self.longitudinal.sample_accel or 0.0) > 4.0
            )
            if sim <= self._log_sim or (
                not detailed and sim - self._log_sim + 1e-6 < self.cfg.LOG_INTERVAL
            ):
                return
            self._log_sim = sim
            limiting = min(self._dbg, key=self._dbg.get) if self._dbg else "base"
            # 文件和控制台分开限频，避免逐帧打印拖慢仿真。
            if now - self._last_log >= 0.8:
                self._last_log = now
                goal_text = "None" if self._goal_dist is None else f"{self._goal_dist:.1f}"
                print(
                    f"[{self.kind.value}] {self.scene_name} | goal={goal_text} d={ego_d:.2f} "
                    f"v={speed:.2f}->{target:.2f} limit={limiting} mode={self.longitudinal.drive_mode} "
                    f"hold={hold} path={self._path_source}"
                )

            if self._frame_log is None:
                return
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
                            "id": str(getattr(ob, "id", "")),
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
                    "version": "independent-v5",
                    "scene_number": self.NUMBER,
                    "min_accel_scene": self._min_accel,
                    "max_accel_scene": self._max_accel,
                    "above_5_frames": self._above,
                    "below_minus_5_frames": self._below,
                    "pedal_model": self.longitudinal._pedal_model,
                    "still_time": round(self.longitudinal._still_time, 4),
                    "stall_assist": self.longitudinal._assist,
                    "mode": self.longitudinal.drive_mode,
                    "dt_sim": self.longitudinal.sample_dt,
                    "accel_raw": self.longitudinal.sample_accel,
                    "accel_filtered": round(self.longitudinal.filtered_accel, 4),
                    "throttle_feedback": msg.main_vehicle.throttle,
                    "brake_feedback": msg.main_vehicle.brake,
                    "legacy_throttle_cap": round(
                        self.cfg.MAX_THROTTLE_START
                        + (self.cfg.MAX_THROTTLE - self.cfg.MAX_THROTTLE_START)
                        * clamp(speed / 13, 0.0, 1.0),
                        5,
                    ),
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
                    "overtake_active": self._overtake_active,
                    "overtake_waiting": self._overtake_waiting,
                    "signal_gap": self._signal_memory.gap if self._signal_memory else None,
                    "emergency_brake": self._urgent,
                    "lane": self._lane_debug(x0, y0),
                    "route": self._route_debug(x0, y0),
                    "middle": self._middle_line_debug(x0, y0),
                    "throttle": round(float(vc.throttle), 6),
                    "brake": round(float(vc.brake), 3),
                    "steering": round(float(vc.steering), 3),
                    "gear": int(vc.gear.value),
                    "max_abs_accel": round(self.longitudinal.max_abs_accel, 2),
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
                try:
                    self._frame_log.write(json.dumps(record, ensure_ascii=False) + "\n")
                    self._frame_log.flush()
                except OSError as exc:
                    print(f"[日志] 写入失败 {exc}")
                    try:
                        self._frame_log.close()
                    except OSError:
                        pass
                    self._frame_log = None
                self.longitudinal.max_abs_accel = 0.0  # 记录本次写入间隔内的峰值

        def close(self):
            if self.cfg.LOG_INTERVAL > 0 and getattr(self, "_min_accel", None) is not None:
                print(
                    f"[{self.scene_name}] 加速度范围 {self._min_accel:.3f} 至 {self._max_accel:.3f} m/s²，"
                    f"超过 +5 共 {self._above} 帧，低于 -5 共 {self._below} 帧"
                )
            if self._frame_log is not None:
                self._frame_log.close()
                self._frame_log = None


    # ================= 第 01 题  车辆直行  [s01_straight.py] =================
    class LongitudinalController(BaseLongitudinal):
        """第 01 题已实测的 V4 控制律。"""

        def _reset_straight(self):
            self._pedal_model = "unknown"
            self._start_age = 0.0
            self._still_time = 0.0
            self._assist = False
            self._next_boost = 0.0
            self._boost_v = None
            self._boost = 0.011

        def _straight_command(self, v, target, dt):
            """直行巡航。小油门起步，有延迟的车辆不按速度误差持续加大油门。"""
            cfg = self.cfg
            a, af = self._accel, self.filtered_accel
            self._start_age += dt
            self._next_boost = max(0.0, self._next_boost - dt)
            self._still_time = self._still_time + dt if v < 0.07 else 0.0
            if self._pedal_model == "unknown":
                # 常规车辆很快就会响应。首次介入时车辆已经在运动，或反馈延迟长，
                # 均按敏感车辆处理。毫米每秒量级的静止抖动不算起步。
                if (self._start_age <= dt and v >= 0.010) or self._start_age >= 0.65:
                    self._pedal_model = "delayed"
                elif v >= 0.010 and self._last_speed is not None:
                    self._pedal_model = "gradual"

            self.drive_mode = "coast"
            if v > target + 0.12:
                if v > target + 0.55 and min(a, af) > -1.5:
                    self.drive_mode = "trim"
                    return 0.0, min(
                        0.07, 0.10 * (v - target - 0.55), self.last_brake + 0.12 * dt, cfg.MAX_BRAKE
                    )
                return 0.0, 0.0

            if a > 2.2 and v < 2.3:
                self._pedal_model = "delayed"
            if a >= 2.65 or af >= 2.15:
                self.drive_mode = "ease"
                return 0.0, 0.0

            # 油门长期无响应时才试探死区，平时不切断维持油门。
            # 只在持续近静止后允许进入，普通掉速不会触发大幅追速。
            if self._still_time >= cfg.STALL_TIME:
                self._assist = True
                self._pedal_model = "delayed"
            if self._assist and v >= min(2.4, target - 0.25):
                self._assist = False
                self._boost = 0.011
                self._boost_v = None
            if self._assist and self._next_boost <= 1e-6 and max(a, af) < 0.16:
                if self._boost_v is not None and v < self._boost_v + 0.01:
                    self._boost = min(self._boost + 0.001, 0.024)
                self._boost_v = v
                self._next_boost = 0.30
                self.drive_mode = "assist"
                return min(cfg.MAX_THROTTLE, self._boost), 0.0

            if self._pedal_model == "gradual":
                # 仅有明确早期响应的车辆可使用较大的调节范围。
                self.drive_mode = "cruise"
                desired = clamp(0.85 * (target - v), -0.6, cfg.STRAIGHT_ACCEL)
                gain = 0.024 + 0.055 * smoothstep(v / 3)
                rate = clamp(gain * (desired - max(af, 0.7 * a)), -0.5, 0.105)
                u = self.last_throttle + dt * rate
                if v + max(a, af, 0.0) * 0.20 > target + 0.02:
                    u = min(u, self.last_throttle)
                return clamp(u, 0.0, min(cfg.MAX_THROTTLE, 0.34)), 0.0

            # 平台日志中，静止到起步存在明显时延。保持低开度，车刚动就预收油；
            # 加速度回落后直接恢复连续牵引，避免每 0.3 秒只给一帧导致掉速。
            if v < 0.045:
                self.drive_mode = "launch"
                u = min(cfg.CRAWL_PEDAL, cfg.LAUNCH_PEDAL + 0.002 * max(0.0, self._still_time - 2.1))
                if a >= 0.15 or (v >= 0.010 and af > 0.08):
                    self.drive_mode = "soften"
                    u = min(u, 0.002)
                return min(u, cfg.MAX_THROTTLE), 0.0

            self.drive_mode = "sustain"
            blend = smoothstep((v - 1.9) / 0.9)
            cap = cfg.CRAWL_PEDAL + blend * 0.008
            desired = clamp(0.85 * (target - v), -0.6, cfg.STRAIGHT_ACCEL)
            measured = max(a, af)
            # 减少油门快于恢复油门，复用上次开度时排除脱困指令。
            last = min(self.last_throttle, cap)
            rate = clamp((0.006 + 0.006 * blend) * (desired - measured), -0.06, 0.014)
            u = last + dt * rate
            if v < target - 0.4:
                u = max(u, 0.0035 if measured < 0.65 else 0.0015)
            if measured > 1.5 or (v < 0.25 and a > 0.4):
                u = min(u, 0.0015)
                self.drive_mode = "soften"
            if v + 0.22 * max(measured, 0.0) > target + 0.03:
                u = min(u, last)
            return clamp(u, 0.0, min(cfg.MAX_THROTTLE, cap)), 0.0


    class Scene01(SceneBase):
        NUMBER = 1
        TITLE = "车辆直行"
        KIND = SceneKind.DRIVE
        SETTINGS = {
            "STRAIGHT_TRIAL": True,
            "LAUNCH_PEDAL": 0.006,
            "STRAIGHT_SPEED": 3.5,
            "STRAIGHT_ACCEL": 1.15,
            "CRAWL_PEDAL": 0.0085,
            "STALL_TIME": 3.2,
            "STEERING_GAIN": 2.0,
        }
        STRAIGHT = True
        PEDALS = LongitudinalController

        def _pedals(self, msg, speed, target, now, forward, waiting):
            straight = (
                self.cfg.STRAIGHT_TRIAL
                and forward
                and not self._urgent
                and not waiting
                and self._path_source in ("trajectory", "route")
                and self._drive_plan is None
                and target >= min(self.cfg.STRAIGHT_SPEED, self.cfg.CRUISE_SPEED) - 1e-4
                and self._speed_cap >= min(self.cfg.STRAIGHT_SPEED, self.cfg.CRUISE_SPEED)
                and self._lead_last is None
                and not msg.lights
            )
            return self.longitudinal.command(speed, target, now, straight=straight)


    # ================= 第 02 题  车辆停止  [s02_stop.py] =================
    class StopPedals(BaseLongitudinal):
        """第 02 题独立的起步与停车控制，不导入第 01 题。"""

        def _reset_straight(self):
            self._pedal_model = "stop_v7"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0
            self._braking_time = 0.0
            self._brake_scale = 9.0

        def reset(self):
            super().reset()
            self.remaining = None
            self.restricted = False
            self.braking = False
            self.rest = 0.0
            self.creeping = False

        def stop_parameters(self):
            if self._pedal_model == "low_gain":
                return 3.25, self._response_lag + 0.025
            return self.cfg.STOP_DECEL, self.cfg.STOP_DELAY

        def _identify(self, v, dt):
            # 仅低开度下连续、平缓的实测响应才允许提高驱动增益。
            # 单帧微动不足以判定。任何分支都遵守同一巡航上限与制动阶段。
            self._start_age += dt
            self._still_time = self._still_time + dt if v < 0.045 else 0.0
            if self._start_age > 0.60 or self._pedal_model == "low_gain":
                return
            self._peak = max(self._peak, abs(self._accel))
            if 0.09 < self._accel < 0.34 and 0.004 <= self.last_throttle <= 0.007 and self._peak < 0.4:
                if self._weak_time and abs(self._accel - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = self._accel
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.10 - 1e-6 and 0.010 < v < 0.15:
                self._pedal_model = "low_gain"

        def _drive(self, v, target, dt):
            cfg = self.cfg
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            if self._pedal_model == "low_gain" and (a > 4.25 or af > 4.2):
                self._pedal_model = "stop_v7"
                self._peak = max(self._peak, abs(a))
            if self._pedal_model == "low_gain":
                self.drive_mode = "stop_v7_track"
                # 低增益动力系统也使用同一速度上限。接近目标前预先收油。
                lead = self._response_lag + 0.5 * dt
                prediction = v + max(a, 0.0) * lead
                want = clamp(6.0 * (target - prediction - 0.035), -0.8, 3.9)
                # 低驱动力时按速度调整前馈，并预留响应期间的速度变化。
                gain = 21.5 + 34.0 / (1.0 + v) ** 2
                u = (want + 0.21 * v + 0.14) / gain
                u = min(u, self.last_throttle + dt * 0.9)
                if v >= target:
                    u = 0.0
                return clamp(u, 0.0, min(0.23, cfg.MAX_THROTTLE)), 0.0
            # 低速下，实测峰值可滞后约 0.13 秒。先限制给油，再根据反馈缓慢恢复。
            if v < 2.15:
                if measured > 1.15 or (v < 0.045 and (a > 0.16 or (v >= 0.008 and af > 0.09))):
                    self._soft_time = 0.22
                else:
                    self._soft_time = max(0.0, self._soft_time - dt)
            if a >= 3.6 or af >= 3.0:
                self.drive_mode = "stop_v7_ease"
                return 0.0, 0.0
            if v < 0.045:
                self.drive_mode = "stop_v7_launch"
                # 持续静止才逐步试探，出现移动立即取消增量。
                extra = min(0.001, 0.0005 * max(0.0, self._still_time - 2.5)) if v < 0.006 else 0.0
                u = cfg.LAUNCH_PEDAL + extra
                if self._soft_time > 0.0:
                    u = min(u, 0.0015)
                return min(u, cfg.MAX_THROTTLE), 0.0
            if v < 2.15 and v < target - 0.4:
                self.drive_mode = "stop_v7_ramp"
                if self._soft_time > 0.0:
                    u = 0.001 if measured >= 1.4 else 0.0015
                else:
                    # 延迟期间不按速度误差堆叠油门，长帧也限制单帧增幅。
                    rate = clamp(0.006 * (0.70 - measured), -0.010, 0.003)
                    u = clamp(self.last_throttle + rate * min(dt, 0.04), 0.001, 0.0038)
                    if a - af > 0.18 and a > 0.25:
                        u = min(u, 0.0020)
                return min(u, cfg.MAX_THROTTLE), 0.0
            if a >= 2.5 or af >= 2.05:
                self.drive_mode = "stop_v7_ease"
                return 0.0, 0.0
            self.drive_mode = "stop_v7_drive"
            blend = smoothstep((v - 1.9) / 0.9)
            cap = cfg.CRAWL_PEDAL + blend * 0.008
            # 预留惯性滑行余量，避免碰到巡航上限后反复断油。
            cruise = max(0.0, target - 0.16)
            desired = clamp(0.85 * (cruise - v), -0.6, cfg.STRAIGHT_ACCEL)
            rate = clamp((0.006 + 0.006 * blend) * (desired - measured), -0.06, 0.014)
            u = min(self.last_throttle, cap) + dt * rate
            if v < target - 0.4:
                u = max(u, 0.0035 if measured < 0.65 else 0.0015)
            if measured > 1.5 or (v < 0.25 and a > 0.4):
                u = min(u, 0.0015)
            if v + 0.22 * max(measured, 0.0) >= cruise:
                u = min(u, self.last_throttle)
            if v >= target:
                u = 0.0
            return clamp(u, 0.0, min(cfg.MAX_THROTTLE, cap)), 0.0

        def _brake_to_point(self, v, d, needed, dt):
            self.drive_mode = "stop_v7_brake"
            cfg = self.cfg
            weak = self._pedal_model == "low_gain"
            required = clamp(needed, 0.0, 3.7 if weak else 2.2)
            if d <= cfg.STOP_AIM:
                required = max(required, 1.3)
            measured = max(0.0, -self.filtered_accel)
            if weak:
                if self._braking_time > self._response_lag + 0.04 and self.last_brake > 0.10:
                    observed = (-self._accel - 0.2 * v - 0.15) / self.last_brake
                    self._brake_scale += clamp(6.0 * dt, 0.0, 1.0) * (
                        clamp(observed, 6.0, 13.0) - self._brake_scale
                    )
                self._braking_time += dt
                b = clamp((required - 0.2 * v - 0.15) / self._brake_scale, 0.0, 0.39)
            else:
                desired = max(0.0, (required - 0.25) / 28.0)
                rate = clamp(
                    0.19 * (required - measured) + 1.8 * (desired - self.last_brake), -0.42, 0.31
                )
                b = clamp(self.last_brake + dt * rate, 0.0, 0.095)
                if self._accel < -3.5:
                    b = min(b, 0.35 * self.last_brake)
            return 0.0, min(b, cfg.MAX_BRAKE)

        def _straight_command(self, v, target, dt):
            cfg = self.cfg
            d = self.remaining
            if d is None:
                return 0.0, cfg.MAX_BRAKE
            self._identify(v, dt)
            decel, delay = self.stop_parameters()
            if self._pedal_model == "low_gain" and self.braking:
                delay = max(0.0, delay - self._braking_time)
            margin = d - cfg.STOP_AIM - delay * v
            needed = v * v / (2.0 * max(margin, 0.025))
            # 进入终点制动后锁住油门。低速下瞬时减速或短暂接近零速都不再触发追速。
            if needed >= decel or d <= cfg.STOP_CAPTURE:
                self.braking = True
            if self.braking:
                self.rest = self.rest + dt if v < 0.035 and d > cfg.STOP_CAPTURE else 0.0
                if self.rest >= 0.50:
                    self.creeping = True
                    self.braking = False
                    self.rest = 0.0
                else:
                    _, b = self._brake_to_point(v, d, needed, dt)
                    if self.restricted:
                        b = max(b, clamp((v - target) * 0.25, 0.0, cfg.MAX_BRAKE))
                    return 0.0, b
            if self.restricted:
                self.drive_mode = "stop_v7_yield"
                return 0.0, clamp((v - target) * 0.25, 0.0, cfg.MAX_BRAKE)
            if self.creeping:
                self.drive_mode = "stop_v7_creep"
                crawl = min(0.30, max(0.10, 0.65 * (d - 0.09)))
                u = clamp(0.018 * (crawl - v), 0.0, 0.0025)
                if v < 0.035:
                    u = max(u, 0.0015)
                return min(cfg.MAX_THROTTLE, u) if self._accel < 0.55 else 0.0, 0.0
            if v > target + 0.15:
                self.drive_mode = "stop_v7_trim"
                if min(self._accel, self.filtered_accel) < -1.0:
                    return 0.0, 0.0
                return 0.0, min(0.04, 0.04 * (v - target), self.last_brake + 0.12 * dt, cfg.MAX_BRAKE)
            return self._drive(v, target, dt)


    class Scene02(SceneBase):
        NUMBER = 2
        TITLE = "车辆停止"
        KIND = SceneKind.STOP
        SETTINGS: ClassVar[dict] = {
            "LAUNCH_PEDAL": 0.004,
            "STRAIGHT_SPEED": 3.5,
            "STRAIGHT_ACCEL": 1.15,
            "CRAWL_PEDAL": 0.0085,
        }
        PEDALS = StopPedals
        LOG_ALL = True
        SETTINGS.update(
            {
                "STOP_AIM": 0.030,  # 车心距离终点的制动余量，米
                "STOP_CAPTURE": 0.175,  # 低速锁定驻车范围，米
                "STOP_DELAY": 0.13,  # 预留响应时间，秒
                "STOP_DECEL": 1.05,  # 开始减速的参考值，米/秒²
            }
        )

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            # 直线停车题固定回正。即使局部轨迹退化到车后，也不追逐末端点。
            self.pursuit.reset()
            return 0.0

        def _goal_constraint(self, msg, ego_s, speed, goal_dist, target, sim_now):
            if goal_dist is None:
                return 0.0, None
            d = goal_dist
            if self.hold_start is not None:
                return 0.0, "hold"
            if d <= self.cfg.STOP_CAPTURE and speed <= 0.045:
                self.hold_start = sim_now
                self._hold_point = self._prev_position
                return 0.0, "hold"
            if d < -0.20:
                return 0.0, None
            decel, delay = self.longitudinal.stop_parameters()
            envelope = stopping_speed(d - self.cfg.STOP_AIM, decel, delay)
            return min(target, self.cfg.STRAIGHT_SPEED, max(0.08, envelope)), None

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            c.remaining = self._goal_dist
            # 限速和跟车等额外约束可以减少油门或触发制动，绝不切回高油门追速。
            if target <= 0 or not forward or self._urgent or self._goal_dist is None:
                return c.command(speed, 0.0, now, straight=False)
            c.restricted = (
                waiting
                or self._path_source not in ("route", "trajectory")
                or target < self._dbg["goal"] - 1e-6
            )
            return c.command(speed, min(target, self.cfg.STRAIGHT_SPEED), now, straight=True)


    # ================= 第 03 题  车辆跟随  [s03_follow.py] =================
    class Scene03(SceneBase):
        NUMBER = 3
        TITLE = "车辆跟随"
        KIND = SceneKind.FOLLOW
        SETTINGS = {
            "FOLLOW_GAP": 6.0,
            "FOLLOW_HORIZON": 50.0,
            "FOLLOW_LATERAL": 2.2,
        }
        PRECISION_FOLLOW = False


    # ================= 第 04 题  车辆紧急停止  [s04_emergency.py] =================
    class EmergencyPedals(BaseLongitudinal):
        """第 04 题独立的起步与停车控制，不导入其他题。"""

        def _reset_straight(self):
            self._pedal_model = "emergency_v8"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0
            self._braking_time = 0.0
            self._brake_scale = 9.0

        def reset(self):
            super().reset()
            self.remaining = None
            self.restricted = False
            self.braking = False
            self.rest = 0.0
            self.creeping = False

        def stop_parameters(self):
            if self._pedal_model == "low_gain":
                return 3.25, self._response_lag + 0.025
            return self.cfg.STOP_DECEL, self.cfg.STOP_DELAY

        def _identify(self, v, dt):
            # 仅低开度下连续、平缓的实测响应才允许提高驱动增益。
            # 单帧微动不足以判定。任何分支都遵守同一巡航上限与制动阶段。
            self._start_age += dt
            self._still_time = self._still_time + dt if v < 0.045 else 0.0
            if self._start_age > 0.60 or self._pedal_model == "low_gain":
                return
            self._peak = max(self._peak, abs(self._accel))
            if 0.09 < self._accel < 0.34 and 0.004 <= self.last_throttle <= 0.007 and self._peak < 0.4:
                if self._weak_time and abs(self._accel - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = self._accel
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.10 - 1e-6 and 0.010 < v < 0.15:
                self._pedal_model = "low_gain"

        def _drive(self, v, target, dt):
            cfg = self.cfg
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            if self._pedal_model == "low_gain" and (a > 4.25 or af > 4.2):
                self._pedal_model = "emergency_v8"
                self._peak = max(self._peak, abs(a))
            if self._pedal_model == "low_gain":
                self.drive_mode = "emergency_v8_track"
                # 低增益动力系统也使用同一速度上限。接近目标前预先收油。
                lead = self._response_lag + 0.5 * dt
                prediction = v + max(a, 0.0) * lead
                want = clamp(6.0 * (target - prediction - 0.035), -0.8, 3.9)
                # 低驱动力时按速度调整前馈，并预留响应期间的速度变化。
                gain = 21.5 + 34.0 / (1.0 + v) ** 2
                u = (want + 0.21 * v + 0.14) / gain
                u = min(u, self.last_throttle + dt * 0.9)
                if v >= target:
                    u = 0.0
                return clamp(u, 0.0, min(0.23, cfg.MAX_THROTTLE)), 0.0
            # 低速下，实测峰值可滞后约 0.13 秒。先限制给油，再根据反馈缓慢恢复。
            if v < 2.15:
                if measured > 1.15 or (v < 0.045 and (a > 0.16 or (v >= 0.008 and af > 0.09))):
                    self._soft_time = 0.22
                else:
                    self._soft_time = max(0.0, self._soft_time - dt)
            if a >= 3.6 or af >= 3.0:
                self.drive_mode = "emergency_v8_ease"
                return 0.0, 0.0
            if v < 0.045:
                self.drive_mode = "emergency_v8_launch"
                # 持续静止才逐步试探，出现移动立即取消增量。
                extra = min(0.001, 0.0005 * max(0.0, self._still_time - 2.5)) if v < 0.006 else 0.0
                u = cfg.LAUNCH_PEDAL + extra
                if self._soft_time > 0.0:
                    u = min(u, 0.0015)
                return min(u, cfg.MAX_THROTTLE), 0.0
            if v < 2.15 and v < target - 0.4:
                self.drive_mode = "emergency_v8_ramp"
                if self._soft_time > 0.0:
                    u = 0.001 if measured >= 1.4 else 0.0015
                else:
                    # 延迟期间不按速度误差堆叠油门，长帧也限制单帧增幅。
                    rate = clamp(0.006 * (0.70 - measured), -0.010, 0.003)
                    u = clamp(self.last_throttle + rate * min(dt, 0.04), 0.001, 0.0038)
                    if a - af > 0.18 and a > 0.25:
                        u = min(u, 0.0020)
                return min(u, cfg.MAX_THROTTLE), 0.0
            if a >= 2.5 or af >= 2.05:
                self.drive_mode = "emergency_v8_ease"
                return 0.0, 0.0
            self.drive_mode = "emergency_v8_drive"
            blend = smoothstep((v - 1.9) / 0.9)
            cap = cfg.CRAWL_PEDAL + blend * 0.008
            # 预留惯性滑行余量，避免碰到巡航上限后反复断油。
            cruise = max(0.0, target - 0.16)
            desired = clamp(0.85 * (cruise - v), -0.6, cfg.STRAIGHT_ACCEL)
            rate = clamp((0.006 + 0.006 * blend) * (desired - measured), -0.06, 0.014)
            u = min(self.last_throttle, cap) + dt * rate
            if v < target - 0.4:
                u = max(u, 0.0035 if measured < 0.65 else 0.0015)
            if measured > 1.5 or (v < 0.25 and a > 0.4):
                u = min(u, 0.0015)
            if v + 0.22 * max(measured, 0.0) >= cruise:
                u = min(u, self.last_throttle)
            if v >= target:
                u = 0.0
            return clamp(u, 0.0, min(cfg.MAX_THROTTLE, cap)), 0.0

        def _brake_to_point(self, v, d, needed, dt):
            self.drive_mode = "emergency_v8_brake"
            cfg = self.cfg
            weak = self._pedal_model == "low_gain"
            required = clamp(needed, 0.0, 3.7 if weak else 2.2)
            if d <= cfg.STOP_AIM:
                required = max(required, 1.3)
            measured = max(0.0, -self.filtered_accel)
            if weak:
                if self._braking_time > self._response_lag + 0.04 and self.last_brake > 0.10:
                    observed = (-self._accel - 0.2 * v - 0.15) / self.last_brake
                    self._brake_scale += clamp(6.0 * dt, 0.0, 1.0) * (
                        clamp(observed, 6.0, 13.0) - self._brake_scale
                    )
                self._braking_time += dt
                b = clamp((required - 0.2 * v - 0.15) / self._brake_scale, 0.0, 0.39)
            else:
                desired = max(0.0, (required - 0.25) / 42.0)
                rate = clamp(0.16 * (required - measured) + (desired - self.last_brake), -0.42, 0.31)
                b = clamp(self.last_brake + dt * rate, 0.0, 0.095)
                if self._accel < -3.5:
                    b = min(b, 0.35 * self.last_brake)
            return 0.0, min(b, cfg.MAX_BRAKE)

        def _straight_command(self, v, target, dt):
            cfg = self.cfg
            d = self.remaining
            if d is None:
                return 0.0, cfg.MAX_BRAKE
            self._identify(v, dt)
            decel, delay = self.stop_parameters()
            if self._pedal_model == "low_gain" and self.braking:
                delay = max(0.0, delay - self._braking_time)
            margin = d - cfg.STOP_AIM - delay * v
            needed = v * v / (2.0 * max(margin, 0.025))
            # 进入终点制动后锁住油门。低速下瞬时减速或短暂接近零速都不再触发追速。
            if needed >= decel or d <= cfg.STOP_CAPTURE:
                self.braking = True
            if self.braking:
                self.rest = self.rest + dt if v < 0.035 and d > cfg.STOP_CAPTURE else 0.0
                if self.rest >= 0.50:
                    self.creeping = True
                    self.braking = False
                    self.rest = 0.0
                else:
                    _, b = self._brake_to_point(v, d, needed, dt)
                    if self.restricted:
                        b = max(b, clamp((v - target) * 0.25, 0.0, cfg.MAX_BRAKE))
                    return 0.0, b
            if self.restricted:
                self.drive_mode = "emergency_v8_yield"
                return 0.0, clamp((v - target) * 0.25, 0.0, cfg.MAX_BRAKE)
            if self.creeping:
                self.drive_mode = "emergency_v8_creep"
                crawl = min(0.30, max(0.10, 0.65 * (d - 0.09)))
                u = clamp(0.018 * (crawl - v), 0.0, 0.0025)
                if v < 0.035:
                    u = max(u, 0.0015)
                return min(cfg.MAX_THROTTLE, u) if self._accel < 0.55 else 0.0, 0.0
            if v > target + 0.15:
                self.drive_mode = "emergency_v8_trim"
                if min(self._accel, self.filtered_accel) < -1.0:
                    return 0.0, 0.0
                return 0.0, min(0.04, 0.04 * (v - target), self.last_brake + 0.12 * dt, cfg.MAX_BRAKE)
            return self._drive(v, target, dt)


    class Scene04(SceneBase):
        """仅用于起点朝向与车道平行的直道紧急停止场景。"""

        NUMBER = 4
        TITLE = "车辆紧急停止"
        KIND = SceneKind.FOLLOW
        SETTINGS: ClassVar[dict] = {
            "EMERGENCY_GAP": 5.0,
            "HOLD_SECONDS": 5.2,
            "FOLLOW_LATERAL": 2.2,
            "LAUNCH_PEDAL": 0.004,
            "STRAIGHT_SPEED": 3.5,
            "STRAIGHT_ACCEL": 1.15,
            "CRAWL_PEDAL": 0.0085,
            "STOP_AIM": 0.03,
            "STOP_CAPTURE": 0.175,
            "STOP_DELAY": 0.13,
            "STOP_DECEL": 1.05,
        }
        PRECISION_FOLLOW = True
        PEDALS = EmergencyPedals
        LOG_ALL = True

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            # 直道只用纵向制动。末端参考点落到车后时也禁止反向追踪。
            self.pursuit.reset()
            return 0.0

        def _goal_constraint(self, msg, ego_s, speed, goal_dist, target, sim_now):
            cfg = self.cfg
            c = self.longitudinal
            leads = find_leads(msg, self._last_path, ego_s, cfg)
            lead = leads[0] if leads else None
            self._stationary_lead = lead is not None and lead.speed < 0.12
            # 车距使用两车中心实测距离，避免用即将耗尽的参考线长度估算。
            d = goal_dist if goal_dist is not None else math.inf
            if self._stationary_lead:
                center = max(
                    cfg.EMERGENCY_GAP, self._half_length(msg) + (lead.obstacle.length or 4.5) / 2 + 0.12
                )
                # 地图停车点和 5 米中心距可能略有偏差。仅在两者接近时
                # 将预计制动余量向地图点修正几厘米，保留车身安全距离。
                error = lead.gap - center
                bias = 0.0
                if (
                    goal_dist is not None
                    and 0.0 < goal_dist - error <= 0.20
                    and c._pedal_model != "low_gain"
                ):
                    bias = min(
                        0.060,
                        0.42 * (goal_dist - error),
                        center - self._half_length(msg) - (lead.obstacle.length or 4.5) / 2 - 0.12,
                    )
                center -= max(0.0, bias)
                self._last_stopped = (lead.obstacle.pos_x, lead.obstacle.pos_y, center)
                d = min(d, lead.gap - center)
            elif (
                lead is None
                and self._lead_last is not None
                and self._lead_last[2] < 0.12
                and hasattr(self, "_last_stopped")
                and (c.braking or sim_now - self._lead_last[0] <= cfg.FRAME_TTL)
            ):
                # 静止车辆短时漏检时，继续用停车前缓存的位置计算剩余距离。
                ox, oy, center = self._last_stopped
                d = min(d, math.dist(self._prev_position, (ox, oy)) - center)
            if self.hold_start is not None:
                if sim_now - self.hold_start < cfg.HOLD_SECONDS or d <= cfg.STOP_CAPTURE:
                    return 0.0, "hold"
                self.hold_start = None
                self._follow_hold = None
                self._lead_last = None
                c.reset()
            if d <= cfg.STOP_CAPTURE and speed <= 0.045:
                self.hold_start = sim_now
                self._hold_point = self._prev_position
                return 0.0, "hold"
            if (
                lead is not None
                and not self._stationary_lead
                and d > cfg.STOP_CAPTURE
                and c.braking
                and c.remaining is not None
                and d > c.remaining + 0.5
            ):
                # 前车恢复行驶时允许重新跟随，不沿用静止前车的停车锁。
                c.braking = c.creeping = False
                c.rest = c._braking_time = 0.0
            c.remaining = d
            decel, lag = c.stop_parameters()
            limit = stopping_speed(d - cfg.STOP_AIM, decel, lag)
            return min(target, cfg.STRAIGHT_SPEED, max(0.08, limit)), None

        def _follow_constraint(
            self, msg, path, ego_s, speed, target, goal_remaining=None, ignore_static=False
        ):
            # 保留公共前车跟踪、间距突变紧急制动和近距离防碰撞保护。
            cap, wait = super()._follow_constraint(
                msg, path, ego_s, speed, target, goal_remaining, ignore_static
            )
            if self._stationary_lead and not self._urgent:
                # 静止前车已在上一步换算为固定停车点，避免在最后 13 cm 切换制动曲线。
                return target, True
            return cap, wait

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if not forward or self._urgent or target <= 0.0 or c.remaining is None:
                return c.command(speed, 0.0, now, straight=False)
            c.restricted = (
                self._path_source not in ("route", "trajectory")
                or self._dbg["yield"] < self._dbg["goal"] - 1e-6
                or target < self._dbg["follow"] - 1e-6
                or (not self._stationary_lead and waiting)
            )
            return c.command(speed, target, now, straight=True)


    # ================= 第 05 题  直角转弯  [s05_corner.py] =================
    class CornerPedals(BaseLongitudinal):
        """第 05 题独立的起步与弯道控制，不导入其他题。"""

        def _reset_straight(self):
            self._pedal_model = "corner_v9"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0

        def _identify(self, v, dt):
            # 仅低开度下连续、平缓的实测响应才允许提高驱动增益。
            # 单帧微动不足以判定。任何分支都遵守相同的弯道速度约束。
            self._start_age += dt
            self._still_time = self._still_time + dt if v < 0.045 else 0.0
            if self._start_age > 0.60 or self._pedal_model == "low_gain":
                return
            self._peak = max(self._peak, abs(self._accel))
            if 0.09 < self._accel < 0.34 and 0.004 <= self.last_throttle <= 0.007 and self._peak < 0.4:
                if self._weak_time and abs(self._accel - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = self._accel
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and 0.010 < v < 0.15:
                self._pedal_model = "low_gain"

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "corner_v9"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            if measured >= 3.6 or af >= 3.0:
                self.drive_mode = "corner_v9_ease"
                return 0.0, 0.0
            # 初动时预收油。强响应车辆持续小开度，避免脱开后突然重新接合。
            if not weak and v < 0.045:
                self.drive_mode = "corner_v9_launch"
                if a > 0.16 or (v >= 0.008 and af > 0.09):
                    self._soft_time = 0.22
                self._soft_time = max(0.0, self._soft_time - dt)
                extra = min(0.001, 0.0005 * max(0.0, self._still_time - 2.5)) if v < 0.006 else 0.0
                pedal = 0.0015 if self._soft_time > 0 else cfg.LAUNCH_PEDAL + extra
                return min(cfg.MAX_THROTTLE, pedal), 0.0
            # 在正常弯道留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.18
            predicted = v + lead * max(0.0, measured)
            error = target - v
            if error < -0.15 or (self.last_brake > 0 and error < -0.045):
                self.drive_mode = "corner_v9_trim"
                want = min(1.35, 1.1 * max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0), 0.0, 0.12 if weak else 0.04
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.10 * dt)
            if self.last_brake > 0:
                self.drive_mode = "corner_v9_coast"
                return 0.0, 0.0
            if weak:
                self.drive_mode = "corner_v9_track"
                desired = clamp(1.6 * (target - predicted - 0.045), -0.75, 1.15)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(
                    u, 0.0, min(cfg.MAX_THROTTLE, 0.12, self.last_throttle + min(dt, 0.05) * 0.10)
                ), 0.0
            if measured > 1.15:
                self._soft_time = 0.22
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            self.drive_mode = "corner_v9_bend" if self.bending else "corner_v9_drive"
            if self._soft_time > 0.0:
                u = 0.001 if measured >= 1.4 else 0.0015
            else:
                desired = clamp(1.05 * (error - 0.08), -0.65, 0.70)
                rate = clamp(0.006 * (desired - max(af, 0.65 * a)), -0.014, 0.003)
                u = clamp(
                    self.last_throttle + rate * min(dt, 0.04), 0.0006, 0.0038 if v < 2.15 else 0.0045
                )
                if a - af > 0.18 and a > 0.25:
                    u = min(u, 0.002)
            if predicted > target:
                u = min(u, 0.0006)
            if v > target + 0.05:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene05(SceneBase):
        """直角转弯，跟踪赛道中心线并独立规划弯前、弯中和出弯速度。"""

        NUMBER = 5
        TITLE = "直角转弯"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "LATERAL_ACCEL": 1.30,
            "LOOKAHEAD_MIN": 1.55,
            "LOOKAHEAD_GAIN": 0.40,
            "STEERING_RATE": 0.12,
            "LAUNCH_PEDAL": 0.004,
            "CRUISE_SPEED": 2.85,
            "STRAIGHT_SPEED": 2.85,
        }
        PEDALS = CornerPedals
        LOG_ALL = True

        def _base_speed(self, msg, path, ego_s, sim_now):
            # 保留信号、限速和障碍物控制。使用当前路径和全局路线提前看弯，
            # 避免滚动轨迹末端离开弯道时提前加速。
            fresh = self._base_target is None
            target = super()._base_speed(msg, path, ego_s, sim_now)
            if fresh:
                self._bend_until = -math.inf
                self._plan_speed = target
            curvature = path.max_curvature_ahead(ego_s, 10.0, step=1.0)
            if self._measure_path is not path:
                curvature = max(
                    curvature, self._measure_path.max_curvature_ahead(self._measure_s, 10.0, step=1.0)
                )
            if curvature > 0.026 or abs(self.pursuit.last_steering) > 0.105:
                self._bend_until = sim_now + 0.65
            c = self.longitudinal
            c.bending = sim_now <= self._bend_until
            if c.bending:
                cap = min(2.05, math.sqrt(self.cfg.LATERAL_ACCEL / max(curvature, 0.001)))
                target = min(target, cap)
            # 入弯平滑降速，回正后缓升。真实限速与碰撞保护仍可立即降低目标。
            dt = self._frame_dt
            self._plan_speed = clamp(target, self._plan_speed - 0.56 * dt, self._plan_speed + 0.38 * dt)
            return min(self._plan_speed, self._speed_cap, self.cfg.MAX_SPEED, self.cfg.RULE_LIMIT)

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            previous = self.pursuit.last_steering
            steering = super()._steer(msg, path, ego_s, speed, forward, ego_d, parking)
            # 极小半径时用前方切线变化提前转向，缓弯维持原跟踪器输出。
            ref = self._measure_path
            s = self._measure_s
            delta = wrap_angle(ref.smooth_heading(s + 3.58) - ref.smooth_heading(max(0.0, s - 0.42)))
            if forward and abs(delta) > 0.60:
                turn = clamp((abs(delta) - 0.60) / 0.39, 0.0, 1.0)
                if delta > 0:
                    steering = min(steering, -turn)
                else:
                    steering = max(steering, turn)
            step = self.cfg.STEERING_RATE * 30.0 * self._frame_dt
            steering = clamp(steering, previous - step, previous + step)
            self.pursuit.last_steering = steering
            return steering

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            u, b = c.command(speed, target, now, straight=True)
            if target < self._dbg["base"] - 1e-6 and speed > target:
                # 路口、障碍物等外部约束优先于正常弯道的舒适性调节。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b


    # ================= 第 06 题  U型弯  [s06_u_turn.py] =================
    class UTurnPedals(BaseLongitudinal):
        """第 06 题独立的起步与弯道控制，不导入其他题。"""

        def _reset_straight(self):
            self._pedal_model = "uturn_v10"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0

        def _identify(self, v, dt):
            # 仅低开度下连续、平缓的实测响应才允许提高驱动增益。
            # 单帧微动不足以判定。任何分支都遵守相同的弯道速度约束。
            self._start_age += dt
            self._still_time = self._still_time + dt if v < 0.045 else 0.0
            if self._start_age > 0.60 or self._pedal_model == "low_gain":
                return
            self._peak = max(self._peak, abs(self._accel))
            if 0.09 < self._accel < 0.34 and 0.004 <= self.last_throttle <= 0.007 and self._peak < 0.4:
                if self._weak_time and abs(self._accel - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = self._accel
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and 0.010 < v < 0.15:
                self._pedal_model = "low_gain"

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "uturn_v10"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            if measured >= 3.6 or af >= 3.0:
                self.drive_mode = "uturn_v10_ease"
                return 0.0, 0.0
            # 初动时预收油。强响应车辆持续小开度，避免脱开后突然重新接合。
            if not weak and v < 0.045:
                self.drive_mode = "uturn_v10_launch"
                if a > 0.16 or (v >= 0.008 and af > 0.09):
                    self._soft_time = 0.22
                self._soft_time = max(0.0, self._soft_time - dt)
                extra = min(0.001, 0.0005 * max(0.0, self._still_time - 2.5)) if v < 0.006 else 0.0
                pedal = 0.0015 if self._soft_time > 0 else cfg.LAUNCH_PEDAL + extra
                return min(cfg.MAX_THROTTLE, pedal), 0.0
            # 在正常弯道留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.18
            predicted = v + lead * max(0.0, measured)
            error = target - v
            if error < -0.15 or (self.last_brake > 0 and error < -0.045):
                self.drive_mode = "uturn_v10_trim"
                want = min(1.35, 1.1 * max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0), 0.0, 0.12 if weak else 0.04
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.10 * dt)
            if self.last_brake > 0:
                self.drive_mode = "uturn_v10_coast"
                return 0.0, 0.0
            if weak:
                self.drive_mode = "uturn_v10_track"
                desired = clamp(1.6 * (target - predicted - 0.045), -0.75, 1.15)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(
                    u, 0.0, min(cfg.MAX_THROTTLE, 0.12, self.last_throttle + min(dt, 0.05) * 0.10)
                ), 0.0
            if measured > 1.15:
                self._soft_time = 0.22
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            self.drive_mode = "uturn_v10_bend" if self.bending else "uturn_v10_drive"
            if self._soft_time > 0.0:
                u = 0.001 if measured >= 1.4 else 0.0015
            else:
                desired = clamp(1.05 * (error - 0.08), -0.65, 0.70)
                rate = clamp(0.006 * (desired - max(af, 0.65 * a)), -0.014, 0.003)
                u = clamp(
                    self.last_throttle + rate * min(dt, 0.04), 0.0006, 0.0038 if v < 2.15 else 0.0058
                )
                if a - af > 0.18 and a > 0.25:
                    u = min(u, 0.002)
            if predicted > target:
                u = min(u, 0.0006)
            if v > target + 0.05:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene06(SceneBase):
        """U型弯，跟踪赛道中心线并独立规划弯前、弯中和出弯速度。"""

        NUMBER = 6
        TITLE = "U型弯"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "LATERAL_ACCEL": 1.30,
            "STEERING_RATE": 0.065,
            "LAUNCH_PEDAL": 0.004,
            "CRUISE_SPEED": 3.40,
            "STRAIGHT_SPEED": 3.40,
        }
        PEDALS = UTurnPedals
        LOG_ALL = True

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            yaw = ego_yaw(msg)
            if fresh:
                self._bend_cap = self.cfg.CRUISE_SPEED
                self._entry_yaw = None
                self._clear_time = 0.0
            dt = self._frame_dt
            # 局部轨迹优先，辅以长路线的切线变化。长缓弯按较高速度通过。
            curve = path.max_curvature_ahead(ego_s, 12.0, step=1.5)
            if self._measure_path is not path:
                curve = max(
                    curve, self._measure_path.max_curvature_ahead(self._measure_s, 12.0, step=1.5)
                )
            steering = abs(self.pursuit.last_steering)
            if curve > 0.013 or steering > 0.062:
                if self._entry_yaw is None:
                    self._entry_yaw = yaw
                self._clear_time = 0.0
                # 同一段 U 弯只收紧限速，防止轨迹采样的曲率波动导致反复补油。
                tight = clamp((curve - 0.024) / 0.028, 0.0, 1.0)
                bend_limit = min(
                    3.18 - 0.82 * tight, math.sqrt(self.cfg.LATERAL_ACCEL / max(curve, 0.001))
                )
                self._bend_cap = min(self._bend_cap, bend_limit)
            elif self._entry_yaw is not None:
                self._clear_time += dt
                # 跨越 ±π 时仍按最短角差判断掉头。短暂近似直线不视为出弯。
                turned = abs(wrap_angle(yaw - self._entry_yaw))
                if self._clear_time >= (0.65 if turned > math.radians(155) else 2.0):
                    self._entry_yaw = None
                    self._bend_cap = self.cfg.CRUISE_SPEED
            self.longitudinal.bending = self._entry_yaw is not None
            target = min(cap, self._bend_cap)
            # 直接在弯中启动或切题时，首帧就采用当前路段的速度上限。
            self._plan_speed = (
                target
                if fresh
                else clamp(target, self._plan_speed - 0.44 * dt, self._plan_speed + 0.34 * dt)
            )
            return min(self._plan_speed, self._speed_cap, self.cfg.MAX_SPEED, self.cfg.RULE_LIMIT)

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            # 只对最终转向限一次变化率。先从前方切线估计曲率，再修正横向和航向误差。
            # 所有角差都折回 [-π, π]，跨越 -180° 不应导致反打方向。
            ref, s = self._measure_path, self._measure_s
            lo, hi = max(0.0, s - 1.5), min(ref.length, s + 2.5)
            curvature = 0.0
            if hi - lo >= 2.0:
                curvature = wrap_angle(ref.smooth_heading(hi) - ref.smooth_heading(lo)) / (hi - lo)
            heading = ref.smooth_heading(s, half=1.35)
            err = wrap_angle(ego_yaw(msg) - heading)
            steer = clamp(-4.05 * curvature + 2.75 * err + 0.62 * ego_d, -1.0, 1.0)
            if (
                path.length - ego_s < 0.40
                and self._goal_dist is not None
                and abs(self._goal_dist) < 1.2
            ):
                steer = 0.0
            step = self.cfg.STEERING_RATE * 30 * self._frame_dt
            prev = self.pursuit.last_steering
            steer = clamp(steer, prev - step, prev + step)
            self.pursuit.last_steering = steer
            return steer

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            u, b = c.command(speed, target, now, straight=True)
            if target < self._dbg["base"] - 1e-6 and speed > target:
                # 路口、障碍物等外部约束优先于正常弯道的舒适性调节。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b


    # ================= 第 07 题  连续转弯  [s07_bends.py] =================
    class BendPedals(BaseLongitudinal):
        """第 07 题独立的起步与弯道控制，不导入其他题。"""

        def _reset_straight(self):
            self._pedal_model = "bends_v11"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0

        def _identify(self, v, dt):
            # 仅低开度下连续、平缓的实测响应才允许提高驱动增益。
            # 单帧微动不足以判定。任何分支都遵守相同的弯道速度约束。
            self._start_age += dt
            self._still_time = self._still_time + dt if v < 0.045 else 0.0
            if self._start_age > 0.60 or self._pedal_model == "low_gain":
                return
            self._peak = max(self._peak, abs(self._accel))
            if 0.09 < self._accel < 0.34 and 0.004 <= self.last_throttle <= 0.007 and self._peak < 0.4:
                if self._weak_time and abs(self._accel - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = self._accel
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and 0.010 < v < 0.15:
                self._pedal_model = "low_gain"

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "bends_v11"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            if measured >= 3.6 or af >= 3.0:
                self.drive_mode = "bends_v11_ease"
                return 0.0, 0.0
            # 初动时预收油。强响应车辆持续小开度，避免脱开后突然重新接合。
            if not weak and v < 0.045:
                self.drive_mode = "bends_v11_launch"
                if a > 0.16 or (v >= 0.008 and af > 0.09):
                    self._soft_time = 0.22
                self._soft_time = max(0.0, self._soft_time - dt)
                extra = min(0.001, 0.0005 * max(0.0, self._still_time - 2.5)) if v < 0.006 else 0.0
                pedal = 0.0015 if self._soft_time > 0 else cfg.LAUNCH_PEDAL + extra
                return min(cfg.MAX_THROTTLE, pedal), 0.0
            # 在正常弯道留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.18
            predicted = v + lead * max(0.0, measured)
            error = target - v
            if error < -0.15 or (self.last_brake > 0 and error < -0.045):
                self.drive_mode = "bends_v11_trim"
                want = min(1.35, 1.1 * max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0), 0.0, 0.12 if weak else 0.04
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.10 * dt)
            if self.last_brake > 0:
                self.drive_mode = "bends_v11_coast"
                return 0.0, 0.0
            if weak:
                self.drive_mode = "bends_v11_track"
                desired = clamp(1.6 * (target - predicted - 0.045), -0.75, 1.15)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(
                    u, 0.0, min(cfg.MAX_THROTTLE, 0.12, self.last_throttle + min(dt, 0.05) * 0.10)
                ), 0.0
            if measured > 1.15:
                self._soft_time = 0.22
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            self.drive_mode = "bends_v11_bend" if self.bending else "bends_v11_drive"
            if self._soft_time > 0.0:
                u = 0.001 if measured >= 1.4 else 0.0015
            else:
                desired = clamp(1.05 * (error - 0.08), -0.65, 0.70)
                rate = clamp(0.006 * (desired - max(af, 0.65 * a)), -0.014, 0.003)
                u = clamp(
                    self.last_throttle + rate * min(dt, 0.04), 0.0006, 0.0038 if v < 2.15 else 0.0058
                )
                if a - af > 0.18 and a > 0.25:
                    u = min(u, 0.002)
            if predicted > target:
                u = min(u, 0.0006)
            if v > target + 0.05:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene07(SceneBase):
        """连续转弯，跟踪赛道中心线并独立规划弯前、弯中和出弯速度。"""

        NUMBER = 7
        TITLE = "连续转弯"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "LATERAL_ACCEL": 1.30,
            "STEERING_RATE": 0.07,
            "LAUNCH_PEDAL": 0.004,
            "CRUISE_SPEED": 3.05,
            "STRAIGHT_SPEED": 3.05,
        }
        PEDALS = BendPedals
        LOG_ALL = True

        @staticmethod
        def _preview(ref, s):
            """按弧长依次看前方各小段，左右弯的转角不能相互抵消。"""
            peak = 0.0
            direction = 0
            reversing = False
            stop = min(ref.length, s + 14.0)
            while s < stop:
                lo, hi = max(0.0, s - 1.8), min(ref.length, s + 1.8)
                if hi - lo > 1.2:
                    k = wrap_angle(ref.smooth_heading(hi) - ref.smooth_heading(lo)) / (hi - lo)
                    peak = max(peak, abs(k))
                    if abs(k) > 0.024:
                        turn = 1 if k > 0 else -1
                        if direction and direction != turn:
                            reversing = True
                        direction = turn
                s += 1.4
            return peak, reversing

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            if fresh:
                self._bend_cap = self.cfg.CRUISE_SPEED
                self._exit_distance = 0.0
            curve, reverse_curve = self._preview(path, ego_s)
            if self._measure_path is not path:
                other, change = self._preview(self._measure_path, self._measure_s)
                curve = max(curve, other)
                reverse_curve |= change
            dt = self._frame_dt
            # 换向点转角会短时过零。必须看到前方变直、方向回正且已走过一段直路才恢复巡航。
            if curve > 0.020 or abs(self.pursuit.last_steering) > 0.095:
                self._exit_distance = 0.0
                limit = 2.70 - 0.45 * clamp((curve - 0.025) / 0.040, 0.0, 1.0)
                if reverse_curve:
                    limit = min(limit, 2.25)
                self._bend_cap = min(
                    self._bend_cap, limit, math.sqrt(self.cfg.LATERAL_ACCEL / max(curve, 0.001))
                )
            elif self._bend_cap < self.cfg.CRUISE_SPEED:
                self._exit_distance += abs(msg.main_vehicle.speed) * dt
                if self._exit_distance >= 3.0:
                    self._bend_cap = self.cfg.CRUISE_SPEED
            self.longitudinal.bending = self._bend_cap < self.cfg.CRUISE_SPEED
            target = min(cap, self._bend_cap)
            self._plan_speed = (
                target
                if fresh
                else clamp(target, self._plan_speed - 0.42 * dt, self._plan_speed + 0.30 * dt)
            )
            return min(self._plan_speed, self._speed_cap, self.cfg.MAX_SPEED, self.cfg.RULE_LIMIT)

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            # 有符号曲率用于转向。左右换向时先回正，再逐渐转向另一侧。
            ref, s = self._measure_path, self._measure_s
            lo, hi = max(0.0, s - 1.25), min(ref.length, s + 2.35)
            curvature = 0.0
            if hi - lo >= 1.8:
                curvature = wrap_angle(ref.smooth_heading(hi) - ref.smooth_heading(lo)) / (hi - lo)
            heading = ref.smooth_heading(s, half=1.25)
            err = wrap_angle(ego_yaw(msg) - heading)
            desired = clamp(-4.05 * curvature + 2.8 * err + 0.66 * ego_d, -1.0, 1.0)
            if path.length - ego_s < 0.4 and self._goal_dist is not None and abs(self._goal_dist) < 1.2:
                desired = 0.0
            step = self.cfg.STEERING_RATE * 30 * self._frame_dt
            prev = self.pursuit.last_steering
            steer = clamp(desired, prev - step, prev + step)
            self.pursuit.last_steering = steer
            return steer

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            u, b = c.command(speed, target, now, straight=True)
            if target < self._dbg["base"] - 1e-6 and speed > target:
                # 路口、障碍物等外部约束优先于正常弯道的舒适性调节。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b


    # ================= 第 08 题  环形转弯  [s08_loop.py] =================
    class LoopPedals(BaseLongitudinal):
        """第 08 题独立的起步与弯道控制，不导入其他题。"""

        def _reset_straight(self):
            self._pedal_model = "loop_v12"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0

        def _identify(self, v, dt):
            # 仅低开度下连续、平缓的实测响应才允许提高驱动增益。
            # 单帧微动不足以判定。任何分支都遵守相同的弯道速度约束。
            self._start_age += dt
            self._still_time = self._still_time + dt if v < 0.045 else 0.0
            if self._start_age > 0.60 or self._pedal_model == "low_gain":
                return
            self._peak = max(self._peak, abs(self._accel))
            if 0.07 < self._accel < 0.34 and 0.0035 <= self.last_throttle <= 0.007 and self._peak < 0.4:
                if self._weak_time and abs(self._accel - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = self._accel
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and 0.009 < v < 0.15:
                self._pedal_model = "low_gain"

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "loop_v12"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            if measured >= 3.35 or af >= 2.75:
                self.drive_mode = "loop_v12_ease"
                return 0.0, 0.0
            # 初动时预收油。强响应车辆持续小开度，避免脱开后突然重新接合。
            if not weak and v < 0.045:
                self.drive_mode = "loop_v12_launch"
                if a > 0.16 or (v >= 0.008 and af > 0.09):
                    self._soft_time = 0.22
                self._soft_time = max(0.0, self._soft_time - dt)
                extra = min(0.001, 0.0005 * max(0.0, self._still_time - 2.5)) if v < 0.006 else 0.0
                pedal = 0.0015 if self._soft_time > 0 else cfg.LAUNCH_PEDAL + extra
                return min(cfg.MAX_THROTTLE, pedal), 0.0
            # 在正常弯道留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.18
            predicted = v + lead * max(0.0, measured)
            error = target - v
            if error < -0.24 or (self.last_brake > 0 and error < -0.045):
                self.drive_mode = "loop_v12_trim"
                want = min(1.35, 1.1 * max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0), 0.0, 0.12 if weak else 0.04
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.10 * dt)
            if self.last_brake > 0:
                self.drive_mode = "loop_v12_coast"
                return 0.0, 0.0
            # 仅经持续低增益响应确认的模型使用常规开度。
            if weak:
                self.drive_mode = "loop_v12_track"
                desired = clamp(1.5 * (target - predicted - 0.025), -0.7, 1.55)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(u, 0.0, min(cfg.MAX_THROTTLE, 0.14, self.last_throttle + dt * 0.13)), 0.0

            # 先在小开度下建立牵引，防止时延期间油门累积。加速度突升时优先卸力。
            if measured > 1.75 or (v < 0.35 and a > 0.8):
                self._soft_time = 0.16
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            if self._soft_time > 0:
                self.drive_mode = "loop_v12_soft"
                return min(cfg.MAX_THROTTLE, 0.0012), 0.0

            # 连续驱动。随车速逐步放宽允许开度，接近巡航后停止追逐微小速度差。
            reserve = clamp((v - 1.32) / 2.65, 0.0, 1.0)
            upper = 0.0044 + reserve * 0.026
            if v < 0.8:
                upper = cfg.LAUNCH_PEDAL
            near = target - predicted
            self.drive_mode = "loop_v12_cruise" if abs(near) < 0.20 else "loop_v12_ramp"
            desired = clamp(1.35 * (near - 0.03), -0.65, 1.40)
            if 0 <= near < 0.15 and abs(af) < 0.09:
                desired = 0.0
            response = max(af, 0.60 * a) if a > 0.20 else af
            rate = clamp(
                (0.006 + 0.022 * reserve) * (desired - response),
                -0.018 - 0.046 * reserve,
                0.0045 + 0.016 * reserve,
            )
            u = clamp(self.last_throttle + rate * dt, 0.0008, upper)
            if a - af > 0.40 and a > 0.60:
                u = min(u, max(0.0015, self.last_throttle * 0.65))
            if near < -0.045:
                u = min(u, 0.0008)
            if v > target + 0.14:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene08(SceneBase):
        """长弧优先保持巡航，只有曲率明显增大时才提前减速。"""

        NUMBER = 8
        TITLE = "环形转弯"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "LOOKAHEAD_MIN": 1.2,
            "LOOKAHEAD_GAIN": 0.40,
            "STEERING_RATE": 0.105,
            "LAUNCH_PEDAL": 0.0036,
            "CRUISE_SPEED": 4.90,
            "STRAIGHT_SPEED": 4.90,
            "LATERAL_ACCEL": 2.25,
        }
        PEDALS = LoopPedals
        LOG_ALL = True

        @staticmethod
        def _curve_limit(path, s, budget, limit):
            # 按弧长估计曲率，使用较缓的进弯减速度，给车辆留出滑行距离。
            for i in range(11):
                pos = s + i * 1.5
                if pos > path.length:
                    break
                lo, hi = max(0.0, pos - 1.9), min(path.length, pos + 1.9)
                if hi - lo < 1.8:
                    continue
                k = abs(wrap_angle(path.smooth_heading(hi) - path.smooth_heading(lo))) / (hi - lo)
                if k > 1e-4:
                    limit = min(limit, math.sqrt(budget / k + 2 * 0.45 * max(0.0, pos - s - 2.0)))
            return limit

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            budget = self.cfg.LATERAL_ACCEL
            cap = self._curve_limit(path, ego_s, budget, cap)
            if self._measure_path is not path:
                cap = self._curve_limit(self._measure_path, self._measure_s, budget, cap)
            # 只平滑本题的巡航指令。路牌限速和后续的避障约束仍然优先。
            dt = self._frame_dt
            self._plan_speed = (
                cap if fresh else clamp(cap, self._plan_speed - 0.55 * dt, self._plan_speed + 0.32 * dt)
            )
            return min(self._plan_speed, self._speed_cap, self.cfg.RULE_LIMIT, self.cfg.MAX_SPEED)

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            u, b = c.command(speed, target, now, straight=True)
            if target < self._dbg["base"] - 1e-6 and speed > target:
                # 路口、障碍物等外部约束优先于正常弯道的舒适性调节。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b


    # ================= 第 09 题  限速行驶  [s09_speed_limit.py] =================
    class LimitPedals(BaseLongitudinal):
        """第 09 题独立的起步和巡航控制，不导入其他题。"""

        def reset(self):
            super().reset()
            self._can_boost = False

        def _reset_straight(self):
            self._pedal_model = "limit_v15"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0
            self._coast_time = 0.0
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._launch_complete = False

            self._probing = False
            self._probe_done = False
            self._probe_time = 0.0

        def _identify(self, v, dt):
            # 静摩擦附近也可能出现持续小加速度。用一次小幅增量验证响应后才允许常规油门。
            self._start_age += dt
            if self._pedal_model == "low_gain" or self._probe_done:
                return
            a = self._accel
            self._peak = max(self._peak, abs(a))
            if not self._can_boost or self._peak > 0.28 or self._start_age > 1.4 or v >= 0.18:
                self._probe_done = True
                self._probing = False
                return
            if self._probing:
                self._probe_time += dt
                if self._probe_time >= 0.42:
                    self._probing = False
                    self._probe_done = True
                    if 0.015 <= a - self._weak_start <= 0.065 and 0.08 <= a < 0.18:
                        self._pedal_model = "low_gain"
                return
            if self._start_age > 0.65:
                self._probe_done = True
                return
            if 0.060 < a < 0.14 and 0.0034 <= self.last_throttle <= 0.0036:
                if self._weak_time and abs(a - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = a
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and v > 0.009:
                self._probing = True

        def _update_launch(self, v, error, weak, dt):
            # 低速抖动不等于起步成功。退出、重新启动使用不同的速度阈值。
            if weak or not self._can_boost or error < 0.55:
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
                self._launch_complete = True
                return
            if v >= (2.05 if self._assist else 0.90):
                self._launch_complete = True
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            elif v < 0.50:
                self._still_time += dt
                if self._still_time >= 0.85:
                    self._assist = True
                    self._launch_complete = False
            else:
                self._still_time = 0.0

        def _launch(self, measured, dt):
            # 起步阶段不以单帧的轻微移动触发降油。迟迟没有建立牵引时缓增开度。
            base = self.cfg.LAUNCH_PEDAL
            self.drive_mode = "limit_v15_assist" if self._assist else "limit_v15_launch"
            if self._assist:
                # 只在持续低速且允许通行时补偿动力死区，车速开始上升后仍维持牵引。
                rate = clamp(0.0011 * (0.58 - self.filtered_accel), -0.0018, 0.00036)
                self._launch_level = clamp(self._launch_level + rate * dt, 0.0023, 0.0048)
            if measured >= 1.45:
                self.drive_mode = "limit_v15_soft"
                self._launch_level = base
                return min(self.cfg.MAX_THROTTLE, 0.0013)
            if measured > 0.75 and not self._assist:
                self.drive_mode = "limit_v15_soft"
                return min(self.cfg.MAX_THROTTLE, base, max(0.0020, self.last_throttle - 0.004 * dt))
            # 发生明显加速并收油后，平滑恢复到维持牵引所需的开度。
            pedal = self._launch_level
            if self._last_speed is not None and self.last_throttle < pedal:
                pedal = min(pedal, self.last_throttle + 0.006 * dt)
            return min(self.cfg.MAX_THROTTLE, pedal)

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "limit_v15"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            # 仅在普通巡航超目标时等待滑行响应，外部限速及避障由场景优先处理。
            error = target - v
            self._coast_time = self._coast_time + dt if error < -0.14 else 0.0
            self._update_launch(v, error, weak, dt)
            if measured >= 3.1 or af >= 2.35:
                self.drive_mode = "limit_v15_ease"
                return 0.0, 0.0
            if self._probing and error >= 0.55:
                self.drive_mode = "limit_v15_probe"
                return min(cfg.MAX_THROTTLE, cfg.LAUNCH_PEDAL + 0.0007), 0.0
            if not weak and not self._launch_complete and self._can_boost:
                return self._launch(measured, dt), 0.0
            # 接近限速时留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.26
            predicted = v + lead * max(0.0, measured)
            if error < -0.24 or (self.last_brake > 0 and error < -0.045):
                if error > -1.8 and self.last_brake <= 0 and self._coast_time < 0.35:
                    self.drive_mode = "limit_v15_coast"
                    return 0.0, 0.0
                self.drive_mode = "limit_v15_trim"
                want = min(1.05, max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0), 0.0, 0.065 if weak else 0.016
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.055 * dt)
            if self.last_brake > 0:
                self.drive_mode = "limit_v15_coast"
                return 0.0, 0.0
            # 仅经持续低增益响应确认的模型使用常规开度。
            if weak:
                self.drive_mode = "limit_v15_track"
                desired = clamp(1.5 * (target - predicted - 0.025), -0.7, 1.0)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(u, 0.0, min(cfg.MAX_THROTTLE, 0.10, self.last_throttle + dt * 0.085)), 0.0

            if target <= 1.75:
                # 极低限速时保留踏板响应时间，低速恢复牵引时避免大幅补油。
                self.drive_mode = "limit_v15_crawl"
                if predicted >= target or measured > 1.05:
                    return min(cfg.MAX_THROTTLE, 0.00018), 0.0
                demand = clamp(0.85 * (target - predicted - 0.06), -0.25, 0.36)
                rate = clamp(0.0022 * (demand - af), -0.0035, 0.0010)
                pedal = clamp(self.last_throttle + rate * dt, 0.00018, 0.0048)
                return min(cfg.MAX_THROTTLE, pedal), 0.0

            # 先在小开度下建立牵引，防止时延期间油门累积。加速度突升时优先卸力。
            if measured > 1.30 or (v < 0.35 and a > 0.8):
                self._soft_time = 0.16
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            if self._soft_time > 0:
                self.drive_mode = "limit_v15_soft"
                return min(cfg.MAX_THROTTLE, 0.0012), 0.0

            # 连续驱动。随车速逐步放宽允许开度，接近巡航后停止追逐微小速度差。
            reserve = clamp((v - 1.45) / 1.70, 0.0, 1.0)
            upper = 0.0040 + reserve * 0.0050
            if v < 0.8:
                upper = cfg.LAUNCH_PEDAL
            near = target - predicted
            self.drive_mode = "limit_v15_cruise" if abs(near) < 0.20 else "limit_v15_drive"
            desired = clamp(1.10 * (near - 0.05), -0.60, 0.72)
            if 0 <= near < 0.09 and abs(af) < 0.09:
                desired = 0.0
            response = max(af, 0.60 * a) if a > 0.20 else af
            rate = clamp(
                (0.006 + 0.004 * reserve) * (desired - response),
                -0.015 - 0.010 * reserve,
                0.0030 + 0.002 * reserve,
            )
            u = clamp(self.last_throttle + rate * dt, 0.00065, upper)
            if a - af > 0.40 and a > 0.60:
                u = min(u, max(0.0015, self.last_throttle * 0.65))
            if near < -0.045:
                u = min(u, 0.00065)
            if v > target + 0.07:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene09(SceneBase):
        """直路平稳巡航。用已识别的限速牌位置提前留出减速距离。"""

        NUMBER = 9
        TITLE = "限速行驶"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "LAUNCH_PEDAL": 0.0035,
            "CRUISE_SPEED": 3.20,
            "STRAIGHT_SPEED": 3.20,
            "LIMIT_SCENE_STARTUP": 3.20,
            "SPEED_LIMIT_MARGIN": 0.80,
            "REACTION_TIME": 0.28,
        }
        SPEED_SIGN = True
        PEDALS = LimitPedals
        LOG_ALL = True

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            # 共享引擎处理 km/h 换算、限速生效和标牌暂时丢失。
            # 这里按较缓的减速度提前滑行，留出车头、响应延迟和速度跟踪余量。
            ref, s = self._measure_path, self._measure_s
            front = self._half_length(msg) + 1.5 + 0.45 * abs(msg.main_vehicle.speed)
            for x, y, value in self._speed_signs.values():
                ds, side = ref.nearby(x, y, s, ahead=120.0)
                if ds <= 0.0 or abs(side) > 8.0:
                    continue
                safe = value - min(value * 0.15, self.cfg.SPEED_LIMIT_MARGIN)
                remaining = max(0.0, ds - front)
                cap = min(cap, math.sqrt(safe * safe + 2 * 0.20 * remaining))
            # 很低的限速下，给延迟和速度量化多留一段余量。
            cap -= min(0.14 * cap, max(0.0, 1.8 - cap) * 0.25)
            # 提高限速后逐步恢复，限速降低立即服从当前上界。
            self._planned_speed = (
                cap if fresh else min(cap, self._planned_speed + 0.35 * self._frame_dt)
            )
            return self._planned_speed

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            c._can_boost = (
                not waiting
                and self._path_source in ("trajectory", "route")
                and target >= 0.85
                and target >= self._dbg["base"] - 1e-6
            )
            u, b = c.command(speed, target, now, straight=True)
            if target < self._dbg["base"] - 1e-6 and speed > target:
                # 保留跟车、避障和路口停车约束的优先级。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            if speed >= target + 0.04:
                return 0.0, b
            return u, b


    # ================= 第 10 题  匝道行驶  [s10_ramp.py] =================
    class RampPedals(BaseLongitudinal):
        """第 10 题独立的起步与弯道控制，不导入其他题。"""

        def reset(self):
            super().reset()
            self._can_boost = False

        def _reset_straight(self):
            self._pedal_model = "ramp_v14"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0
            self._coast_time = 0.0
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._launch_complete = False

            self._probing = False
            self._probe_done = False
            self._probe_time = 0.0

        def _identify(self, v, dt):
            # 静摩擦附近也可能出现持续小加速度。用一次小幅增量验证响应后才允许常规油门。
            self._start_age += dt
            if self._pedal_model == "low_gain" or self._probe_done:
                return
            a = self._accel
            self._peak = max(self._peak, abs(a))
            if not self._can_boost or self._peak > 0.28 or self._start_age > 1.4 or v >= 0.18:
                self._probe_done = True
                self._probing = False
                return
            if self._probing:
                self._probe_time += dt
                if self._probe_time >= 0.42:
                    self._probing = False
                    self._probe_done = True
                    if 0.015 <= a - self._weak_start <= 0.065 and 0.08 <= a < 0.18:
                        self._pedal_model = "low_gain"
                return
            if self._start_age > 0.65:
                self._probe_done = True
                return
            if 0.060 < a < 0.14 and 0.0034 <= self.last_throttle <= 0.0036:
                if self._weak_time and abs(a - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = a
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and v > 0.009:
                self._probing = True

        def _update_launch(self, v, error, weak, dt):
            # 低速抖动不等于起步成功。退出、重新启动使用不同的速度阈值。
            if weak or not self._can_boost or error < 0.55:
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
                self._launch_complete = True
                return
            if v >= (2.05 if self._assist else 0.90):
                self._launch_complete = True
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            elif v < 0.50:
                self._still_time += dt
                if self._still_time >= 0.85:
                    self._assist = True
                    self._launch_complete = False
            else:
                self._still_time = 0.0

        def _launch(self, measured, dt):
            # 起步阶段不以单帧的轻微移动触发降油。迟迟没有建立牵引时缓增开度。
            base = self.cfg.LAUNCH_PEDAL
            self.drive_mode = "ramp_v14_assist" if self._assist else "ramp_v14_launch"
            if self._assist:
                # 只在持续低速且允许通行时补偿动力死区，车速开始上升后仍维持牵引。
                rate = clamp(0.0011 * (0.58 - self.filtered_accel), -0.0018, 0.00042)
                self._launch_level = clamp(self._launch_level + rate * dt, 0.0023, 0.0052)
            if measured >= 1.45:
                self.drive_mode = "ramp_v14_soft"
                self._launch_level = base
                return min(self.cfg.MAX_THROTTLE, 0.0013)
            if measured > 0.75 and not self._assist:
                self.drive_mode = "ramp_v14_soft"
                return min(self.cfg.MAX_THROTTLE, base, max(0.0020, self.last_throttle - 0.004 * dt))
            # 发生明显加速并收油后，平滑恢复到维持牵引所需的开度。
            pedal = self._launch_level
            if self._last_speed is not None and self.last_throttle < pedal:
                pedal = min(pedal, self.last_throttle + 0.006 * dt)
            return min(self.cfg.MAX_THROTTLE, pedal)

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "ramp_v14"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            # 仅在普通巡航超目标时等待滑行响应，外部限速及避障由场景优先处理。
            error = target - v
            self._coast_time = self._coast_time + dt if error < -0.14 else 0.0
            self._update_launch(v, error, weak, dt)
            if measured >= 3.1 or af >= 2.35:
                self.drive_mode = "ramp_v14_ease"
                return 0.0, 0.0
            if self._probing and error >= 0.55:
                self.drive_mode = "ramp_v14_probe"
                return min(cfg.MAX_THROTTLE, cfg.LAUNCH_PEDAL + 0.0007), 0.0
            if not weak and not self._launch_complete and self._can_boost:
                return self._launch(measured, dt), 0.0
            # 在正常弯道留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.18
            predicted = v + lead * max(0.0, measured)
            if error < -0.24 or (self.last_brake > 0 and error < -0.045):
                if error > -1.8 and self.last_brake <= 0 and self._coast_time < 0.35:
                    self.drive_mode = "ramp_v14_coast"
                    return 0.0, 0.0
                self.drive_mode = "ramp_v14_trim"
                want = min(1.05, max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0), 0.0, 0.065 if weak else 0.016
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.055 * dt)
            if self.last_brake > 0:
                self.drive_mode = "ramp_v14_coast"
                return 0.0, 0.0
            # 仅经持续低增益响应确认的模型使用常规开度。
            if weak:
                self.drive_mode = "ramp_v14_track"
                desired = clamp(1.5 * (target - predicted - 0.025), -0.7, 1.0)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(u, 0.0, min(cfg.MAX_THROTTLE, 0.10, self.last_throttle + dt * 0.085)), 0.0

            # 先在小开度下建立牵引，防止时延期间油门累积。加速度突升时优先卸力。
            if measured > 1.30 or (v < 0.35 and a > 0.8):
                self._soft_time = 0.16
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            if self._soft_time > 0:
                self.drive_mode = "ramp_v14_soft"
                return min(cfg.MAX_THROTTLE, 0.0012), 0.0

            # 连续驱动。随车速逐步放宽允许开度，接近巡航后停止追逐微小速度差。
            reserve = clamp((v - 1.45) / 1.70, 0.0, 1.0)
            upper = 0.0040 + reserve * 0.0050
            if v < 0.8:
                upper = cfg.LAUNCH_PEDAL
            near = target - predicted
            self.drive_mode = "ramp_v14_cruise" if abs(near) < 0.20 else "ramp_v14_drive"
            desired = clamp(1.10 * (near - 0.05), -0.60, 0.85)
            if 0 <= near < 0.09 and abs(af) < 0.09:
                desired = 0.0
            response = max(af, 0.60 * a) if a > 0.20 else af
            rate = clamp(
                (0.006 + 0.004 * reserve) * (desired - response),
                -0.015 - 0.010 * reserve,
                0.0030 + 0.002 * reserve,
            )
            u = clamp(self.last_throttle + rate * dt, 0.00065, upper)
            if a - af > 0.40 and a > 0.60:
                u = min(u, max(0.0015, self.last_throttle * 0.65))
            if near < -0.045:
                u = min(u, 0.00065)
            if v > target + 0.14:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene10(SceneBase):
        """匝道入口提前看弯，缓弯保持速度，避免目标变化触发反复制动。"""

        NUMBER = 10
        TITLE = "匝道行驶"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "CLEAR_SECONDS": 0.45,
            "LATERAL_ACCEL": 1.5,
            "LAUNCH_PEDAL": 0.0035,
            "CRUISE_SPEED": 3.45,
            "STRAIGHT_SPEED": 3.45,
        }
        CROSSING = True
        PEDALS = RampPedals
        LOG_ALL = True

        @staticmethod
        def _curve_limit(path, s, budget, limit):
            # 按弧长估计曲率，使用较缓的进弯减速度，给车辆留出滑行距离。
            for i in range(11):
                pos = s + i * 1.5
                if pos > path.length:
                    break
                lo, hi = max(0.0, pos - 1.9), min(path.length, pos + 1.9)
                if hi - lo < 1.8:
                    continue
                k = abs(wrap_angle(path.smooth_heading(hi) - path.smooth_heading(lo))) / (hi - lo)
                if k > 1e-4:
                    limit = min(limit, math.sqrt(budget / k + 2 * 0.36 * max(0.0, pos - s - 2.0)))
            return limit

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            budget = self.cfg.LATERAL_ACCEL
            cap = self._curve_limit(path, ego_s, budget, cap)
            if self._measure_path is not path:
                cap = self._curve_limit(self._measure_path, self._measure_s, budget, cap)
            # 只平滑本题的巡航指令。路牌限速和后续的避障约束仍然优先。
            dt = self._frame_dt
            self._plan_speed = (
                cap if fresh else clamp(cap, self._plan_speed - 0.40 * dt, self._plan_speed + 0.28 * dt)
            )
            return min(self._plan_speed, self._speed_cap, self.cfg.RULE_LIMIT, self.cfg.MAX_SPEED)

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            c._can_boost = (
                not waiting
                and not self._urgent
                and self._path_source in ("trajectory", "route")
                and target >= 1.5
                and target >= self._dbg["base"] - 1e-6
            )
            u, b = c.command(speed, target, now, straight=True)
            constrained = target < self._dbg["base"] - 1e-6 or self._speed_cap < self.cfg.CRUISE_SPEED
            if constrained and speed > target:
                # 路口、障碍物等外部约束优先于正常弯道的舒适性调节。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b


    # ================= 第 11 题  车辆变道  [s11_lane_change.py] =================
    class ChangePedals(BaseLongitudinal):
        """第 11 题独立的起步与变道控制，不导入其他题。"""

        def reset(self):
            super().reset()
            self._can_boost = False

        def _reset_straight(self):
            self._pedal_model = "change_v16"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0
            self._coast_time = 0.0
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._launch_complete = False

            self._probing = False
            self._probe_done = False
            self._probe_time = 0.0

        def _identify(self, v, dt):
            # 静摩擦附近也可能出现持续小加速度。用一次小幅增量验证响应后才允许常规油门。
            self._start_age += dt
            if self._pedal_model == "low_gain" or self._probe_done:
                return
            a = self._accel
            self._peak = max(self._peak, abs(a))
            if not self._can_boost or self._peak > 0.28 or self._start_age > 1.4 or v >= 0.18:
                self._probe_done = True
                self._probing = False
                return
            if self._probing:
                self._probe_time += dt
                if self._probe_time >= 0.42:
                    self._probing = False
                    self._probe_done = True
                    if 0.015 <= a - self._weak_start <= 0.065 and 0.08 <= a < 0.18:
                        self._pedal_model = "low_gain"
                return
            if self._start_age > 0.65:
                self._probe_done = True
                return
            if 0.060 < a < 0.14 and 0.0034 <= self.last_throttle <= 0.0036:
                if self._weak_time and abs(a - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = a
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and v > 0.009:
                self._probing = True

        def _update_launch(self, v, error, weak, dt):
            # 低速抖动不等于起步成功。退出、重新启动使用不同的速度阈值。
            if weak or not self._can_boost or error < 0.55:
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
                self._launch_complete = True
                return
            if v >= (2.05 if self._assist else 0.90):
                self._launch_complete = True
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            elif v < 0.50:
                self._still_time += dt
                if self._still_time >= 0.85:
                    self._assist = True
                    self._launch_complete = False
            else:
                self._still_time = 0.0

        def _launch(self, measured, dt):
            # 起步阶段不以单帧的轻微移动触发降油。迟迟没有建立牵引时缓增开度。
            base = self.cfg.LAUNCH_PEDAL
            self.drive_mode = "change_v16_assist" if self._assist else "change_v16_launch"
            if self._assist:
                # 只在持续低速且允许通行时补偿动力死区，车速开始上升后仍维持牵引。
                rate = clamp(0.0011 * (0.58 - self.filtered_accel), -0.0018, 0.00036)
                self._launch_level = clamp(self._launch_level + rate * dt, 0.0023, 0.0048)
            if measured >= 1.45:
                self.drive_mode = "change_v16_soft"
                self._launch_level = base
                return min(self.cfg.MAX_THROTTLE, 0.0013)
            if measured > 0.75 and not self._assist:
                self.drive_mode = "change_v16_soft"
                return min(self.cfg.MAX_THROTTLE, base, max(0.0020, self.last_throttle - 0.004 * dt))
            # 发生明显加速并收油后，平滑恢复到维持牵引所需的开度。
            pedal = self._launch_level
            if self._last_speed is not None and self.last_throttle < pedal:
                pedal = min(pedal, self.last_throttle + 0.006 * dt)
            return min(self.cfg.MAX_THROTTLE, pedal)

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "change_v16"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            # 仅在普通巡航超目标时等待滑行响应，外部限速及避障由场景优先处理。
            error = target - v
            self._coast_time = self._coast_time + dt if error < -0.14 else 0.0
            self._update_launch(v, error, weak, dt)
            if measured >= 3.1 or af >= 2.35:
                self.drive_mode = "change_v16_ease"
                return 0.0, 0.0
            if self._probing and error >= 0.55:
                self.drive_mode = "change_v16_probe"
                return min(cfg.MAX_THROTTLE, cfg.LAUNCH_PEDAL + 0.0007), 0.0
            if not weak and not self._launch_complete and self._can_boost:
                return self._launch(measured, dt), 0.0
            # 在正常弯道留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.24
            predicted = v + lead * max(0.0, measured)
            if error < -0.24 or (self.last_brake > 0 and error < -0.045):
                if error > -1.8 and self.last_brake <= 0 and self._coast_time < 0.35:
                    self.drive_mode = "change_v16_coast"
                    return 0.0, 0.0
                self.drive_mode = "change_v16_trim"
                want = min(1.05, max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0), 0.0, 0.065 if weak else 0.016
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.055 * dt)
            if self.last_brake > 0:
                self.drive_mode = "change_v16_coast"
                return 0.0, 0.0
            # 仅经持续低增益响应确认的模型使用常规开度。
            if weak:
                self.drive_mode = "change_v16_track"
                desired = clamp(1.5 * (target - predicted - 0.025), -0.7, 1.0)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(u, 0.0, min(cfg.MAX_THROTTLE, 0.10, self.last_throttle + dt * 0.085)), 0.0

            # 先在小开度下建立牵引，防止时延期间油门累积。加速度突升时优先卸力。
            if measured > 1.30 or (v < 0.35 and a > 0.8):
                self._soft_time = 0.16
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            if self._soft_time > 0:
                self.drive_mode = "change_v16_soft"
                return min(cfg.MAX_THROTTLE, 0.0012), 0.0

            # 连续驱动。随车速逐步放宽允许开度，接近巡航后停止追逐微小速度差。
            reserve = clamp((v - 1.45) / 1.70, 0.0, 1.0)
            upper = 0.0040 + reserve * 0.0050
            if v < 0.8:
                upper = cfg.LAUNCH_PEDAL
            near = target - predicted
            self.drive_mode = "change_v16_cruise" if abs(near) < 0.20 else "change_v16_drive"
            desired = clamp(1.10 * (near - 0.05), -0.60, 0.72)
            if 0 <= near < 0.09 and abs(af) < 0.09:
                desired = 0.0
            response = max(af, 0.60 * a) if a > 0.20 else af
            rate = clamp(
                (0.006 + 0.004 * reserve) * (desired - response),
                -0.015 - 0.010 * reserve,
                0.0030 + 0.002 * reserve,
            )
            u = clamp(self.last_throttle + rate * dt, 0.00065, upper)
            if a - af > 0.40 and a > 0.60:
                u = min(u, max(0.0015, self.last_throttle * 0.65))
            if near < -0.045:
                u = min(u, 0.00065)
            if v > target + 0.14:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene11(SceneBase):
        """起点和终点位于平行车道时，换道一次，随后沿目标车道行驶。"""

        NUMBER = 11
        TITLE = "车辆变道"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "STATIC_OBSTACLE_SIDE": 4.5,
            "CLEAR_SECONDS": 0.45,
            "LAUNCH_PEDAL": 0.0035,
            "CRUISE_SPEED": 2.40,
            "STRAIGHT_SPEED": 2.40,
            "LATERAL_ACCEL": 1.5,
            "LOOKAHEAD_MIN": 1.85,
            "LOOKAHEAD_GAIN": 0.35,
            "STEERING_RATE": 0.085,
        }
        CHANGE_LANE = True
        CROSSING = True
        LOG_ALL = True
        PEDALS = ChangePedals

        def _entry_clear(self, msg, axis, start, shift, length):
            # 起步时速度接近零，单按当前车速外推可能遗漏变道终点附近的障碍。
            if not self._free_gap(msg, axis, start, shift, seconds=4.5):
                return False
            return self._free_gap(msg, axis, start + max(0.0, length - 4.0), shift, seconds=0.0)

        def _drive_path(self, msg, path, ego_s, x, y, goal):
            self._waiting_for_gap = False
            # 共享引擎切题或重置时清空 _drive_plan。局部轨迹的滚动不应撤销并线。
            if self._drive_plan is not None and self._drive_plan is getattr(self, "_merge", None):
                planned, finish = self._drive_plan
                at, d, _ = planned.project(x, y)
                if planned.close_to(x, y, at, 3.0) and (
                    goal is None or math.dist(goal, self._merge_goal) < 0.8
                ):
                    if at < 0.50 and msg.main_vehicle.speed < 0.20:
                        self._waiting_for_gap = not self._entry_clear(msg, *self._entry)
                    if at >= finish:
                        self._static_avoid_dir = 0.0
                    return planned, at, d
                self._drive_plan = None
                self._static_avoid_dir = 0.0
            if goal is None or self._drive_plan is not None:
                return super()._drive_path(msg, path, ego_s, x, y, goal)
            # 用车道方向作纵轴，避免把连接起终点的斜线当作车道中心线。
            angle = ego_yaw(msg)
            lane = self._lane_at(x, y, angle)
            for mapped, center in self._lane_index:
                if mapped is lane:
                    at, _, _ = center.project(x, y)
                    angle = center.smooth_heading(at)
                    break
            ux, uy = math.cos(angle), math.sin(angle)
            dx, dy = goal[0] - x, goal[1] - y
            distance, shift = dx * ux + dy * uy, dy * ux - dx * uy
            if not (8.0 <= distance <= 120.0 and 2.0 <= abs(shift) <= 5.3):
                return super()._drive_path(msg, path, ego_s, x, y, goal)

            def point(s, d):
                return x + ux * s - uy * d, y + uy * s + ux * d

            axis = Path([point(-55.0, 0.0), point(distance + 8.0, 0.0)])
            start = 55.0
            length = min(16.0, 0.75 * distance)
            for ob, _, _ in find_static_blockers(msg, self.cfg):
                ds, side = axis.nearby(ob.pos_x, ob.pos_y, start)
                if 0.0 < ds < distance and abs(side) < 1.55:
                    length = min(length, ds + 0.20)
            # 不允许跨实线或在车流中强行挤入。等待期间保留车身保护。
            if (
                length < 6.0
                or not self._permitted(lane, shift)
                or not self._entry_clear(msg, axis, start, shift, length)
            ):
                self._waiting_for_gap = True
                return axis, start, 0.0
            count = math.ceil(length / 0.32)
            pts = [point(length * j / count, shift * smoothstep(j / count)) for j in range(count + 1)]
            pts.extend([goal, point(distance + 2.0, shift)])
            planned = Path(pts)
            finish = planned.s[count]
            self._entry = (axis, start, shift, length)
            self._merge_goal = goal
            self._static_avoid_dir = math.copysign(1.0, shift)
            self._merge = self._drive_plan = (planned, finish)
            return planned, 0.0, 0.0

        def _base_speed(self, msg, path, ego_s, sim_now):
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            return 0.0 if self._waiting_for_gap else cap

        def _blinkers(self, path, ego_s, forward):
            if (
                forward
                and self._drive_plan is not None
                and self._drive_plan is getattr(self, "_merge", None)
            ):
                return self._static_avoid_dir > 0, self._static_avoid_dir < 0
            return super()._blinkers(path, ego_s, forward)

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            c._can_boost = (
                not waiting
                and not self._urgent
                and self._path_source in ("trajectory", "route")
                and target >= 1.5
                and target >= self._dbg["base"] - 1e-6
            )
            u, b = c.command(speed, target, now, straight=True)
            constrained = target < self._dbg["base"] - 1e-6 or self._speed_cap < self.cfg.CRUISE_SPEED
            if constrained and speed > target:
                # 路口、障碍物等外部约束优先于正常弯道的舒适性调节。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b


    # ================= 第 12 题  辅路驶入、驶出  [s12_service_road.py] =================
    class ServicePedals(BaseLongitudinal):
        """第 12 题独立的起步与弯道控制，不导入其他题。"""

        def reset(self):
            super().reset()
            self._can_boost = False

        def _reset_straight(self):
            self._pedal_model = "service_v17"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0
            self._coast_time = 0.0
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._launch_complete = False

            self._probing = False
            self._probe_done = False
            self._probe_time = 0.0

        def _identify(self, v, dt):
            # 静摩擦附近也可能出现持续小加速度。用一次小幅增量验证响应后才允许常规油门。
            self._start_age += dt
            if self._pedal_model == "low_gain" or self._probe_done:
                return
            a = self._accel
            self._peak = max(self._peak, abs(a))
            if not self._can_boost or self._peak > 0.28 or self._start_age > 1.4 or v >= 0.18:
                self._probe_done = True
                self._probing = False
                return
            if self._probing:
                self._probe_time += dt
                if self._probe_time >= 0.42:
                    self._probing = False
                    self._probe_done = True
                    if 0.015 <= a - self._weak_start <= 0.065 and 0.08 <= a < 0.18:
                        self._pedal_model = "low_gain"
                return
            if self._start_age > 0.65:
                self._probe_done = True
                return
            if 0.060 < a < 0.14 and 0.0034 <= self.last_throttle <= 0.0036:
                if self._weak_time and abs(a - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = a
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and v > 0.009:
                self._probing = True

        def _update_launch(self, v, error, weak, dt):
            # 低速抖动不等于起步成功。退出、重新启动使用不同的速度阈值。
            if weak or not self._can_boost or error < 0.55:
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
                self._launch_complete = True
                return
            if v >= (2.05 if self._assist else 0.90):
                self._launch_complete = True
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            elif v < 0.50:
                self._still_time += dt
                if self._still_time >= 0.85:
                    self._assist = True
                    self._launch_complete = False
            else:
                self._still_time = 0.0

        def _launch(self, measured, dt):
            # 起步阶段不以单帧的轻微移动触发降油。迟迟没有建立牵引时缓增开度。
            base = self.cfg.LAUNCH_PEDAL
            self.drive_mode = "service_v17_assist" if self._assist else "service_v17_launch"
            if self._assist:
                # 只在持续低速且允许通行时补偿动力死区，车速开始上升后仍维持牵引。
                rate = clamp(0.0011 * (0.58 - self.filtered_accel), -0.0018, 0.00036)
                self._launch_level = clamp(self._launch_level + rate * dt, 0.0023, 0.0048)
            if measured >= 1.45:
                self.drive_mode = "service_v17_soft"
                self._launch_level = base
                return min(self.cfg.MAX_THROTTLE, 0.0013)
            if measured > 0.75 and not self._assist:
                self.drive_mode = "service_v17_soft"
                return min(self.cfg.MAX_THROTTLE, base, max(0.0020, self.last_throttle - 0.004 * dt))
            # 发生明显加速并收油后，平滑恢复到维持牵引所需的开度。
            pedal = self._launch_level
            if self._last_speed is not None and self.last_throttle < pedal:
                pedal = min(pedal, self.last_throttle + 0.006 * dt)
            return min(self.cfg.MAX_THROTTLE, pedal)

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "service_v17"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            # 仅在普通巡航超目标时等待滑行响应，外部限速及避障由场景优先处理。
            error = target - v
            self._coast_time = self._coast_time + dt if error < -0.14 else 0.0
            self._update_launch(v, error, weak, dt)
            if measured >= 3.1 or af >= 2.35:
                self.drive_mode = "service_v17_ease"
                return 0.0, 0.0
            if self._probing and error >= 0.55:
                self.drive_mode = "service_v17_probe"
                return min(cfg.MAX_THROTTLE, cfg.LAUNCH_PEDAL + 0.0007), 0.0
            if not weak and not self._launch_complete and self._can_boost:
                return self._launch(measured, dt), 0.0
            # 在正常弯道留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.24
            predicted = v + lead * max(0.0, measured)
            if error < -0.24 or (self.last_brake > 0 and error < -0.045):
                if error > -1.8 and self.last_brake <= 0 and self._coast_time < 0.35:
                    self.drive_mode = "service_v17_coast"
                    return 0.0, 0.0
                self.drive_mode = "service_v17_trim"
                want = min(1.05, max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0), 0.0, 0.065 if weak else 0.016
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.055 * dt)
            if self.last_brake > 0:
                self.drive_mode = "service_v17_coast"
                return 0.0, 0.0
            # 仅经持续低增益响应确认的模型使用常规开度。
            if weak:
                self.drive_mode = "service_v17_track"
                desired = clamp(1.5 * (target - predicted - 0.025), -0.7, 1.0)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(u, 0.0, min(cfg.MAX_THROTTLE, 0.10, self.last_throttle + dt * 0.085)), 0.0

            # 先在小开度下建立牵引，防止时延期间油门累积。加速度突升时优先卸力。
            if measured > 1.30 or (v < 0.35 and a > 0.8):
                self._soft_time = 0.16
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            if self._soft_time > 0:
                self.drive_mode = "service_v17_soft"
                return min(cfg.MAX_THROTTLE, 0.0012), 0.0

            # 连续驱动。随车速逐步放宽允许开度，接近巡航后停止追逐微小速度差。
            reserve = clamp((v - 1.45) / 1.70, 0.0, 1.0)
            upper = 0.0040 + reserve * 0.0050
            if v < 0.8:
                upper = cfg.LAUNCH_PEDAL
            near = target - predicted
            self.drive_mode = "service_v17_cruise" if abs(near) < 0.20 else "service_v17_drive"
            desired = clamp(1.10 * (near - 0.05), -0.60, 0.72)
            if 0 <= near < 0.09 and abs(af) < 0.09:
                desired = 0.0
            response = max(af, 0.60 * a) if a > 0.20 else af
            rate = clamp(
                (0.006 + 0.004 * reserve) * (desired - response),
                -0.015 - 0.010 * reserve,
                0.0030 + 0.002 * reserve,
            )
            u = clamp(self.last_throttle + rate * dt, 0.00065, upper)
            if a - af > 0.40 and a > 0.60:
                u = min(u, max(0.0015, self.last_throttle * 0.65))
            if near < -0.045:
                u = min(u, 0.00065)
            if v > target + 0.14:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene12(SceneBase):
        """辅路提前看弯，缓弯保持速度，避免目标变化触发反复制动。"""

        NUMBER = 12
        TITLE = "辅路驶入、驶出"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "CLEAR_SECONDS": 0.45,
            "LATERAL_ACCEL": 1.15,
            "LOOKAHEAD_MIN": 1.90,
            "LOOKAHEAD_GAIN": 0.38,
            "STEERING_RATE": 0.085,
            "LAUNCH_PEDAL": 0.0035,
            "CRUISE_SPEED": 3.30,
            "STRAIGHT_SPEED": 3.30,
        }
        CROSSING = True
        PEDALS = ServicePedals
        LOG_ALL = True

        def _select_path(self, msg):
            """分流口仅在全局路线连续、通向检查点且当前位置吻合时纠正直行轨迹。"""
            local = super()._select_path(msg)
            route = self._static_path
            if self._path_source != "trajectory" or route is None or route.is_empty:
                return local
            _, goal = self._goal(msg)
            if not goal or max(route.seg_len) > 6.0:
                return local
            end_s, _, _ = route.project(*goal)
            if not route.close_to(*goal, end_s, 1.25):
                return local
            x, y = msg.pose_gnss.pos_x, msg.pose_gnss.pos_y
            rs, _, idx = route.project(x, y, hint=self._route_hint)
            ls, _, _ = local.project(x, y)
            if (
                end_s <= rs or not route.close_to(x, y, rs, 1.25)
                or abs(wrap_angle(route.smooth_heading(rs) - ego_yaw(msg))) > 0.55
            ):
                return local
            # 局部轨迹还在沿主路直行，但到达检查点的全局路线已经分岔。
            span = min(16.0, local.length - ls, end_s - rs)
            if span < 4.0:
                return local
            if math.dist(route.point_at(rs + span), local.point_at(ls + span)) < 1.35:
                return local
            if local.max_curvature_ahead(ls, span, step=1.0) > 0.025:
                return local
            self._path_source = "route"
            self._route_hint = idx
            return route

        @staticmethod
        def _curve_limit(path, s, budget, limit):
            # 按弧长估计曲率，使用较缓的进弯减速度，给车辆留出滑行距离。
            for i in range(11):
                pos = s + i * 1.5
                if pos > path.length:
                    break
                lo, hi = max(0.0, pos - 1.9), min(path.length, pos + 1.9)
                if hi - lo < 1.8:
                    continue
                k = abs(wrap_angle(path.smooth_heading(hi) - path.smooth_heading(lo))) / (hi - lo)
                if k > 1e-4:
                    limit = min(limit, math.sqrt(budget / k + 2 * 0.36 * max(0.0, pos - s - 2.0)))
            return limit

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            budget = self.cfg.LATERAL_ACCEL
            cap = self._curve_limit(path, ego_s, budget, cap)
            if self._measure_path is not path:
                cap = self._curve_limit(self._measure_path, self._measure_s, budget, cap)
            # 只平滑本题的巡航指令。路牌限速和后续的避障约束仍然优先。
            dt = self._frame_dt
            self._plan_speed = (
                cap if fresh else clamp(cap, self._plan_speed - 0.40 * dt, self._plan_speed + 0.28 * dt)
            )
            return min(self._plan_speed, self._speed_cap, self.cfg.RULE_LIMIT, self.cfg.MAX_SPEED)

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            c._can_boost = (
                not waiting
                and not self._urgent
                and self._path_source in ("trajectory", "route")
                and target >= 1.5
                and target >= self._dbg["base"] - 1e-6
            )
            u, b = c.command(speed, target, now, straight=True)
            constrained = target < self._dbg["base"] - 1e-6 or self._speed_cap < self.cfg.CRUISE_SPEED
            if constrained and speed > target:
                # 路口、障碍物等外部约束优先于正常弯道的舒适性调节。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b


    # ================= 第 13 题  环岛驶入、驶出  [s13_roundabout.py] =================
    class RoundaboutPedals(BaseLongitudinal):
        """第 13 题独立的起步与弯道控制，不导入其他题。"""

        def reset(self):
            super().reset()
            self._can_boost = False
            self._wheel = 0.0

        def _reset_straight(self):
            self._moving_seen = False
            self._unload = 0.0
            self._turn_time = 0.0
            self._pedal_model = "round_v19"
            self._still_time = 0.0
            self._assist = False
            self._start_age = 0.0
            self._weak_time = 0.0
            self._peak = 0.0
            self._weak_start = None
            self._soft_time = 0.0
            self._response_lag = 0.0
            self._coast_time = 0.0
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._launch_complete = False

            self._probing = False
            self._probe_done = False
            self._probe_time = 0.0

        def _identify(self, v, dt):
            # 静摩擦附近也可能出现持续小加速度。用一次小幅增量验证响应后才允许常规油门。
            self._start_age += dt
            if self._pedal_model == "low_gain" or self._probe_done:
                return
            a = self._accel
            self._peak = max(self._peak, abs(a))
            if (
                not self._can_boost
                or self._peak > 0.28
                or self._start_age > 1.4
                or v >= 0.18
            ):
                self._probe_done = True
                self._probing = False
                return
            if self._probing:
                self._probe_time += dt
                if self._probe_time >= 0.42:
                    self._probing = False
                    self._probe_done = True
                    if 0.015 <= a - self._weak_start <= 0.065 and 0.08 <= a < 0.18:
                        self._pedal_model = "low_gain"
                return
            if self._start_age > 0.65:
                self._probe_done = True
                return
            if 0.060 < a < 0.14 and 0.0034 <= self.last_throttle <= 0.0036:
                if self._weak_time and abs(a - self._weak_start) > 0.035:
                    self._weak_time = 0.0
                if self._weak_time == 0.0:
                    self._weak_start = a
                    self._response_lag = clamp(self._start_age - dt - 1.0 / 30.0, 0.0, 0.18)
                self._weak_time += dt
            else:
                self._weak_time = 0.0
            if self._weak_time >= 0.16 - 1e-6 and v > 0.009:
                self._probing = True

        def _update_launch(self, v, error, weak, dt):
            # 低速抖动不等于起步成功。退出、重新启动使用不同的速度阈值。
            if weak or not self._can_boost or error < 0.55:
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
                self._launch_complete = True
                return
            if v >= (2.05 if self._assist else 0.90):
                self._launch_complete = True
                self._assist = False
                self._still_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            elif v < 0.50:
                self._still_time += dt
                if self._still_time >= 0.85:
                    self._assist = True
                    self._launch_complete = False
            else:
                self._still_time = 0.0

        def _launch(self, measured, dt):
            # 起步阶段不以单帧的轻微移动触发降油。迟迟没有建立牵引时缓增开度。
            base = self.cfg.LAUNCH_PEDAL
            self.drive_mode = "round_v19_assist" if self._assist else "round_v19_launch"
            if self._assist:
                # 只在持续低速且允许通行时补偿动力死区，车速开始上升后仍维持牵引。
                rate = clamp(0.0011 * (0.58 - self.filtered_accel), -0.0018, 0.00036)
                self._launch_level = clamp(self._launch_level + rate * dt, 0.0023, 0.0047)
            if measured >= 1.45:
                self.drive_mode = "round_v19_soft"
                self._launch_level = base
                return min(self.cfg.MAX_THROTTLE, 0.0013)
            if measured > 0.75 and not self._assist:
                self.drive_mode = "round_v19_soft"
                return min(
                    self.cfg.MAX_THROTTLE,
                    base,
                    max(0.0020, self.last_throttle - 0.004 * dt),
                )
            # 发生明显加速并收油后，平滑恢复到维持牵引所需的开度。
            pedal = self._launch_level
            if self._last_speed is not None and self.last_throttle < pedal:
                pedal = min(pedal, self.last_throttle + 0.006 * dt)
            return min(self.cfg.MAX_THROTTLE, pedal)

        def _turn_command(self, v, target, dt, measured):
            """只处理已经正常行驶后在急弯中的失速，不改变首次起步。"""
            if v >= 1.0:
                self._moving_seen = True
            if (
                not self._can_boost
                or not self._moving_seen
                or self._pedal_model == "low_gain"
            ):
                self._turn_time = 0.0
                self._unload = 0.0
                return None
            # 弯中持续掉速时保留牵引，不再套用起步油门上限。
            turning = self._wheel >= 0.42 or self._unload > 0.0
            if not turning or v > target + 0.08 or self.last_brake > 0:
                self._turn_time = self._unload = 0.0
                return None
            self._turn_time = self._turn_time + dt if v < 0.10 else 0.0
            if self._turn_time > 0.55:
                # 满舵下长时间不动，保持同一转向方向，逐步回正减小阻力。
                self._unload = min(0.78, self._unload + 0.64 * dt)
            elif v > 0.50:
                self._unload = max(0.0, self._unload - 0.78 * dt)
            self._assist = False
            self._still_time = self._turn_time
            self._launch_complete = True
            self.drive_mode = "round_v19_recover" if self._unload else "round_v19_turn"
            if measured >= 1.25 or (v < 0.45 and measured >= 0.85):
                self.drive_mode = "round_v19_soft"
                return min(self.cfg.MAX_THROTTLE, 0.0012), 0.0
            # 根据实测速度趋势补油。慢速时限制上限，避免恢复附着后突然冲出。
            projected = v + 0.27 * max(0.0, measured)
            desired = clamp(1.10 * (target - 0.06 - projected), -0.40, 0.55)
            feedback = max(self.filtered_accel, 0.7 * self._accel)
            rate = clamp(0.008 * (desired - feedback), -0.019, 0.0065)
            if v < 0.30:
                rate = min(rate, 0.0011)
            cap = 0.0058 + 0.0047 * clamp((v - 0.06) / 0.60, 0.0, 1.0)
            if self._unload and v < 0.40:
                cap = min(cap, 0.0055)
            if self._wheel < 0.68:
                cap = min(cap, 0.0058 + 0.0047 * max(0.0, (self._wheel - 0.42) / 0.26))
            pedal = clamp(self.last_throttle + rate * dt, 0.0, cap)
            if projected > target + 0.045:
                pedal = min(pedal, 0.0012)
            return min(self.cfg.MAX_THROTTLE, pedal), 0.0

        def _straight_command(self, v, target, dt):
            """复用基类的实测加速度采样接口。转向由场景的路径跟踪独立计算。"""
            self._identify(v, dt)
            a, af = self._accel, self.filtered_accel
            measured = max(a, af)
            cfg = self.cfg
            if self._pedal_model == "low_gain" and measured > 2.3:
                self._pedal_model = "round_v19"
                self._peak = max(self._peak, measured)
            weak = self._pedal_model == "low_gain"
            # 仅在普通巡航超目标时等待滑行响应，外部限速及避障由场景优先处理。
            error = target - v
            self._coast_time = self._coast_time + dt if error < -0.14 else 0.0
            self._update_launch(v, error, weak, dt)
            if measured >= 3.1 or af >= 2.35:
                self.drive_mode = "round_v19_ease"
                return 0.0, 0.0
            turn = self._turn_command(v, target, dt, measured)
            if turn is not None:
                return turn
            if self._probing and error >= 0.55:
                self.drive_mode = "round_v19_probe"
                return min(cfg.MAX_THROTTLE, cfg.LAUNCH_PEDAL + 0.0007), 0.0
            if not weak and not self._launch_complete and self._can_boost:
                return self._launch(measured, dt), 0.0
            # 在正常弯道留出惯性余量。实际超过目标且滑行不足时才逐渐加刹车。
            lead = clamp(self._response_lag + 0.05, 0.08, 0.22) if weak else 0.24
            predicted = v + lead * max(0.0, measured)
            if error < -0.24 or (self.last_brake > 0 and error < -0.045):
                if error > -1.8 and self.last_brake <= 0 and self._coast_time < 0.35:
                    self.drive_mode = "round_v19_coast"
                    return 0.0, 0.0
                self.drive_mode = "round_v19_trim"
                want = min(1.05, max(0.0, -error))
                natural = 0.13 + 0.22 * v if weak else 0.27 + 0.023 * v
                pressure = clamp(
                    (want - natural) / (9.0 if weak else 32.0),
                    0.0,
                    0.065 if weak else 0.016,
                )
                if min(a, af) < -1.4:
                    pressure = 0.0
                return 0.0, min(cfg.MAX_BRAKE, pressure, self.last_brake + 0.055 * dt)
            if self.last_brake > 0:
                self.drive_mode = "round_v19_coast"
                return 0.0, 0.0
            # 仅经持续低增益响应确认的模型使用常规开度。
            if weak:
                self.drive_mode = "round_v19_track"
                desired = clamp(1.5 * (target - predicted - 0.025), -0.7, 1.0)
                u = (desired + 0.22 * v + 0.13) / (18.0 + 42.0 * math.exp(-v / 1.6))
                return clamp(
                    u, 0.0, min(cfg.MAX_THROTTLE, 0.10, self.last_throttle + dt * 0.085)
                ), 0.0

            # 先在小开度下建立牵引，防止时延期间油门累积。加速度突升时优先卸力。
            if measured > 1.30 or (v < 0.35 and a > 0.8):
                self._soft_time = 0.16
            else:
                self._soft_time = max(0.0, self._soft_time - dt)
            if self._soft_time > 0:
                self.drive_mode = "round_v19_soft"
                return min(cfg.MAX_THROTTLE, 0.0012), 0.0

            # 连续驱动。随车速逐步放宽允许开度，接近巡航后停止追逐微小速度差。
            reserve = clamp((v - 1.45) / 1.70, 0.0, 1.0)
            upper = 0.0040 + reserve * 0.0050
            if v < 0.8:
                upper = cfg.LAUNCH_PEDAL
            near = target - predicted
            self.drive_mode = "round_v19_cruise" if abs(near) < 0.20 else "round_v19_drive"
            desired = clamp(1.10 * (near - 0.05), -0.60, 0.72)
            if 0 <= near < 0.09 and abs(af) < 0.09:
                desired = 0.0
            response = max(af, 0.60 * a) if a > 0.20 else af
            rate = clamp(
                (0.006 + 0.004 * reserve) * (desired - response),
                -0.015 - 0.010 * reserve,
                0.0030 + 0.002 * reserve,
            )
            u = clamp(self.last_throttle + rate * dt, 0.00065, upper)
            if a - af > 0.40 and a > 0.60:
                u = min(u, max(0.0015, self.last_throttle * 0.65))
            if near < -0.045:
                u = min(u, 0.00065)
            if v > target + 0.14:
                u = 0.0
            return min(cfg.MAX_THROTTLE, u), 0.0


    class Scene13(SceneBase):
        """环岛进出口提前看弯，缓弯保持速度，避免目标变化触发反复制动。"""

        NUMBER = 13
        TITLE = "环岛驶入、驶出"
        KIND = SceneKind.DRIVE
        SETTINGS: ClassVar[dict] = {
            "CLEAR_SECONDS": 0.45,
            "LATERAL_ACCEL": 1.15,
            "LOOKAHEAD_MIN": 1.80,
            "LOOKAHEAD_GAIN": 0.38,
            "STEERING_RATE": 0.12,
            "LAUNCH_PEDAL": 0.0035,
            "CRUISE_SPEED": 3.35,
            "STRAIGHT_SPEED": 3.35,
        }
        CROSSING = True
        PEDALS = RoundaboutPedals
        LOG_ALL = True

        @staticmethod
        def _preview(path, s, cap):
            # 急弯前留出转向建立距离，缓和收油。大半径环岛保持稳定的巡航目标。
            near = False
            for i in range(18):
                pos = s + i
                if pos + 1.5 > path.length:
                    break
                lo = max(0.0, pos - 1.5)
                hi = pos + 1.5
                delta = wrap_angle(
                    path.smooth_heading(hi, 1.3) - path.smooth_heading(lo, 1.3)
                )
                k = abs(delta) / (hi - lo)
                if k < 0.065:
                    continue
                bend = clamp(math.sqrt(0.90 / k), 1.92, 3.35)
                if k >= 0.16:
                    bend = 1.90
                    near |= i <= 6
                cap = min(cap, math.sqrt(bend**2 + 2 * 0.23 * max(0.0, i - 4.0)))
            return cap, near

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            cap, turn = self._preview(path, ego_s, cap)
            if self._measure_path is not path:
                cap, other = self._preview(self._measure_path, self._measure_s, cap)
                turn |= other
            if fresh:
                self._exit_after = -math.inf
                self._plan_speed = cap
            # 车头转过折点后曲率会突然变小。方向未回正之前不追高目标车速。
            err = abs(wrap_angle(path.smooth_heading(ego_s + 1.0) - ego_yaw(msg)))
            if turn or abs(self.pursuit.last_steering) > 0.52 or err > 0.35:
                self._exit_after = sim_now + 0.65
            if sim_now < self._exit_after:
                cap = min(cap, 1.95)
            dt = self._frame_dt
            self._plan_speed = clamp(
                cap, self._plan_speed - 0.45 * dt, self._plan_speed + 0.25 * dt
            )
            return min(
                self._plan_speed, self.cfg.MAX_SPEED, self._speed_cap, self.cfg.RULE_LIMIT
            )

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            last = self.pursuit.last_steering
            u = super()._steer(msg, path, ego_s, speed, forward, ego_d, parking)
            # 仅在进出口急转时提前建立转角，抑制先冲过折点再反打修正。
            near = path.smooth_heading(ego_s, 1.5)
            ahead = path.smooth_heading(ego_s + 2.30, 1.5)
            turn = wrap_angle(ahead - near)
            error = wrap_angle(ahead - ego_yaw(msg))
            if forward and abs(turn) > 0.48 and turn * error > 0:
                weight = clamp((min(abs(error), abs(turn)) - 0.48) / 0.52, 0.0, 1.0)
                u = min(u, -weight) if turn > 0 else max(u, weight)
            if self.longitudinal._unload > 0.0:
                bound = 1.0 - self.longitudinal._unload
                u = clamp(u, -bound, bound)
            step = self.cfg.STEERING_RATE * 30.0 * self._frame_dt
            self.pursuit.last_steering = clamp(u, last - step, last + step)
            return self.pursuit.last_steering

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            c._wheel = abs(self.pursuit.last_steering)
            c._can_boost = (
                not waiting
                and not self._urgent
                and self._path_source in ("trajectory", "route")
                and target >= 1.5
                and target >= self._dbg["base"] - 1e-6
            )
            u, b = c.command(speed, target, now, straight=True)
            constrained = (
                target < self._dbg["base"] - 1e-6 or self._speed_cap < self.cfg.CRUISE_SPEED
            )
            if constrained and speed > target:
                # 路口、障碍物等外部约束优先于正常弯道的舒适性调节。
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b


    # ================= 第 14 题  左侧车道超车  [s14_pass_left.py] =================
    class PassPedals(BaseLongitudinal):
        """按实际加速度反馈限速，低速小开度起步，高速段渐增驱动力。"""

        def _reset_straight(self):
            self._pedal_model = "pass_v20"
            self._still_time = 0.0
            self._assist = False
            self._gentle = 0.0
            self._age = 0.0
            self._weak = False
            self._peak = 0.0

        def _straight_command(self, v, target, dt):
            self._age += dt
            a, af = self._accel, self.filtered_accel
            high = max(a, af)
            self._peak = max(self._peak, abs(a))
            err = target - v
            self._still_time = self._still_time + dt if v < 0.12 and err > 0.5 else 0.0
            self._assist = self._still_time > 1.0
            # 持续低增益的车辆使用独立的低响应标定，不能用单帧速度判定。
            if (
                self._age < 0.8
                and self._peak < 0.30
                and 0.05 < a < 0.17
                and 0.0034 <= self.last_throttle <= 0.0036
            ):
                self._gentle += dt
                if self._gentle > 0.18 and v > 0.009:
                    self._weak = True
            elif not self._weak:
                self._gentle = 0.0
            if high > 3.25 or af > 2.95:
                self.drive_mode = "pass_v20_ease"
                return 0.0, 0.0
            if err < -0.14 or (self.last_brake > 0 and err < -0.05):
                self.drive_mode = "pass_v20_trim"
                pressure = clamp((-err - 0.15) * 0.035, 0.0, 0.046)
                if min(a, af) < -1.9:
                    pressure = 0.0
                return 0.0, min(self.cfg.MAX_BRAKE, pressure, self.last_brake + 0.09 * dt)
            if self.last_brake > 0:
                return 0.0, 0.0
            pred = v + 0.20 * max(0.0, high)
            desired = clamp(1.35 * (target - pred - 0.09), -0.40, 2.85)
            if self._weak:
                self.drive_mode = "pass_v20_low"
                level = (desired + 0.13 + 0.22 * v) / (18 + 42 * math.exp(-v / 1.6))
                return clamp(
                    level,
                    0.0,
                    min(0.26, self.cfg.MAX_THROTTLE, self.last_throttle + 0.24 * dt),
                ), 0.0
            if v < 0.12:
                self.drive_mode = "pass_v20_launch"
                level = 0.0035 + clamp(self._still_time - 1.0, 0, 2.5) * 0.00055
                if high > 1.4:
                    level = 0.0016
                return min(self.cfg.MAX_THROTTLE, level), 0.0
            self.drive_mode = "pass_v20_drive"
            # 由实测加速度控制开度增量。低速防止延迟期间连续叠加油门。
            factor = 1 + 0.48 * v * v
            rate = clamp(
                0.006 * factor * (desired - max(af, 0.75 * a)),
                -0.022 * factor,
                0.0038 * factor,
            )
            ceiling = min(0.24, 0.0052 + 0.0031 * v * v)
            u = clamp(self.last_throttle + rate * dt, 0.0, ceiling)
            if high > 2.75:
                u = min(u, self.last_throttle * 0.85)
            if pred > target + 0.03:
                u = 0.0
            return min(self.cfg.MAX_THROTTLE, u), 0.0


    class Scene14(SceneBase):
        NUMBER = 14
        TITLE = "左侧车道超车"
        KIND = SceneKind.OVERTAKE
        SETTINGS: ClassVar[dict] = {
            "CRUISE_SPEED": 7.8,
            "OVERTAKE_SPEED": 7.8,
            "STRAIGHT_SPEED": 7.8,
            "LATERAL_ACCEL": 2.45,
            "STEERING_RATE": 0.09,
            "LOOKAHEAD_MIN": 1.65,
            "LOOKAHEAD_GAIN": 0.38,
            "OVERTAKE_OFFSET": 3.75,
            "OVERTAKE_RAMP": 18.0,
            "OVERTAKE_TRIGGER": 36.0,
        }
        PEDALS = PassPedals
        LOG_ALL = True

        def _refresh_scene(self, msg):
            super()._refresh_scene(msg)
            if self._base_target is None:
                self._line = None
                self._done = False
                self._crossed = False
                self._tracked = None
                self._return_s = None
                self._peer = None

        def _select_path(self, msg):
            # 本题为平行直道。原参考线有时在检查点前约一米截断，延长切线以避免追踪身后端点。
            raw = super()._select_path(msg)
            if self._line is None:
                _, goal = self._goal(msg)
                route = self._static_path
                if route is None or route.is_empty:
                    route = raw
                if route.is_empty or goal is None:
                    return raw
                x, y = self._prev_position
                s, _, _ = route.project(x, y)
                h = route.smooth_heading(s)
                dx, dy = goal[0] - x, goal[1] - y
                along = dx * math.cos(h) + dy * math.sin(h)
                if (
                    along < 15
                    or abs(dy * math.cos(h) - dx * math.sin(h)) > 1.0
                    or abs(wrap_angle(h - ego_yaw(msg))) > 0.35
                    or route.max_curvature_ahead(s, min(along, 80)) > 0.018
                ):
                    return raw
                self._finish = math.hypot(dx, dy)
                self._line = Path(
                    [
                        (x, y),
                        goal,
                        (
                            goal[0] + dx * 12 / self._finish,
                            goal[1] + dy * 12 / self._finish,
                        ),
                    ]
                )
            if raw.is_empty:
                return raw
            return self._line

        def _plan(self, start=None, span=None):
            # 两个变道段的长度独立。左侧直行段一直保留到安全回道条件满足。
            pts = []
            n = math.ceil(self._line.length / 0.35)
            for j in range(n + 1):
                s = self._line.length * j / n
                w = smoothstep((s - self._depart) / self._out)
                if start is not None:
                    w *= 1 - smoothstep((s - start) / span)
                x, y = self._line.point_at(s)
                h = self._line.heading_at(s)
                d = self._overtake_offset * w
                pts.append((x - d * math.sin(h), y + d * math.cos(h)))
            return Path(pts)

        def _track(self, msg, rs, now):
            for ob in msg.obstacles:
                if is_vehicle(ob) and ob.id == self._peer:
                    dx, d = self._line.nearby(ob.pos_x, ob.pos_y, rs)
                    h = self._line.heading_at(rs)
                    v = ob.vel_x * math.cos(h) + ob.vel_y * math.sin(h)
                    self._tracked = (rs + dx, d, v, now, ob.length or 4.5, ob.width or 1.85)
                    break

        def _safe_return(self, msg, rs, start, span, now):
            # 预测车身开始横向重合时的纵向间隔，禁止按“丢失目标”直接回道。
            h = self._line.heading_at(rs)
            speed = msg.main_vehicle.speed
            agents = []
            for ob in msg.obstacles:
                if ob.type in NON_BLOCKING_TYPES:
                    continue
                dx, d = self._line.nearby(ob.pos_x, ob.pos_y, rs)
                v = ob.vel_x * math.cos(h) + ob.vel_y * math.sin(h)
                vy = ob.vel_y * math.cos(h) - ob.vel_x * math.sin(h)
                agents.append((rs + dx, d, v, vy, ob.length or 4.5, ob.width or 1.85))
            last, d, v, stamp, length, width = self._tracked
            if now > stamp:
                if now - stamp > 1.2:
                    return False
                agents.append(
                    (last + max(0.0, v) * (now - stamp), d, v, 0.0, length, width)
                )
            for pos, side, vel, vy, length, width in agents:
                if pos < rs - 50 or pos > rs + span + 35:
                    continue
                for j in range(21):
                    f = j / 20
                    ds = start - rs + span * f
                    if ds < 0:
                        continue
                    t = ds / max(speed, 1.0)
                    offset = self._overtake_offset * (1 - smoothstep(f))
                    if (
                        abs(side + vy * t - offset)
                        > (width + msg.main_vehicle.width) / 2 + 0.55
                    ):
                        continue
                    if abs(vel) < 0.25 and abs(vy) < 0.15 and pos <= rs:
                        # 车尾转出时，按本车与静止车辆的定向矩形计算分离余量。
                        slope = -6 * f * (1 - f) * self._overtake_offset / span
                        cs = 1 / math.sqrt(1 + slope * slope)
                        sn = cs * slope
                        dx, dy = pos - rs - ds, side - offset
                        half = msg.main_vehicle.length / 2
                        lateral = msg.main_vehicle.width / 2
                        clearance = max(
                            abs(dx) - length / 2 - half * cs - lateral * abs(sn),
                            abs(dy) - width / 2 - half * abs(sn) - lateral * cs,
                            abs(dx * cs + dy * sn)
                            - half
                            - length / 2 * cs
                            - width / 2 * abs(sn),
                            abs(dy * cs - dx * sn)
                            - lateral
                            - width / 2 * cs
                            - length / 2 * abs(sn),
                        )
                        if clearance < 0.30:
                            return False
                        continue
                    gap = pos + vel * t - (rs + ds)
                    if (
                        -(length + msg.main_vehicle.length) / 2 - 0.45
                        < gap
                        < max(7.0, 1.3 * speed)
                    ):
                        return False
            return True

        def _overtake_path(self, msg, path, ego_s, x, y, sim_now):
            if self._line is None:
                return super()._overtake_path(msg, path, ego_s, x, y, sim_now)
            route = self._line
            rs, rd, _ = route.project(x, y)
            remaining = self._finish - rs
            same = (route, rs, rd, False)
            if self._done:
                return same
            if not self._overtake_active:
                leads = find_leads(msg, route, rs, self.cfg)
                if not leads or leads[0].ds > self.cfg.OVERTAKE_TRIGGER:
                    return same
                lead = leads[0]
                lane = self._lane_at(x, y, route.heading_at(rs))
                shift = clamp(lane.width, 3.0, 4.1) if lane else self.cfg.OVERTAKE_OFFSET
                if (
                    lead.speed >= self.cfg.OVERTAKE_SPEED - 0.7
                    or lead.gap < 7.0
                    or remaining < 26.0
                    or not self._permitted(lane, 1)
                    or not self._free_gap(msg, route, rs, shift)
                ):
                    self._overtake_waiting = True
                    return same
                self._overtake_active = True
                self._overtake_waiting = False
                self._overtake_offset = shift
                self._depart = rs
                self._out = clamp(lead.ds - 5.0, 10.0, self.cfg.OVERTAKE_RAMP)
                self._peer = lead.obstacle.id
                self._overtake_plan = self._plan()
            self._track(msg, rs, sim_now)
            self._overtake_speed_cap = self.cfg.OVERTAKE_SPEED
            if self._return_s is None:
                pos, side, vel, stamp, length, width = self._tracked
                pos += max(0.0, vel) * (sim_now - stamp)
                gap = rs - pos
                # 还未超越且余程较短时提前减速，为短距离回道留余量。
                if remaining < 30 and (gap < 3.0 or remaining < 15):
                    self._overtake_speed_cap = min(
                        self._overtake_speed_cap,
                        math.sqrt(2.25**2 + 1.3 * max(0.0, remaining - 10.0)),
                    )
                if rs > self._depart + self._out and gap > 0 and abs(side) < 1.55:
                    lane = self._lane_at(x, y, route.heading_at(rs))
                    stationary = abs(vel) < 0.25
                    tight = remaining < 13.0
                    span = clamp(remaining - 1.6, 6.15, 18.0)
                    start = max(rs, pos + (0.55 if stationary else 3.2))
                    if (
                        start - rs < 2.1
                        and start + span <= self._finish + 2.6
                        and (not tight or stationary)
                        and self._permitted(lane, -1)
                        and self._safe_return(msg, rs, start, span, sim_now)
                    ):
                        self._return_s = start
                        self._overtake_return = start
                        self._back = span
                        self._overtake_plan = self._plan(start, span)
                if self._return_s is None and remaining < 5.5:
                    self._overtake_speed_cap = min(
                        self._overtake_speed_cap, math.sqrt(1.8 * max(0.0, remaining - 1.0))
                    )
            if self._return_s is not None:
                if self._back < 13:
                    self._overtake_speed_cap = min(self._overtake_speed_cap, 2.3)
                if rs >= self._return_s + self._back - 0.8 and abs(rd) < 0.55:
                    self._overtake_active = False
                    self._done = True
                    return same
            plan = self._overtake_plan
            s, d, _ = plan.project(x, y)
            return plan, s, d, True

        def _blinkers(self, path, ego_s, forward):
            if self._overtake_active and self._line is not None:
                if self._return_s is not None:
                    return False, True
                s, _, _ = self._line.project(*self._prev_position)
                return s < self._depart + self._out, False
            return False, False

        def _base_speed(self, msg, path, ego_s, sim_now):
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            if self._line is not None:
                rs, _, _ = self._line.project(*self._prev_position)
                # 短距离回道后保持匀速通过检查点，不再突然追高巡航车速。
                if (
                    self._return_s is not None
                    and self._back < 13
                    and rs > self._finish - 7.0
                ):
                    cap = min(cap, 2.30)
                if rs >= self._finish:
                    self._crossed = True
                    cap = 0.0
            return cap

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if (
                self._crossed
                and not waiting
                and not self._urgent
                and forward
                and speed > 0.1
            ):
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "pass_v20_finish"
                return 0.0, min(self.cfg.MAX_BRAKE, 0.038, 0.04 * speed)
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            u, b = c.command(speed, target, now, straight=True)
            if waiting and speed > target:
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.15 * (speed - target)))
            return u, b

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            last = self.pursuit.last_steering
            u = super()._steer(msg, path, ego_s, speed, forward, ego_d, parking)
            if self._line is not None:
                rs, d, _ = self._line.project(*self._prev_position)
                left = self._finish - rs
                # 车身已回到原车道时提前消除航向误差。越过终点后不追逐后方的参考点。
                if left < 1.95 and abs(d) < 1.1 and self._return_s is not None:
                    err = wrap_angle(ego_yaw(msg) - self._line.heading_at(rs))
                    align = clamp(2.2 * err + 0.40 * d, -0.88, 0.88)
                    blend = clamp((1.95 - left) / 1.2, 0.0, 1.0)
                    u = u * (1.0 - blend) + align * blend
                if left < -3.0 or (left <= 0 and abs(d) > 1.2):
                    u = 0.0
            step = self.cfg.STEERING_RATE * 30 * self._frame_dt
            self.pursuit.last_steering = clamp(u, last - step, last + step)
            return self.pursuit.last_steering


    # ================= 第 15 题  复杂路况超车  [s15_pass_complex.py] =================
    class ComplexPedals(BaseLongitudinal):
        """按实际加速度反馈限速，低速小开度起步，高速段渐增驱动力。"""

        def _reset_straight(self):
            self._pedal_model = "complex_v22"
            self._still_time = 0.0
            self._assist = False
            self._gentle = 0.0
            self._age = 0.0
            self._weak = False
            self._peak = 0.0
            self._relax = 0.0

        def _straight_command(self, v, target, dt):
            self._age += dt
            a, af = self._accel, self.filtered_accel
            high = max(a, af)
            self._peak = max(self._peak, abs(a))
            err = target - v
            self._still_time = self._still_time + dt if v < 0.12 and err > 0.5 else 0.0
            self._assist = self._still_time > 1.0
            # 持续低增益的车辆使用独立的低响应标定，不能用单帧速度判定。
            if (
                self._age < 0.8
                and self._peak < 0.30
                and 0.012 < a < 0.12
                and 0.00255 <= self.last_throttle <= 0.00265
            ):
                self._gentle += dt
                if self._gentle > 0.32 and v > 0.009:
                    self._weak = True
            elif not self._weak:
                self._gentle = 0.0
            if high > 2.65 or af > 2.10:
                self._weak = False
                self.drive_mode = "complex_v22_ease"
                return 0.0, 0.0
            if err < -0.14 or (self.last_brake > 0 and err < -0.05):
                self.drive_mode = "complex_v22_trim"
                pressure = clamp((-err - 0.15) * 0.035, 0.0, 0.046)
                if min(a, af) < -1.9:
                    pressure = 0.0
                return 0.0, min(self.cfg.MAX_BRAKE, pressure, self.last_brake + 0.09 * dt)
            if self.last_brake > 0:
                return 0.0, 0.0
            pred = v + 0.26 * max(0.0, high)
            desired = clamp(1.35 * (target - pred - 0.09), -0.40, 0.85)
            if self._weak:
                self.drive_mode = "complex_v22_low"
                level = (desired + 0.13 + 0.22 * v) / (18 + 42 * math.exp(-v / 1.6))
                return clamp(
                    level,
                    0.0,
                    min(0.26, self.cfg.MAX_THROTTLE, self.last_throttle + 0.24 * dt),
                ), 0.0
            if v < 0.12:
                self.drive_mode = "complex_v22_launch"
                level = (
                    self.cfg.LAUNCH_PEDAL + clamp(self._still_time - 1.0, 0, 4.0) * 0.00032
                )
                if high > 0.75:
                    level = 0.0016
                return min(self.cfg.MAX_THROTTLE, level), 0.0
            self.drive_mode = "complex_v22_drive"
            # 由实测加速度控制开度增量。低速防止延迟期间连续叠加油门。
            blend = clamp((v - 1.25) / 1.9, 0, 1)
            rate = clamp(
                (0.0045 + 0.005 * blend) * (desired - max(af, 0.70 * a)),
                -0.012 - 0.009 * blend,
                0.00145 + 0.003 * blend,
            )
            ceiling = 0.00325 + 0.006 * blend
            u = clamp(self.last_throttle + rate * dt, 0.0, ceiling)
            # 在速度刚开始突升时提前卸力，给执行器约 0.15 秒响应时间。
            if high > 1.35 or (a > 0.80 and a - af > 0.42):
                self._relax = 0.15
            self._relax = max(0.0, self._relax - dt)
            if self._relax > 0:
                u = min(u, 0.0013)
            if pred > target + 0.03:
                u = 0.0
            return min(self.cfg.MAX_THROTTLE, u), 0.0


    class Scene15(SceneBase):
        NUMBER = 15
        TITLE = "复杂路况超车"
        KIND = SceneKind.OVERTAKE
        SETTINGS: ClassVar[dict] = {
            "LAUNCH_PEDAL": 0.0026,
            "CRUISE_SPEED": 3.95,
            "OVERTAKE_SPEED": 3.95,
            "STRAIGHT_SPEED": 3.95,
            "LATERAL_ACCEL": 1.6,
            "STEERING_RATE": 0.055,
            "LOOKAHEAD_MIN": 1.65,
            "LOOKAHEAD_GAIN": 0.38,
            "OVERTAKE_OFFSET": 3.5,
            "OVERTAKE_RAMP": 16.0,
            "OVERTAKE_TRIGGER": 36.0,
            "STATIC_OBSTACLE_RANGE": 30.0,
        }
        PEDALS = ComplexPedals
        LOG_ALL = True

        def _refresh_scene(self, msg):
            super()._refresh_scene(msg)
            if self._base_target is None:
                self._line = None
                self._crossed = False
                self._dest = self._direction = 0
                self._peers = {}
                self._fixed = []
                self._motion = None
                self._vector_accel = None
                self._width = self.cfg.OVERTAKE_OFFSET

        def _select_path(self, msg):
            # 本题为平行直道。原参考线有时在检查点前约一米截断，延长切线以避免追踪身后端点。
            raw = super()._select_path(msg)
            if self._line is None:
                _, goal = self._goal(msg)
                route = self._static_path
                if route is None or route.is_empty:
                    route = raw
                if route.is_empty or goal is None:
                    return raw
                x, y = self._prev_position
                s, _, _ = route.project(x, y)
                h = route.smooth_heading(s)
                dx, dy = goal[0] - x, goal[1] - y
                along = dx * math.cos(h) + dy * math.sin(h)
                if (
                    along < 15
                    or abs(dy * math.cos(h) - dx * math.sin(h)) > 1.0
                    or abs(wrap_angle(h - ego_yaw(msg))) > 0.35
                    or route.max_curvature_ahead(s, min(along, 80)) > 0.018
                ):
                    return raw
                self._finish = math.hypot(dx, dy)
                self._line = Path(
                    [
                        (x, y),
                        goal,
                        (
                            goal[0] + dx * 12 / self._finish,
                            goal[1] + dy * 12 / self._finish,
                        ),
                    ]
                )

                lane = self._lane_at(x, y, h)
                if lane:
                    self._width = clamp(lane.width, 3.0, 4.1)
            # 第二次向左时静态路线离本车约两条车道，超出通用路径的选取范围。
            if raw.is_empty or self._path_source == "recent":
                x, y = self._prev_position
                rs, rd, _ = self._line.project(x, y)
                if (
                    not self._overtake_active
                    or not (-1.0 < rd < 2 * self._width + 1.0)
                    or abs(wrap_angle(ego_yaw(msg) - self._line.heading_at(rs))) > 0.65
                ):
                    return raw
                self._path_source = "overtake_line"
            return self._line

        def _observe_stops(self, msg, now):
            # 同号车辆按位置分开。只有持续静止、没有横移的车辆才进入静态候选。
            recent = [item for item in self._fixed if 0 <= now - item[3] <= 0.30]
            for ob in msg.obstacles:
                if not is_vehicle(ob):
                    continue
                point = (ob.pos_x, ob.pos_y)
                match = next(
                    (item for item in recent if math.dist(item[:2], point) < 0.22), None
                )
                if match is not None:
                    recent.remove(match)
                if math.hypot(ob.vel_x, ob.vel_y) < 0.10:
                    recent.append((*match[:3], now) if match else (*point, now, now))
            self._fixed = recent

        def _beside_parked(self, msg, ob, path, ego_s):
            if math.hypot(ob.vel_x, ob.vel_y) >= 0.10:
                return False
            now = msg.scene_status.used_time
            if not any(
                last == now
                and now - start >= 1.2
                and math.hypot(ob.pos_x - x, ob.pos_y - y) < 0.22
                for x, y, start, last in self._fixed
            ):
                return False
            _, d = path.nearby(ob.pos_x, ob.pos_y, ego_s)
            # 计划路线与对方车身之间须有额外余量。实际跟车及紧急制动始终生效。
            return abs(d) > 0.5 * (msg.main_vehicle.width + (ob.width or 1.85)) + 0.65

        def _traffic(self, msg, rs):
            # 使用统一的道路坐标系，避免本车转向后把相邻车投到同一条车道。
            h = self._line.heading_at(rs)
            for ob in msg.obstacles:
                if not is_vehicle(ob):
                    continue
                ds, d = self._line.nearby(ob.pos_x, ob.pos_y, rs, back=55, ahead=65)
                ix = round(d / self._width)
                if ix not in (0, 1, 2) or abs(d - ix * self._width) > 1.55:
                    continue
                speed = ob.vel_x * math.cos(h) + ob.vel_y * math.sin(h)
                yield ix, ds, speed, ob.length or 4.5, ob

        def _can_shift(self, msg, rs, side, span):
            h = self._line.heading_at(rs)
            to = self._dest + side
            if not 0 <= to <= 2:
                return False
            for delta in (0, span / 2, span):
                x, y = self._line.point_at(rs + delta)

                def at(i):
                    d = i * self._width
                    return self._lane_at(x - d * math.sin(h), y + d * math.cos(h), h)

                src, dst = at(self._dest), at(to)
                if not self._permitted(src, side) or not self._permitted(dst, -side):
                    return False
                # 未提供车道信息时只允许常规的一次左移，不猜测存在第三条车道。
                if to == 2 and (
                    not src
                    or not src.left_border
                    or src.left_border.type != LineType.DASH_LINE
                    or not dst
                ):
                    return False
            return self._free_gap(
                msg,
                self._line,
                rs,
                to * self._width,
                clamp(span / max(2, msg.main_vehicle.speed), 3.0, 5.0),
            )

        def _shift(self, rs, rd, side, span):
            self._dest += side
            self._direction = side
            self._overtake_active = True
            self._overtake_waiting = False
            self._end_shift = rs + span
            self._shift_span = span
            self._overtake_return = rs if side < 0 else None
            pts = []
            h = self._line.heading_at(rs)
            n = math.ceil(self._line.length / 0.35)
            for j in range(n + 1):
                s = self._line.length * j / n
                x, y = self._line.point_at(s)
                d = rd + (self._dest * self._width - rd) * smoothstep((s - rs) / span)
                pts.append((x - d * math.sin(h), y + d * math.cos(h)))
            self._overtake_plan = Path(pts)

        def _overtake_path(self, msg, path, ego_s, x, y, sim_now):
            if self._line is None:
                return super()._overtake_path(msg, path, ego_s, x, y, sim_now)
            rs, rd, _ = self._line.project(x, y)
            remain = self._finish - rs
            cfg = self.cfg
            self._overtake_waiting = False
            self._overtake_speed_cap = cfg.OVERTAKE_SPEED
            if (
                self._direction
                and rs >= self._end_shift
                and abs(rd - self._dest * self._width) < 0.45
            ):
                self._direction = 0
                if self._dest == 0:
                    self._overtake_active = False
                    self._overtake_return = None
                    self._peers.clear()

            self._observe_stops(msg, sim_now)
            traffic = list(self._traffic(msg, rs))
            # SDK 中不同车可能同号。每条已离开的车道单独跟踪，按预测位置关联。
            # 目标短时不可见时沿最后速度外推，不把丢帧当作已经超过。
            for i, (pos, v, stamp, length) in list(self._peers.items()):
                expected = pos + v * (sim_now - stamp)
                candidates = [
                    (abs(rs + ds - expected), rs + ds, max(0, spd), size)
                    for lane, ds, spd, size, _ in traffic
                    if lane == i
                ]
                if candidates:
                    err, p, speed, size = min(candidates)
                    if err < 3 + min(3, sim_now - stamp):
                        self._peers[i] = (p, speed, sim_now, size)
                        expected, length = p, size
                if rs - expected > 0.5 * (msg.main_vehicle.length + length) + 3.0:
                    del self._peers[i]

            # 不向仍有近距离慢车的右侧车道提前并回，避免来回换道。
            pending = any(
                i < self._dest
                and 0 < ds < cfg.OVERTAKE_TRIGGER
                and -0.3 <= v < cfg.OVERTAKE_SPEED - 0.3
                for i, ds, v, _, _ in traffic
            )
            if not self._direction and not self._crossed:
                leads = sorted(
                    (ds, v, size)
                    for i, ds, v, size, _ in traffic
                    if i == self._dest
                    and 0 < ds <= cfg.OVERTAKE_TRIGGER
                    and -0.3 <= v < cfg.OVERTAKE_SPEED - 0.3
                )
                if leads and self._dest < 2:
                    ds, v, size = leads[0]
                    span = clamp(ds - 5, 10.0, cfg.OVERTAKE_RAMP)
                    # 前方余量充足时先直线建立牵引，再驶入第一段变道曲线。
                    straight = (
                        min(4.5, max(0.0, ds - span - 5.0))
                        if self._dest == 0 and msg.main_vehicle.speed < 1.2
                        else 0.0
                    )
                    if (
                        ds > 10
                        and remain > straight + span + 12 * (self._dest + 1)
                        and self._can_shift(msg, rs, 1, straight + span)
                    ):
                        self._peers[self._dest] = (rs + ds, max(0, v), sim_now, size)
                        self._shift(rs + straight, rd, 1, span)
                    else:
                        self._overtake_waiting = True
                elif self._dest and not self._peers and not pending:
                    span = clamp((remain - 2) / self._dest, 10.0, cfg.OVERTAKE_RAMP)
                    # 前方静止车较近时缩短回道曲线，避免车尾在完成横移前接近它。
                    if leads and abs(leads[0][1]) < 0.1:
                        span = min(span, max(10.0, leads[0][0] - 4.5))
                    if remain >= span and self._can_shift(msg, rs, -1, span):
                        self._shift(rs, rd, -1, span)
                    else:
                        self._overtake_waiting = True

            if not self._overtake_active:
                return self._line, rs, rd, False
            if self._dest and self._direction >= 0 and remain < 12:
                self._overtake_speed_cap = min(
                    self._overtake_speed_cap, math.sqrt(2.4 * max(0, remain - 1.0))
                )
            if self._direction and self._shift_span < 14:
                self._overtake_speed_cap = min(
                    self._overtake_speed_cap, 0.22 * self._shift_span
                )
            plan = self._overtake_plan
            s, d, _ = plan.project(x, y)
            return plan, s, d, True

        def _follow_constraint(
            self, msg, path, ego_s, speed, target, goal_remaining=None, ignore_static=False
        ):
            target, waiting = super()._follow_constraint(
                msg, path, ego_s, speed, target, goal_remaining, ignore_static
            )
            if self._line is not None:
                rs, rd, _ = self._line.project(*self._prev_position)
                # 左侧慢车还在本车前方时，在低速车道内保持纵向余量。
                # 变道途中以实际车身横向位置判断，避免提前释放限速。
                for lane, ds, v, length, ob in self._traffic(msg, rs):
                    if (
                        lane * self._width - rd < self._width * 0.5
                        or not 0 <= ds < 24
                        or v < -0.3
                        or self._beside_parked(msg, ob, path, ego_s)
                    ):
                        continue
                    clearance = ds - 0.5 * (length + msg.main_vehicle.length) - 2.0
                    cap = max(0.0, v + 0.55 * clearance)
                    if cap < target:
                        target = cap
                        waiting = True
            return target, waiting

        def _blinkers(self, path, ego_s, forward):
            if self._line is None:
                return super()._blinkers(path, ego_s, forward)
            return self._direction > 0, self._direction < 0

        def _base_speed(self, msg, path, ego_s, sim_now):
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            if self._line is not None and ego_s >= self._finish:
                self._crossed = True
                return 0.0
            return cap

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            # SDK 不提供评分器的瞬时加速度。补充 GNSS 平面速度矢量差分，避免纯车速遗漏横向变化。
            vx = getattr(msg.pose_gnss, "vel_x", None)
            vy = getattr(msg.pose_gnss, "vel_y", None)
            self._vector_accel = None
            if (
                isinstance(vx, (int, float))
                and isinstance(vy, (int, float))
                and math.isfinite(math.hypot(vx, vy))
            ):
                if self._motion:
                    t, x, y = self._motion
                    if 0.008 <= now - t <= 0.20:
                        self._vector_accel = math.hypot(vx - x, vy - y) / (now - t)
                self._motion = (now, vx, vy)
            else:
                self._motion = None
            if (
                self._crossed
                and not waiting
                and not self._urgent
                and forward
                and speed > 0.1
            ):
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "complex_v22_finish"
                return 0.0, min(self.cfg.MAX_BRAKE, 0.038, 0.04 * speed)
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            u, b = c.command(speed, target, now, straight=True)
            if self._vector_accel is not None and self._vector_accel > 2.6 and u > 0:
                c.drive_mode = "complex_v22_vector_ease"
                u = min(u, 0.0012)
            if waiting and speed > target:
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.055, 0.045 * (speed - target)))
            return u, b

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            if not self._crossed:
                return super()._steer(msg, path, ego_s, speed, forward, ego_d, parking)
            step = self.cfg.STEERING_RATE * 30 * self._frame_dt
            last = self.pursuit.last_steering
            self.pursuit.last_steering = clamp(0.0, last - step, last + step)
            return self.pursuit.last_steering


    # ================= 第 16 题  上下坡驻车  [s16_hill_stop.py] =================
    class HillPedals(BaseLongitudinal):
        def _reset_straight(self):
            self._pedal_model = "hill_v24"
            self._still_time = 0.0
            self._assist = False
            self._launch = True
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._rolling_time = 0.0
            self.settle = 0.0

        def reset(self):
            super().reset()
            self.remaining = None
            self.grade = 0.0
            self.backwards = False
            self.restricted = False
            self.stopping = False
            self.brake_time = 0.0
            self.creep = False
            self.pause = 0.0
            self._gain = 850.0

        def decel(self):
            # 上坡可利用自然减速，避免过早制动又补大油门。下坡提前准备制动力。
            return clamp(self.grade + 0.70, 1.05, 3.18)

        def delay(self):
            return self.cfg.STOP_DELAY - 0.029 * clamp(self.grade / 1.5, 0.0, 1.0)

        def _start(self, v, high, dt):
            # 静止时缓慢试探，车身微动后继续维持牵引，避免只走几厘米又停。
            self._still_time += dt
            self._assist = self._still_time > 0.55
            self.drive_mode = "hill_v24_assist" if self._assist else "hill_v24_launch"
            if high > 2.45 or self.filtered_accel > 1.90:
                self._launch_level = min(self._launch_level, 0.0023)
                self.drive_mode = "hill_v24_ease"
                return 0.0, 0.0
            if high > 1.35:
                self._launch_level = min(self._launch_level, 0.0026)
            elif self._assist:
                change = clamp(
                    0.0019 * (0.83 - max(self.filtered_accel, 0.65 * high)), -0.004, 0.00062
                )
                # 长延迟下不能在动力尚未接合时持续累加。确认微动后再平缓补偿。
                ceiling = 0.00405
                if v > 0.045 or self._still_time > 3.35:
                    ceiling = 0.0052
                    if v < 0.3 and high < 0.4:
                        change = max(change, 0.00092)
                self._launch_level = clamp(
                    self._launch_level + dt * change,
                    0.0021,
                    max(ceiling, self._launch_level),
                )
            u = self._launch_level
            if self._last_speed is not None:
                u = min(u, self.last_throttle + 0.0045 * dt)
            return u, 0.0

        def _drive(self, v, target, dt):
            a, af = self._accel, self.filtered_accel
            high = max(a, af)
            # 仅在有充足行驶空间、没有让行或制动约束时使用起步辅助。
            clear = (
                not self.restricted
                and self.remaining > 3.0
                and target >= 1.5
                and self.grade >= -0.35
                and self.last_brake <= 0
                and not self.backwards
            )
            if not clear or v >= 1.70:
                self._launch = False
            elif self._launch:
                self._rolling_time = self._rolling_time + dt if v >= 1.15 else 0.0
                if self._rolling_time >= 0.32:
                    self._launch = False
            elif v < 0.28:
                self._launch = True
                self._rolling_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            if self._launch:
                return self._start(v, high, dt)
            self._still_time = 0.0
            self._assist = False
            if high > 2.55 or af > 2.15:
                self.drive_mode = "hill_v24_ease"
                return 0.0, 0.0
            if self.backwards and not self.restricted:
                self.drive_mode = "hill_v24_assist"
                return clamp(self.last_throttle + 0.005 * dt, 0.0026, 0.009), 0.0
            self.drive_mode = "hill_v24_drive"
            prediction = v + 0.23 * max(0.0, high)
            want = clamp(1.3 * (target - prediction - 0.07), -1.15, 0.88)
            # 下坡速度上升时跟踪所需减速度，不等到超过巡航速度才突然踩刹车。
            if self.last_brake > 0 or (
                self.last_throttle < 0.0004
                and (v > target + 0.10 or (self.grade < -0.45 and want < 0.25))
            ):
                force = clamp(
                    self.last_brake + dt * 0.063 * (0.8 * a + 0.2 * af - want), 0.0, 0.23
                )
                if a < -2.8:
                    force = min(force, self.last_brake * 0.7)
                if force > 0.0001 or v >= target - 0.18 or self.grade < -0.5:
                    self.drive_mode = "hill_v24_descent"
                    return 0.0, force
            if high > 1.35 or (a > 0.80 and a - af > 0.45):
                self.settle = 0.15
            self.settle = max(0.0, self.settle - dt)
            blend = clamp((v - 1.1) / 1.8, 0.0, 1.0)
            rate = clamp(
                (0.005 + 0.010 * blend) * (want - max(af, 0.7 * a)),
                -0.014 - 0.02 * blend,
                0.0016 + 0.008 * blend,
            )
            # 持续爬坡时，按测得的坡度和车速放宽牵引上限。
            load = max(0.0, self.grade)
            ceiling = 0.0035 + 0.007 * blend + load * (0.002 + 0.007 * blend)
            # 平顺交接，避免切换巡航时把刚建立的牵引强行降到起步临界值以下。
            if clear and v < 1.9:
                ceiling = max(ceiling, min(0.0052, self._launch_level))
            u = clamp(self.last_throttle + rate * dt, 0.0, ceiling)
            if self.settle > 0:
                u = min(u, 0.0013)
            if prediction > target + 0.08 or (
                self.grade < -0.45 and prediction > target - 0.25
            ):
                u = 0.0
            return u, 0.0

        def _stop(self, v, d, dt):
            self.drive_mode = "hill_v24_brake"
            self.brake_time += dt
            delay = max(0.0, self.delay() - self.brake_time)
            margin = max(0.02, d - self.cfg.STOP_AIM - v * delay)
            needed = clamp(v * v / (2 * margin), 0.0, 3.15)
            if d <= self.cfg.STOP_AIM:
                needed = max(needed, 1.1)
            # 以实测减速度修正刹车，坡上已自然减速时不重复加压。
            a, af = self._accel, self.filtered_accel
            err = needed + 0.65 * a + 0.35 * af
            if self.grade > 0.4 and self.brake_time < 0.15:
                err = min(err, needed - self.grade - 0.24)
            rate = clamp((0.068 if self.grade < -0.35 else 0.11) * err, -0.36, 0.27)
            b = clamp(self.last_brake + rate * dt, 0.0, 0.26)
            if self.grade > 0.45:
                b = min(b, max(0.022, (3.9 - self.grade) / 55))
            if a < -3.25:
                b = min(b, self.last_brake * 0.42)
            if (
                self.grade > 0.35
                and d > self.cfg.STOP_CAPTURE
                and (
                    self.backwards
                    or (v < 0.60 and v * v < 1.6 * (self.grade + 0.20) * (d - 0.10))
                )
            ):
                self.creep = True
                self.stopping = False
                return self._creep(v, d, dt)
            if v < 0.05 and d > self.cfg.STOP_CAPTURE:
                self.pause += dt
            else:
                self.pause = 0.0
            if self.pause >= 0.32 or self.backwards:
                self.creep = True
                self.stopping = False
                self.pause = 0.0
                return 0.0, 0.0
            return 0.0, b

        def _creep(self, v, d, dt):
            self.drive_mode = "hill_v24_creep"
            crawl = clamp(0.85 * (d - 0.09), 0.12, 0.40)
            if self.grade < -0.35:
                # 下坡停早只减小制动，让重力恢复前进，避免重新给油。
                return 0.0, clamp(
                    self.last_brake + dt * 0.065 * (self._accel + 1.3 * (v - crawl)),
                    0.0,
                    0.22,
                )
            if self.grade > 0.35:
                signed = -v if self.backwards else v
                correction = clamp(2.1 * (crawl - signed), -0.65, 1.1)
                u = (self.grade + 0.28 + correction) * (1.0 + 0.55 * v * v) / self._gain
                if self._accel > 1.25 and not self.backwards:
                    u *= 0.55
                return clamp(u, 0.0, 0.009), 0.0
            u = clamp(
                self.last_throttle
                + dt
                * clamp(0.010 * (crawl - v) - 0.003 * self.filtered_accel, -0.008, 0.002),
                0.0,
                0.004,
            )
            if self._accel > 0.65 or v > crawl:
                u = 0.0
            return u, 0.0

        def _straight_command(self, v, target, dt):
            d = self.remaining
            if (
                self.last_throttle > 0.001
                and abs(self.filtered_accel) < 0.15
                and v > 1.4
                and not self.stopping
            ):
                scale = (
                    (self.grade + 0.27 + 0.023 * v)
                    * (1.0 + 0.55 * v * v)
                    / self.last_throttle
                )
                self._gain += min(dt * 2.0, 1.0) * (
                    clamp(scale, 400.0, 1350.0) - self._gain
                )
            if self.restricted and v > target:
                self.drive_mode = "hill_v24_yield"
                return 0.0, min(self.cfg.MAX_BRAKE, 0.12 * (v - target))
            # 接近停车点只切换一次到制动。只有确实停早或发生溜车才允许低速修正。
            if not self.stopping and (
                d <= self.cfg.STOP_CAPTURE
                or (
                    (not self.creep or v > 0.45)
                    and v >= 0.12
                    and v
                    >= stopping_speed(d - self.cfg.STOP_AIM, self.decel(), self.delay())
                )
            ):
                self.stopping = True
                self.brake_time = 0.0
            if self.stopping:
                u, b = self._stop(v, d, dt)
            elif self.creep:
                u, b = self._creep(v, d, dt)
            else:
                u, b = self._drive(v, target, dt)
            return min(self.cfg.MAX_THROTTLE, u), min(self.cfg.MAX_BRAKE, b)


    class Scene16(SceneBase):
        NUMBER = 16
        TITLE = "上下坡驻车"
        KIND = SceneKind.STOP
        SETTINGS: ClassVar[dict] = {
            "CRUISE_SPEED": 3.35,
            "STRAIGHT_SPEED": 3.35,
            "LAUNCH_PEDAL": 0.0038,
            "STOP_AIM": 0.070,
            "STOP_CAPTURE": 0.16,
            "STOP_DELAY": 0.15,
            "HOLD_SECONDS": 5.2,
        }
        PEDALS = HillPedals
        LOG_ALL = True

        def _refresh_scene(self, msg):
            super()._refresh_scene(msg)
            if self._base_target is None:
                self._hill_grade = 0.0
                self._hill_last = None
                self._previous_v = 0.0
                self._hill_back = False

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            # 本题为直坡，短轨迹末端有时落在车后，固定回正防止反向追点。
            self.pursuit.reset()
            return 0.0

        def _goal_constraint(self, msg, ego_s, speed, goal_dist, target, sim_now):
            if self.hold_start is not None:
                return 0.0, "hold"
            if goal_dist is None:
                return 0.0, None
            if goal_dist <= self.cfg.STOP_CAPTURE and speed <= 0.055:
                self.hold_start = sim_now
                self._hold_point = self._prev_position
                return 0.0, "hold"
            pose = msg.pose_gnss
            z = number(getattr(pose, "pos_z", None), None)
            vz = number(getattr(pose, "vel_z", None), None)
            self._hill_back = False
            if self._hill_last:
                stamp, d, alt = self._hill_last
                delta = d - goal_dist
                dt = sim_now - stamp
                if 0.001 < dt < 0.4:
                    self._hill_back = delta < -max(0.001, 0.040 * dt) and goal_dist > 0.0
                    if speed > 0.45 and delta > 0:
                        # GNSS 高度差或竖直速度给出坡度。没有高度信息时仍使用车速反馈。
                        if z is not None and alt is not None and abs(z - alt) > 1e-5:
                            sin_grade = (z - alt) / math.hypot(z - alt, delta)
                        elif vz is not None:
                            sin_grade = vz / speed
                        else:
                            # 缺少高度时，用水平位移相对路程的缩短量估计坡度，踏板反馈辅助判别方向。
                            travel = dt * (speed + self._previous_v) * 0.5
                            ratio = clamp(delta / max(1e-5, travel), 0.0, 1.0)
                            brake = msg.main_vehicle.brake
                            if brake is None:
                                brake = self.longitudinal.last_brake
                            sign = -1 if brake > 0.012 or self._hill_grade < -0.5 else 1
                            if self.longitudinal.stopping:
                                sign = math.copysign(1.0, self._hill_grade)
                            sin_grade = (
                                sign * math.sqrt(1.0 - ratio * ratio)
                                if ratio < 0.997
                                else 0.0
                            )
                        self._hill_grade += min(1.0, dt / 0.36) * (
                            clamp(9.81 * sin_grade, -2.65, 2.65) - self._hill_grade
                        )
            self._previous_v = speed
            self._hill_last = (sim_now, goal_dist, z)
            c = self.longitudinal
            c.grade = self._hill_grade
            c.backwards = self._hill_back
            envelope = stopping_speed(goal_dist - self.cfg.STOP_AIM, c.decel(), c.delay())
            return min(target, self.cfg.STRAIGHT_SPEED, max(0.08, envelope)), None

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0 or self._goal_dist is None:
                return c.command(speed, 0.0, now, straight=False)
            c.remaining = self._goal_dist
            c.restricted = waiting or target < self._dbg["goal"] - 1e-6
            return c.command(speed, target, now, straight=True)


    # ================= 第 17 题  丁字路口通行  [s17_junction_t.py] =================
    class JunctionPedals(BaseLongitudinal):
        def _reset_straight(self):
            self._pedal_model = "junction_v25"
            self._still_time = 0.0
            self._assist = False
            self._launch = True
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._rolling_time = 0.0
            self.settle = 0.0

        def _start(self, v, high, dt):
            # 静止时缓慢试探，车身微动后继续维持牵引，避免只走几厘米又停。
            self._still_time += dt
            self._assist = self._still_time > 0.55
            self.drive_mode = (
                "junction_v25_assist" if self._assist else "junction_v25_launch"
            )
            if high > 2.45 or self.filtered_accel > 1.90:
                self._launch_level = min(self._launch_level, 0.0023)
                self.drive_mode = "junction_v25_ease"
                return min(self.cfg.MAX_THROTTLE, 0.00045), 0.0
            if high > 1.35:
                self._launch_level = min(self._launch_level, 0.0026)
            elif self._assist:
                change = clamp(
                    0.0019 * (0.83 - max(self.filtered_accel, 0.65 * high)), -0.004, 0.00062
                )
                # 长延迟下不能在动力尚未接合时持续累加。确认微动后再平缓补偿。
                ceiling = 0.00405
                if v > 0.045 or self._still_time > 3.35:
                    ceiling = 0.0052
                    if v < 0.3 and high < 0.4:
                        change = max(change, 0.00092)
                self._launch_level = clamp(
                    self._launch_level + dt * change,
                    0.0021,
                    max(ceiling, self._launch_level),
                )
            u = self._launch_level
            if self._last_speed is not None:
                u = min(u, self.last_throttle + 0.0045 * dt)
            return min(self.cfg.MAX_THROTTLE, u), 0.0

        def _straight_command(self, v, target, dt):
            a, af = self._accel, self.filtered_accel
            high = max(a, af)
            clear = (
                self.clear and target >= 1.5 and self.last_brake <= 0 and v < target - 0.35
            )
            if not clear or v >= 1.70:
                self._launch = False
            elif self._launch:
                self._rolling_time = self._rolling_time + dt if v >= 1.15 else 0.0
                if self._rolling_time >= 0.32:
                    self._launch = False
            elif v < 0.28:
                self._launch = True
                self._rolling_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            if self._launch:
                return self._start(v, high, dt)
            self._still_time = 0.0
            self._assist = False
            if high > 2.55 or af > 2.15:
                self.drive_mode = "junction_v25_ease"
                return 0.0, 0.0

            prediction = v + 0.24 * max(0.0, high)
            want = clamp(1.25 * (target - prediction - 0.08), -0.85, 0.82)
            if v > target + 0.13 or (self.last_brake > 0 and v > target + 0.03):
                self.drive_mode = "junction_v25_trim"
                b = clamp(
                    (v - target - 0.08) * 0.028,
                    0.0,
                    min(0.032, self.last_brake + 0.065 * dt),
                )
                if min(a, af) < -1.65:
                    b = 0.0
                return 0.0, min(self.cfg.MAX_BRAKE, b)
            if self.last_brake > 0:
                return 0.0, 0.0
            self.drive_mode = "junction_v25_bend" if self.bending else "junction_v25_drive"
            if high > 1.4 or (a > 0.8 and a - af > 0.42):
                self.settle = 0.15
            self.settle = max(0.0, self.settle - dt)
            blend = clamp((v - 1.1) / 1.8, 0.0, 1.0)
            rate = clamp(
                (0.005 + 0.009 * blend) * (want - max(af, 0.7 * a)),
                -0.016 - 0.018 * blend,
                0.0018 + 0.004 * blend,
            )
            limit = 0.00385 + 0.00735 * blend
            u = clamp(self.last_throttle + rate * dt, 0.0, limit)
            if self.settle > 0:
                u = min(u, 0.0013)
            if prediction > target + 0.05:
                u = 0.0
            return min(self.cfg.MAX_THROTTLE, u), 0.0


    class Scene17(SceneBase):
        NUMBER = 17
        TITLE = "丁字路口通行"
        KIND = SceneKind.INTERSECTION
        SETTINGS: ClassVar[dict] = {
            "INTERSECTION_SPEED": 6.5,
            "STOP_LINE_MARGIN": 1.5,
            "SIGNAL_LIGHT_HORIZON": 120.0,
            "STRAIGHT_SPEED": 3.15,
            "LAUNCH_PEDAL": 0.0038,
            "LATERAL_ACCEL": 1.35,
            "STEERING_RATE": 0.086,
            "LOOKAHEAD_MIN": 1.7,
            "LOOKAHEAD_GAIN": 0.40,
        }
        CROSSING = True
        PEDALS = JunctionPedals
        LOG_ALL = True

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            if fresh:
                self._bend_until = -math.inf
                self._plan_speed = self.cfg.STRAIGHT_SPEED
            # 同时检查全局路线和滚动轨迹，提前减速，避免出弯时突然提速。
            curve = path.max_curvature_ahead(ego_s, 11.0, step=1.0)
            if self._measure_path is not path:
                curve = max(
                    curve,
                    self._measure_path.max_curvature_ahead(self._measure_s, 11.0, step=1.0),
                )
            if curve > 0.03 or abs(self.pursuit.last_steering) > 0.12:
                self._bend_until = sim_now + 0.65
            self.longitudinal.bending = sim_now <= self._bend_until
            desired = 1.98 if self.longitudinal.bending else self.cfg.STRAIGHT_SPEED
            # 若进场已有较高车速，分段释放速度，实际踏板始终受 STRAIGHT_SPEED 约束。
            if fresh:
                self._plan_speed = max(desired, msg.main_vehicle.speed + 0.06)
            dt = self._frame_dt
            self._plan_speed = clamp(
                desired, self._plan_speed - 0.58 * dt, self._plan_speed + 0.36 * dt
            )
            return min(cap, self._plan_speed)

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            constrained = target < self._dbg["base"] - 1e-6
            c.clear = (
                not waiting
                and not constrained
                and self._path_source in ("route", "trajectory")
            )
            u, b = c.command(speed, target, now, straight=True)
            if constrained and speed > target:
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            previous = self.pursuit.last_steering
            steering = super()._steer(msg, path, ego_s, speed, forward, ego_d, parking)
            # 极小半径时用前方切线变化提前转向，缓弯维持原跟踪器输出。
            ref = self._measure_path
            s = self._measure_s
            delta = wrap_angle(
                ref.smooth_heading(s + 2.35) - ref.smooth_heading(max(0.0, s - 0.42))
            )
            if forward and abs(delta) > 0.60:
                turn = clamp((abs(delta) - 0.60) / 0.39, 0.0, 1.0)
                if delta > 0:
                    steering = min(steering, -turn)
                else:
                    steering = max(steering, turn)
            step = self.cfg.STEERING_RATE * 30.0 * self._frame_dt
            steering = clamp(steering, previous - step, previous + step)
            self.pursuit.last_steering = steering
            return steering


    # ================= 第 18 题  十字路口通行  [s18_crossroads.py] =================
    class CrossroadsPedals(BaseLongitudinal):
        def _reset_straight(self):
            self._pedal_model = "crossroads_v27"
            self._still_time = 0.0
            self._assist = False
            self._launch = True
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._rolling_time = 0.0
            self.settle = 0.0
            self.weak_time = 0.0
            self.probe_time = 0.0
            self.probe_start = None
            self.low_gain = False
            self.slow_roll = 0.0

        def _start(self, v, high, dt):
            # 静止时缓慢试探，车身微动后继续维持牵引，避免只走几厘米又停。
            self._still_time += dt
            self._assist = self._still_time > 0.55
            self.drive_mode = (
                "crossroads_v27_assist" if self._assist else "crossroads_v27_launch"
            )
            if high > 2.45 or self.filtered_accel > 1.90:
                self._launch_level = min(self._launch_level, 0.0023)
                self.drive_mode = "crossroads_v27_ease"
                return min(self.cfg.MAX_THROTTLE, 0.00045), 0.0
            if high > 1.35:
                self._launch_level = min(self._launch_level, 0.0026)
            elif self._assist:
                change = clamp(
                    0.0019 * (0.83 - max(self.filtered_accel, 0.65 * high)), -0.004, 0.00062
                )
                # 长延迟下不能在动力尚未接合时持续累加。确认微动后再平缓补偿。
                ceiling = 0.00405
                if v > 0.045 or self._still_time > 3.35:
                    ceiling = 0.0052
                    if v < 0.3 and high < 0.4:
                        change = max(change, 0.00092)
                self._launch_level = clamp(
                    self._launch_level + dt * change,
                    0.0021,
                    max(ceiling, self._launch_level),
                )
            u = self._launch_level
            if self._last_speed is not None:
                u = min(u, self.last_throttle + 0.0045 * dt)
            return min(self.cfg.MAX_THROTTLE, u), 0.0

        def _straight_command(self, v, target, dt):
            a, af = self._accel, self.filtered_accel
            high = max(a, af)
            # 小步提高油门后再次验证响应。动力未接合、车速不变时不切换。
            if self._launch and self.clear and v < 0.16 and self._still_time < 1.1:
                if self.probe_start is None:
                    if 0.05 < a < 0.13 and 0.0035 <= self.last_throttle <= 0.0037:
                        self.weak_time += dt
                    else:
                        self.weak_time = 0.0
                    if self.weak_time >= 0.17 and v > 0.01:
                        self.probe_start = a
                if self.probe_start is not None and 0.035 < a < 0.22:
                    self.probe_time += dt
                    if self.probe_time < 0.37:
                        self.drive_mode = "crossroads_v27_probe"
                        return min(0.00455, self.cfg.MAX_THROTTLE), 0.0
                    self.low_gain = 0.016 < a - self.probe_start < 0.075
            if high > 1.5:
                self.low_gain = False
                self.probe_start = None
            clear = (
                self.clear and target >= 1.5 and self.last_brake <= 0 and v < target - 0.35
            )
            if not clear or v >= 1.70:
                self._launch = False
            elif self._launch:
                self._rolling_time = self._rolling_time + dt if v >= 1.15 else 0.0
                if self._rolling_time >= 0.32:
                    self._launch = False
            elif v < 0.28:
                self._launch = True
                self._rolling_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            # 仅在直道且前方可通行时补偿持续低速。等到车轮已滚动，避免动力接合延迟造成冲击。
            if clear and not self.bending and 0.12 <= v < target - 0.55 and af < 1.15 and high < 2.1:
                self.slow_roll += dt
            else:
                self.slow_roll = 0.0
            if self.slow_roll >= 0.18:
                self.drive_mode = "crossroads_v27_pull"
                ceiling = min(0.012, 0.00395 + 0.00165*v*v)
                rate = clamp(0.010*(1.20 - af) - 0.004*max(0, a-af), -0.012, 0.006)
                return clamp(self.last_throttle + dt*rate, 0, min(ceiling, self.cfg.MAX_THROTTLE)), 0.0
            if self._launch:
                return self._start(v, high, dt)
            self._still_time = 0.0
            self._assist = False
            if high > 2.55 or af > 2.15:
                self.drive_mode = "crossroads_v27_ease"
                return 0.0, 0.0

            prediction = v + 0.24 * max(0.0, high)
            want = clamp(1.25 * (target - prediction - 0.08), -0.85, 0.82)
            if v > target + 0.13 or (self.last_brake > 0 and v > target + 0.03):
                self.drive_mode = "crossroads_v27_trim"
                b = clamp(
                    (v - target - 0.08) * 0.028,
                    0.0,
                    min(0.032, self.last_brake + 0.065 * dt),
                )
                if min(a, af) < -1.65:
                    b = 0.0
                return 0.0, min(self.cfg.MAX_BRAKE, b)
            if self.last_brake > 0:
                return 0.0, 0.0
            self.drive_mode = "crossroads_v27_bend" if self.bending else "crossroads_v27_drive"
            if high > 1.4 or (a > 0.8 and a - af > 0.42):
                self.settle = 0.15
            self.settle = max(0.0, self.settle - dt)
            blend = clamp((v - 1.1) / 1.8, 0.0, 1.0)
            rate = clamp(
                (0.005 + 0.009 * blend) * (want - max(af, 0.7 * a)),
                -0.016 - 0.018 * blend,
                0.0018 + 0.004 * blend,
            )
            limit = 0.00385 + 0.00735 * blend
            u = clamp(self.last_throttle + rate * dt, 0.0, limit)
            if self.settle > 0:
                u = min(u, 0.0013)
            if prediction > target + 0.05:
                u = 0.0
            return min(self.cfg.MAX_THROTTLE, u), 0.0


    class Scene18(SceneBase):
        NUMBER = 18
        TITLE = "十字路口通行"
        KIND = SceneKind.INTERSECTION
        SETTINGS: ClassVar[dict] = {
            "INTERSECTION_SPEED": 6.5,
            "STOP_LINE_MARGIN": 1.5,
            "SIGNAL_LATERAL": 13.0,
            "STRAIGHT_SPEED": 3.9,
            "LAUNCH_PEDAL": 0.0036,
            "LATERAL_ACCEL": 1.35,
            "STEERING_RATE": 0.086,
            "LOOKAHEAD_MIN": 1.7,
            "LOOKAHEAD_GAIN": 0.40,
        }
        CROSSING = True
        PEDALS = CrossroadsPedals
        LOG_ALL = True

        def _step_valid(self, msg):
            # 引擎在速度低于 0.08 时补足驻车制动力。临时配置只用于本帧正常等灯。
            original = self.cfg
            try:
                return super()._step_valid(msg)
            finally:
                self.cfg = original

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            if fresh:
                self._bend_until = -math.inf
                self._weak_drive = False
                self._light_hold = False
                self._plan_speed = self.cfg.STRAIGHT_SPEED
            # 同时检查全局路线和滚动轨迹，提前减速，避免出弯时突然提速。
            curve = path.max_curvature_ahead(ego_s, 11.0, step=1.0)
            if self._measure_path is not path:
                curve = max(
                    curve,
                    self._measure_path.max_curvature_ahead(self._measure_s, 11.0, step=1.0),
                )
            if curve > 0.03 or abs(self.pursuit.last_steering) > 0.12:
                self._bend_until = sim_now + 0.65
            self.longitudinal.bending = sim_now <= self._bend_until
            desired = 1.98 if self.longitudinal.bending else self.cfg.STRAIGHT_SPEED
            # 若进场已有较高车速，分段释放速度，实际踏板始终受 STRAIGHT_SPEED 约束。
            if fresh:
                self._plan_speed = max(desired, msg.main_vehicle.speed + 0.06)
            dt = self._frame_dt
            self._plan_speed = clamp(
                desired, self._plan_speed - 0.58 * dt, self._plan_speed + 0.36 * dt
            )
            if self._weak_drive and not self.longitudinal.bending:
                return min(cap, 4.55)
            return min(cap, self._plan_speed)

        def _signal_constraint(self, msg, path, measure_path, measure_s, ego_s, speed, target):
            cap, blocked = super()._signal_constraint(
                msg, path, measure_path, measure_s, ego_s, speed, target)
            self._stop_distance = None
            if self._weak_drive:
                return cap, blocked
            if blocked and self._signal_memory is not None:
                gap = self._signal_memory.gap - self._half_length(msg) - self.cfg.STOP_LINE_MARGIN
                self._stop_distance = gap
                # 为制动响应预留时间，接近停止点时按剩余距离降低目标速度。
                cap = min(cap, math.sqrt(0.16 + 2.1 * max(0, gap)) - 0.4, max(0, gap))
            self._signal_cap = cap
            return cap, blocked

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            dist = getattr(self, "_stop_distance", None)
            signal_only = dist is not None and target >= self._signal_cap - 1e-6
            release = self._light_hold
            self._light_hold = False
            if (signal_only and forward and not self._urgent and target <= 0
                    and dist > -0.85 and speed < (0.28 if release else 0.14)):
                self._light_hold = True
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "crossroads_v27_hold"
                self.cfg = copy(self.cfg)
                self.cfg.MAX_BRAKE = 0.009
                return 0.0, self.cfg.MAX_BRAKE
            if getattr(c, "low_gain", False):
                self._weak_drive = True
            if self._weak_drive and (c._accel > 4.35 or c.filtered_accel > 4.1):
                self._weak_drive = False
            if self._weak_drive:
                if speed < 0.08 and target <= 0:
                    self._weak_drive = False
                return super()._pedals(msg, speed, target, now, forward, waiting)
            # 正常红灯停车时避免低速直接满刹。紧急避障或制动距离不足时保留强制制动。
            if (signal_only and forward and not self._urgent and target <= 0
                    and speed >= 0.08 and speed**2/3.0 + 0.2*speed < dist + 1.1):
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "crossroads_v27_stop"
                return 0.0, clamp(0.045 * speed, 0.006, 0.033)
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            constrained = target < self._dbg["base"] - 1e-6
            c.clear = (not waiting or signal_only) and not constrained and self._path_source in ("route", "trajectory")
            # 真实放行、无冲突才恢复起步。保留速度差分历史，解除上一帧的制动记忆。
            if release and c.clear and speed < 0.28 and target >= 1.5:
                c.last_brake = 0.0
                c.last_throttle = self.cfg.LAUNCH_PEDAL
            previous_brake = c.last_brake
            u, b = c.command(speed, target, now, straight=True)
            if signal_only and dist < 0.45 and speed > 0.08:
                u = 0.0
            if constrained and speed > target:
                if signal_only and dist > 0.0:
                    limit = min(0.065, previous_brake + 0.14*self._frame_dt)
                    b = min(limit, max(b, 0.09*(speed-target)))
                    if c._accel < -1.9:
                        b = 0.0
                    c.last_brake = b
                    return 0.0, b
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            if self._light_hold:
                self.pursuit.last_steering = 0.0
                return 0.0
            previous = self.pursuit.last_steering
            steering = super()._steer(msg, path, ego_s, speed, forward, ego_d, parking)
            # 极小半径时用前方切线变化提前转向，缓弯维持原跟踪器输出。
            ref = self._measure_path
            s = self._measure_s
            delta = wrap_angle(
                ref.smooth_heading(s + 2.35) - ref.smooth_heading(max(0.0, s - 0.42))
            )
            if forward and abs(delta) > 0.60:
                turn = clamp((abs(delta) - 0.60) / 0.39, 0.0, 1.0)
                if delta > 0:
                    steering = min(steering, -turn)
                else:
                    steering = max(steering, turn)
            step = self.cfg.STEERING_RATE * 30.0 * self._frame_dt
            steering = clamp(steering, previous - step, previous + step)
            self.pursuit.last_steering = steering
            return steering


    # ================= 第 19 题  无保护左转  [s19_unprotected_left.py] =================
    class LeftTurnPedals(BaseLongitudinal):
        def _reset_straight(self):
            self._pedal_model = "left_v29"
            self._still_time = 0.0
            self._assist = False
            self._launch = True
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._rolling_time = 0.0
            self.settle = 0.0
            self.weak_time = 0.0
            self.probe_time = 0.0
            self.probe_start = None
            self.low_gain = False
            self.slow_roll = 0.0

        def _start(self, v, high, dt):
            # 静止时缓慢试探，车身微动后继续维持牵引，避免只走几厘米又停。
            self._still_time += dt
            self._assist = self._still_time > 0.55
            self.drive_mode = "left_v29_assist" if self._assist else "left_v29_launch"
            if high > 2.45 or self.filtered_accel > 1.90:
                self._launch_level = min(self._launch_level, 0.0023)
                self.drive_mode = "left_v29_ease"
                return min(self.cfg.MAX_THROTTLE, 0.00045), 0.0
            if high > 1.35:
                self._launch_level = min(self._launch_level, 0.0026)
            elif self._assist:
                change = clamp(
                    0.0019 * (0.83 - max(self.filtered_accel, 0.65 * high)), -0.004, 0.00062
                )
                # 长延迟下不能在动力尚未接合时持续累加。确认微动后再平缓补偿。
                ceiling = 0.00405
                if v > 0.045 or self._still_time > 3.35:
                    ceiling = 0.0052
                    if v < 0.3 and high < 0.4:
                        change = max(change, 0.00092)
                self._launch_level = clamp(
                    self._launch_level + dt * change,
                    0.0021,
                    max(ceiling, self._launch_level),
                )
            u = self._launch_level
            if self._last_speed is not None:
                u = min(u, self.last_throttle + 0.0045 * dt)
            return min(self.cfg.MAX_THROTTLE, u), 0.0

        def _straight_command(self, v, target, dt):
            a, af = self._accel, self.filtered_accel
            high = max(a, af)
            # 小步提高油门后再次验证响应。动力未接合、车速不变时不切换。
            if self._launch and self.clear and v < 0.16 and self._still_time < 1.1:
                if self.probe_start is None:
                    if 0.05 < a < 0.13 and 0.0035 <= self.last_throttle <= 0.0037:
                        self.weak_time += dt
                    else:
                        self.weak_time = 0.0
                    if self.weak_time >= 0.17 and v > 0.01:
                        self.probe_start = a
                if self.probe_start is not None and 0.035 < a < 0.22:
                    self.probe_time += dt
                    if self.probe_time < 0.37:
                        self.drive_mode = "left_v29_probe"
                        return min(0.00455, self.cfg.MAX_THROTTLE), 0.0
                    self.low_gain = 0.016 < a - self.probe_start < 0.075
            if high > 1.5:
                self.low_gain = False
                self.probe_start = None
            clear = (
                self.clear and target >= 1.5 and self.last_brake <= 0 and v < target - 0.35
            )
            if not clear or v >= 1.70:
                self._launch = False
            elif self._launch:
                self._rolling_time = self._rolling_time + dt if v >= 1.15 else 0.0
                if self._rolling_time >= 0.32:
                    self._launch = False
            elif v < 0.28:
                self._launch = True
                self._rolling_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            # 仅在直道且前方可通行时补偿持续低速。等到车轮已滚动，避免动力接合延迟造成冲击。
            if (
                clear
                and not self.bending
                and 0.12 <= v < target - 0.55
                and af < 1.15
                and high < 2.1
            ):
                self.slow_roll += dt
            else:
                self.slow_roll = 0.0
            if self.slow_roll >= 0.18:
                self.drive_mode = "left_v29_pull"
                ceiling = min(0.012, 0.00395 + 0.00165 * v * v)
                rate = clamp(0.010 * (1.20 - af) - 0.004 * max(0, a - af), -0.012, 0.006)
                return clamp(
                    self.last_throttle + dt * rate, 0, min(ceiling, self.cfg.MAX_THROTTLE)
                ), 0.0
            if self._launch:
                return self._start(v, high, dt)
            self._still_time = 0.0
            self._assist = False
            if high > 2.55 or af > 2.15:
                self.drive_mode = "left_v29_ease"
                return 0.0, 0.0

            prediction = v + 0.24 * max(0.0, high)
            want = clamp(1.25 * (target - prediction - 0.08), -0.85, 0.82)
            if v > target + 0.13 or (self.last_brake > 0 and v > target + 0.03):
                self.drive_mode = "left_v29_trim"
                b = clamp(
                    (v - target - 0.08) * 0.028,
                    0.0,
                    min(0.032, self.last_brake + 0.065 * dt),
                )
                if min(a, af) < -1.65:
                    b = 0.0
                return 0.0, min(self.cfg.MAX_BRAKE, b)
            if self.last_brake > 0:
                return 0.0, 0.0
            self.drive_mode = "left_v29_bend" if self.bending else "left_v29_drive"
            if high > 1.4 or (a > 0.8 and a - af > 0.42):
                self.settle = 0.15
            self.settle = max(0.0, self.settle - dt)
            blend = clamp((v - 1.1) / 1.8, 0.0, 1.0)
            rate = clamp(
                (0.005 + 0.009 * blend) * (want - max(af, 0.7 * a)),
                -0.016 - 0.018 * blend,
                0.0018 + 0.004 * blend,
            )
            limit = 0.00385 + 0.00735 * blend
            u = clamp(self.last_throttle + rate * dt, 0.0, limit)
            if self.settle > 0:
                u = min(u, 0.0013)
            if prediction > target + 0.05:
                u = 0.0
            return min(self.cfg.MAX_THROTTLE, u), 0.0


    class Scene19(SceneBase):
        NUMBER = 19
        TITLE = "无保护左转"
        KIND = SceneKind.INTERSECTION
        SETTINGS: ClassVar[dict] = {
            "INTERSECTION_SPEED": 6.5,
            "STOP_LINE_MARGIN": 1.5,
            "SIGNAL_LATERAL": 12.0,
            "CLEAR_SECONDS": 0.45,
            "STRAIGHT_SPEED": 3.9,
            "LAUNCH_PEDAL": 0.0036,
            "LATERAL_ACCEL": 1.35,
            "STEERING_RATE": 0.086,
            "LOOKAHEAD_MIN": 1.7,
            "LOOKAHEAD_GAIN": 0.40,
        }
        CROSSING = True
        SIGNAL_DIRECTION = LEFT_TURN
        PEDALS = LeftTurnPedals
        LOG_ALL = True

        def _step_valid(self, msg):
            # 引擎在速度低于 0.08 时补足驻车制动力。临时配置只用于本帧正常等灯。
            original = self.cfg
            try:
                return super()._step_valid(msg)
            finally:
                self.cfg = original

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            if fresh:
                self._bend_until = -math.inf
                self._weak_drive = False
                self._light_hold = False
                self._entry_heading = path.smooth_heading(ego_s)
                self._entry_key = None
                self._brake_since = None
                self._sensitive_brake = False
                self._prepare_stop = False
                self._phase_end = None
                self._plan_speed = self.cfg.STRAIGHT_SPEED
            # 同时检查全局路线和滚动轨迹，提前减速，避免出弯时突然提速。
            curve = path.max_curvature_ahead(ego_s, 11.0, step=1.0)
            if self._measure_path is not path:
                curve = max(
                    curve,
                    self._measure_path.max_curvature_ahead(self._measure_s, 11.0, step=1.0),
                )
            if curve > 0.03 or abs(self.pursuit.last_steering) > 0.12:
                self._bend_until = sim_now + 0.65
            self.longitudinal.bending = sim_now <= self._bend_until
            desired = 1.98 if self.longitudinal.bending else self.cfg.STRAIGHT_SPEED
            # 若进场已有较高车速，分段释放速度，实际踏板始终受 STRAIGHT_SPEED 约束。
            if fresh:
                self._plan_speed = max(desired, msg.main_vehicle.speed + 0.06)
            dt = self._frame_dt
            self._plan_speed = clamp(
                desired, self._plan_speed - 0.58 * dt, self._plan_speed + 0.36 * dt
            )
            if self._weak_drive and not self.longitudinal.bending:
                return min(cap, 4.55)
            return min(cap, self._plan_speed)

        def _lane_debug(self, x, y):
            return (
                super()._lane_debug(x, y)
                + " 灯组(id/road/左/直/前/侧)="
                + getattr(self, "_lamp_debug", "")
            )

        def _signal_constraint(
            self, msg, path, measure_path, measure_s, ego_s, speed, target
        ):
            # 灯杆位于入口对面，沿弯道投影会把横向道路的灯误当成本车灯。
            # 只用入口直线定位停止线和灯组，转向和避让仍使用真实弯道。
            x, y = self._prev_position
            ux, uy = math.cos(self._entry_heading), math.sin(self._entry_heading)
            axis = Path([(x, y), (x + 130 * ux, y + 130 * uy)])
            rid = _nearest_road_id(self.static, x, y)
            lines = line_candidates(self.static, axis, 0, self.cfg.SIGNAL_LIGHT_HORIZON)
            gap = min((d for d, _, zebra in lines if not zebra), default=None)
            ranked, info = [], []
            for lamp in msg.lights:
                lx, ly = xy(lamp.position)
                front = (lx - x) * ux + (ly - y) * uy
                side = (ly - y) * ux - (lx - x) * uy
                key = (
                    str(field(lamp, "id", default="")),
                    str(field(lamp, "road_id", default="")),
                )
                left, _ = _state_for_movement(lamp, LEFT_TURN)
                straight, _ = _state_for_movement(lamp, STRAIGHT)
                info.append(
                    f"{key[0]}/{key[1]}/{left.name}/{straight.name}/{front:.1f}/{side:.1f}"
                )
                if self._entry_key is not None and key != self._entry_key:
                    continue
                if front < -1 or front > self.cfg.SIGNAL_LIGHT_HORIZON:
                    continue
                same = rid is not None and key[1] == str(rid)
                if abs(side) > self.cfg.SIGNAL_LATERAL and not same:
                    continue
                if gap is not None and not -5 <= front - gap <= 55:
                    continue
                ranked.append((abs(side) + (0 if same else 20), key, lamp))
            self._lamp_debug = " ".join(info)
            view = copy(msg)
            view.lights = [min(ranked, key=lambda item: item[:2])[2]] if ranked else []
            if self._passed_lights:
                self._stop_distance = None
                self._last_signal = None
                return target, False
            cap, blocked = super()._signal_constraint(
                msg=view,
                path=path,
                measure_path=axis,
                measure_s=0.0,
                ego_s=ego_s,
                speed=speed,
                target=target,
            )
            if self._signal_memory is not None:
                self._entry_key = self._signal_memory.key
            if self._passed_lights:
                self._last_signal = None
                self._stop_distance = None
                return target, False
            self._stop_distance = None
            # 绿灯末段：以车头抵达停止线所需时间判断能否在变灯前进入。
            # 剩余时间缺失或一直为零时不据此停车，也不按倒计时自行放行。
            signal = self._last_signal
            now = float(msg.scene_status.used_time)
            if blocked or signal is None or signal.state.name != "GREEN":
                self._prepare_stop = False
                self._phase_end = None
            elif self._signal_memory is not None:
                front = self._signal_memory.gap - self._half_length(msg)
                remaining = signal.remaining
                if self._phase_end is not None and (
                    now > self._phase_end + 0.35 or now + remaining > self._phase_end + 0.6
                ):
                    self._prepare_stop = False
                    self._phase_end = None
                if not self._prepare_stop and 0 < remaining <= 4.5:
                    reach = max(speed, 0.55) * max(remaining - 0.4, 0)
                    room = front - self.cfg.STOP_LINE_MARGIN
                    if front > reach and room > 0.30 * speed + speed * speed / 4.4:
                        self._prepare_stop = True
                        self._phase_end = now + remaining
                if self._prepare_stop:
                    blocked = True
            if blocked and self._signal_memory is not None:
                gap = (
                    self._signal_memory.gap
                    - self._half_length(msg)
                    - self.cfg.STOP_LINE_MARGIN
                )
                self._stop_distance = gap
                cap = min(cap, stopping_speed(gap, 0.88, 0.55), max(0, gap))
                if gap <= 0.22:
                    cap = 0.0
            self._signal_cap = cap
            return cap, blocked

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            dist = getattr(self, "_stop_distance", None)
            signal_only = dist is not None and target >= self._signal_cap - 1e-6
            if not signal_only or c.last_brake <= 0:
                self._brake_since = None
                self._sensitive_brake = False
            release = self._light_hold
            self._light_hold = False
            if (
                signal_only
                and forward
                and not self._urgent
                and target <= 0
                and dist > -1.40
                and speed < (0.28 if release else 0.14)
            ):
                self._light_hold = True
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "left_v29_hold"
                self.cfg = copy(self.cfg)
                self.cfg.MAX_BRAKE = 0.009
                return 0.0, self.cfg.MAX_BRAKE
            if getattr(c, "low_gain", False):
                self._weak_drive = True
            if self._weak_drive and (c._accel > 4.35 or c.filtered_accel > 4.1):
                self._weak_drive = False
            if self._weak_drive:
                if speed < 0.08 and target <= 0:
                    self._weak_drive = False
                return super()._pedals(msg, speed, target, now, forward, waiting)
            # 突然变红时按车头剩余空间分配制动，保留安全控制的紧急制动优先级。
            if (
                signal_only
                and forward
                and not self._urgent
                and speed >= 0.08
                and (target <= 0 or (speed > target + 0.55 and dist < 2.0))
            ):
                last = c.last_brake
                if self._brake_since is None:
                    self._brake_since = now
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "left_v29_stop"
                room = max(0.15, dist + self.cfg.STOP_LINE_MARGIN - 0.35 - 0.16 * speed)
                required = speed**2 / (2 * room)
                effort = clamp(max(0.032 * speed, required / 32), 0.006, 0.105)
                if c._accel < -2.7 and (last < 0.08 or required < 2.3):
                    effort = min(effort, max(0.012, last - 0.32 * self._frame_dt))
                elif c._accel < -1.7:
                    effort = min(effort, max(0.015, last))
                if speed > 1.5:
                    limit = max(0.046, last + 0.18 * self._frame_dt)
                else:
                    limit = last + 0.20 * self._frame_dt
                if now - self._brake_since >= 0.15 and c._accel > -1.3 and required > 1.8:
                    limit = max(limit, last + 0.58 * self._frame_dt)
                    effort = min(0.115, required / 23)
                if c._accel < -2.85 and last <= 0.075:
                    self._sensitive_brake = True
                if self._sensitive_brake or now - self._brake_since < 0.115:
                    limit = min(limit, 0.047)
                return 0.0, min(effort, limit, self.cfg.MAX_BRAKE)
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            constrained = target < self._dbg["base"] - 1e-6
            c.clear = (
                (not waiting or signal_only)
                and not constrained
                and self._path_source in ("route", "trajectory")
            )
            # 真实放行、无冲突才恢复起步。保留速度差分历史，解除上一帧的制动记忆。
            if release and c.clear and speed < 0.28 and target >= 1.5:
                c.last_brake = 0.0
                c.last_throttle = self.cfg.LAUNCH_PEDAL
            previous_brake = c.last_brake
            u, b = c.command(speed, target, now, straight=True)
            if signal_only and dist < 0.45 and speed > 0.08:
                u = 0.0
            if constrained and speed > target:
                if signal_only and dist > 0.0:
                    limit = min(0.049, previous_brake + 0.13 * self._frame_dt)
                    b = min(limit, max(b, 0.09 * (speed - target)))
                    if c._accel < -1.9:
                        b = 0.0
                    c.drive_mode = "left_v29_approach"
                    c.last_brake = b
                    return 0.0, b
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            if self._light_hold:
                self.pursuit.last_steering = 0.0
                return 0.0
            previous = self.pursuit.last_steering
            steering = super()._steer(msg, path, ego_s, speed, forward, ego_d, parking)
            # 极小半径时用前方切线变化提前转向，缓弯维持原跟踪器输出。
            ref = self._measure_path
            s = self._measure_s
            delta = wrap_angle(
                ref.smooth_heading(s + 2.35) - ref.smooth_heading(max(0.0, s - 0.42))
            )
            if forward and abs(delta) > 0.60:
                turn = clamp((abs(delta) - 0.60) / 0.39, 0.0, 1.0)
                if delta > 0:
                    steering = min(steering, -turn)
                else:
                    steering = max(steering, turn)
            step = self.cfg.STEERING_RATE * 30.0 * self._frame_dt
            steering = clamp(steering, previous - step, previous + step)
            self.pursuit.last_steering = steering
            return steering


    # ================= 第 20 题  有行人右转  [s20_right_pedestrian.py] =================
    class RightTurnPedals(BaseLongitudinal):
        def _reset_straight(self):
            self._pedal_model = "right_v31"
            self._still_time = 0.0
            self._assist = False
            self._launch = True
            self._launch_level = self.cfg.LAUNCH_PEDAL
            self._rolling_time = 0.0
            self.settle = 0.0
            self.weak_time = 0.0
            self.probe_time = 0.0
            self.probe_start = None
            self.low_gain = False
            self.slow_roll = 0.0

        def _start(self, v, high, dt):
            # 静止时缓慢试探，车身微动后继续维持牵引，避免只走几厘米又停。
            self._still_time += dt
            self._assist = self._still_time > 0.55
            self.drive_mode = "right_v31_assist" if self._assist else "right_v31_launch"
            if high > 2.45 or self.filtered_accel > 1.90:
                self._launch_level = min(self._launch_level, 0.0023)
                self.drive_mode = "right_v31_ease"
                return min(self.cfg.MAX_THROTTLE, 0.00045), 0.0
            if high > 1.35:
                self._launch_level = min(self._launch_level, 0.0026)
            elif self._assist:
                change = clamp(
                    0.0019 * (0.83 - max(self.filtered_accel, 0.65 * high)), -0.004, 0.00062
                )
                # 长延迟下不能在动力尚未接合时持续累加。确认微动后再平缓补偿。
                ceiling = 0.00405
                if v > 0.045 or self._still_time > 3.35:
                    ceiling = 0.0052
                    if v < 0.3 and high < 0.4:
                        change = max(change, 0.00092)
                self._launch_level = clamp(
                    self._launch_level + dt * change,
                    0.0021,
                    max(ceiling, self._launch_level),
                )
            u = self._launch_level
            if self._last_speed is not None:
                u = min(u, self.last_throttle + 0.0045 * dt)
            return min(self.cfg.MAX_THROTTLE, u), 0.0

        def _straight_command(self, v, target, dt):
            a, af = self._accel, self.filtered_accel
            high = max(a, af)
            # 小步提高油门后再次验证响应。动力未接合、车速不变时不切换。
            if self._launch and self.clear and v < 0.16 and self._still_time < 1.1:
                if self.probe_start is None:
                    if 0.05 < a < 0.13 and 0.0035 <= self.last_throttle <= 0.0037:
                        self.weak_time += dt
                    else:
                        self.weak_time = 0.0
                    if self.weak_time >= 0.17 and v > 0.01:
                        self.probe_start = a
                if self.probe_start is not None and 0.035 < a < 0.22:
                    self.probe_time += dt
                    if self.probe_time < 0.37:
                        self.drive_mode = "right_v31_probe"
                        return min(0.00455, self.cfg.MAX_THROTTLE), 0.0
                    self.low_gain = 0.016 < a - self.probe_start < 0.075
            if high > 1.5:
                self.low_gain = False
                self.probe_start = None
            clear = (
                self.clear and target >= 1.5 and self.last_brake <= 0 and v < target - 0.35
            )
            if not clear or v >= 1.70:
                self._launch = False
            elif self._launch:
                self._rolling_time = self._rolling_time + dt if v >= 1.15 else 0.0
                if self._rolling_time >= 0.32:
                    self._launch = False
            elif v < 0.28:
                self._launch = True
                self._rolling_time = 0.0
                self._launch_level = self.cfg.LAUNCH_PEDAL
            # 仅在直道且前方可通行时补偿持续低速。等到车轮已滚动，避免动力接合延迟造成冲击。
            if (
                clear
                and not self.bending
                and 0.12 <= v < target - 0.55
                and af < 1.15
                and high < 2.1
            ):
                self.slow_roll += dt
            else:
                self.slow_roll = 0.0
            if self.slow_roll >= 0.18:
                self.drive_mode = "right_v31_pull"
                ceiling = min(0.012, 0.00395 + 0.00165 * v * v)
                rate = clamp(0.010 * (1.20 - af) - 0.004 * max(0, a - af), -0.012, 0.006)
                return clamp(
                    self.last_throttle + dt * rate, 0, min(ceiling, self.cfg.MAX_THROTTLE)
                ), 0.0
            if self._launch:
                return self._start(v, high, dt)
            self._still_time = 0.0
            self._assist = False
            if high > 2.55 or af > 2.15:
                self.drive_mode = "right_v31_ease"
                return 0.0, 0.0

            prediction = v + 0.24 * max(0.0, high)
            want = clamp(1.25 * (target - prediction - 0.08), -0.85, 0.82)
            if v > target + 0.13 or (self.last_brake > 0 and v > target + 0.03):
                self.drive_mode = "right_v31_trim"
                b = clamp(
                    (v - target - 0.08) * 0.028,
                    0.0,
                    min(0.032, self.last_brake + 0.065 * dt),
                )
                if min(a, af) < -1.65:
                    b = 0.0
                return 0.0, min(self.cfg.MAX_BRAKE, b)
            if self.last_brake > 0:
                return 0.0, 0.0
            self.drive_mode = "right_v31_bend" if self.bending else "right_v31_drive"
            if high > 1.4 or (a > 0.8 and a - af > 0.42):
                self.settle = 0.15
            self.settle = max(0.0, self.settle - dt)
            blend = clamp((v - 1.1) / 1.8, 0.0, 1.0)
            rate = clamp(
                (0.005 + 0.009 * blend) * (want - max(af, 0.7 * a)),
                -0.016 - 0.018 * blend,
                0.0018 + 0.004 * blend,
            )
            limit = 0.00385 + 0.00735 * blend
            u = clamp(self.last_throttle + rate * dt, 0.0, limit)
            if self.settle > 0:
                u = min(u, 0.0013)
            if prediction > target + 0.05:
                u = 0.0
            return min(self.cfg.MAX_THROTTLE, u), 0.0


    class Scene20(SceneBase):
        NUMBER = 20
        TITLE = "有行人右转"
        KIND = SceneKind.INTERSECTION
        SETTINGS: ClassVar[dict] = {
            "INTERSECTION_SPEED": 6.5,
            "STOP_LINE_MARGIN": 1.5,
            "SIGNAL_LATERAL": 12.0,
            "CLEAR_SECONDS": 0.45,
            "PEDESTRIAN_HORIZON": 28.0,
            "STRAIGHT_SPEED": 3.9,
            "LAUNCH_PEDAL": 0.0036,
            "LATERAL_ACCEL": 1.35,
            "STEERING_RATE": 0.086,
            "LOOKAHEAD_MIN": 1.7,
            "LOOKAHEAD_GAIN": 0.40,
        }
        CROSSING = True
        SIGNAL_DIRECTION = RIGHT_TURN
        PEDALS = RightTurnPedals
        LOG_ALL = True

        def _step_valid(self, msg):
            # 引擎在速度低于 0.08 时补足驻车制动力。临时配置只用于本帧正常等灯。
            original = self.cfg
            try:
                return super()._step_valid(msg)
            finally:
                self.cfg = original

        def _base_speed(self, msg, path, ego_s, sim_now):
            fresh = self._base_target is None
            cap = super()._base_speed(msg, path, ego_s, sim_now)
            if fresh:
                self._bend_until = -math.inf
                self._weak_drive = False
                self._light_hold = False
                self._entry_heading = path.smooth_heading(ego_s)
                self._entry_key = None
                self._walk_until = -math.inf
                self._walk_hold = False
                self._brake_since = None
                self._sensitive_brake = False
                self._prepare_stop = False
                self._phase_end = None
                self._plan_speed = self.cfg.STRAIGHT_SPEED
            # 同时检查全局路线和滚动轨迹，提前减速，避免出弯时突然提速。
            curve = path.max_curvature_ahead(ego_s, 11.0, step=1.0)
            if self._measure_path is not path:
                curve = max(
                    curve,
                    self._measure_path.max_curvature_ahead(self._measure_s, 11.0, step=1.0),
                )
            if curve > 0.03 or abs(self.pursuit.last_steering) > 0.12:
                self._bend_until = sim_now + 0.65
            self.longitudinal.bending = sim_now <= self._bend_until
            desired = 1.98 if self.longitudinal.bending else self.cfg.STRAIGHT_SPEED
            # 若进场已有较高车速，分段释放速度，实际踏板始终受 STRAIGHT_SPEED 约束。
            if fresh:
                self._plan_speed = max(desired, msg.main_vehicle.speed + 0.06)
            dt = self._frame_dt
            self._plan_speed = clamp(
                desired, self._plan_speed - 0.58 * dt, self._plan_speed + 0.36 * dt
            )
            if self._weak_drive and not self.longitudinal.bending:
                return min(cap, 4.55)
            return min(cap, self._plan_speed)

        def _lane_debug(self, x, y):
            return (
                super()._lane_debug(x, y)
                + " 灯组(id/road/右/直/前/侧)="
                + getattr(self, "_lamp_debug", "")
                + getattr(self, "_static_debug", "")
            )

        def _signal_constraint(
            self, msg, path, measure_path, measure_s, ego_s, speed, target
        ):
            # 灯杆位于入口对面，沿弯道投影会把横向道路的灯误当成本车灯。
            # 只用入口直线定位停止线和灯组，转向和避让仍使用真实弯道。
            x, y = self._prev_position
            ux, uy = math.cos(self._entry_heading), math.sin(self._entry_heading)
            axis = Path([(x, y), (x + 130 * ux, y + 130 * uy)])
            rid = _nearest_road_id(self.static, x, y)
            lines = line_candidates(self.static, axis, 0, self.cfg.SIGNAL_LIGHT_HORIZON)
            gap = min((d for d, _, zebra in lines if not zebra), default=None)
            ranked, info = [], []
            for lamp in msg.lights:
                lx, ly = xy(lamp.position)
                front = (lx - x) * ux + (ly - y) * uy
                side = (ly - y) * ux - (lx - x) * uy
                key = (
                    str(field(lamp, "id", default="")),
                    str(field(lamp, "road_id", default="")),
                )
                right, _ = _state_for_movement(lamp, RIGHT_TURN)
                straight, _ = _state_for_movement(lamp, STRAIGHT)
                info.append(
                    f"{key[0]}/{key[1]}/{right.name}/{straight.name}/{front:.1f}/{side:.1f}"
                )
                if self._entry_key is not None and key != self._entry_key:
                    continue
                if front < -1 or front > self.cfg.SIGNAL_LIGHT_HORIZON:
                    continue
                same = rid is not None and key[1] == str(rid)
                if abs(side) > self.cfg.SIGNAL_LATERAL and not same:
                    continue
                if gap is not None and not -5 <= front - gap <= 55:
                    continue
                ranked.append((abs(side) + (0 if same else 20), key, lamp))
            self._lamp_debug = " ".join(info)
            view = copy(msg)
            view.lights = [min(ranked, key=lambda item: item[:2])[2]] if ranked else []
            if self._passed_lights:
                self._stop_distance = None
                self._last_signal = None
                return target, False
            cap, blocked = super()._signal_constraint(
                msg=view,
                path=path,
                measure_path=axis,
                measure_s=0.0,
                ego_s=ego_s,
                speed=speed,
                target=target,
            )
            if self._signal_memory is not None:
                self._entry_key = self._signal_memory.key
            if self._passed_lights:
                self._last_signal = None
                self._stop_distance = None
                return target, False
            self._stop_distance = None
            # 绿灯末段：以车头抵达停止线所需时间判断能否在变灯前进入。
            # 剩余时间缺失或一直为零时不据此停车，也不按倒计时自行放行。
            signal = self._last_signal
            now = float(msg.scene_status.used_time)
            if blocked or signal is None or signal.state.name != "GREEN":
                self._prepare_stop = False
                self._phase_end = None
            elif self._signal_memory is not None:
                front = self._signal_memory.gap - self._half_length(msg)
                remaining = signal.remaining
                if self._phase_end is not None and (
                    now > self._phase_end + 0.35 or now + remaining > self._phase_end + 0.6
                ):
                    self._prepare_stop = False
                    self._phase_end = None
                if not self._prepare_stop and 0 < remaining <= 4.5:
                    reach = max(speed, 0.55) * max(remaining - 0.4, 0)
                    room = front - self.cfg.STOP_LINE_MARGIN
                    if front > reach and room > 0.30 * speed + speed * speed / 4.4:
                        self._prepare_stop = True
                        self._phase_end = now + remaining
                if self._prepare_stop:
                    blocked = True
            if blocked and self._signal_memory is not None:
                gap = (
                    self._signal_memory.gap
                    - self._half_length(msg)
                    - self.cfg.STOP_LINE_MARGIN
                )
                self._stop_distance = gap
                cap = min(cap, stopping_speed(gap, 0.88, 0.55), max(0, gap))
                if gap <= 0.22:
                    cap = 0.0
            self._signal_cap = cap
            return cap, blocked

        def _fixture_gap(self, msg, ob):
            # 静态灯架的长宽在物体自身坐标系下。用车身外接圆包住转弯时所有车身姿态。
            if not (ob.length > 0 and ob.width > 0 and math.isfinite(ob.ori_z)):
                return -math.inf
            x, y = self._prev_position
            angle = -math.radians(ob.ori_z)
            c, s = math.cos(angle), math.sin(angle)
            radius = 0.5 * math.hypot(msg.main_vehicle.length, msg.main_vehicle.width)

            def gap(px, py):
                dx, dy = px - ob.pos_x, py - ob.pos_y
                along = max(0.0, abs(c * dx + s * dy) - ob.length / 2)
                across = max(0.0, abs(c * dy - s * dx) - ob.width / 2)
                return math.hypot(along, across) - radius

            minimum = gap(x, y)
            paths = [self._measure_path]
            if self._last_path is not self._measure_path:
                paths.append(self._last_path)
            for path in paths:
                start, _, _ = path.project(x, y)
                ahead = min(10.0, path.length - start)
                if ahead < 1.0 or math.dist((x, y), path.point_at(start)) > 0.65:
                    return -math.inf
                count = math.ceil(ahead / 0.25)
                step = ahead / count
                for k in range(count + 1):
                    # 两个采样点间额外扣除半步，保守估计连续轨迹的间距。
                    minimum = min(minimum, gap(*path.point_at(start + k * step)) - step / 2)
            return minimum

        def _guard(self, msg, speed, target, forward):
            self._static_debug = ""
            if (
                not forward
                or not self._passed_lights
                or self._path_source not in ("route", "trajectory")
            ):
                return super()._guard(msg, speed, target, forward)
            view = copy(msg)
            view.obstacles = []
            for ob in msg.obstacles:
                if (
                    ob.type == ObstacleType.STATIC
                    and math.hypot(ob.vel_x, ob.vel_y) < 0.01
                    and math.dist(self._prev_position, (ob.pos_x, ob.pos_y)) < 13
                    and any(
                        math.dist(xy(lamp.position), (ob.pos_x, ob.pos_y)) < 0.35
                        for lamp in msg.lights
                    )
                ):
                    clearance = self._fixture_gap(msg, ob)
                    self._static_debug += f" 灯架长宽/角度/净距={ob.length:.2f}/{ob.width:.2f}/{ob.ori_z:.1f}/{clearance:.2f}"
                    if clearance > 0.40:
                        continue
                view.obstacles.append(ob)
            return super()._guard(view, speed, target, forward)

        def _conflict_constraint(self, msg, ref, rs, speed, target):
            cap, waiting = super()._conflict_constraint(msg, ref, rs, speed, target)
            now = float(msg.scene_status.used_time)
            # 近处人行横道被占用时保持停车，避免绿灯亮起后向行人缓慢挪动。
            # 预测沿真实右转轨迹进行，灯杆定位使用的直线不参与行人判断。
            for ob in msg.obstacles:
                if not is_pedestrian(ob):
                    continue
                for k in range(11):
                    dt = 0.2 * k
                    ahead, side = ref.nearby(
                        ob.pos_x + dt * ob.vel_x, ob.pos_y + dt * ob.vel_y, rs
                    )
                    if (
                        -0.1 <= ahead <= self._half_length(msg) + 4.4
                        and abs(side) <= msg.main_vehicle.width / 2 + 0.9
                    ):
                        self._walk_until = now + self.cfg.CLEAR_SECONDS
                        break
            if now < self._walk_until and speed < 0.35:
                return 0.0, True
            return cap, waiting

        def _pedals(self, msg, speed, target, now, forward, waiting):
            c = self.longitudinal
            dist = getattr(self, "_stop_distance", None)
            signal_only = dist is not None and target >= self._signal_cap - 1e-6
            if not signal_only or c.last_brake <= 0:
                self._brake_since = None
                self._sensitive_brake = False
            release = self._light_hold or self._walk_hold
            self._walk_hold = False
            if (
                now < self._walk_until
                and speed < 0.14
                and target <= 0
                and forward
                and not self._urgent
                and not signal_only
            ):
                self._walk_hold = True
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "right_v31_pedestrian"
                self.cfg = copy(self.cfg)
                self.cfg.MAX_BRAKE = 0.014
                return 0.0, self.cfg.MAX_BRAKE
            self._light_hold = False
            if (
                signal_only
                and forward
                and not self._urgent
                and target <= 0
                and dist > -1.40
                and speed < (0.28 if release else 0.14)
            ):
                self._light_hold = True
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "right_v31_hold"
                self.cfg = copy(self.cfg)
                self.cfg.MAX_BRAKE = 0.009
                return 0.0, self.cfg.MAX_BRAKE
            if getattr(c, "low_gain", False):
                self._weak_drive = True
            if self._weak_drive and (c._accel > 4.35 or c.filtered_accel > 4.1):
                self._weak_drive = False
            if self._weak_drive:
                if speed < 0.08 and target <= 0:
                    self._weak_drive = False
                return super()._pedals(msg, speed, target, now, forward, waiting)
            # 突然变红时按车头剩余空间分配制动，保留安全控制的紧急制动优先级。
            if (
                signal_only
                and forward
                and not self._urgent
                and speed >= 0.08
                and (target <= 0 or (speed > target + 0.55 and dist < 2.0))
            ):
                last = c.last_brake
                if self._brake_since is None:
                    self._brake_since = now
                c.command(speed, 0.0, now, straight=False)
                c.drive_mode = "right_v31_stop"
                room = max(0.15, dist + self.cfg.STOP_LINE_MARGIN - 0.35 - 0.16 * speed)
                required = speed**2 / (2 * room)
                effort = clamp(max(0.032 * speed, required / 32), 0.006, 0.105)
                if c._accel < -2.7 and (last < 0.08 or required < 2.3):
                    effort = min(effort, max(0.012, last - 0.32 * self._frame_dt))
                elif c._accel < -1.7:
                    effort = min(effort, max(0.015, last))
                if speed > 1.5:
                    limit = max(0.046, last + 0.18 * self._frame_dt)
                else:
                    limit = last + 0.20 * self._frame_dt
                if now - self._brake_since >= 0.15 and c._accel > -1.3 and required > 1.8:
                    limit = max(limit, last + 0.58 * self._frame_dt)
                    effort = min(0.115, required / 23)
                if c._accel < -2.85 and last <= 0.075:
                    self._sensitive_brake = True
                if self._sensitive_brake or now - self._brake_since < 0.115:
                    limit = min(limit, 0.047)
                return 0.0, min(effort, limit, self.cfg.MAX_BRAKE)
            if self._urgent or not forward or target <= 0:
                return c.command(speed, 0.0, now, straight=False)
            constrained = target < self._dbg["base"] - 1e-6
            c.clear = (
                (not waiting or signal_only)
                and not constrained
                and self._path_source in ("route", "trajectory")
            )
            # 真实放行、无冲突才恢复起步。保留速度差分历史，解除上一帧的制动记忆。
            if release and c.clear and speed < 0.28 and target >= 1.5:
                c.last_brake = 0.0
                c.last_throttle = self.cfg.LAUNCH_PEDAL
            previous_brake = c.last_brake
            u, b = c.command(speed, target, now, straight=True)
            if signal_only and dist < 0.45 and speed > 0.08:
                u = 0.0
            if constrained and speed > target:
                if signal_only and dist > 0.0:
                    limit = min(0.049, previous_brake + 0.13 * self._frame_dt)
                    b = min(limit, max(b, 0.09 * (speed - target)))
                    if c._accel < -1.9:
                        b = 0.0
                    c.drive_mode = "right_v31_approach"
                    c.last_brake = b
                    return 0.0, b
                return 0.0, max(b, min(self.cfg.MAX_BRAKE, 0.18 * (speed - target)))
            return u, b

        def _steer(self, msg, path, ego_s, speed, forward, ego_d, parking):
            if self._light_hold or self._walk_hold:
                self.pursuit.last_steering = 0.0
                return 0.0
            previous = self.pursuit.last_steering
            steering = super()._steer(msg, path, ego_s, speed, forward, ego_d, parking)
            # 极小半径时用前方切线变化提前转向，缓弯维持原跟踪器输出。
            ref = self._measure_path
            s = self._measure_s
            delta = wrap_angle(
                ref.smooth_heading(s + 2.35) - ref.smooth_heading(max(0.0, s - 0.42))
            )
            if forward and abs(delta) > 0.60:
                turn = clamp((abs(delta) - 0.60) / 0.39, 0.0, 1.0)
                if delta > 0:
                    steering = min(steering, -turn)
                else:
                    steering = max(steering, turn)
            step = self.cfg.STEERING_RATE * 30.0 * self._frame_dt
            steering = clamp(steering, previous - step, previous + step)
            self.pursuit.last_steering = steering
            return steering


    # ================= 第 21 题  垂直车道泊车  [s21_perpendicular.py] =================
    class Scene21(SceneBase):
        NUMBER = 21
        TITLE = "垂直车道泊车"
        KIND = SceneKind.PARK
        LOG_ALL = True
        SETTINGS = {"PARK_SPEED": 2.15, "PARK_REVERSE_SPEED": 0.95, "PARK_MIN_RADIUS": 4.65}

        def _plan_parking(self, msg, goal):
            # 车位中心为原点，u 沿道路，n 指向车位。左右车位使用同一套几何。
            self._park_target = goal
            self.heading = ego_yaw(msg)
            self.u = (math.cos(self.heading), math.sin(self.heading))
            x, y = self._prev_position
            dx, dy = goal[0] - x, goal[1] - y
            self.side = 1 if self.u[0] * dy - self.u[1] * dx > 0 else -1
            self.n = (-self.side * self.u[1], self.side * self.u[0])
            self.depth = dx * self.n[0] + dy * self.n[1]
            # 在本车道内略靠近车位，给倒车时外摆的车头留出空间。
            self.approach_bias = (
                clamp((self.depth - 4.9) * 0.45, 0, 0.32) if dx > 12 else 0.0
            )
            self.offset = 1.44
            self.gain = 4.0
            self.start = self.cfg.PARK_MIN_RADIUS + self.offset
            self._park_reverse_start = self._world(
                self.start, -self.depth + self.approach_bias
            )
            self._park_final_yaw = wrap_angle(self.heading - self.side * math.pi / 2)
            self._park_path = Path([(x, y), self._park_reverse_start])
            self.phase = "approach"
            self.since = None
            self.sample = None
            self.weak = False
            self.probe = 0.0
            self.weak_time = 0.0
            self.last_angle = 0.0
            self.rolling = 0.0

        def _world(self, x, y):
            return tuple(
                self._park_target[i] + x * self.u[i] + y * self.n[i] for i in (0, 1)
            )

        def _local(self):
            dx, dy = (self._prev_position[i] - self._park_target[i] for i in (0, 1))
            return dx * self.u[0] + dy * self.u[1], dx * self.n[0] + dy * self.n[1]

        def _reverse_angle(self, x, y, phi):
            # 根据位移和航向增量估计定位点到后轴的距离及实际转弯半径。
            if self.sample is None:
                self.sample = (x, y, phi)
            px, py, pa = self.sample
            da = phi - pa
            if abs(da) > 0.075:
                mid = (phi + pa) / 2
                along = -(x - px) * math.cos(mid) + (y - py) * math.sin(mid)
                lateral = (x - px) * math.sin(mid) + (y - py) * math.cos(mid)
                if 0.12 < along < 0.85 and da > 0 and abs(self.last_angle) > 0.42:
                    offset = clamp(-lateral / (2 * math.sin(da / 2)), 0.0, 1.8)
                    self.offset += 0.75 * (offset - self.offset)
                    gain = clamp(abs(self.last_angle) * along / da, 3.2, 4.65)
                    self.gain += 0.4 * (gain - self.gain)
                self.sample = (x, y, phi)
            # 在后轴参考系中跟踪四分之一圆弧，再沿车位轴线直退。
            r = clamp(self.switch_x - self.offset, 3.9, 6.2)
            co, si = math.cos(phi), math.sin(phi)
            rx, ry = x - self.offset * co, y + self.offset * si
            arc = clamp(math.atan2(r - rx, r - self.depth - ry), 0, math.pi / 2)
            length = 1.45
            angle = min(math.pi / 2, arc + length / r)
            tx = r * (1 - math.sin(angle))
            ty = -self.depth + r * (1 - math.cos(angle))
            if angle >= math.pi / 2:
                ty += max(0.0, length - r * (math.pi / 2 - arc), ry + length - ty)
            ax, ay = tx - rx, ty - ry
            k = 2 * (co * ay + si * ax) / max(0.5, ax * ax + ay * ay)
            return clamp(-self.side * self.gain * k, -1, 1)

        def _control(self, v, target, now, dt):
            c = self.longitudinal
            elapsed = now - c._last_time if c._last_time is not None else 0
            raw = (v - c._last_speed) / elapsed if elapsed > 0 else None
            c.sample_accel = raw
            c.sample_dt = elapsed if elapsed > 0 else None
            c._last_speed, c._last_time = v, now
            c.max_abs_accel = max(c.max_abs_accel, abs(raw or 0))
            a = clamp(raw or 0, -12, 12)
            c.filtered_accel += (1 - math.exp(-dt / 0.14)) * (a - c.filtered_accel)
            af = c.filtered_accel
            c._pedal_model = "park_v32"
            c.drive_mode = "park_v32_" + self.phase
            if self._urgent:
                return 0.0, 1.0
            if target <= 0:
                if v < 0.055:
                    return 0.0, 0.014
                return 0.0, min(0.18 if self.weak else 0.042, 0.015 + 0.055 * v)
            # 低响应模型需先用微小油门增量验证，静止时不持续加大油门。
            if (
                not self.weak
                and not self.reverse
                and v < 0.16
                and target > 1
                and now - self.begin < 1.15
            ):
                if self.probe > 0:
                    self.probe += dt
                    if self.probe < 0.38 and a < 0.23:
                        return 0.00455, 0.0
                    self.weak = 0.016 < a - self.probe_a < 0.075 and 0.07 < a < 0.19
                    self.probe = 0
                elif 0.05 < a < 0.13 and 0.0035 <= c.last_throttle <= 0.0037:
                    self.weak_time += dt
                    if self.weak_time > 0.16:
                        self.probe = dt
                        self.probe_a = a
                        return 0.00455, 0.0
                else:
                    self.weak_time = 0.0
            err = target - v
            if self.weak:
                if err < -0.035:
                    return 0.0, min(0.18, -err * 0.42)
                power = (0.13 + 0.22 * v + clamp(2 * err, -0.8, 1.22)) / (
                    18 + 42 * math.exp(-v / 1.6)
                )
                return clamp(power, 0.0, c.last_throttle + 0.085 * dt), 0.0
            if err < -0.045:
                return 0.0, 0.0 if min(a, af) < -1.55 else min(
                    0.038, c.last_brake + 0.1 * dt, -err * 0.072
                )
            if a > 2.2 or af > 1.6:
                return (0.0002 if err > 0.15 else 0.0), 0.0
            if v < 0.1 and target > 0.16:
                self.rolling += dt
                return min(0.004, 0.0036 + max(0, self.rolling - 1.1) * 0.00045), 0.0
            self.rolling = 0.0
            pred = v + 0.20 * max(0, af, a * 0.7)
            if pred > target + 0.035:
                return (0.0002 if err > 0.15 else 0.0), 0.0
            want = clamp(1.5 * (target - pred), -0.5, 0.85)
            rate = clamp(0.009 * (want - af), -0.023, 0.005)
            pedal = clamp(
                c.last_throttle + dt * rate, 0.0, min(0.009, 0.00395 + 0.00165 * v * v)
            )
            return max(0.0002 if err > 0.15 else 0.0, pedal), 0.0

        def _step_valid(self, msg):
            self._refresh_scene(msg)
            self._urgent = False
            self._prev_position = (float(msg.pose_gnss.pos_x), float(msg.pose_gnss.pos_y))
            now = float(msg.scene_status.used_time)
            dt = min(0.10, self._frame_dt)
            v = msg.main_vehicle.speed
            if self.static.vla_extension is not None:
                return self._brake()
            if self._park_path is None:
                _, goal = self._goal(msg)
                if not goal:
                    return self._brake()
                self._plan_parking(msg, goal)
                self.begin = now
            x, y = self._local()
            phi = -self.side * wrap_angle(ego_yaw(msg) - self.heading)
            self._goal_dist = math.hypot(x, y)
            self._path_source = "parking"
            margin = self.start - x if not self.reverse else -y
            limit = self.cfg.PARK_REVERSE_SPEED if self.reverse else self.cfg.PARK_SPEED
            target = min(
                limit, stopping_speed(margin, 0.73, 0.44), max(0.19, 1.05 * margin)
            )
            angle = 0.0
            if self.phase == "approach" and margin <= 0.09:
                self.phase = "settle"
            if self.phase == "settle":
                target = 0.0
                if v < 0.025:
                    if self.since is None:
                        self.since = now
                    if now - self.since >= 0.45:
                        self.reverse = True
                        self.switch_x = x
                        self.depth = -y
                        self.phase = "shift"
                        self.since = now
                        self.rolling = 0.0
                        r = max(3.9, x - self.offset)
                        pts = [
                            self._world(
                                r * (1 - math.sin(i * math.pi / 64))
                                + self.offset * math.cos(i * math.pi / 64),
                                -self.depth
                                + r * (1 - math.cos(i * math.pi / 64))
                                - self.offset * math.sin(i * math.pi / 64),
                            )
                            for i in range(33)
                        ]
                        self._park_path = Path(pts + [self._park_target])
                else:
                    self.since = None
            if self.reverse:
                angle = self._reverse_angle(x, y, phi)
                if self.phase == "shift":
                    target = 0.0
                    if now - self.since >= 0.32:
                        self.phase = "reverse"
                elif self.phase == "reverse" and -y <= 0.095:
                    self.phase = "finish"
                if self.phase == "finish":
                    target = 0.0
                    if (
                        v < 0.025
                        and abs(y) < 0.35
                        and abs(x) < 0.35
                        and abs(phi - math.pi / 2) < math.radians(7)
                    ):
                        self.phase = "park"
                        self.hold_start = now
                if self.phase == "park":
                    target = 0.0
                    angle = 0.0
                    if v > 0.055:
                        self.hold_start = None
                    elif self.hold_start is None:
                        self.hold_start = now
            else:
                angle = self.side * clamp(
                    0.36 * (y + self.depth - self.approach_bias) - 1.8 * phi, -0.065, 0.065
                )
            self.last_angle = clamp(
                angle, self.last_angle - 3.2 * dt, self.last_angle + 3.2 * dt
            )
            path = self._park_path
            s, d, _ = path.project(*self._prev_position)
            self._dbg = {"goal": target}
            target, wait = self._conflict_constraint(msg, path, s, v, target)
            self._dbg["yield"] = target
            target, _ = self._guard(msg, v, target, not self.reverse)
            if self._urgent:
                target = 0.0
            self._last_target = target
            self._dbg["safety"] = target
            throttle, brake = self._control(v, target, now, dt)
            gear = GearMode.REVERSE if self.reverse else GearMode.DRIVE
            if self.phase == "park":
                gear = GearMode.PARKING
                throttle, brake = 0.0, 1.0
            self.longitudinal.last_throttle = throttle
            self.longitudinal.last_brake = brake
            cmd = VehicleControl(
                gear=gear, throttle=throttle, brake=brake, steering=self.last_angle
            )
            if self.cfg.LOG_INTERVAL > 0:
                self._log(msg, path, s, d, v, target, self.phase == "park", cmd)
            return cmd


    # ================= 第 22 题  平行车道泊车  [s22_parallel.py] =================
    class Scene22(SceneBase):
        NUMBER = 22
        TITLE = "平行车道泊车"
        KIND = SceneKind.PARK
        SETTINGS = {
            "PARK_SPEED": 2.0,
            "PARK_PARALLEL_MIN_RADIUS": 4.95,
            "PARK_PARALLEL_CLEARANCE": 0.15,
            "PARK_REVERSE_SPEED": 1.2,
        }

        def _plan_parking(self, msg, goal_point):
            self._park_path = self._parallel_path(msg, goal_point)


    # ================= 第 23 题  异形车道泊车  [s23_angled.py] =================
    class Scene23(SceneBase):
        NUMBER = 23
        TITLE = "异形车道泊车"
        KIND = SceneKind.PARK
        SETTINGS = {
            "PARK_SPEED": 2.0,
            "PARK_ANGLED_RADIUS": 5.0,
            "PARK_ANGLED_LEAD": 3.3,
            "PARK_ANGLED_STEER_BOOST": 1.30,
        }

        def _plan_parking(self, msg, goal_point):
            self._park_path = self._angled_park_path(msg, goal_point)
            if self._park_path is None:
                self._park_path = self._parallel_path(msg, goal_point)


    # ================= 第 24 题  斜坡泊车  [s24_slope_parking.py] =================
    class Scene24(SceneBase):
        NUMBER = 24
        TITLE = "斜坡泊车"
        KIND = SceneKind.PARK
        SETTINGS = {
            "PARK_SPEED": 2.0,
            "PARK_SLOPE_REVERSE_SPEED": 0.35,
            "PARK_PARALLEL_MIN_RADIUS": 4.95,
        }

        def _plan_parking(self, msg, goal_point):
            self._park_reverse_speed = self.cfg.PARK_SLOPE_REVERSE_SPEED
            self._park_path = self._parallel_path(
                msg, goal_point, max_dist=45.0, clearance=-0.5, target_bias=0.0
            )
            if self._park_path is None:
                self._park_path = self._slope_park_path(msg, goal_point)


    # ================= 第 25 题  绿灯禁行  [s25_blocked_green.py] =================
    class Scene25(SceneBase):
        NUMBER = 25
        TITLE = "绿灯禁行"
        KIND = SceneKind.INTERSECTION
        SETTINGS = {
            "INTERSECTION_SPEED": 6.5,
            "DOWNSTREAM_BLOCK_DIST": 20.0,
            "GREEN_BLOCK_CREEP_SPEED": 4.0,
            "STOP_LINE_MARGIN": 1.5,
        }
        CHECK_EXIT = True
        CROSSING = True


    # ================= 第 26 题  车辆汇入  [s26_merge.py] =================
    class Scene26(SceneBase):
        NUMBER = 26
        TITLE = "车辆汇入"
        KIND = SceneKind.DRIVE
        SETTINGS = {
            "CRUISE_SPEED": 8.0,
            "CLEAR_SECONDS": 0.45,
            "FOLLOW_HORIZON": 50.0,
        }
        CROSSING = True


    # ================= 第 27 题  车辆切出  [s27_cut_out.py] =================
    class Scene27(SceneBase):
        NUMBER = 27
        TITLE = "车辆切出"
        KIND = SceneKind.DRIVE
        SETTINGS = {
            "CRUISE_SPEED": 8.0,
            "STATIC_OBSTACLE_RANGE": 30.0,
            "STATIC_OBSTACLE_SPEED": 6.0,
            "CLEAR_SECONDS": 0.45,
        }
        CHANGE_LANE = True
        CROSSING = True


    # ================= AIC 单车 27 题 V5  [main.py] =================
    try:
        import keyboard
    except ImportError:
        keyboard = None

    SCENES = (
        Scene01,
        Scene02,
        Scene03,
        Scene04,
        Scene05,
        Scene06,
        Scene07,
        Scene08,
        Scene09,
        Scene10,
        Scene11,
        Scene12,
        Scene13,
        Scene14,
        Scene15,
        Scene16,
        Scene17,
        Scene18,
        Scene19,
        Scene20,
        Scene21,
        Scene22,
        Scene23,
        Scene24,
        Scene25,
        Scene26,
        Scene27,
    )


    def scene_key(name):
        s = compact_name(name)
        s = re.sub(r"^(?:第)?(?:2[0-7]|1[0-9]|0?[1-9])(?:题|[.、:：])?", "", s)
        return re.sub(r"[、,，/]", "", s).replace("ｕ", "U").replace("Ｕ", "U").replace("u", "U")


    BY_NAME = {scene_key(c.TITLE): c for c in SCENES}
    BY_NAME.update(
        {
            "直行": Scene01,
            "停车": Scene02,
            "车辆停车": Scene02,
            "车辆跟车": Scene03,
            "车辆紧急制动": Scene04,
            "急停": Scene04,
            "紧急停止": Scene04,
            "辅路驶入": Scene12,
            "辅路驶出": Scene12,
            "环岛驶入": Scene13,
            "环岛驶出": Scene13,
            "平行泊车": Scene22,
            "垂直泊车": Scene21,
            "异形泊车": Scene23,
        }
    )


    def resolve_scene(name):
        index = re.fullmatch(r"第?(2[0-7]|1[0-9]|0?[1-9])题?", compact_name(name))
        if index:
            return SCENES[int(index[1])-1]
        return BY_NAME.get(scene_key(name), SceneBase)


    class SingleCarController:
        """只负责分派。切题或计时回退时重新创建控制器，配置和运行状态不会带到下一题。"""

        def __init__(self, static, cfg=None, retry_cb=None):
            self._raw_static = static
            self._defaults = deepcopy(cfg if cfg is not None else CONFIG)
            self._retry = retry_cb
            self._active = None
            self._name = ""
            self._errors = 0
            self._clock = None

        @property
        def cfg(self):
            return self._active.cfg if self._active is not None else self._defaults

        @property
        def fault_count(self):
            return self._errors + (self._active.fault_count if self._active else 0)

        def __getattr__(self, key):
            active = self.__dict__.get("_active")
            if active is None:
                raise AttributeError(key)
            return getattr(active, key)

        def _switch(self, name):
            if self._active is not None:
                self._errors += self._active.fault_count
                self._active.close()
            scene = resolve_scene(name)
            cfg = deepcopy(self._defaults)
            for key, value in scene.SETTINGS.items():
                if key not in vars(self._defaults):
                    setattr(cfg, key, deepcopy(value))
            self._active = scene(self._raw_static, cfg, retry_cb=self._retry)
            self._name = name
            self._clock = None

        def step(self, msg):
            status = field(msg, "scene_status")
            name = compact_name(field(status, "sub_scene_name", default="")) or self._name
            if not name:
                sub = field(self._raw_static, "sub_scenes", default=[])
                if len(sub) == 1:
                    name = compact_name(field(sub[0], "name", "sub_scene_name"))
            stamp = number(field(status, "used_time"), None)
            restart = stamp is not None and self._clock is not None and stamp + 0.25 < self._clock
            if self._active is None or self._name != name or restart:
                self._switch(name)
            if stamp is not None:
                self._clock = stamp
            return self._active.step(msg)

        def close(self):
            if self._active is not None:
                self._active.close()
    return SimpleNamespace(**locals())
# endregion

# region 离线检查
import re
from types import SimpleNamespace as N, ModuleType
from pathlib import Path
from enum import IntEnum
from contextlib import redirect_stdout
from io import StringIO
ROOT=Path(__file__).resolve().parent

def fake_sdk():
    sdk=ModuleType("metacar")
    code=FilePath(__file__).read_text(encoding="utf-8")
    for k in ("GearMode","LineType","ObstacleType","TrafficLightState"):
        setattr(sdk,k,IntEnum(k,sorted(set(re.findall(k+r"\.([A-Z0-9_]+)",code)))))
    class VC:
        def __init__(self,**kw):
            self.brake=self.steering=self.throttle=0.
            self.gear=sdk.GearMode.DRIVE
            self.__dict__.update(kw)
    sdk.SceneAPI=sdk.SceneStaticData=sdk.SimCarMsg=object
    sdk.VehicleControl=VC
    sys.modules["metacar"]=sdk

def frame(name,t=0,v=0):
    return N(scene_status=N(sub_scene_name=name,used_time=t,time_limit=100,end_point=(110,0)),
        pose_gnss=N(pos_x=0.,pos_y=0.,ori_z=0.,vel_x=v,vel_y=0.),
        main_vehicle=N(id=1,speed=v),trajectory=[(x,0) for x in range(21)],
        obstacles=[],traffic_light_groups=[])

def test_parking_neighbors(rt, base, spec):
    """简化自行车模型，30 Hz，执行器延迟两帧。邻车位置为测试值。"""
    for depth in (3.50, 3.80, 3.05):
        static = N(sub_scenes=[N(name=e.name) for e in spec.elements],
                   roads=[], route=[], vla_extension=None)
        controller = rt.build_controller(base, static, spec)
        x = y = heading = throttle = brake = 0.0
        speed, direction = 1.6, 1
        gear = base.GearMode.DRIVE
        delay = [(0., 0., 0.)] * 2
        protected = False
        with redirect_stdout(StringIO()):
            for i in range(1350):
                msg = frame("垂直泊车", i / 30, speed)
                msg.scene_status.end_point = (18., -3.05)
                msg.obstacles = [N(id=2, type=base.ObstacleType.CAR, pos_x=21.,
                                   pos_y=-depth, ori_z=90., length=4.5, width=1.85)]
                pose, car = msg.pose_gnss, msg.main_vehicle
                pose.pos_x, pose.pos_y, pose.ori_z = x, y, -math.degrees(heading)
                car.gear, car.throttle, car.brake = gear, throttle, brake
                cmd = controller.step(msg)
                active = controller._active
                assert not active.last_fault, active.last_fault
                if active._park_confirmed:
                    break
                gear = cmd.gear
                if gear == base.GearMode.REVERSE:
                    direction = -1
                delay.append((cmd.throttle, cmd.brake, cmd.steering))
                throttle, brake, steer = delay.pop(0)
                acc = 100 * throttle - .18 - .04 * speed - 32 * brake
                speed = max(0., speed + acc / 30)
                ds = speed * direction / 30
                dh = -ds * steer / 4
                mid = heading + dh / 2
                x += ds * math.cos(mid) - 1.44 * math.sin(mid) * dh
                y += ds * math.sin(mid) + 1.44 * math.cos(mid) * dh
                heading += dh
                if (active.reverse and active.phase == "reverse" and speed < .01
                        and active._guard_limited and active._last_target <= 0):
                    protected = cmd.throttle == 0
                    break
            controller.close()
        if depth == 3.05:
            assert protected and not active._park_confirmed, "窄间距应保护停车"
        else:
            assert active._park_confirmed, f"邻车纵深 {depth} 未入位"
    print("模拟邻车测试通过（两组入位，一组窄间距保护停车）")


def offline_test(rt):
    if rt.SceneAPI is None:
        fake_sdk()
        print("使用模拟 SDK 数据类型与内置控制器")
    failures=[]
    if not rt.SCENARIOS: raise RuntimeError("没有场景")
    for i,spec in rt.SCENARIOS.items():
        base=rt.build_elements()
        static=N(sub_scenes=[N(name=e.name) for e in spec.elements],roads=[],route=[(x,0) for x in range(120)],vla_extension=None)
        assert rt.detect_scenario(static).scenario.idx==i
        c=rt.build_controller(base,static,spec)
        for e in spec.elements:
            try:
                m=frame(e.name,0,3.32 if i==1 and e.idx==3 else 0)
                with redirect_stdout(StringIO()):
                    vc=c.step(m)
                assert c._active.NUMBER, e.name
                assert not c._active.last_fault,c._active.last_fault
                assert all(math.isfinite(k) for k in (vc.throttle,vc.brake,vc.steering))
                if i==1 and e.idx==0:
                    first=vc.throttle
                    for n in range(1,91):
                        with redirect_stdout(StringIO()):vc=c.step(frame(e.name,n/30))
                    print("场景1 直角转弯，静止合成帧首次油门",first,"3 秒后",vc.throttle)
                    assert vc.throttle>first>0 and not vc.brake
                    assert c._active._pedals(m,0,0,3.1,True,True)[0]==0
                    with redirect_stdout(StringIO()):c.step(frame(e.name,3.2,.3))
                    assert c._active._drive_u <= 0.003 and not c._active.last_fault
                if i==1 and e.idx==3:
                    with redirect_stdout(StringIO()):
                        for j in range(1, 16):
                            vc=c.step(frame(e.name, j/30, 3.32))
                    active=c._active
                    assert not active.last_fault and active._phase=="持续给油"
                    assert vc.throttle > 0.0058 and vc.brake==0
                    assert active.cfg.STRAIGHT_SPEED == 5.65
                    assert active._pedals(m,3.32,5.3,0.55,True,True)[0]==0
                    active._gear=base.GearMode.REVERSE
                    assert active._pedals(m,3.32,5.3,0.60,True,False)[0]==0
                    print("连续转弯直段加速、等待及倒挡检查通过")
                if i==1 and e.idx==4:
                    assert c._active._drive_t is None
                    assert c._active._park_path is None and c._active._park_reverse_start is None
                    assert c._active._path_source=="trajectory"
                    print("远端车道跟踪检查通过")
                    if hasattr(base.Scene21,"_reverse_angle"):
                        a=c._active
                        # 新版 内置控制器 应在进入车位附近后才建立局部坐标系。
                        with redirect_stdout(StringIO()):
                            for j in range(1,311):
                                m=frame(e.name,j/30,0)
                                m.scene_status.end_point=(16.,-4.5)
                                if j>=2:
                                    m.pose_gnss.pos_x = min(22.08,(j-1)*5.)
                                m.main_vehicle.gear=base.GearMode.REVERSE if j>=46 else base.GearMode.DRIVE
                                if j==121: m.main_vehicle.brake=0.10
                                if j>=125:
                                    m.pose_gnss.pos_x=16.
                                    m.pose_gnss.pos_y=-4.5
                                    m.pose_gnss.ori_z=-90.
                                vc=c.step(m)
                                assert not a.last_fault, a.last_fault
                                if j==1: assert a._slot_active and a.phase=="approach"
                                if j==10: assert not a.reverse
                                if j==40: assert a.reverse and vc.gear==base.GearMode.REVERSE
                                if j==41: assert vc.throttle==0
                                if j==120: assert 0.004 < vc.throttle <=0.015
                                if j==121: assert vc.throttle==0
                                if j==130: assert not a._park_confirmed
                            assert a._park_confirmed
                    else:
                        # 合成停车点，检查低速制动、静止换挡和连续 5 秒驻车确认。
                        a = c._active
                        a._park_path = base.Path([(0.,0.), (5.,0.)])
                        a._park_reverse_start = (5.,0.)
                        a._park_overshoot = a._park_angled = True
                        a._park_axis = (0.,-1.)
                        a._park_target = (0.,-4.3)
                        a._park_final_yaw = math.pi/2
                        a._park_entry = a._park_target
                        a._park_script = [math.pi/2,.9,0.,0]
                        with redirect_stdout(StringIO()):
                            for j in range(1,12):
                                m=frame(e.name,j/30,0.04 if j==1 else 0.0)
                                m.pose_gnss.pos_x=4.85
                                vc=c.step(m)
                                assert not a.last_fault and vc.brake<0.1, a.last_fault
                                if j<7: assert not a.reverse
                            assert a.reverse and vc.gear==base.GearMode.REVERSE
                            assert not a._park_confirmed
                            for j in range(12,170):
                                m=frame(e.name,j/30,0)
                                m.pose_gnss.pos_y=-4.3
                                m.pose_gnss.ori_z=-90
                                vc=c.step(m)
                                assert not a.last_fault and vc.gear==base.GearMode.PARKING
                            assert a._park_confirmed
                    print("停车、静止换挡与到位保持检查通过")
                    test_parking_neighbors(rt,base,spec)
            except Exception as exc:
                import traceback
                failures.append((i,e.name,repr(exc)))
                traceback.print_exc()
        c.close()
        print("场景",i,"检查元素数",len(spec.elements))
    print("未通过",failures) if failures else print("全部通过")
    return int(bool(failures))


_RELEASE = {1: '531b8bd3c230c3eb49a406dd346ed19d43d44f09f49439a329865f4c308b6676', 2: '85979db22c6e3e788655e0516c9472d53ca2fec0f2b6e843ee81f64521a96d4a', 3: 'd85d6e9a18c559ae623ed09bef562203b3fcff733d6dc1b84f3f8f499e34c2ba', 4: '9a0dc56fc96abd854c392262c6736c450d6dfec0c1b7b31cbdac34937e7cdf8d', 5: 'b0b8107b644792cb7e5abaddafc588ee8a1de87297d0ebe4d8d292363c8d6542'}
def check_regions():
    src = FilePath(__file__).read_text(encoding="utf-8")
    for i, digest in _RELEASE.items():
        start = src.index(f"# region 连续场景{i} ")
        end = src.index("# endregion", start) + len("# endregion")
        same = hashlib.sha256(src[start:end].encode()).hexdigest() == digest
        print(f"场景{i}", "与发布版一致" if same else "已修改")
    print("只对比五个分区。")
    return 0
# endregion

if __name__ == "__main__":
    raise SystemExit(main())
