# -*- coding: utf-8 -*-
"""V33 | MetaCar V0.4 停车区违规检测单关脚本。仅用于比赛仿真。
原工程可直接替换 main_one.py。独立运行需官方 metacar、numpy、opencv-python、
shapely，以及原工程 vision.engine/read 或 rapidocr_onnxruntime。
控制量按上传的 v29 仿真日志设置。更换车型或动力学后请先在训练场复测。
"""
import os, sys, math, re, subprocess, json, hashlib, threading, time
from pathlib import Path
from datetime import datetime
import atexit
import zipfile
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache


SUBMIT = True
DEBUG_OCR = True  # 保存本轮 OCR 裁剪图及原始结果，方便检查漏读
CRUISE = 1.55             # m/s，直线目标约 5.58 km/h
READ_CAP = 1.05           # 靠近未读车辆时的目标速度
PASS_OFFSET = 4.5         # 主车中心到目标中心的期望横距，仍须通过避障检查
STEER_SIGN = -1.0         # 与上传日志的转向正负方向一致
TASK_BUDGET = 285.0       # 常规巡检预算，含提交预留
EXTRA_SCAN = 80.0         # 仍有未确认读数或明显漏扫时的单关补扫上限
TOTAL_LIMIT = 1000.0
RESERVE_SECONDS = 6.0
MIN_VOTE_CONF = .70
TARGET_KINDS = (0, 6, 7, 18, 19, 20)
ROOT = Path(__file__).resolve().parent
PY312 = ROOT.parent / ".venv312" / "Scripts" / "python.exe"


def ensure_runtime():
    # Windows 下优先使用 VLA 自带环境，忽略外部 PYTHONPATH 和用户包。
    if os.name != "nt":
        return
    current = Path(sys.executable).absolute()
    target = PY312 if PY312.is_file() else current
    if current != target or not (sys.flags.ignore_environment and sys.flags.no_user_site):
        env = os.environ.copy()
        env.pop("PYTHONHOME", None)
        env.pop("PYTHONPATH", None)
        env["VIRTUAL_ENV"] = str(target.parent.parent)
        env["PATH"] = str(target.parent) + os.pathsep + env.get("PATH", "")
        print("[V33] 启动解释器", target, flush=True)
        cmd = [str(target), "-E", "-s", "-X", "utf8", "-u",
               str(ROOT / Path(__file__).name), *sys.argv[1:]]
        raise SystemExit(subprocess.call(cmd, cwd=ROOT, env=env))
    print("[V33] Python", sys.version.split()[0], current, flush=True)
    if PY312.is_file() and sys.version_info[:2] != (3, 12):
        raise SystemExit("VLA 的 .venv312 实际并非 Python 3.12，请检查该环境的 pyvenv.cfg。")
    if not PY312.is_file():
        print("[提示] 未找到", PY312, "，尝试当前环境。", flush=True)


if __name__ == "__main__":
    ensure_runtime()

try:
    import numpy as np
    import cv2
except ImportError:
    print("依赖加载失败，当前解释器为", sys.executable, "，预期位置为", PY312, file=sys.stderr)
    raise

from shapely.geometry import MultiPoint, LineString
from shapely.affinity import affine_transform, translate
from shapely.ops import unary_union, nearest_points
from shapely.prepared import prep

from shapely.geometry import box
from metacar import VehicleControl, GearMode, SceneAPI
try:
    from metacar import ParkingResult, VLAExtensionOutput
except ImportError:
    from metacar.models import ParkingResult, VLAExtensionOutput
try:
    import vision
    make_engine, run_ocr = vision.engine, vision.read
except (ImportError, AttributeError):
    from rapidocr_onnxruntime import RapidOCR

    def make_engine():
        return RapidOCR(intra_op_num_threads=1, inter_op_num_threads=1)

    def run_ocr(engine, image):
        rows, _ = engine(image)
        return rows or []


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def xy(o):
    return o.pos_x, o.pos_y


def kind(o):
    return int(getattr(o.type, "value", o.type))


def rotation(o):
    a = -math.radians(o.ori_z)
    return math.cos(a), math.sin(a)


def local(o, pos):
    c, s = rotation(o)
    x, y = pos[0]-o.pos_x, pos[1]-o.pos_y
    return c*x+s*y, -s*x+c*y


def offset(o, x, y):
    c, s = rotation(o)
    return o.pos_x+c*x-s*y, o.pos_y+s*x+c*y


def rect(o):
    return MultiPoint([offset(o, x, y)
                       for x in (-max(.1, o.length)/2, max(.1, o.length)/2)
                       for y in (-max(.1, o.width)/2, max(.1, o.width)/2)]).convex_hull


def compact_log(folder):
    """程序正常退出时只打包本次文字日志，避免累积的旧截图影响上传。"""
    try:
        if not folder.is_dir():
            return
        target = folder / "v33_report.zip"
        with zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED) as z:
            for name in ("v33.log", "v33_control.csv", "candidates.json",
                         "submission.json", "v33_obstacles.txt"):
                file = folder / name
                if file.is_file():
                    z.write(file, name)
        print("[本次精简日志]", target)
    except OSError as exc:
        print("[打包日志失败]", exc)


def arc(k, s):
    if not k:
        return s, 0.
    return math.sin(k*s)/k, (1-math.cos(k*s))/k


@lru_cache(maxsize=128)
def sweeps(length, width, k):
    # 每半米检查一次车身扫过的区域，含转向时的车尾
    last, result = [], []
    for j in range(23):
        s = j * .5
        x, y = arc(k, s)
        c, b = math.cos(k*s), math.sin(k*s)
        corners = [(x+u*c-v*b, y+u*b+v*c)
                   for u in (-length/2-.25, length/2+.25)
                   for v in (-width/2-.25, width/2+.25)]
        if last:
            result.append(MultiPoint(last+corners).convex_hull)
        last = corners
    return result



def route(scene, pose, obstacles=(), visual=()):
    """按区域尺寸生成平行往返路线。小车位从相邻通道观察。"""
    zones = [r for r in scene.regions if kind(r) in (0, 1)
             and min(r.length, r.width) > 0]
    path = []
    anchor = xy(pose)

    def add(pt):
        if path:
            a = path[-1]
            d = math.dist(a, pt)
            if d < .05:
                return
            n = math.ceil(d/.5)
            path.extend((a[0]+(pt[0]-a[0])*i/n, a[1]+(pt[1]-a[1])*i/n)
                        for i in range(1, n))
        path.append(pt)

    while zones:
        z = min(zones, key=lambda r: (kind(r) != 1, math.dist(xy(r), anchor)))
        zones.remove(z)
        swap = z.width > z.length
        length, width = sorted((z.length, z.width), reverse=True)
        def point(x, y):
            return offset(z, y, x) if swap else offset(z, x, y)
        u, v = local(z, anchor)
        if swap:
            u, v = v, u
        sign = 1 if v >= 0 else -1
        end = 1 if u <= 0 else -1
        span = max(2., length/2-1.5)
        if width < 8:
            lanes = [sign*(width/2+2.8)]
        else:
            count = max(2, math.ceil(width/7.8))
            lanes = [sign*width*(.5-(i+.5)/count) for i in range(count)]
            # 隔行巡检增大掉头半径，让车先进入中部，再补扫外侧。
            if count >= 4:
                lanes = lanes[::2]+lanes[1::2][::-1]
        # 从上一条相邻平行通道驶出时用半圆连接，避免直角切入停车区。
        if len(path) >= 2:
            x0, y0 = local(z, path[-1])
            x1, y1 = local(z, path[-2])
            if swap:
                x0,y0,x1,y1 = y0,x0,y1,x1
            dy = lanes[0]-y0
            if abs(x0+end*span)<2 and (x0-x1)*end < -.1 and 9 <= abs(dy) <= 19:
                for ang in np.linspace(0, math.pi, 45)[1:]:
                    add(point(x0-end*abs(dy)/2*math.sin(ang), y0+dy*(1-math.cos(ang))/2))
        for i, lane in enumerate(lanes):
            add(point(-end*span, lane))
            add(point(end*span, lane))
            if i+1 < len(lanes):
                dy = lanes[i+1]-lane
                for angle in np.linspace(0, math.pi, 33)[1:]:
                    add(point(end*(span+max(5., abs(dy)/2)*math.sin(angle)),
                              lane+dy*(1-math.cos(angle))/2))
            end *= -1
        anchor = path[-1]
    if path:
        add(path[0])
        path.pop()
    return path


def observe(msg, frames):
    cams = {str(c.id): c for c in msg.sensor.ego_rgb_cams}
    sign = -1
    front = min(cams, key=lambda k: 1-math.cos(math.radians(cams[k].orientation.ori_z)), default=None)
    shapes, crops = [], []
    reason = "缺前视或标定"
    for f in frames:
        cam, im = cams.get(str(f.id)), f.frame
        if cam is None or im is None or im.ndim != 3 or im.shape[2] < 3 or not im.size:
            continue
        if np.size(cam.intrinsic_matrix) != 9:
            continue
        K = np.asarray(cam.intrinsic_matrix).reshape(3, 3)
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        p = cam.position
        if not np.isfinite(K).all() or min(fx, fy, p.z) <= 0:
            continue
        h, w = im.shape[:2]
        if h < 24 or w < 32:
            continue
        if str(f.id) == front and math.cos(math.radians(cam.orientation.ori_z)) > .9:
            roi = im[int(.53*h):int(.84*h), int(.41*w):int(.59*w), :3]
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
            reason = ""
            if gray.mean() < 8 or gray.mean() > 247 or (gray < 72).mean() > .58:
                reason = "前方近障或画面异常"
        a = sign*math.radians(cam.orientation.ori_z)
        c, s = math.cos(a), math.sin(a)
        b, g, r = cv2.split(im[:, :, :3].astype("int16"))
        mask = ((g < 68) & ((b > g+10) | (r > g+14))).astype("uint8")
        mask[:int(.51*h)] = 0
        # 侧相机下方没有车头。保留完整画面，识别车轮是否已被画面底边截断
        side_cam = abs(s) > .8
        if not side_cam:
            mask[int(.89*h):] = 0
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((4, 5), "uint8"))
        _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        for i, (x, y, W, H, n) in enumerate(stats[1:], 1):
            if W < .04*w or H < .025*h or n < .22*W*H or y > .68*h:
                continue
            # 网格地面蓝灰色斑块：仅过滤下部、低反差且没有深色车身的区域
            if y > .59*h:
                region = labels[y:y+H, x:x+W] == i
                green = g[y:y+H, x:x+W][region]
                red = r[y:y+H, x:x+W][region]
                blue = b[y:y+H, x:x+W][region]
                if (np.mean(green < 45) < .02 and np.std(green) < 12
                        and np.mean(np.maximum(red, blue)-green > 28) < .04
                        and 53 < np.mean(green) < 85):
                    continue
            # 形态学闭运算会把蓝灰色路面与车影连起来。只在原始像素
            # 支持车身延伸到底边时增加盲区，常规障碍轮廓始终保留。
            clipped = side_cam and y+H >= h-3 and W > w*.10
            if clipped:
                band = np.s_[h-max(8, h//32):h, x:x+W]
                component = labels[band] == i
                gb = g[band]
                chroma = np.maximum(r[band], b[band])-gb
                solid = component & ((gb < 38) | (chroma >= 35))
                supported = solid.mean(axis=0) >= .30
                span = max(5, int(w*.012))
                clipped = (supported.size >= span and
                           np.convolve(supported.astype(int), np.ones(span), "valid").max() >= .7*span)

            pts = []
            blind = []
            for col in range(x, x+W, max(2, W//16)):
                rows = np.flatnonzero(labels[y:y+H, col] == i)
                if len(rows) < .18*H or y+rows[-1] <= cy+3:
                    continue
                d = p.z*fy/(y+rows[-1]-cy)
                if not .3 < d < 18:
                    continue
                if clipped and y+rows[-1] >= h-4:
                    # 车身延伸到图像外，无法将底边当作轮胎接地点，保留侧方盲区
                    u = (cx-col)*d/fx
                    blind.append((p.x+d*c-u*s, p.y+.16*s+u*c))
                # 未截断的车身仅沿视线向远侧延伸
                for z in (d, d+2):
                    u = (cx-col)*z/fx
                    pts.append((p.x+z*c-u*s, p.y+z*s+u*c))
            if pts:
                body = MultiPoint(pts).convex_hull
                shapes.append(MultiPoint(pts+blind).convex_hull.buffer(.45))
                score = n if x > 4 and x+W < w-4 else n*.25
                center = body.centroid
                crops.append((score, (center.x, center.y),
                              im[max(0, y-H//3):y+H+9, max(0, x-9):x+W+9, :3],
                              str(f.id), (x, y, W, H)))
    return shapes, crops, reason


def narrow_gaps(shapes, car):
    """封住前方两车之间净宽不足的入口，避免贴到车边才尝试转向。"""
    gates = []
    for i, a in enumerate(shapes):
        if a.bounds[2] < car.length/2 or a.bounds[0] > 14:
            continue
        for b in shapes[i+1:]:
            if b.bounds[2] < car.length/2 or b.bounds[0] > 14:
                continue
            gap = a.distance(b)
            if not .05 < gap < car.width+1.55:
                continue
            p, q = nearest_points(a, b)
            if min(p.x, q.x) < car.length/2+.35 or abs(p.y-q.y) < .55*gap:
                continue
            gates.append(LineString([p, q]).buffer(.15))
    return gates


def sticker(pic):
    gray = cv2.cvtColor(pic[:, :, :3], cv2.COLOR_BGR2GRAY)
    H, W = gray.shape
    mask = (gray > 125).astype('uint8')
    mask[:int(.19*H)] = 0
    mask[int(.83*H):] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 7), 'uint8'))
    best = None
    for cnt in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        (x, y), (w, h), a = cv2.minAreaRect(cnt)
        if w < h:
            w, h, a = h, w, a+90
        if a > 90:
            a -= 180
        if not (14 <= w <= W*.48 and h >= 3 and 2 < w/h < 9 and abs(a) < 32):
            continue
        M = cv2.getRotationMatrix2D((x, y), a, 1)
        flat = cv2.warpAffine(gray, M, (W, H))
        cut = cv2.getRectSubPix(flat, (int(w+7), int(h+7)), (x, y))
        if np.median(cut) > 95:
            continue
        if best is None or w > best[0]:
            best = (w, cut, x, y)
    return best


class Target:
    def __init__(self, key, pos, t):
        self.key = key
        self.pos = pos
        self.lock_pos = None
        self.last = t
        self.votes = Counter()
        self.confs = {}
        self.label = None
        self.stable = 0
        self.moving = False
        self.anchor = pos
        self.since = t
        self.zone = False
        self.views = {}
        self.ballots = {}
        self.still = None
        self.station = pos
        self.in_count = 0
        self.out_count = 0
        self.epoch = 0
        self.box = None          # (length, width, ori_z) 来自SDK
        self.sdk_id = None       # 绑定的SDK障碍物id
        self.tries = 0
        self.readless = False
        self.read_outside = False
        self.last_try = -10.
        self.seen_tags = set()
        self.paused = False
        self.zone_hits = 0
        self.zone_misses = 0
        self.move_hits = 0
        self.size = 0



class One:
    def __init__(self, scene):
        self.scene = scene
        self.start_time = None
        self.visited = set()
        self.prefixes = Counter()
        self.pause_until = -1.
        self.pause_cooldown = -1.
        self.cover_points = ()
        self.region_checks = []
        self.blocked_at = None
        self.reverse_origin = None
        self.reverse_end = self.cooldown_end = -1.
        self.reverse_stopping = False
        self.ocr_ok = 0
        self.integral = 0.
        self.ramp = 0.
        self.acc_filtered = 0.
        self.drive_trim = .00625
        self.gap_prev = None
        self.gap_rate = 0.
        self.last_rejoin = -10.
        self.norm_shapes = [(z, rect(z)) for z in scene.regions if kind(z) == 0]
        self.restricted = [rect(z) for z in scene.regions if kind(z) == 1]
        self.slots = {}
        self.loop = None
        self.index = 0
        self.station = self.laps = 0
        self.cross = 0.
        self.credit = 5.
        self.rejoin = False
        self.prev_nav = None
        self.conflicts = set()
        self.ocr_pool = ThreadPoolExecutor(3)
        self.batch = []
        self.next_ocr = self.next_log = 0.
        self.prev_time = None
        self.ref = self.last_k = 0.
        self.history = []
        self.targets = {}
        self.serial = 0
        self.focus = None
        self.until = 0.
        self.zones = [r for r in self.scene.regions if kind(r) == 1]
        self.last_reason = None
        self.saved = None
        self.last_change = 0.
        self.next_output = 0.
        self.output_given = False
        self.candidates = {}
        self.evidence = {}
        self.progress = None
        self.started = False
        self.stall_since = None
        self.retry_at = 0.
        self.retries = 0
        self.frozen = False
        self.gain = .28
        self.turn = self.pedal_g = self.pedal_b = 0.
        self.low = self.high = 0.
        self.sample = None
        self.entered = False
        self.pending_count = 99
        self.read_legal = set()
        self.coverage = 0.
        self.read_activity = 0.
        self.retry_points = []
        self.retry_until = -1.
        self.retry_goal = None
        self.next_retry = 0.
        self.retry_center = None
        self.extra_scan = 0.
        self.last_progress_time = 0.
        self.cover_count = 0
        self.lost_since = None
        folder = ROOT / "route_debug" / datetime.now().strftime("v33_%Y%m%d_%H%M%S_%f")
        self.trace = folder / "v33.log"
        if __name__ == "__main__":
            atexit.register(compact_log, folder)
        # 预热后台OCR引擎: 引擎初始化约10-15秒, 提前完成让首票提前出现
        for _ in range(3):
            self.ocr_pool.submit(self.ocr_worker, np.zeros((64, 64, 3), "uint8"))

    def log(self, *args):
        line = " ".join(map(str, args))
        print(line, flush=True)
        try:
            self.trace.parent.mkdir(parents=True, exist_ok=True)
            with self.trace.open("a", encoding="utf-8") as stream:
                print(line, file=stream)
        except OSError:
            pass

    def inside(self, pos):
        for zone in self.zones:
            x, y = local(zone, pos)
            if abs(x) <= zone.length/2 and abs(y) <= zone.width/2:
                return True
        return False


    def violation(self, o):
        body = rect(o)
        if any(body.intersection(z).area > .015 for z in self.restricted):
            return True
        # 有单车位矩形时逐个判断完整车身，避免把两个相邻车位合并。
        slots = [z for z in self.slots.values() if z.intersects(body)]
        if slots:
            return not any(z.buffer(-.015).covers(body) for z in slots)
        nearby = [z for _, z in self.norm_shapes if z.intersects(body)]
        return bool(nearby) and not any(z.buffer(-.015).covers(body) for z in nearby)

    def zone_of(self, q):
        # 纯视觉时只对多帧稳定、明显越界的目标作判定。整片区域不虚构车位线。
        for z in self.zones:
            x, y = local(z, q.pos)
            if abs(x) < z.length/2-min(.65, z.length*.12) and abs(y) < z.width/2-min(.65, z.width*.12):
                return True
        if q.stable < 5:
            return False
        if self.slots and math.dist(q.pos, q.anchor) < .45:
            from shapely.geometry import Point
            pt = Point(q.pos)
            if any(slot.covers(pt) and slot.boundary.distance(pt) < .45
                   for slot in self.slots.values()):
                return True
        for z, _ in self.norm_shapes:
            x, y = map(abs, local(z, q.pos))
            margin = min(z.length/2-x, z.width/2-y)
            if 0 <= margin < .48 and math.dist(q.pos, q.anchor) < .55:
                return True
        return False

    def vote_zone(self, q):
        """违停区判定滞后投票: 连续多次在区内才置 True, 减少位置噪声抖动。"""
        inside = self.zone_of(q)
        if inside:
            q.zone_hits += 1
            q.zone_misses = 0
            if q.zone_hits >= 2 and not q.zone:
                q.zone = True
        else:
            q.zone_misses += 1
            q.zone_hits = 0
            if q.zone_misses >= 4 and q.zone:
                q.zone = False


    def associate(self, msg, crops, t):
        self.targets = {k:q for k,q in self.targets.items()
                        if t-q.last < 45 or q.label or q.votes}
        sdk, pics = [], {}
        for o in msg.obstacles:
            if kind(o) == 30 and min(o.width, o.length) > 1:
                self.slots[o.id] = rect(o)
        for o in msg.obstacles:
            if kind(o) not in TARGET_KINDS or min(o.width, o.length) < .6:
                continue
            key = "S"+str(o.id)
            pos = xy(o)
            q = self.targets.setdefault(key, Target(key, pos, t))
            q.pos, q.last, q.sdk_id = pos, t, o.id
            q.stable += 1
            q.moving = math.hypot(o.vel_x, o.vel_y) > .15
            q.zone = self.violation(o)
            sdk.append(q)
        for score, center, pic, cid, bbox in sorted(crops, key=lambda r: -r[0]):
            pos = offset(msg.pose_gnss, *center)
            q = min(sdk, key=lambda a: math.dist(pos, a.pos), default=None)
            if q is None or math.dist(pos, q.pos) > 2.25:
                # 已确认目标仅在原地附近续接，避免一条轨迹沿相邻车辆连续漂移。
                matches = [a for a in self.targets.values()
                           if a.key.startswith("V") and not a.moving
                           and (a.lock_pos is None or math.dist(pos, a.lock_pos) <= 1.25)
                           and (not a.votes or math.dist(pos, a.station) < 2.2)]
                q = min(matches, key=lambda a: math.dist(pos, a.pos), default=None)
                if q is None or math.dist(pos, q.pos) > (1.45 if t-q.last > 1.5 else 1.85):
                    self.serial += 1
                    q = Target("V"+str(self.serial), pos, t)
                    self.targets[q.key] = q
                if q.key not in pics:
                    if t-q.last > 1.:
                        q.anchor, q.since, q.stable = pos, t, 0
                        q.moving = False
                    q.pos = tuple(.66*x+.34*y for x, y in zip(q.pos, pos))
                    q.last = t
                    q.stable += 1
                    if t-q.since > 1.2:
                        moved = math.dist(q.anchor, q.pos) > 1.45
                        q.anchor, q.since = q.pos, t
                        # 移动判定带滞后: 连续两窗位移超限才算移动,
                        # 避免位置噪声每1.2秒清空一次已积累的票
                        q.move_hits = q.move_hits+1 if moved else max(0, q.move_hits-1)
                        q.moving = q.move_hits >= 2
                    if q.key.startswith("V"):
                        self.vote_zone(q)

            if q.key not in pics and not q.moving:
                pics[q.key] = (score, pic)
                q.size = min(pic.shape[:2])
        for q in self.targets.values():
            if q.last != t:
                continue
            if q.moving:
                # 仅确认移动的目标才清票; 位置噪声不再清票
                q.lock_pos = None
                q.station = q.pos
                q.still = None
                q.epoch += 1
                q.in_count = q.out_count = 0
                q.seen_tags.clear()
                q.tries = 0
                q.readless = q.paused = q.inferred = q.partial_support = False
                q.votes.clear()
                q.views.clear()
                q.ballots.clear()
                q.confs.clear()
                q.label = None
                q.read_outside = False
                self.candidates.pop(q.key, None)
            elif q.still is None or t-getattr(q, "sample", t) > 1.:
                q.still = t
                q.station = q.pos
                q.in_count = q.out_count = 0
            q.sample = t
            if q.zone:
                q.in_count += 1
                q.out_count = 0
            else:
                q.in_count = 0
                q.out_count += 1
                if q.out_count >= 3:
                    self.candidates.pop(q.key, None)
        return pics

    def review(self, t):
        """独立复核编号和区域，提交阶段只使用本次运行的证据。"""
        for q in self.targets.values():
            if (q.label and q.still is not None and q.last-q.still >= .6
                    and not q.moving and q.zone and q.in_count >= 3):
                if q.lock_pos is None:
                    q.lock_pos = tuple(q.pos)
                self.candidates[q.key] = q.label
                if not getattr(q, "inferred", False) and (q.sdk_id is not None or
                        self.evidence.get(q.label, {}).get("inferred", False)):
                    self.conflicts.discard(q.label)
                    if q.sdk_id is not None:
                        self.read_legal.discard(q.label)
                if (q.label not in self.evidence or
                        (self.evidence[q.label].get("inferred") and not getattr(q, "inferred", False))):
                    self.evidence[q.label] = dict(time=round(t, 2), track=q.key,
                        observed_position=[round(float(z), 2) for z in q.pos],
                        inferred=getattr(q, "inferred", False), votes=int(q.votes[q.label] or q.votes["?-"+q.label.split("-")[1]]), views=len(q.views.get(q.label, ())),
                        partial_support=getattr(q,"partial_support",False), zone=True)
        # 混合前缀出现时撤销仅靠数字推断的结果，保留直接读出的同名证据。
        if len({k.split("-")[0] for k in self.prefixes}) > 1:
            for sid, proof in list(self.evidence.items()):
                if proof.get("inferred") and sid not in self.prefixes:
                    del self.evidence[sid]
            for q in self.targets.values():
                if getattr(q, "inferred", False):
                    q.label, q.inferred = None, False
        # SDK 权威位置读为区外 → 该编号视为合法, 不与区内证据并列
        for q in self.targets.values():
            if (q.label and q.key.startswith("S") and not q.zone and q.out_count >= 4
                    and q.still is not None and q.last-q.still >= .6 and not q.moving):
                self.read_legal.add(q.label)
        # 纯视觉轨迹号不是车辆身份。视觉漂移只重置当前跟踪，不能撤销已确认的静态编号。
        # 同一 SDK 车辆确实移动或在正常区持续被确认时，才撤回相应证据。
        for q in self.targets.values():
            if q.last != t or not q.moving:
                continue
            for sid, proof in self.evidence.items():
                if proof["track"] != q.key:
                    continue
                if q.sdk_id is not None or proof.get("inferred", False):
                    if sid not in self.conflicts:
                        self.log("[撤回复核]", round(t,2), sid, q.key, "SDK移动或推断不稳")
                    self.conflicts.add(sid)
                elif not proof.get("drift_seen"):
                    proof["drift_seen"] = True
                    self.log("[视觉轨迹漂移，保留原始多帧证据]", round(t,2), sid, q.key)
        ids = sorted(set(self.evidence) - self.conflicts - self.read_legal)
        if ids == self.saved:
            return
        self.last_change = t
        self.log("[禁停区候选]", ids, "待读违停车", self.pending_count)
        try:
            path = self.trace.with_name("candidates.json")
            temp = path.with_suffix(".tmp")
            temp.write_text(json.dumps({"ids": ids, "mode": "candidates",
                "needs_review": sorted(set(self.evidence)-set(ids)),
                "first_confirmations": self.evidence}, indent=2), encoding="utf-8")
            temp.replace(path)
            self.saved = ids
        except OSError as e:
            self.log("[保存异常]", e)


    def deadline(self, status):
        # 按单关已用时间设置策略预算。整场跨关累计用时需由外层调度器另行管理。
        return min(TOTAL_LIMIT, self.start_time+TASK_BUDGET+self.extra_scan)-RESERVE_SECONDS

    def revisit(self, pose, t):
        """对未确认读数选择横向通过点。只改变导航目标，碰撞规划仍独立生效。"""
        pos = xy(pose)
        self.retry_points = [r for r in self.retry_points if not any(
            sid not in self.conflicts and math.dist(r[0], p["observed_position"]) < 1.65
            for sid,p in self.evidence.items())]
        if self.retry_goal is not None:
            if (t >= self.retry_until or math.dist(pos,self.retry_goal) < 2.5
                    or not any(r[0] == self.retry_center for r in self.retry_points)):
                self.retry_goal = None
                self.next_retry = t+12
                self.station = min(range(len(self.loop)), key=lambda j: math.dist(pos,self.loop[j]))
                self.credit, self.prev_nav, self.entered = 5., pos, True
            else:
                x,y = local(pose,self.retry_goal)
                return clip(math.atan2(y,x)/3.8,-.18,.18)
        if t < self.next_retry or t-self.start_time < 95 or (self.focus and self.focus.votes):
            return None
        choices = []
        for r in self.retry_points:
            center, since, tries = r
            x,y = local(pose,center)
            if t-since < 15 or tries >= 2 or x < 4 or abs(y) > 18 or math.hypot(x,y)>24:
                continue
            side = 1 if y >= 0 else -1
            goal = offset(pose,x+2.,y-side*PASS_OFFSET)
            choices.append((math.hypot(x,y)+tries*8, r, goal))
        if choices:
            _, item, self.retry_goal = min(choices, key=lambda r:r[0])
            self.retry_center = item[0]
            item[2] += 1
            self.retry_until = t+min(22.,math.dist(pos,self.retry_goal)/.7+3)
            self.log("[补拍导航]",round(t,2),item[0], "第",item[2],"次")
            x,y = local(pose,self.retry_goal)
            return clip(math.atan2(y,x)/3.8,-.18,.18)
        return None

    def submission(self, status):
        if not SUBMIT or self.output_given:
            return None
        t = float(status.used_time)
        ids = sorted(set(self.evidence)-self.read_legal-self.conflicts)
        unresolved = any(r[2] < 2 and not any(
            sid in ids and math.dist(r[0], proof["observed_position"]) < 1.65
            for sid,proof in self.evidence.items()) for r in self.retry_points)
        if (not self.extra_scan and t < TOTAL_LIMIT-RESERVE_SECONDS
                and self.start_time+TASK_BUDGET-RESERVE_SECONDS-2 <= t < self.start_time+TASK_BUDGET
                and (unresolved or self.coverage < .90) and self.loop):
            self.extra_scan = EXTRA_SCAN
            self.log("[补扫延期]", round(t,2), round(self.coverage,3), "未决读数", unresolved)
        ready = (not unresolved and self.coverage >= .96 and not self.batch and not self.pending_count
                 and all(ix and len(ix & self.visited) >= .90*len(ix) for ix in self.region_checks)
                 and t-max(self.last_change, self.read_activity) >= 4
                 and t-self.start_time > 20
                 and (self.ocr_ok or not any(q.zone for q in self.targets.values())))
        if t < self.deadline(status) and not ready:
            return None
        why = "覆盖完成" if ready else "自定预算到达"
        if t < self.next_output:
            return None
        try:
            out = VLAExtensionOutput(parking_result=ParkingResult(violating_sticker_ids=ids))
        except Exception as exc:
            self.next_output = t+.5
            self.log("[构造提交失败]", round(t, 2), str(exc))
            return None
        self.output_given = True
        self.log("[提交请求已生成]", round(t, 2), why, ids, "请以比赛回执为准")
        try:
            self.trace.with_name("submission.json").write_text(json.dumps({
                "ids": ids, "time": round(t, 3), "reason": why,
                "status": "payload_created", "server_acknowledged": None
            }, ensure_ascii=False, indent=2), encoding="utf-8")
        except OSError as exc:
            self.log("[提交记录写入失败]", exc)
        return out


    def read_crop(self, engine, pic, raw_out=None):
        # 同帧所有增强只保留一个得分最高的候选。仅数字保留为待核实的后缀。
        best = {}
        scale = clip(540/max(pic.shape[:2]), 1.5, 4.)
        views = [pic, cv2.resize(pic, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)]
        patch = sticker(pic)
        if patch is not None:
            gray = cv2.resize(patch[1], None, fx=5, fy=6, interpolation=cv2.INTER_CUBIC)
            views.append(cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR))
        for view in views:
            for _, txt, conf in run_ocr(engine, view):
                conf = float(conf)
                if raw_out is not None:
                    raw_out.append((str(txt), round(conf, 3)))
                sid = re.sub(r"\s+", "", str(txt).upper()).strip("[]()【】")
                sid = re.sub("[－–—]", "-", sid)
                m = re.fullmatch(r"([A-Z]{1,6})-?([0-9OIL]{2,5})", sid)
                if m and any(ch.isdigit() for ch in m[2]):
                    digits = m[2].translate(str.maketrans("OIL", "011"))
                    key = m[1]+"-"+digits
                    if digits != m[2]:
                        conf -= .09
                elif re.fullmatch(r"-?\d{2,5}", sid) and conf >= .86:
                    key = "?-"+sid.lstrip("-")
                    conf -= .09
                else:
                    continue
                if conf >= MIN_VOTE_CONF:
                    best[key] = max(best.get(key, 0.), conf)
            if any(not k.startswith("?") and v >= .91 for k,v in best.items()):
                break
        ranked = sorted(best.items(), key=lambda r: r[1]+.08*(r[0][0] != "?"), reverse=True)
        if len(ranked)>1 and ranked[0][0].split("-")[1] != ranked[1][0].split("-")[1]:
            if abs(ranked[0][1]-ranked[1][1]) < .05:
                return []
        return ranked[:1]

    _thread_engine = threading.local()

    def ocr_worker(self, pic):
        engine = getattr(One._thread_engine, "engine", None)
        if engine is None:
            engine = make_engine()
            One._thread_engine.engine = engine
        if DEBUG_OCR:
            raw = []
            result = self.read_crop(engine, pic, raw)
            try:
                folder = self.trace.parent / "ocr_dbg"
                folder.mkdir(parents=True, exist_ok=True)
                name = f"{time.time():.2f}_{id(pic) % 100000}.jpg"
                ok, data = cv2.imencode(".jpg", pic)
                if ok:
                    (folder / name).write_bytes(data.tobytes())
                with (folder / "results.jsonl").open("a", encoding="utf-8") as f:
                    print(json.dumps([name, result, raw], ensure_ascii=False), file=f)
            except Exception:
                pass
            return result
        return self.read_crop(engine, pic)


    def apply_vote(self, key, epoch, sid, conf, eye, t):
        q = self.targets.get(key)
        if not q or q.epoch != epoch or q.moving or q.label or conf < MIN_VOTE_CONF:
            return
        self.log("[OCR有效读数]", round(t,2), key, sid, round(conf,3),
                 "位置", tuple(round(v,2) for v in q.pos), "区内", q.zone,
                 "采集位置", tuple(round(v,3) for v in eye), "连续区内帧", q.in_count,
                 "静止秒", round(q.last-q.still,3) if q.still is not None else None)
        points = q.ballots.setdefault(sid, [])
        if any(math.dist(eye, p) < .045 for p in points):
            return
        points.append(eye)
        q.votes[sid] += 1
        q.confs.setdefault(sid, []).append(conf)
        views = q.views.setdefault(sid, [])
        if all(math.dist(eye, p) >= .23 for p in views):
            views.append(eye)
        self.confirm(q)
        if not q.label:
            self.fuse_nearby(q)
        if not q.label and q.zone and not sid.startswith("?"):
            if not any(math.dist(q.pos, item[0]) < 1.25 for item in self.retry_points):
                self.retry_points.append([tuple(q.pos), t, 0])

    def fuse_nearby(self, q):
        """按空间和采集位置去重。不同轨迹必须静止、在区内且相距不足一米。"""
        if q.label or q.moving or not q.zone or not q.votes:
            return
        peers = [a for a in self.targets.values()
                 if a is not q and a.zone and not a.moving and not a.label and a.votes
                 and a.sdk_id == q.sdk_id and a.sdk_id is None
                 and math.dist(q.pos, a.pos) <= .90 and abs(q.last-a.last) <= 45]
        if not peers:
            return
        samples = []
        for track in [q]+peers:
            for key, eyes in track.ballots.items():
                for eye, conf in zip(eyes, track.confs[key]):
                    samples.append((conf, key, eye, track.key))
        selected = []
        for row in sorted(samples, key=lambda r: -r[0]):
            if all(math.dist(row[2], seen[2]) >= .12 for seen in selected):
                selected.append(row)
        full = Counter(row[1] for row in selected if not row[1].startswith("?"))
        if not full:
            return
        sid, n = full.most_common(1)[0]
        support = [row for row in selected if row[1] == sid]
        if (n < 3 or 3*n < 2*len(selected) or len({r[3] for r in support}) < 2
                or sum(r[0] for r in support)/n < .77 or sid not in q.votes):
            return
        if any(r[1] != sid and r[0] > .90 for r in selected):
            return
        # 把跨轨迹票交给已有连续静止观测的轨迹，避免最后一帧刚好是新轨迹。
        candidates = [a for a in [q]+peers if a.key in {r[3] for r in support}]
        q = max(candidates, key=lambda a: (a.still is not None and a.last-a.still >= .6
                                          and a.in_count >= 3, a.in_count, a.last))
        q.label = sid
        q.read_outside = False
        q.views[sid] = [r[2] for r in support]
        q.votes[sid] = n
        q.confs[sid] = [r[0] for r in support]
        q.ballots[sid] = list(q.views[sid])
        self.prefixes[sid] = 1
        self.log("[跨轨迹确认]", sid, sorted({r[3] for r in support}), n)

    def confirm(self, q):
        if q.moving or q.label or not q.votes:
            return
        full = [k for k in q.votes if not k.startswith("?")]
        top = max(full or q.votes, key=lambda k: (q.votes[k], sum(q.confs[k])))
        count = q.votes[top]
        avg = sum(q.confs[top])/count
        multi = len(q.views[top]) >= 2
        suffix = top.split("-")[1]
        votes = sum(n for k,n in q.votes.items() if k.split("-")[1] == suffix)
        if 3*votes < 2*sum(q.votes.values()):
            return
        if full:
            # 两个高质量视角一致时，允许压过各只出现一次的低置信度错读。
            dominant = (multi and count >= 2 and min(q.confs[top]) >= .94
                        and all(q.votes[k] == 1 and max(q.confs[k]) < .88
                                for k in full if k != top))
            if 3*count < 2*sum(q.votes[k] for k in full) and not dominant:
                return
            # 高质量完整编号可由独立画面中相同的数字后缀复核。存在冲突则继续采样。
            partial = "?-"+suffix
            if (count == 1 and avg >= .94 and len(full) == 1 and votes == sum(q.votes.values())
                    and any(c >= .82 and math.dist(p,q.ballots[top][0]) >= .18
                            for c,p in zip(q.confs.get(partial, []), q.ballots.get(partial, [])))):
                q.views[top] = q.views[top]+q.views[partial]
                q.partial_support = True
                self.log("[完整编号与后缀一致]", q.key, top)
            elif not (multi and ((count >= 2 and avg >= .87) or count >= 3)
                    or count >= 4 and avg >= .80):
                return
            q.label = top
            self.prefixes[top] = 1
        else:
            prefixes = {k.split("-")[0] for k in self.prefixes}
            if count < 4 or avg < .82 or not multi or len(prefixes) != 1 or len(self.prefixes)<2:
                return
            if not all(len(k.split("-")[1]) == len(suffix) for k in self.prefixes):
                return
            q.label = next(iter(prefixes))+"-"+suffix
            q.views[q.label] = q.views[top]
            q.inferred = True
        q.read_outside = not q.zone
        self.log("[编号确认]", q.key, q.label, dict(q.votes), "视角", len(q.views.get(q.label, ())), "置信度", q.confs)

    def background(self, pics, t, pose):
        # 流水线式后台OCR: 完成即收割, 在途任务数不超过容量, 不等整批完成
        if self.batch:
            kept = []
            for f, key, epoch, eye, since in self.batch:
                if f.done():
                    try:
                        rows = f.result()
                        self.ocr_ok += 1
                        for sid, conf in rows or ():
                            self.apply_vote(key, epoch, sid, conf, eye, t)
                    except Exception as exc:
                        self.log("[批量OCR异常]", exc)
                elif t-since > 8.:
                    # 看门狗: 单任务滞留超8秒丢弃(引擎卡死时可见日志)
                    if not f.cancel():
                        kept.append((f, key, epoch, eye, t))
                    self.log("[OCR任务滞留]", round(t, 2), key)
                else:
                    kept.append((f, key, epoch, eye, since))
            self.batch = kept
        if t < self.next_ocr:
            return
        position = tuple(xy(pose))
        jobs = []
        for k in pics:
            q = self.targets.get(k)
            if q is None or q.label or q.moving:
                continue
            if not q.zone:
                continue

            if any(sid not in self.conflicts and not proof.get("inferred")
                   and math.dist(q.pos, proof["observed_position"]) < 1.05
                   for sid, proof in self.evidence.items()):
                continue
            if q.stable < 2 or min(pics[k][1].shape[:2]) < 62:
                continue
            if q.tries >= 24 and t-q.last_try < (1.2 if q.votes else 5):
                continue
            tag = hashlib.blake2b(pics[k][1].tobytes(), digest_size=8).hexdigest()
            if tag in q.seen_tags:
                continue
            dist = math.dist(position, q.pos)
            if dist > 9.5:
                continue
            jobs.append((2*q.zone + (1.5 if dist < 9 else 0)
                         + (.8 if q is self.focus else 0)
                         + .5*min(2., sum(q.votes.values())) - .3*q.tries,
                         q, tag))
        jobs.sort(key=lambda r: -r[0])
        scheduled = []
        for _, q, tag in jobs:
            if len(self.batch) >= 5:
                break
            # 同车重复轨迹聚类去重: 每次批次每聚类只送一个任务
            if any(math.dist(q.pos, p) < 1.5 for p in scheduled):
                continue
            scheduled.append(q.pos)
            q.tries += 1
            q.last_try = t
            q.seen_tags.add(tag)
            if q.tries >= 24 and not q.readless:
                q.readless = True
                self.log("[多次未读清]", q.key, "转为低频重试")
            f = self.ocr_pool.submit(self.ocr_worker, pics[q.key][1].copy())
            self.batch.append((f, q.key, q.epoch, position, t))
        if self.batch:
            self.read_activity = t
            self.next_ocr = t+.15

    def choose(self, pose, t):
        q = self.focus
        if q:
            if self.targets.get(q.key) is not q or q.label or q.moving or not q.zone or t-q.last > .7 or t >= self.until or local(pose, q.pos)[0] < -1.5:
                self.log("[切换]", q.key, q.label or "暂未读清")
                self.focus = None
        if not self.focus:
            choices = []
            for a in self.targets.values():
                if a.label or a.moving or a.stable < 3 or t-a.last > .5 or a.readless or a.size < 48:
                    continue
                if not a.zone or any(sid not in self.conflicts and
                        math.dist(a.pos, proof["observed_position"]) < 1.25
                        for sid, proof in self.evidence.items()):
                    continue
                x, y = local(pose, a.pos)
                if -.8 < x < 14 and abs(y) < 9:
                    choices.append((math.hypot(x, y)-2*a.zone, a))
            if choices:
                self.focus = min(choices, key=lambda z: z[0])[1]
                self.until = t+7
                self.log("[跟拍]", self.focus.key, "禁停区内估计", self.focus.zone)

    def guide(self, pose):
        # 沿环线的最近点和转向预瞄点分开管理，防止车头向外时跳过一整段路线
        pos = tuple(xy(pose))
        n = len(self.loop)
        if not self.entered:
            x, y = local(pose, self.loop[0])
            if math.hypot(x, y) > 4.6 and x > .2:
                return math.atan2(y, x)/1.65 if x > 5 else 2*y/max(19., x*x+y*y)
            self.entered = True
            self.prev_nav = pos
        moved = math.dist(pos, self.prev_nav)
        self.prev_nav = pos
        self.credit = min(9., self.credit+2.6*moved)
        ahead = min(int(self.credit), n-1)
        distance = lambda j: math.dist(pos, self.loop[j % n])
        delta = min(range(ahead+1), key=lambda d: distance(self.station+d)+.025*d)
        self.station += delta
        self.credit -= delta
        self.cross = distance(self.station)
        if self.station//n > self.laps:
            self.laps = self.station//n
            self.log("[环线进度]", self.laps, "次经过起点附近", "偏距", round(self.cross, 2))
        self.index = (self.station+8) % n
        x, y = local(pose, self.loop[self.index])
        # 当目标位于侧后方，纯追踪曲率会随着偏离而减小，需要主动掉转车头
        self.rejoin = self.cross > 3.5 or x < 1.6 or abs(y) > 4.
        if self.rejoin:
            angle = math.atan2(y, x)
            if x < 0 and abs(y) < .4:
                angle = math.copysign(math.pi, self.last_k or 1.)
            # 大偏距时在前方更远处汇入，减少向相邻车辆急转
            if self.cross > 3.5 and x > 1.6:
                u, v = local(pose, self.loop[(self.index+4) % n])
                if u > x:
                    angle = math.atan2(v, u)
            return max(-.22, min(.22, angle/3.2))
        return 2*y/max(19., x*x+y*y)

    def plan(self, car, occupied, want, speed, preferred=None):
        # 优先选择能继续向前的弧线。转向响应偏弱时也检查短程包络。
        best, free, k = -1e9, 0., 0.
        need = .65+.45*speed+speed**2/3.2
        distances = {}
        roomy = {}
        for j in range(-14, 15):
            dist = 0.
            for area in sweeps(car.length, car.width, j*.02):
                if occupied.intersects(area):
                    break
                dist += .5
            distances[j] = dist
            # 先检查硬性车身包络，再在可行路线中优先选出有额外侧向空间的路线
            room = dist
            if preferred is not None:
                for m, area in enumerate(sweeps(car.length, car.width, j*.02)[:min(14, int(dist*2))]):
                    if preferred.intersects(area):
                        room = m*.5
                        break
            roomy[j] = room
        for j, dist in distances.items():
            turn = j*.02
            if abs(turn) > min(.24, .68*self.gain):
                continue
            weak = distances[round(j*.70)]
            strong = distances[max(-14, min(14, round(j*1.2)))]
            if min(dist, weak, strong) < need:
                continue
            # 优先保留足够长的可行通道，避免接近障碍后左右反复打方向
            score = .7*min(8., dist) + .9*min(8., dist, weak)-12*abs(turn-want)-4*abs(turn-self.last_k)
            score += .88*min(7., roomy[j], roomy[round(j*.70)])
            if self.rejoin and self.cross > 4. and min(dist, weak, strong) >= 5.:
                score -= 10*abs(turn-want)
            if self.entered and not self.rejoin and abs(turn) > .12:
                score -= 10*(abs(turn)-.12)
            if turn*self.last_k < 0 and abs(self.last_k) >= .08 and distances[0] < 6:
                score -= 1.8
            if score > best:
                best, free, k = score, min(dist, weak), turn
        return free, k

    def steer_gain(self, pose):
        # 从位移、实际航向变化和上一控制量估计单位转向对应的曲率
        p = xy(pose)
        yaw = -math.radians(pose.ori_z)
        if self.sample:
            start, angle, cmd = self.sample
            d = math.dist(start, p)
            if abs(cmd-self.turn) < .065 and abs(cmd) > .12:
                if d < .55:
                    return
                if d < 1.4:
                    delta = math.atan2(math.sin(yaw-angle), math.cos(yaw-angle))
                    measured = delta/(d*cmd)
                    if .15 < measured < 1.35:
                        self.gain = min(.95, max(.21, .76*self.gain+.24*measured))
        self.sample = (p, yaw, self.turn)


    def recover(self, msg, frames, occupied, reason, t, dt, accel):
        """连续受阻时仅在有效后视、后方通道清空且车已停稳时短距直退。"""
        speed = abs(msg.main_vehicle.speed)
        car = msg.main_vehicle
        pos = xy(msg.pose_gnss)
        if self.reverse_origin is None:
            if reason != "制动范围内没有安全前进弧线" or speed > .05 or t < self.cooldown_end:
                self.blocked_at = None
                return None
            if self.blocked_at is None:
                self.blocked_at = t
            if t-self.blocked_at < 3.5 or abs(self.turn) > .03:
                return None
        rear = {str(c.id) for c in msg.sensor.ego_rgb_cams
                if math.cos(math.radians(c.orientation.ori_z)) < -.92
                and np.size(c.intrinsic_matrix) == 9 and c.position.z > 0}
        valid = False
        for f in frames:
            if str(f.id) not in rear or f.frame is None or not f.frame.size:
                continue
            im = f.frame
            h, w = im.shape[:2]
            if im.ndim == 3 and im.shape[2] >= 3 and min(h,w) >= 32:
                roi = im[int(.53*h):int(.82*h), int(.35*w):int(.65*w), :3]
                valid = 20 < roi.mean() < 240 and roi.std() > 5 and (roi < 65).mean() < .4
        rear_box = box(-car.length/2-2.4, -car.width/2-.45, .1, car.width/2+.45)
        clear = valid and not occupied.intersects(rear_box)
        if self.reverse_origin is None:
            if not clear:
                return None
            self.reverse_origin, self.reverse_end = pos, t+4.
            self.reverse_stopping = False
            self.log("[后方净空复核通过，短距直退]", round(t,2))
        if not clear or t >= self.reverse_end or math.dist(pos,self.reverse_origin) >= 1.05 or speed > .70:
            self.reverse_stopping = True
        if self.reverse_stopping and speed < .04:
            self.reverse_origin, self.blocked_at = None, None
            self.cooldown_end = t+8
            self.ref = self.ramp = self.integral = self.turn = 0.
            self.pedal_g, self.pedal_b = 0., .006
            return VehicleControl(gear=GearMode.DRIVE, throttle=0., brake=.006, steering=0.)
        vc = self.speed_control(speed, .42, dt, accel, self.reverse_stopping, not clear and speed > .15)
        vc.gear = GearMode.REVERSE
        vc.steering = self.turn = 0.
        return vc

    def speed_control(self, speed, limit, dt, accel, stop, urgent):
        # 对目标加速度及其变化率限幅。实测加速度另作反馈，不截断日志数据。
        if accel is not None:
            self.acc_filtered += dt/(.16+dt)*(accel-self.acc_filtered)
        if stop:
            self.ref = self.ramp = self.integral = 0.
        else:
            target = clip((limit-self.ref)*2., -1.35, .72)
            self.ramp += clip(target-self.ramp, -2.6*dt, 1.65*dt)
            new = self.ref+self.ramp*dt
            if (limit-new)*(limit-self.ref) <= 0:
                new, self.ramp = limit, 0.
            self.ref = clip(new, 0., CRUISE)
        error = self.ref-speed
        if not stop and abs(error) < .5:
            self.integral = clip(self.integral+error*dt, -.35, .35)
        # 低速传动存在响应延迟。实际加速刚出现时即提前退油，避免反复大幅补油。
        recent = clip(accel or 0., -2., 2.)
        predicted = error-.26*self.acc_filtered-.12*max(0., recent)
        if not stop and speed > .38 and abs(error) < .23 and abs(recent) < .6:
            self.drive_trim = clip(self.drive_trim+.00085*error*dt, .0056, .00685)
        cap = .00735 if speed > .45 else .0085
        # 若持续低于目标且没有加速，缓慢补偿不同车型的油门死区。
        if speed > .45 and error > .25 and recent <= .05 and self.acc_filtered <= .05:
            cap += min(.0009, .003*max(0., self.integral))
        if speed < .12:
            cap = .0102
        gas = clip(self.drive_trim+.0026*predicted+.0012*self.integral
                   -.0015*max(0.,recent)-.0007*self.acc_filtered, 0., cap)
        if speed > .32 and recent > .25 and predicted < .35:
            gas = min(gas, max(0., self.pedal_g-.012*dt))
        brake = 0.
        if predicted < -.15 or stop or speed > CRUISE+.22:
            gas = 0.
        if predicted < -.25 or speed > CRUISE+.22:
            brake = clip(-.018*predicted, .003, .026)
        if stop:
            brake = clip(.003+.023*speed, .003, .035)
        # V32 低速转弯时每次轻微加速都清空油门，导致反复掉速。
        # 保留小幅维持油门，急加速、接近目标或制动时立即退出。
        if recent > .65 and not stop:
            if recent < 1.6 and predicted > .18 and speed < limit-.28:
                gas = min(gas, .0043)
            else:
                gas = 0.
        if accel is not None and accel < -2.2 and not urgent:
            brake = 0.
        if urgent:
            gas, brake = 0., .55
        else:
            gas = min(gas, self.pedal_g+(.004 if speed < .22 else .0075)*dt)
            brake = min(brake, self.pedal_b+.09*dt)
        self.pedal_g, self.pedal_b = (0. if brake else gas), brake
        return VehicleControl(throttle=self.pedal_g, brake=brake, steering=0.)

    def record(self, msg, vc, a, free, k, reason):
        if a is not None:
            self.high = max(self.high, a)
            self.low = min(self.low, a)
        p = msg.pose_gnss
        values = (msg.scene_status.used_time, p.pos_x, p.pos_y, p.ori_z,
                  msg.main_vehicle.speed, a, self.low, self.high, self.ref, free, k,
                  self.gain, vc.throttle, vc.brake, vc.steering, self.index, self.cross, self.laps)
        try:
            with self.trace.with_name("v33_control.csv").open("a", encoding="utf-8") as f:
                if not f.tell():
                    print("time,x,y,yaw,speed,accel,min_a,max_a,ref,free,k,gain,gas,brake,steer,index,cross_track,laps,state", file=f)
                print(",".join("" if n is None else f"{n:.6f}" for n in values), reason or "drive", sep=",", file=f)
        except OSError:
            pass

    def step(self, msg, frames):
        frames = list(frames)
        pose, car = msg.pose_gnss, msg.main_vehicle
        t, speed = msg.scene_status.used_time, abs(car.speed)

        if self.start_time is None:
            self.start_time = t
        dt = .05 if self.prev_time is None else t-self.prev_time
        accel = None
        if self.prev_time is not None and .001 < dt <= .2:
            accel = (speed-abs(self.prev_v))/dt
            if abs(accel) > 5:
                self.log("[实测加速度超限]", round(t, 4), round(accel, 3))
        self.steer_gain(pose)
        pos = tuple(xy(pose))
        if self.progress is None or math.dist(pos, self.progress) > .16:
            if self.progress is not None:
                self.started = True
            self.progress = pos
            self.retries = 0
            self.stall_since = None
            self.frozen = False
            self.retry_at = 0.
        if self.reverse_origin is None and self.started and self.ref > .25 and self.pedal_g > .003 and speed < .055:
            if self.stall_since is None:
                self.stall_since = t
            if t-self.stall_since >= 1.5:
                self.stall_since = None
                self.retries += 1
                self.retry_at = t+1.3
                self.frozen = self.retries > 1
                self.log("[有油门无位移]", round(t, 2), pos, "次数", self.retries,
                         "挡位", getattr(car, "gear", None), "反馈", getattr(car, "throttle", None), getattr(car, "brake", None))
        else:
            self.stall_since = None
        self.prev_time, self.prev_v = t, car.speed
        dt = max(0., min(.2, dt))
        if self.loop is None:
            self.zones = [r for r in self.scene.regions if kind(r) == 1]
            self.loop = route(self.scene, pose, msg.obstacles, ())
            self.cover_points = tuple(self.loop)
            # 每个区域分开检查，避免大区域的覆盖率掩盖遗漏的小区域。
            for region in self.scene.regions:
                if kind(region) not in (0, 1):
                    continue
                indices = set()
                for j, pt in enumerate(self.loop):
                    u, v = local(region, pt)
                    if abs(u) <= region.length/2+3 and abs(v) <= region.width/2+3:
                        indices.add(j)
                self.region_checks.append(indices)
            self.log("[V33启动]", "自动提交", SUBMIT, "兜底提交秒数", round(self.deadline(msg.scene_status), 1),
                     "禁停区数", len(self.zones), "巡检点数", len(self.loop))
            for cam in msg.sensor.ego_rgb_cams:
                cp = cam.position
                self.log("[相机]", cam.id, "安装位置", (cp.x, cp.y, cp.z),
                         "航向", cam.orientation.ori_z, "内参", np.asarray(cam.intrinsic_matrix).flatten().tolist())
            for region in self.scene.regions:
                self.log("[区域]", kind(region), xy(region), region.ori_z, region.length, region.width)
        obs, crops, reason = observe(msg, frames)
        pics = self.associate(msg, crops, t)
        self.background(pics, t, pose)

        for q in self.targets.values():
            if q.votes and not q.label:
                self.confirm(q)
        pending = []
        for q in self.targets.values():
            if not q.zone or q.label or q.moving or q.stable < 3 or q.tries >= 24:
                continue
            if t-q.last > (22 if q.votes else 4) or (not q.votes and q.size < 62 and q.sdk_id is None):
                continue
            if any(math.dist(q.pos,p) < 1.45 for p in pending):
                continue
            if any(sid not in self.conflicts and math.dist(q.pos,proof["observed_position"]) < 1.4
                   for sid,proof in self.evidence.items()):
                continue
            pending.append(q.pos)
        self.pending_count = len(pending)
        if not reason and self.loop:
            self.visited.update(i for i, pt in enumerate(self.cover_points) if math.dist(pos, pt) < 4.)
            self.coverage = len(self.visited)/len(self.loop)
            if len(self.visited) > self.cover_count:
                self.last_progress_time, self.cover_count = t, len(self.visited)
        self.review(t)
        self.choose(pose, t)
        out = self.submission(msg.scene_status)
        X, Y = xy(pose)
        h = -math.radians(pose.ori_z)
        c, s = math.cos(h), math.sin(h)
        world = [rect(b) for b in self.scene.buildings]
        for o in msg.obstacles:
            if kind(o) in (12, 30):
                continue
            shape = rect(o)
            ahead = translate(shape, o.vel_x*1.6, o.vel_y*1.6)
            world.append(shape.union(ahead).convex_hull)
        gates = narrow_gaps(obs, car)
        obs.extend(gates)
        self.history = [(u, q) for u, q in self.history if t-u < .4]
        world.extend(q for _, q in self.history)
        if obs and (not self.history or t-self.history[-1][0] >= .15):
            self.history.append((t, affine_transform(unary_union(obs), [c, -s, s, c, X, Y])))
        if world:
            obs.append(affine_transform(unary_union(world), [c, s, -s, c, -X*c-Y*s, X*s-Y*c]))
        merged = unary_union(obs)
        occupied = prep(merged)
        nose = box(-car.length/2, -car.width/2, car.length/2, car.width/2)
        gap = merged.distance(nose) if not merged.is_empty else 99.
        if not self.loop:
            reason = "未读取到禁停区域"
        free, k = 0., 0.
        if not reason:
            want = self.guide(pose)
            revisit_k = self.revisit(pose,t)
            if revisit_k is not None:
                want = revisit_k

            # 横向靠近只修改期望曲率，不修改任何硬避障边界。
            if self.focus and not self.rejoin and gap > 2.0 and t-self.focus.last < .4:
                x, y = local(pose, self.focus.pos)
                if 4 < x < 12 and PASS_OFFSET < abs(y) < 9. and abs(want) < .11:
                    dy = math.copysign(min(1.2, abs(y)-PASS_OFFSET), y)
                    want += clip(2*dy/(x*x+dy*dy), -.055, .055)
            # 保持路线编号固定，重定位兼顾朝向和未覆盖路段，避免反复重置到同一路段。
            if self.cross > 6.5 and revisit_k is None:
                if self.lost_since is None:
                    self.lost_since = t
                elif t-self.lost_since >= 2.8 and t-self.last_rejoin >= 7.:
                    n = len(self.loop)
                    def cost(j):
                        u, v = local(pose, self.loop[j])
                        x, y = local(pose, self.loop[(j+8)%n])
                        heading = math.atan2(y-v, x-u)
                        unseen = sum((j+i)%n not in self.visited for i in (0,5,10,15,20))
                        return (math.hypot(u,v)+2.6*abs(heading)+.8*max(0.,-x)
                                -.85*unseen)
                    best = min(range(n), key=cost)
                    self.station = self.laps*n+best
                    self.credit, self.prev_nav = 5., pos
                    self.entered, self.last_rejoin, self.lost_since = True, t, None
                    want = self.guide(pose)
                    self.log("[V33重定位]", round(t,2), "目标点", best)
            else:
                self.lost_since = None
            if (revisit_k is None and self.entered and self.coverage < .96
                    and t-self.last_progress_time > 18 and t-self.last_rejoin > 12):
                # 沿行驶方向寻找尚未经过的路线点，避免在已覆盖区域循环。
                def score(j):
                    u,v = local(pose,self.loop[j])
                    return math.hypot(u,v)+5*abs(math.atan2(v,u))
                missed = [j for j in range(len(self.loop)) if j not in self.visited]
                if missed:
                    self.station = min(missed,key=score)
                    self.last_rejoin = t
                    self.prev_nav, self.credit = pos, 5.
                    want = self.guide(pose)
                    self.log("[转向未覆盖路段]",round(t,2),self.station)
            preferred = prep(merged.buffer(.72)) if gap < 11 else None
            # 并排近车时优先低速直行通过，避免向近车急转或甩尾。
            # 前方净空不足时仍交给完整弧线规划器处理。
            if gap < 1.15 and all(not occupied.intersects(area)
                                  for area in sweeps(car.length, car.width, 0.)[:10]):
                want = 0.
            free, k = self.plan(car, occupied, want, speed, preferred)
            if not free:
                reason = "制动范围内没有安全前进弧线"
        if self.retries and not reason:
            # 无位移可能代表物理接触。只允许一次已验证的低速直行重试，绝不加大油门顶车
            if self.frozen:
                reason = "重复无位移，保护停车"
            elif t < self.retry_at:
                reason = "无位移，暂停复查"
            else:
                straight = sweeps(car.length, car.width, 0.)
                if gap < .7 or any(occupied.intersects(a) for a in straight[:7]):
                    reason = "无位移，直行空间不足"
                elif abs(self.turn) > .04:
                    reason = "无位移，回正复查"
                else:
                    k, free = 0., 3.5

        limit = min(CRUISE, .50*free, math.sqrt(1.1/max(.01, abs(k))))
        if self.rejoin or abs(k) > .14:
            limit = min(limit, 1.25)
        if self.focus and t-self.focus.last < .6:
            x, y = local(pose, self.focus.pos)
            if -1.5 < x < 8.5 and abs(y) < 7.5 and self.focus.size >= 62:
                limit = min(limit, READ_CAP)
        # 静态目标在侧视中心附近，已有多次尝试但未确认时才短停一次。
        q = self.focus
        if (not reason and q and q.key in pics and q.zone and not q.moving
                and not q.paused and q.tries >= 3 and q.size >= 95 and not q.label
                and gap > 1.55 and free >= 4 and abs(k) <= .08 and speed < 1.3
                and t >= self.pause_cooldown and self.deadline(msg.scene_status)-t > 12
                and not any(math.hypot(o.vel_x, o.vel_y) > .15 and math.dist(pos, xy(o)) < 10
                            for o in msg.obstacles)):
            x, y = local(pose, q.pos)
            if .4 < x < 2.2 and 3.3 < abs(y) < 6.4:
                self.pause_until, self.pause_cooldown = t+1.8, t+9.
                q.paused = True
        if not reason and t < self.pause_until and q and not q.label:
            reason = "侧向补拍"
        # 对正在收窄的净距提前减速，保留真正紧急情况下的强制制动。
        if self.gap_prev is not None and .01 <= dt <= .2:
            closing = clip((self.gap_prev-gap)/dt, -1.8, 1.8)
            self.gap_rate += dt/(.28+dt)*(closing-self.gap_rate)
        self.gap_prev = gap
        projected_gap = max(0., gap-.65*max(0., self.gap_rate))
        if projected_gap < 2.6:
            limit = min(limit, .32+.47*projected_gap)
        if gap < 1.25:
            limit = min(limit, .28+.42*gap)
        if self.retries:
            limit = min(limit, .45)
        # 检查有限转向速度下本帧实际会执行的弧线。
        desired = clip(k/self.gain, -.68, .68) if not reason else 0.
        self.turn += clip(desired-self.turn, -1.55*dt, 1.55*dt)
        actual = round(self.turn*self.gain/.02)*.02
        if not reason:
            n = math.ceil(2*(.45+.42*speed+speed*speed/3.2))
            if any(occupied.intersects(a) for a in sweeps(car.length, car.width, actual)[:n]):
                reason = "转向过渡净空不足"
        urgent = bool(reason) and speed > .18 and (
            gap <= .18+.35*speed+speed**2/5 or "前方近障" in reason or speed > 2.)
        if not reason and gap < 1.5 and speed > limit+.07:
            self.ref = min(self.ref, limit+.04)
            self.ramp = min(0., self.ramp)
        vc = self.recover(msg, frames, occupied, reason, t, dt, accel)
        if vc is None:
            vc = self.speed_control(speed, limit, dt, accel, bool(reason), urgent)
            vc.steering = self.turn*STEER_SIGN
        else:
            reason = "短距脱困"
            k = 0.
        if self.output_given:
            vc.throttle = 0.
            vc.brake = max(vc.brake, .012)
        if urgent:
            self.log("[紧急制动]", round(t,2), reason, "速度", round(speed,3), "净距", round(gap,3))
        self.last_k = k
        self.record(msg, vc, accel, free, k, reason)
        if t >= self.next_log or reason != self.last_reason:
            self.last_reason = reason
            tries_total = sum(q.tries for q in self.targets.values())
            votes_total = sum(sum(q.votes.values()) for q in self.targets.values())
            self.log("[V33]", round(t, 2), reason or ("禁停区扫描" if self.inside((X, Y)) else "巡检"),
                     "目标", self.focus.key if self.focus else "-", "检测数", len(crops),
                     "最近障碍", round(min((q.distance(MultiPoint([(0, 0)])) for q in obs), default=99), 2), "点", self.index, "采样点覆盖率", round(self.coverage, 3), "偏距", round(self.cross, 2),
                     "速度/目标", round(speed, 2), round(self.ref, 2), "可行米数", free,
                     "加速度范围", round(self.low, 2), round(self.high, 2), "窄缝数", len(gates), "车身净距", round(gap, 2), "曲率", k, "油门/刹车/转向", vc.throttle, vc.brake, vc.steering,
                     "待读违停", self.pending_count, "OCR尝试/票数", tries_total, "/", votes_total)
            self.next_log = t+1
        return vc, out


def main():
    os.chdir(ROOT)
    api = SceneAPI()
    api.connect()
    scene = api.get_scene_static_data().vla_extension
    if scene is None:
        raise RuntimeError("请启动 VLA 停车区违规检测场景")
    task = One(scene)
    level = None
    try:
        for msg, frames in api.main_loop():
            status = msg.scene_status
            if level is None:
                level = status.sub_scene_name
            if status.sub_scene_name != level:
                print("停车检测子场景已切换，结束单关脚本")
                break
            if task.prev_time is not None and status.used_time < task.prev_time-.5:
                task.ocr_pool.shutdown(wait=False, cancel_futures=True)
                task = One(scene)
            vc, result = task.step(msg, frames)
            api.set_vehicle_control(vc, vla_extension=result)
    finally:
        task.ocr_pool.shutdown(wait=False, cancel_futures=True)


if __name__ == "__main__":
    if "--check" in sys.argv:
        print("NumPy", np.__version__, np.__file__)
        print("OpenCV", cv2.__version__, cv2.__file__)
        print("MetaCar、Shapely 和 OCR 接口导入成功，未连接仿真。")
    else:
        main()
