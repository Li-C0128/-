# -*- coding: utf-8 -*-
"""厂仓物流协同运输 v1 练习版 V8。依赖原项目的 metacar_multiagent。
同目录有 factory_monitor.py 时默认同时记录，不需要另开程序。
"""
from pathlib import Path
import sys
import time, math, cmath, re, heapq, itertools
from pydantic_core import to_jsonable_python as dump
from metacar_multiagent import ScenarioTaskAPI, VehicleControl, GearMode, ScenarioCommandError

def xy(p):
    return complex(p['x'], p['y'])

def park():
    return VehicleControl(gear=GearMode.PARKING, brake=1.0)

def points(lane):
    raw = list(map(xy, lane['pathPoint']))
    path = [raw[0]]
    for a,b in zip(raw,raw[1:]):
        n = math.ceil(abs(b-a))
        path.extend(a+(b-a)*k/n for k in range(1,n+1))
    return path

class Map:
    def __init__(self, s):
        self.paths, self.edges, self.stop = {}, {}, {}
        self.block = set()
        self.arms = {a['inbound_road_id']:a['exit_road_id'] for a in s['junction_arms']}
        self.lights = {a['road_id'] for a in s['traffic_signal_approaches']}
        cones = [xy(o['position']) for o in s['static_objects']]
        for r in s['roads']:
            i = r['id']
            lanes = [points(l) for l in r['laneData']]
            p = min(lanes, key=lambda path: sum(abs(q-c)<2.4 for q in path for c in cones))
            if any(abs(q-c)<2.4 for q in p for c in cones):
                self.block.add(i)
            self.paths[i] = p
            self.edges[i] = r['successor']
            if r['stopLine']:
                a,b = map(xy,r['stopLine'][:2])
                self.stop[i] = min(range(len(p)),key=lambda k:abs(p[k]-(a+b)/2))
        self.ring = {j for i in self.arms for j in self.edges[i]}
        self.seen = set()
        self.targets = {i for i,p in self.paths.items() if self.edges[i] and len(p)>1
                        and abs(p[-1]-p[0])>15 and i not in self.block}

    def _plan(self, car, mode, target):
        p,h = car.p,car.h
        def start(i):
            a = self.paths[i]
            k = min(range(len(a)), key=lambda j:abs(a[j]-p))
            d = a[min(k+1,len(a)-1)]-a[max(0,k-1)]
            return abs(a[k]-p)+4*abs(h-d/(abs(d) or 1)),i,k
        _,root,k = min(map(start,self.paths))
        blocked = self.block | (set(self.arms) if mode not in ('entry','cross') else set())
        blocked |= self.ring if mode!='cross' else set()
        if root in self.block or (root in self.ring and mode!='cross'):
            return []
        if mode=='search':
            free = set(self.paths)-blocked
            while True:
                viable = {i for i in free if free.intersection(self.edges[i])}
                if viable==free: break
                free = viable
            blocked = set(self.paths)-free
        counter = itertools.count()
        queue = [(0,next(counter),root,k,[])]
        visited = set()
        best,route = math.inf,[]
        while queue:
            cost,_,i,first,prefix = heapq.heappop(queue)
            if i in visited or cost>=best or (i in blocked and i!=root):
                continue
            visited.add(i)
            path = self.paths[i]
            seg = [(q,i,j) for j,q in enumerate(path) if j>=first]
            if not seg: continue
            end = None
            if mode=='entry' and i in self.arms and self.arms[i] not in self.block:
                end = max(0,self.stop[i]-first-3)
            elif mode=='cross' and i==target:
                end = len(seg)-1
            elif mode=='search' and i in self.targets-self.seen:
                end = len(seg)-1
            elif isinstance(target,complex):
                j = min(range(len(seg)),key=lambda n:abs(seg[n][0]-target))
                dist = abs(seg[j][0]-target)
                if dist < {'signal':5.8,'scan':10,'check':2.7,'deliver':2.4}[mode]:
                    end = j
                    if mode=='scan':
                        end = next((n for n,x in enumerate(seg) if abs(x[0]-target)<9.7),j)
            length = sum(abs(x[0]-y[0]) for x,y in zip(seg,seg[1:]))
            if end is not None:
                score = cost+length*end/max(1,len(seg)-1)
                if isinstance(target,complex): score += 4*abs(seg[end][0]-target)
                if score<best:
                    best,route = score,prefix+seg[:end+1]
            for j in self.edges[i]:
                if j not in visited and (mode!='cross' or j in self.ring or j==target):
                    gap = abs(seg[-1][0]-self.paths[j][0])
                    heapq.heappush(queue,(cost+length+gap,next(counter),j,0,prefix+seg))
        return route

    def plan(self, car, mode, target):
        if mode == 'search':
            # 前两段搜索使用已经走通的道路，信号坐标和验证码仍来自本局观测。
            original=self.targets
            try:
                self.targets={target}
                self.seen.discard(target)
                return self._plan(car,mode,None)
            finally:
                self.targets=original
        if mode in ('staging','approach'):
            # 156 的远端放有锥桶，只走到扫码点附近，不穿越远端。
            return [(q,i,k) for i in ('456','156') for k,q in enumerate(self.paths[i])
                    if q.imag>=target.imag]
        if mode=='deliver':
            end=min((p[-1] for i,p in self.paths.items() if not self.edges[i]),key=lambda q:abs(q-target))
            path=self._plan(car,mode,end)
            if not path or abs(end-target)>8: return []
            shift=target.real-end.real
            path=[(q+shift*max(0,1-abs(q-end)/12),i,k) for q,i,k in path]
            return path+[(target,path[-1][1],path[-1][2]+1)]
        path=self._plan(car,mode,target)
        if mode=='signal' and path and path[-1][1]=='153':
            end=path[-1][0]
            shift=max(-.60,min(.60,target.real-end.real))
            path=[(q+shift*max(0,1-abs(q-end)/15) if i=='153' else q,i,k) for q,i,k in path]
        return path

# 仅对这张 v1 地图中已发生压线的转弯和同型泊位入口使用。
# 参数依次为进弯方向、出弯方向、后轴参考半径、进弯偏置、出弯偏置、弯心限速。
TURNS = {
    '341': (-1j, -1, 13.25, 0, -.12, 3.30),
    '414': (1, -1j, 13.25, 0, -.12, 3.30),
    '405': (1, -1j, 10.55, 0, -.13, 3.25),
    '302': (-1, -1j, 9.85, 0, -.14, 3.15),
    '429': (-1, -1j, 9.45, -.59, .04, 2.45),
    '460': (-1j, 1, 9.45, -.59, .04, 2.45),
    '513': (-1, -1j, 9.45, -.59, .04, 2.45),
    '326': (-1, -1j, 9.45, -.75, -.07, 2.45),
}

def smooth(f):
    f=max(0,min(1,f))
    return f*f*(3-2*f)

class Bend:
    def __init__(self,g,road):
        self.road=road
        a,b,r,lead,out,self.cap=TURNS[road]
        self.a,self.b,self.r=a,b,r
        # 两条直道中心线的交点。302 之前的 56 有两条车道，沿实际来向衔接。
        enter=g.paths['56'][-1] if road=='302' else g.paths[road][0]
        leave=g.paths[road][-1]
        self.origin=enter+a*((leave-enter)/a).real
        def point(x,y):
            return self.origin+a*x+b*y
        # B 泊位的 326 接 79。提前在直道上平缓调整横向位置，留 5 米摆正车身。
        self.berth_b = road == '326'
        if self.berth_b:
            self.line=[point(-r+out-u/4,lead*smooth((30-u/4)/25)) for u in range(128,0,-1)]
        else:
            self.line=[point(-r+out-u/4,lead*smooth(1-u/48)) for u in range(60,0,-1)]
        for k in range(91):
            t=math.pi*k/180
            self.line.append(point(out+r*(math.sin(t)-1),lead+r*(1-math.cos(t))))
        self.line.extend(point(out*(1-smooth(k/32)),lead+r+k/4) for k in range(1,57))

    def control(self,car,cargo):
        rear=car.p-car.nose*(1.55 if cargo else 1.35)
        z=rear-self.origin
        u,w=(z/self.a).real,(z/self.b).real
        approach=30 if self.berth_b else 13
        if u< -self.r-approach or w>self.r+5 or u>4 or w< -4: return None
        ix=min(range(len(self.line)),key=lambda k:abs(self.line[k]-rear))
        look=3.35 if cargo else 3.05
        if self.berth_b and cargo and -14<u< -2:
            # 收短入弯预瞄，避免过早切到内侧。出弯恢复原来的预瞄。
            look=1.9
        aim=next((q for q in self.line[ix:] if abs(q-rear)>=look),self.line[-1])
        delta=(aim-rear)/car.nose
        if delta.real<=0: return None
        curvature=-2*delta.imag/max(1,abs(delta)**2)
        gain=(.105 if cargo else .164)
        steering=curvature/gain
        if cargo and self.r<10 and -10.5<u< -2.0:
            # 估算以当前航向继续最大曲率转弯时出弯的横向偏移。
            proj=u+9.77*(1-(car.nose/self.b).real)
            # B 泊位提前修正外摆，避免右前角扫到 79 号路外边线。
            bias,span=(.51,.62) if self.berth_b else (.25,.45)
            steering=min(steering,-smooth((proj+bias)/span))
        # 弯前按距离减速，出弯逐渐加速。
        remain=max(0,-self.r-u-1.6)
        limit=math.sqrt(self.cap**2+2.3*remain)+.40*max(0,w-self.r+1.1)
        return steering,limit

class Car:
    def __init__(self):
        self.path,self.goal,self.steer = [],None,0
        self.h = None
        self.ring_k=0
        self.bends=[]

    def update(self,s):
        z = s.pose
        self.p,self.v = complex(z.pos_x,z.pos_y),abs(s.speed_mps)
        self.nose=cmath.exp(-1j*math.radians(z.ori_z))
        vel = complex(z.vel_x,z.vel_y)
        if abs(vel)>.45: self.h = vel/abs(vel)
        if self.h is None: self.h = cmath.exp(-1j*math.radians(z.ori_z))

    def drive(self,g,mode,target,obs,other):
        if mode=='wait':
            self.goal = None
            if self.v>.12: return VehicleControl(gear=GearMode.DRIVE,brake=.26)
            return park()
        if self.goal!=(mode,target,g.block):
            self.goal = (mode,target,g.block.copy())
            self.path = g.plan(self,mode,target)
            self.bends=[Bend(g,i) for i in dict.fromkeys(z[1] for z in self.path) if i in TURNS]
            print(mode,target,'路线',list(dict.fromkeys(x[1] for x in self.path)),flush=True)
        if not self.path:
            if mode=='search' and g.seen:
                g.seen.clear()
                self.goal = None
            return park()
        k = min(range(min(24,len(self.path))),key=lambda k:abs(self.path[k][0]-self.p))
        del self.path[:k]
        last,i,_ = self.path[-1]
        if mode=='search' and abs(last-self.p)<4.8:
            g.seen.add(i)
            self.goal = None
        # 216 和 24 是本局触发过区域超速的路段。速度是练习参数，不是官方限速。
        upcoming={i for q,i,j in self.path if abs(q-self.p)<11}
        limited=bool(upcoming & {'216','24'}) or (-76<self.p.real<-21 and -38<self.p.imag<-30) or (-17<self.p.real<-7 and -99<self.p.imag<-43)
        lights = {o.road_id:o for o in obs.traffic_signals}
        aim = None
        prev = self.p
        left = 0
        for q,i,j in self.path:
            left += abs(q-prev)
            prev = q
            if aim is None and abs(q-self.p)>3.0+.38*self.v: aim=q
            if i in g.lights and j==g.stop.get(i):
                lamp = lights.get(i)
                if left>0 and (not lamp or lamp.color.lower()!='green'
                                  or lamp.seconds_until_change < 1.0+max(0,left-2.0)/max(1.8,min(self.v,2.3 if limited else 4.0))):
                    left -= 6.25
                    break
            if left>22: break
        for o in obs.visible_objects:
            if o.position and o.object_type.lower() in ('vehicle','parked_vehicle','obstacle','roadblock','pedestrian','two_wheeler'):
                pos = complex(o.position.x,o.position.y)
                margin = 7 if o.object_type.lower()=='roadblock' else 6
                delta = (pos-self.p)/self.h
                if delta.real>0 and abs(delta.imag)<2.5: left=min(left,delta.real-margin)
        delta = (other.p-self.p)/self.h
        if delta.real>0 and abs(delta.imag)<2.7: left=min(left,delta.real-6)
        vec = ((aim if aim is not None else last)-self.p)/self.h
        angle = cmath.phase(vec)
        cargo=obs.role=='Cargo'
        adjust=None
        for turn in self.bends:
            adjust=turn.control(self,cargo)
            if adjust is not None: break
        speed = min(4.96,max(1.2,5.1-5.2*abs(angle)),math.sqrt(max(0,3*(left-.3))))
        if adjust is not None:
            speed=min(4.96,adjust[1],math.sqrt(max(0,3*(left-.3))))
        if limited: speed=min(speed,2.28)
        if mode in ('staging','approach'): speed=min(speed,2.15)
        if adjust is None and abs(angle)>.21: speed=min(speed,3.1)
        if mode=='deliver':
            dist=abs(self.p-target)
            if dist<18:
                # 始终根据真实泊位距离控速，避免弯道余长或过冲影响刹车点。
                speed=min(speed,2.45,math.sqrt(max(0,1.5*(dist-1.18))))
        if abs(angle)>1.85: speed=0
        if speed<.1 and self.v<.1: return park()
        steer = -math.atan2(5.7*math.sin(angle),max(3,abs(vec)))/.59
        if adjust is not None: steer=adjust[0]
        self.steer = max(-1,self.steer-.23,min(1,self.steer+.23,steer))
        error = speed-self.v
        if mode=='deliver' and dist<18 and error<-.03:
            return VehicleControl(gear=GearMode.DRIVE,steering=self.steer,brake=min(.42,.065-.38*error))
        return VehicleControl(gear=GearMode.DRIVE,steering=self.steer,
            throttle=max(0,min(.36,.29*error+.04)) if speed and error>-.06 else 0,
            brake=min(.45,max(0,-.26*(error+.06),.16 if not speed else 0)))


def pt(o):
    return complex(o.position.x,o.position.y)

def back(car, pose, route, obs):
    gear = next((getattr(GearMode, n) for n in ("REVERSE","REVERSE_GEAR","BACKWARD","R")
                 if hasattr(GearMode,n)), None)
    if gear is None:
        raise SystemExit(f"没有识别到倒挡 {dir(GearMode)}")
    p = car.p
    k = min(range(len(route)), key=lambda i: abs(route[i]-p))
    if abs(route[k]-p) > 1.65:
        raise SystemExit(f"退车偏离路线，停车 {p}")
    for o in obs.visible_objects:
        if o.position and o.object_type.lower() in (
            "vehicle","parked_vehicle","truck","suv","two_wheeler","pedestrian","obstacle","cone","roadblock"):
            if abs(pt(o)-p)<12 and min(abs(q-pt(o)) for q in route[k:]) < 2.9:
                return park()
    d = abs(route[-1]-p)
    if d < 1.2 and car.v < .12:
        return None
    aim = next((q for q in route[k:] if abs(q-p)>4),route[-1])
    vel = complex(pose.vel_x, pose.vel_y)
    heading = vel if abs(vel)>.35 else -cmath.exp(-1j*math.radians(pose.ori_z))
    angle = cmath.phase((aim-p)/heading)
    if abs(angle)>1.45 and d>1.2:
        raise SystemExit(f"退车方向异常 {p} {pose.ori_z}")
    turn = math.atan2(5.4*math.sin(angle),max(3,abs(aim-p)))/.59
    speed = min(2.25 if p.imag > -218 else (1.7 if p.imag < -240 else 1.15), max(0,d-.8))
    err = speed-car.v
    return VehicleControl(gear=gear, steering=max(-1,min(1,turn)),
        throttle=max(0,min(.23,.30*err)),brake=max(0,min(.4,-.33*err)))

def ring_path(scene, center):
    # 入口 90 和出口 85 对应，沿 95、94 的中间车道，连接处用相切圆弧。
    roads={r['id']:r for r in scene['roads']}
    mid=[]
    for i in ('95','94'):
        lanes=roads[i]['laneData']
        if len(lanes)!=3:
            raise SystemExit('环岛车道数有变化，请核对场景')
        mid.append(sorted(lanes,key=lambda l:abs(xy(l['pathPoint'][0])-center))[1])
    R=sum(abs(xy(l['pathPoint'][0])-center) for l in mid)/2
    if not 17<R<18.2: raise SystemExit('环岛半径与 v1 不符')
    x=xy(roads['90']['laneData'][0]['pathPoint'][0]).real
    turn=10.5
    dx=center.real-x+turn
    dy=math.sqrt((R+turn)**2-dx**2)
    alpha=math.atan2(dy,-dx)
    def arc(c,r,a,b):
        n=math.ceil(abs(b-a)*r/.35)
        return [c+r*cmath.exp(1j*(a+(b-a)*k/n)) for k in range(n+1)]
    start=complex(x-turn,center.imag+dy)
    half=[complex(x,y) for y in (-101,-102,-103) if y>start.imag]
    half+=arc(start,turn,0,alpha-math.pi)
    half+=arc(center,R,alpha,math.pi)[1:]
    return half+[complex(z.real,2*center.imag-z.imag) for z in reversed(half[:-1])]+[complex(x,-158.3)]

def cross(car, route, obs):
    p=car.p
    j=car.ring_k
    j=min(range(j,min(j+24,len(route))),key=lambda k:abs(route[k]-p))
    car.ring_k=j
    # 在抵达另一入口之前留出制动余量，避免车身扫过 88 的停止线。
    if abs(route[j]-p)>2.45 or p.real < -103.25:
        raise SystemExit(f'环岛偏离中间轨迹，停止继续通行 {p}')
    aim=next((q for q in route[j:] if abs(q-p)>=4.2),route[-1])
    a=cmath.phase((aim-p)/car.nose)
    # 运输车实测单位转向曲率约 0.106 /m。考虑车身中心相对后轴的偏移。
    avel=cmath.phase((aim-p)/car.h)
    turn=-2*math.sin(.52*a+.48*avel)/(max(3.2,abs(aim-p))*.106)
    car.steer=max(-1,car.steer-.19,min(1,car.steer+.19,turn))
    speed=min(3.05 if -145<p.imag<-113 else 2.35,math.sqrt(max(0,2.1*(abs(route[-1]-p)-.3))))
    for o in obs.visible_objects:
        if o.position and o.object_type.lower() in ('vehicle','parked_vehicle','obstacle','roadblock','pedestrian','two_wheeler','cone'):
            q=(pt(o)-p)/car.nose
            if 0<q.real<8 and abs(q.imag)<2.6: return park()
    err=speed-car.v
    return VehicleControl(gear=GearMode.DRIVE,steering=car.steer,
        throttle=min(.32,max(0,.30*err+.02)) if err>=-.05 else 0,
        brake=min(.45,max(0,-.32*(err+.05))))

def run(api, task):
    ids={o.role:o.vehicle_id for o in task.vehicles}
    c,p=ids['Cargo'],ids['Patrol']
    if set(api.get_vehicle_ids())!={c,p}: raise SystemExit('在线车辆有变化')
    api.stop_vehicles([c,p])
    scene=dump(api.get_scene_static_data(),by_alias=True)
    g=Map(scene)
    objects={o.object_id:o for o in task.shared_task_objects}
    signals=sorted((o for o in objects.values() if o.object_type=='signal'),key=lambda o:o.display_name)
    ring,=[o for o in objects.values() if o.object_type=='intersection']
    cp,=[o for o in objects.values() if o.object_type=='checkpoint']
    if len(signals)!=3 or g.arms.get('90')!='85': raise SystemExit('路网或任务变化')
    loop=ring_path(scene,pt(ring))
    reverse=[q for i in ('153','259','458','256') for q in reversed(g.paths[i])]
    # 在 458 连接段提前转向，减小倒车时向路外偏摆。
    reverse=[q for q in reverse if q.imag>=-228.45]+[
        complex(-88.21,-228.45)+6.63*cmath.exp(-1j*math.pi*k/64) for k in range(33)
    ]+[q for q in reverse if q.real< -88.21]
    retreat=[q for i in ('156','456') for q in reversed(g.paths[i]) if -255.5<q.imag<-242.8]
    truck,scout=Car(),Car()
    seen={}
    last,log=-50,-50
    stage='signals'
    prev=None
    old_phase=None
    dwell=None
    scanned=False
    reversing=False
    def act(who,obj,action,payload=None):
        nonlocal last
        if now-last<.8: return False
        last=now
        try:
            r=api.interact(who,obj.object_id,action,payload)
        except ScenarioCommandError as e:
            if 'locked' in str(e).lower() or 'mission has ended' in str(e).lower(): raise
            print(action,e,flush=True)
            return False
        print(action,obj.object_id,r.granted,r.object_state,r.message,flush=True)
        return r.granted and r.object_state.lower() not in ('pending','waiting','in_progress','dwelling')
    while True:
        now=time.monotonic()
        s=api.get_task_state()
        phase=s.phase.lower()
        if phase in ('failed','completed','finished','terminated','timeout','timedout','timed_out'):
            api.ended=True
            print('裁判最终阶段',s.phase)
            return
        states={x.vehicle_id:x for x in api.get_vehicle_states()}
        truck.update(states[c]); scout.update(states[p])
        po=api.get_observation(p); co=api.get_observation(c)
        objects.update((o.object_id,o) for o in s.shared_task_objects)
        def find(kind):
            return next((o for o in objects.values() if o.object_type==kind and o.position is not None),None)
        b,dest=find('roadblock'),find('berth')
        visible={o.object_id:o for o in po.visible_objects}
        ob=visible.get(b.object_id) if b else None
        moving=pt(ob) if ob and ob.position is not None else None
        for o in s.shared_task_objects:
            if o.object_type=='closed_road' or (o.object_type=='roadblock' and o.state.lower()=='blocked'):
                g.block.update(map(str,getattr(o,'road_ids',[]) or []))
        n=s.verified_signal_count
        pc,cc=park(),park()
        if n<3:
            if stage!='signals': raise SystemExit('信号进度回退')
            for o in [*objects.values(),*co.visible_objects,*po.visible_objects]:
                if o.object_type=='signal' and o.position is not None: seen[o.object_id]=pt(o)
            z=signals[n]
            hit=visible.get(z.object_id)
            target=seen.get(z.object_id)
            if target is not None: mode='signal'
            elif n<2: mode,target='search',('150','223')[n]
            else: mode,target='signal',g.paths['153'][-5]
            if hit and hit.distance_m<=6.9 and getattr(hit,'hint',''):
                key=re.split(r'(?:key|验证码)\s*[:：=]\s*',hit.hint.strip(),flags=re.I)[-1].split()
                if key and act(p,hit,'submit_key',{'key':key[0]}): mode,target='wait',None
            pc=scout.drive(g,mode,target,po,truck)
            if n>0 and not s.roadblock_active:
                cc=truck.drive(g,'signal',g.paths['104'][-5],co,scout)
        elif stage=='signals':
            if b and scout.v<.12 and truck.v<.12 and phase=='scan':
                if abs(pt(b)+81.67+261.67j)>2 or abs(scout.p+82+178j)>10:
                    raise SystemExit('扫码点与已验证路网不符')
                stage='back'
        elif stage in ('back','staging','wait_gap','approach') and (not b or phase!='scan'):
            raise SystemExit('扫码阶段发生变化')
        elif stage=='back':
            cmd=back(scout,states[p].pose,reverse,po)
            if cmd is None:
                scout.h=None
                stage='staging'
            else: pc=cmd
        elif stage=='staging':
            if scout.p.imag<=-242.7:
                if scout.v<.12: stage='wait_gap'
            else:
                pc=scout.drive(g,'staging',complex(-85.08,-244.6),po,truck)
        elif stage=='wait_gap':
            # 实测动态路障绕黄标运动。只在北边一段刚向右通过时放行。
            if moving is not None and prev is not None and b:
                rel=moving-pt(b)
                if 2.6<rel.real<7.8 and rel.imag>8 and moving.real>prev.real+.025 and abs(moving-scout.p)>8:
                    print('发现路障离开窗口',moving,flush=True)
                    start=now
                    scout.goal=None
                    stage='approach'
        elif stage=='approach':
            if moving is None or abs(moving-scout.p)<6.2 or now-start>12:
                print('扫码窗口已关闭，先退回等待区')
                stage='retreat'
            elif abs(scout.p-pt(b))<=9.65:
                if scout.v<.12 and act(p,b,'scan'):
                    scanned=True
                    stage='retreat'
            else:
                pc=scout.drive(g,'approach',pt(b)+6.3j,po,truck)
        elif stage=='retreat':
            if scout.v<.12 or reversing:
                reversing=True
                cmd=back(scout,states[p].pose,retreat,po)
                if cmd is None:
                    scout.h=None
                    reversing=False
                    stage='confirm' if scanned else 'wait_gap'
                else: pc=cmd
        elif stage=='confirm':
            if scanned and phase not in ('signals','scan',''): stage='entry'
        elif phase in ('signals','scan') or not scanned: raise SystemExit('扫描尚未确认')
        elif stage=='entry':
            if {'90','95','94','85'}&g.block or abs(truck.p+85.1+100j)>7 or truck.p.imag< -103.5:
                raise SystemExit('入口区域或封闭道路与计划不符')
            if not s.intersection_owner:
                if truck.p.imag> -101.3:
                    u=truck.drive(g,'entry',None,co,scout)
                    cc=VehicleControl(gear=GearMode.DRIVE,steering=u.steering,
                        throttle=min(.1,u.throttle) if truck.v<.85 else 0,
                        brake=max(u.brake,.1 if truck.v>1 else 0))
                elif truck.v<.12 and act(c,ring,'request_entry'):
                    stage='cross'
                    truck.steer=0
        elif stage=='cross':
            if s.intersection_owner==c:
                if {'90','94','95','85'}&g.block: raise SystemExit('环岛路径封闭')
                if abs(truck.p-g.paths['85'][-1])<1.6:
                    if truck.v<.15 and act(c,ring,'release'): stage='check'
                else: cc=cross(truck,loop,co)
            elif now-last>3: raise SystemExit('未确认本车通行权')
        elif stage=='check' and not s.intersection_owner:
            if objects[cp.object_id].state.lower() in ('passed','completed','reached') or abs(truck.p-pt(cp))<2.1:
                stage='deliver'
            else: cc=truck.drive(g,'check',pt(cp),co,scout)
        elif stage=='deliver' and dest and s.unlocked_destination_count:
            distance=abs(truck.p-pt(dest))
            if distance<=1.52 or (distance<2.45 and truck.v<.09 and dwell is not None):
                if truck.v>.09:
                    # 入位末段持续用 D 挡制动。停稳后才允许换 P 挡。
                    cc=VehicleControl(gear=GearMode.DRIVE,brake=min(.5,.18+.18*truck.v))
                    dwell=None
                else:
                    if dwell is None: dwell=now
                    if now-dwell>=1.25 and act(c,dest,'deliver'):
                        print('交付成功，停止下发控制。',flush=True)
                        api.ended=True
                        return
            else:
                dwell=None
                cc=truck.drive(g,'deliver',pt(dest),co,scout)
        prev=moving
        if now-log>=2 or old_phase!=stage:
            print('V8',s.phase,n,stage,'巡检',round(scout.p.real,2),round(scout.p.imag,2),
                  '运输',round(truck.p.real,2),round(truck.p.imag,2),'路障',moving,flush=True)
            log,old_phase=now,stage
        if time.monotonic()-now>.75: api.stop_vehicles([p,c])
        else: api.set_vehicle_controls({p:pc,c:cc})
        time.sleep(max(0,now+.1-time.monotonic()))

def main():
    api=ScenarioTaskAPI(listen=True,timeout=5)
    api.ended=False
    api.start_listening()
    print('V8 练习版已监听 9100，请重新启动厂仓物流协同运输 v1 场景。',flush=True)
    with api:
        task=api.announced_task
        if not task or task.scenario_name.strip()!='厂仓物流协同运输' or task.scenario_id!='v1':
            raise SystemExit('请选择厂仓物流协同运输 v1')
        if len(task.vehicles)!=2 or {o.role for o in task.vehicles}!={'Cargo','Patrol'}:
            raise SystemExit('车辆角色不符')
        try:
            run(api,task)
        except ScenarioCommandError as exc:
            if 'locked' not in str(exc).lower() and 'mission has ended' not in str(exc).lower(): raise
            api.ended=True
            print('裁判已结束本局',exc)
        finally:
            if api.peer_address:
                if not api.ended:
                    try: api.stop_vehicles([o.vehicle_id for o in task.vehicles])
                    except ScenarioCommandError as err: print('停止控制',err)
                try:
                    for e in api.get_events(0):
                        print('事件',e.sequence,getattr(e,'elapsed_seconds',''),e.event_type,e.message,flush=True)
                except Exception as err: print('读取事件失败',err)

if __name__=='__main__':
    here=Path(__file__).resolve()
    if (here.parent/'factory_monitor.py').is_file() and not hasattr(ScenarioTaskAPI.get_vehicle_states,'__wrapped__'):
        import factory_monitor as fm
        rec=fm.Recorder(here.name)
        try: fm.monitor(here,rec)
        finally: rec.finish()
    else:
        try: main()
        except KeyboardInterrupt: print('已停止')
