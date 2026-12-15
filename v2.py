# -*- coding: utf-8 -*-
"""厂仓物流协同运输 v2，四车练习版 R7。单独运行，等监听提示再启动 v2。
本文件仅用于 MetaCar 仿真。结束时在脚本旁保存 scene2_r7_run_*.zip。
"""
from pathlib import Path
import cmath, math, time, json, zipfile, csv, io, re
from datetime import datetime
from pydantic_core import to_jsonable_python as dump
from metacar_multiagent import ScenarioTaskAPI, ScenarioCommandError, VehicleControl, GearMode

def xy(q):
    return complex(q['x'],q['y'])

def pt(o):
    return complex(o.position.x,o.position.y)

def park():
    return VehicleControl(gear=GearMode.PARKING,brake=1.)

def clip(x,a,b):
    return max(a,min(x,b))

def smooth(f):
    f=clip(f,0,1)
    return f*f*(3-2*f)

def dense(points):
    out=[points[0]]
    for a,b in zip(points,points[1:]):
        n=math.ceil(abs(b-a)/.4)
        out.extend(a+(b-a)*k/n for k in range(1,n+1))
    return out

# 从两辆信号车各自的出生车道进入两侧的搜索区。
A='172 390 175 108 333 107 22 120 351 115 24 12 13 128 364 125 150'
B='36 64 311 63 214 468 32 485 221 68 314 67 40 58 304 55 42'
B_EXIT='223 56 302 55 42'
C='40 58 305 57 222 492 50 51 16 290 508 287 226 256 458 259 153'
C_APPROACH,C_TURN=C.split(' 256 ')
C_TURN='226 256 '+C_TURN
B_Y=-126.45
B_STAGE=complex(-245.08,-141.8)
B_ENTRY=B_STAGE+2j
def b_ready(car,target):
    # 两个换挡点都在向南的直道上。纵向超停仍能沿原车道倒回。
    offset=car.p-target
    if offset.imag>1.0 or car.v>=.09:
        return False
    if (offset.imag < -3.0 or abs(offset.real)>.55
            or abs(cmath.phase(car.nose/(-1j)))>math.radians(14)):
        raise SystemExit(f'{car.mode} 停车位置或朝向异常，禁止倒车 {car.p}')
    return True

def b_reverse(x):
    # 由 55 倒入 302，沿 56 和 223 到护栏西侧。全程位于信号同侧。
    center=complex(-236.74,B_Y-8)
    return dense([B_ENTRY-4j]+[center+8*cmath.exp(1j*math.pi*(1-k/120))
                for k in range(61)]+[complex(x+.8,B_Y)])

C_STOP=-105-235.08j

def c_offset(y):
    # 153 号车道上缓慢靠近信号，退车时复用同一段横向过渡。
    return .74*smooth((y+218)/14)

def c_goal(z):
    if not (-209<=z.imag<=-192 and abs(z.real+85)<.65):
        raise SystemExit(f'C 点超出已核对的安全段，停止接近 {z}')
    goal=complex(-81.58-c_offset(z.imag),z.imag+.10)
    if abs(z-goal)>2.94:
        raise SystemExit(f'C 点超出当前车道可读取范围 {z}')
    return goal

class BikeGate:
    # 从 226 路观察 153 出口。仅识别当前弯道的两轮车，不能把别处的同一辆车算作通过。
    def __init__(self):
        self.tracks={}
        self.clear_since=None
    def update(self,obs,now):
        for o in obs.visible_objects:
            if moving_kind(o)!='bike' or not o.position:continue
            p,v=pt(o),motion(o)
            if -139<p.real<-66 and -259<p.imag<-188:
                away=((p.real<-108 and v.real<-.25) or (p.imag<-245 and v.imag<-.25)
                      or (p.real>-73 and v.real>.25))
                self.tracks[o.object_id]=(now,away,p)
        hazard=any(not gone and now-t<12 for t,gone,p in self.tracks.values())
        if hazard:self.clear_since=None
        elif self.clear_since is None:self.clear_since=now
    def ready(self,now,elapsed):
        if self.clear_since is None or now-self.clear_since<1.5:return False
        if any(gone and now-t<50 for t,gone,p in self.tracks.values()):return True
        # 若因晚到错过观测窗口，保留额外的连续净空观察期。
        return elapsed>=267 and now-self.clear_since>=6

NORTH='30 266 471 261 32 274 483 269'
EAST='20 341 211 238 430 241 213 262 465 261 32 274 483 269'
QUEUE='34 48 49 282 496 279 100 101 88'
CIRCLE='88 94 92 87'
SOUTH='87 98 99 360 6 7 26 198 417 193 14 377 231 144 379 149 233 294'
TO_A='513 293 140'
TO_B='514 297 235 80 326 79 142'

class World:
    def __init__(self,s):
        self.roads={str(r['id']):r for r in s['roads']}
        self.lights={str(t['road_id']) for t in s['traffic_signal_approaches']}
        self.closed=set()
        # 检查窄口锥桶是否仍在采集时的位置。
        cones=[xy(o['position']) for o in s['static_objects'] if o.get('category')=='cone']
        for expected in (-11.67-147.83j,-165.08-147.83j,-84.92-183.33j):
            if not any(abs(q-expected)<.75 for q in cones):
                raise SystemExit('窄口锥桶位置变化，请核对本局路网')
        if not any(str(a['inbound_road_id'])=='88' and str(a['exit_road_id'])=='87'
                   for a in s['junction_arms']):
            raise SystemExit('环岛入口或出口有变化')
        for seq in [A,B,B_EXIT,C,'456 156',NORTH+' '+QUEUE,EAST+' '+QUEUE,CIRCLE,
                    SOUTH+' '+TO_A,SOUTH+' '+TO_B]:
            ids=seq.split()
            for i,j in zip(ids,ids[1:]):
                if j not in map(str,self.roads[i]['successor']):
                    raise SystemExit(f'路网不符 {i} -> {j}')
        self.paths={}
        for i,r in self.roads.items():
            # 两车都从 88 进入。左转进环前保持在内侧车道，出环后预先向右并线。
            lane=-1 if i in '13 128 125 150 57 222 49 282 279 100'.split() else 0
            self.paths[i]=dense([xy(q) for q in r['laneData'][lane]['pathPoint']])
        for i in ['333','311','314','508','458','465','326','513']:
            a,b=self.paths[i][0],self.paths[i][-1]
            if not 7<abs(a-b)<8: raise SystemExit('急弯几何与场景 2 采集包不符')

    def route(self,seq,car,end=None):
        road=seq.split()
        if self.closed.intersection(road):
            raise SystemExit(f'规划道路已封闭 {self.closed.intersection(road)}')
        samples=[]
        for i in road:
            path=self.paths[i]
            if i in ('223','56') and seq==B_EXIT:
                path=[complex(q.real,B_Y) for q in path]
            if i=='57' and seq==C_APPROACH:
                path=[complex(q.real,-132.55) for q in path]
            if i=='222' and seq==C_APPROACH:
                # 东行在双黄线南侧留出车宽，提前并入护栏以南的车道。
                path=[q-1.47j-2.03j*smooth((q.real+224)/23) for q in path]
            # 后车在 100 号路右侧等候，避开两轮车行驶的 101 号单车道。
            if seq==QUEUE and not car.first and i in ('279','100','101'):
                path=[q-3.47j*smooth((q.real+157)/13)*(1-smooth((q.real+140)/19)) for q in path]
            if i=='99':
                # 98 尚为单车道，等道路变宽后再进入转弯过渡段。
                path=[q+3.5j*(1-smooth((q.real+33.73)/8.73)) for q in path]
            if i in ('6','7','50','51'):
                x=-15.25 if i in ('6','7') else -168.58
                path=[complex(x+3.5*smooth((-q.imag-147.5)/11.6),q.imag) for q in path]
            if i=='153':
                path=[q-c_offset(q.imag) for q in path]
            if i=='150':
                path=[q-.60j*smooth((q.real-5)/19) for q in path]
            samples.extend((q,i) for q in path)
        k=min(range(len(samples)),key=lambda k:abs(samples[k][0]-car.p))
        samples=samples[k:]
        if end is not None:
            j=min(range(len(samples)),key=lambda j:abs(samples[j][0]-end))
            samples=samples[:j+1]
        if not samples or abs(samples[0][0]-car.p)>5:
            raise SystemExit(f'无法接入道路 {road[0]}，位置 {car.p}')
        return samples

TURNS={
    '302':(-1,-1j,8.,0,-.48,2.25),
    '305':(-1j,1,8.5,0,0,2.4),
    '360':(1,-1j,13.35,0,.05,2.32),
    '341':(-1j,-1,13.25,0,-.12,3.3),
    '377':(-1j,-1,13.25,0,-.12,3.3),
    '390':(-1j,-1,13.25,0,-.08,3.4),
    '485':(-1j,-1,13.25,0,-.08,3.4),
    '468':(1,-1j,13.25,0,-.08,3.4),
    '333':(-1,-1j,6.85,-.32,0,2.55),
    '314':(-1,-1j,6.85,-.32,-.19,2.28),
    '311':(-1j,1,6.85,-.32,0,2.55),
    '508':(-1j,1,6.85,-.32,0,2.55),
    '458':(1,1j,6.85,-.32,0,2.55),
    '465':(-1,-1j,9.45,-.59,-.05,2.35),
    '513':(-1,-1j,9.45,-.31,-.48,2.32),
    '326':(-1,-1j,9.45,-.63,-.34,2.22),
}
class Bend:
    def __init__(self,g,road):
        self.road=road
        a,b,r,lead,out,self.cap=TURNS[road]
        self.a,self.b,self.r=a,b,r
        # 两条直道中心线的交点。
        enter=g.paths[road][0]
        leave=g.paths[road][-1]
        self.origin=enter+a*((leave-enter)/a).real
        if road=='360':
            # 以 98 单车道为入弯基准，向 6 号路锥桶西侧对正。
            self.origin=complex(leave.real,-131.46)
        if road=='302':self.origin=complex(leave.real,B_Y)
        if road=='305':self.origin=complex(enter.real,-132.55)
        def point(x,y):
            return self.origin+a*x+b*y
        # 运输车小半径弯道。提前在直道上平缓调整横向位置，留 5 米摆正车身。
        self.tight = road in ('326','513','465')
        if self.tight:
            self.line=[point(-r+out-u/4,lead*smooth((30-u/4)/25)) for u in range(128,0,-1)]
        else:
            self.line=[point(-r+out-u/4,lead*smooth(1-u/48)) for u in range(60,0,-1)]
        for k in range(91):
            t=math.pi*k/180
            self.line.append(point(out+r*(math.sin(t)-1),lead+r*(1-math.cos(t))))
        if road=='360':
            # 后轴过弯后平顺收回单车道，车尾经过锥桶前只做小幅横移。
            for k in range(1,75):
                y=lead+r+k/4
                self.line.append(point(out+(3.5-out)*smooth((y-13.7)/12),y))
            return
        self.line.extend(point(out*(1-smooth(k/32)),lead+r+k/4) for k in range(1,57))

    def control(self,car,cargo):
        rear=car.p-car.nose*(1.55 if cargo else 1.35)
        z=rear-self.origin
        u,w=(z/self.a).real,(z/self.b).real
        approach=30 if self.tight else 13
        if u< -self.r-approach or w>self.r+(12 if self.road=="360" else 5) or u>4 or w< -4: return None
        ix=min(range(len(self.line)),key=lambda k:abs(self.line[k]-rear))
        look=3.35 if cargo else 3.05
        if self.tight and cargo and -14<u< -2:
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
            # 提前修正外摆，给运输车右前角留出余量。
            bias,span=(.51,.62) if self.tight else (.25,.45)
            steering=min(steering,-smooth((proj+bias)/span))
        # 弯前按距离减速，出弯逐渐加速。
        remain=max(0,-self.r-u-1.6)
        limit=math.sqrt(self.cap**2+2.3*remain)+.40*max(0,w-self.r+1.1)
        return steering,limit

def moving_kind(o):
    typ=str(o.object_type).lower()
    oid=str(o.object_id).lower()
    if typ in ('pedestrian','person','walker') or 'fac_ped' in oid:return 'pedestrian'
    if typ in ('two_wheeler','bicycle','bike','motorcycle') or 'bike' in oid:return 'bike'
    if typ in ('vehicle','car','truck','sedan','suv','parked_vehicle','obstacle','roadblock'):return typ
    return ''

def motion(o):
    v=getattr(o,'velocity',None)
    return complex(v.x,v.y) if v is not None else 0j

# 在弯道前识别横穿道路的行人或两轮车，包括从车头两侧靠近的目标。
def crossing_risk(car, o):
    kind=moving_kind(o)
    if not o.position or kind not in ('pedestrian','bike'):return False
    z=(pt(o)-car.p)/car.nose
    v=motion(o)/car.nose
    if not -1<z.real<24:return False
    horizon=min(4.5,(z.real+3)/max(2.,car.v)+1.)
    if abs(z.imag)<3.1:return True
    if abs(v.imag)>.12 and z.imag*v.imag<0:
        t=(abs(z.imag)-2.4)/abs(v.imag)
        return t<horizon and -2<z.real+v.real*t<24
    return abs(z.imag)<5.5 and abs(v.imag)<.12 and kind=='pedestrian'

class Car:
    def __init__(self,info,initial):
        self.id=info.vehicle_id
        self.cargo=info.role=='Cargo'
        self.label=getattr(info,'display_name','') or info.role
        self.steer=0.
        self.walk_clear=False
        self.ring_k=0
        self.mode=''
        self.h=None
        self.update(initial)
        self.dwell=None
        self.dest=None
        self.seq=''
        self.lane=''
        self.reason=''

    def update(self,state):
        z=state.pose
        self.p=complex(z.pos_x,z.pos_y)
        self.nose=cmath.exp(-1j*math.radians(z.ori_z))
        self.v=abs(state.speed_mps)
        vel=complex(z.vel_x,z.vel_y)
        self.h=vel/abs(vel) if abs(vel)>.45 else self.nose

    def start(self,g,name,seq='',end=None):
        self.mode=name
        self.seq=seq
        self.reason=''
        self.lane=''
        print(self.label,name,seq,flush=True)
        if not seq:return
        self.path=g.route(seq,self,end)
        self.bends=[Bend(g,i) for i in seq.split() if i in TURNS]
        self.lamps=[]
        self.k=0
        self.dist=[0.]
        for (a,_),(b,_) in zip(self.path,self.path[1:]):
            self.dist.append(self.dist[-1]+abs(a-b))
        for i in seq.split():
            if i not in g.lights:continue
            line=list(map(xy,g.roads[i]['stopLine']))
            if len(line)<2:raise SystemExit(f'灯控入口 {i} 缺少停止线')
            mid=sum(line)/len(line)
            near=[k for k,(q,j) in enumerate(self.path) if j==i]
            if near:
                stop=min(near,key=lambda k:abs(self.path[k][0]-mid))
                self.lamps.append((self.dist[stop],i))

    def command(self,steer,speed):
        self.steer=clip(steer,max(-1,self.steer-.23),min(1,self.steer+.23))
        if speed<.04 and self.v<.09:
            self.steer=0.
            return park()
        error=speed-self.v
        if self.cargo:
            gas=min(.36,max(0,.29*error+.04))
            brake=min(.45,max(0,-.29*(error+.045)))
        else:
            gas=min(.18,max(0,.20*error+.025))
            brake=min(.32,max(0,-.22*(error+.04)))
        if speed<.04:brake=max(brake,.19)
        return VehicleControl(gear=GearMode.DRIVE,steering=self.steer,
             throttle=0 if brake>0 else gas,brake=brake)

    def drive(self,g,obs,fleet,cap=4.94):
        self.reason=''
        k=min(range(self.k,min(len(self.path),self.k+30)),key=lambda t:abs(self.path[t][0]-self.p))
        self.k=k
        p,i=self.path[k]
        self.lane=i
        if abs(p-self.p)>4.5:raise SystemExit(f'{self.label} 偏离路线 {i} {self.p}')
        j=min(len(self.path),k+65)
        if g.closed.intersection(r for _,r in self.path[k:j]):
            raise SystemExit(f'前方封路，停车 {self.label} {i}')
        ahead=self.path[k:j]
        d=self.dist[-1]-self.dist[k]
        goal=self.path[-1][0]
        if d<2.0:d=max(0,((goal-self.p)/self.nose).real)
        left=max(0,d-.22)
        if self.mode in ('B_stage','B_exit'):
            # 预留制动时间，避免最后十几米重新加速。
            if d<18:cap=min(cap,3.05)
            if d<8:cap=min(cap,1.85)
            if d<3:cap=min(cap,1.0)
            if d<.3:
                self.reason='B 点换挡前停车'
                return self.command(0,0)
        if self.mode=='deliver' and d<18:
            cap=min(cap,2.45)
            left=max(0,d-1.22)
        if self.mode in ('queue','entry') and d<8:cap=min(cap,1.25)
        if self.mode in ('A','B','C') and d<12:cap=min(cap,2.0)
        if self.mode in ('A','B','C') and d<2 and self.v<.1:self.reason='原地等待当前信号验证码或任务进度'
        aim=next((q for q,_ in ahead if abs(q-self.p)>3.25+.32*self.v),goal)
        delta=(aim-self.p)/self.h
        ang=cmath.phase(delta)
        steer=-math.atan2(5.7*math.sin(ang),max(3,abs(delta)))/.59
        limit=min(cap,max(1.75,5.15-5.2*abs(ang)))
        for b in self.bends:
            adjustment=b.control(self,self.cargo)
            if adjustment is not None:
                steer,limit=adjustment
                limit=min(limit,cap)
                break
        if any(r in ('24','34','40','216','219') for q,r in ahead if abs(q-self.p)<10):
            limit=min(limit,2.28)
        if i in ('13','128','364','282','496','492','360','6','7','50','51','98','99','58','305'):
            limit=min(limit,2.8)
        if self.mode=='C_wait' and d<8:limit=min(limit,1.6)
        if self.mode=='C_wait' and i=='222':limit=min(limit,4.35)
        # 40 号路入口限速。485、274 路口提前降速并把停车位置让出人行横道。
        if self.mode=='south':
            # 在进入 14 号限速段前减速，直到车尾驶离。目标速度单位 m/s。
            if i in ('417','193','14','377') and self.p.imag>-321.5:
                # 距区域入口留 5 米缓冲，按 1.15 m/s² 逐步降速。
                margin=max(0.,self.p.imag+243.3)
                limit=min(limit,math.sqrt(2.28**2+2.30*margin))
            if i in ('360','6','7'):
                limit=min(limit,2.25)
        if i=='67':limit=min(limit,2.28)
        if i in ('32','485','274') and -30<self.p.imag<4:limit=min(limit,3.05)
        lamps={str(l.road_id):l for l in obs.traffic_signals}
        for dist,r in self.lamps:
            remain=dist-self.dist[k]
            if not 0<remain<24:continue
            lamp=lamps.get(r)
            needed=1.3+max(0,remain-2)/max(1.8,min(self.v,limit))
            crossing=r in ('485','274')
            if crossing and remain>=8.5:
                needed=max(needed,3.5+remain/3.05)
            if not lamp or lamp.color.lower()!='green' or lamp.seconds_until_change<needed:
                left=min(left,max(0,remain-(11.5 if crossing else 5.9)))
                self.reason='灯控 '+r
            break
        # 274 前的行人会沿 y=-25 和 -26.67 两条线来回走。
        # 在上游停车，观察到向东远离且回程时间足够时再启动。
        walk=self.cargo and i in ('32','274','483') and -33<self.p.imag<5
        if walk and not self.walk_clear:
            lamp=lamps.get('274')
            people=[o for o in obs.visible_objects if o.position and moving_kind(o)=='pedestrian'
                    and -29<pt(o).imag<-22 and abs(pt(o).real+165)<12]
            gap=self.p.imag+15.5
            room=all(q.p.imag<-35 or q.p.imag>self.p.imag or abs(q.p.real+165)>6
                     for q in fleet if q!=self)
            def opening(o):
                p,v=pt(o),motion(o)
                # 行人到东端折返再回到车道边缘前，车尾必须已通过。
                return -162.6<p.real<-159.9 and v.real>.85 and p.imag>-25.55
            if (gap<1.3 and room and lamp and lamp.color.lower()=='green'
                    and lamp.seconds_until_change>8 and all(map(opening,people))):
                self.walk_clear=True
            else:
                left=min(left,max(0,gap))
                self.reason='274 横道前等待行人和绿灯'
        others=[o.p for o in fleet if o!=self]
        for o in obs.visible_objects:
            if not o.position or not moving_kind(o) or o.object_id==self.id:continue
            if walk and self.walk_clear and moving_kind(o)=='pedestrian':
                # 对已在车道之外的行人按预计交会时间复核，仍保留近距离制动。
                rel=(pt(o)-self.p)/self.nose
                v=motion(o)/self.nose
                if abs(rel.imag)>2.6 and (v.imag*rel.imag>=0 or
                        (abs(rel.imag)-2.1)/max(.1,abs(v.imag))>(rel.real+3.5)/max(.6,self.v)+.6):
                    continue
            others.append(pt(o))
            if crossing_risk(self,o):
                z=(pt(o)-self.p)/self.nose
                left=min(left,max(0,z.real-8.5))
                self.reason='避让 '+str(o.object_id)
        for q in others:
            z=(q-self.p)/self.nose
            if 0<z.real<22 and abs(z.imag)<2.55 and abs(q-self.p)>.3 and z.real-7.7<left:
                left=min(left,max(0,z.real-7.7))
                self.reason='前车或动态障碍'
        if self.mode in ('scan_in','scan_wait'):limit=min(limit,2.15)
        if self.mode=='scan_in':left=min(left,max(0,d-2.1))
        speed=min(limit,math.sqrt((1.55 if self.mode=='deliver' else 2.35)*left),left*1.45)
        if abs(ang)>1.85 and d>1:raise SystemExit(f'{self.label} 目标方向异常 {i}')
        return self.command(steer,speed)

def reverse(car,path,obs):
    gear=next((getattr(GearMode,n) for n in ('REVERSE','REVERSE_GEAR','BACKWARD','R') if hasattr(GearMode,n)),None)
    if gear is None:raise SystemExit('SDK 未提供倒挡')
    k=min(range(len(path)),key=lambda t:abs(path[t]-car.p))
    if car.mode in ('B_in','B_reset'):
        car.lane=('223' if car.p.real>-228.33 else '56' if car.p.real>-239.83 else '302') if car.mode=='B_in' else '304'
        if car.p.real>-237:
            extent=2.35*abs(car.nose.imag)+.91*abs(car.nose.real)
            if car.p.imag-extent<-129.12:
                raise SystemExit('B 点倒入时车身过于靠近双黄线，已停车')
    if abs(path[k]-car.p)>1.9:raise SystemExit('巡检车退车偏离参考线')
    for o in obs.visible_objects:
        if o.position and o.object_type.lower() in ('vehicle','roadblock','pedestrian','parked_vehicle','obstacle','two_wheeler'):
            if abs(pt(o)-car.p)<10 and min(abs(pt(o)-q) for q in path[k:])<2.8:
                car.reason='倒车避让 '+str(o.object_id)
                return park()
    car.reason=''
    d=abs(path[-1]-car.p)
    if d<1.2 and car.v<.12:return None
    aim=next((q for q in path[k:] if abs(q-car.p)>4.0),path[-1])
    ang=cmath.phase((aim-car.p)/(-car.nose))
    if abs(ang)>1.5 and d>1.2:raise SystemExit('退车方向异常')
    # 倒车时航向相对路径的反馈符号与前进相反。
    turn=2*math.sin(ang)/(.159*max(3.7,abs(aim-car.p)))
    cap=2.15 if car.p.imag>-217 else 1.55
    if car.mode=='B_reset' or (car.mode=='B_in' and -232<car.p.real<-211):cap=2.56
    err=min(cap,max(0,d-.8))-car.v
    return VehicleControl(gear=gear,steering=clip(turn,-1,1),
                  throttle=clip(.23*err,0,.18),brake=clip(-.29*err,0,.32))

def ring_path(g,center):
    # 88 向东，沿 94、92 的中间车道通过，87 驶出。
    R=sum(abs(xy(g.roads[i]['laneData'][1]['pathPoint'][0])-center) for i in ('94','92'))/2
    if not 17<R<18.2:raise SystemExit('环岛半径不符')
    turn=10.5
    y=g.paths['88'][0].imag
    dy=center.imag-y+turn
    dx=math.sqrt((turn+R)**2-dy**2)
    alpha=math.atan2(dy,dx)
    def arc(c,r,a,b):
        n=math.ceil(r*abs(b-a)/.35)
        return [c+r*cmath.exp(1j*(a+(b-a)*k/n)) for k in range(n+1)]
    start=complex(center.real-dx,y-turn)
    half=[complex(-112,y)]+arc(start,turn,math.pi/2,alpha)
    half+=arc(center,R,alpha-math.pi,-math.pi/2)[1:]
    return half+[complex(2*center.real-z.real,z.imag) for z in reversed(half[:-1])]

def cross(car, route, obs):
    p=car.p
    j=car.ring_k
    j=min(range(j,min(j+24,len(route))),key=lambda k:abs(route[k]-p))
    car.ring_k=j
    # 在抵达另一入口之前留出制动余量，避免车身扫过 84 的停止线。
    if abs(route[j]-p)>2.45 or p.imag < -149.3:
        raise SystemExit(f'环岛偏离中间轨迹，停止继续通行 {p}')
    aim=next((q for q in route[j:] if abs(q-p)>=4.2),route[-1])
    a=cmath.phase((aim-p)/car.nose)
    # 运输车实测单位转向曲率约 0.106 /m。考虑车身中心相对后轴的偏移。
    avel=cmath.phase((aim-p)/car.h)
    turn=-2*math.sin(.52*a+.48*avel)/(max(3.2,abs(aim-p))*.106)
    car.steer=max(-1,car.steer-.19,min(1,car.steer+.19,turn))
    speed=min(3.05 if -99<p.real<-67 else 2.35,math.sqrt(max(0,1.85*(abs(route[-1]-p)-1.05))))
    for o in obs.visible_objects:
        if o.position and (moving_kind(o) or o.object_type.lower()=='cone'):
            q=(pt(o)-p)/car.nose
            if 0<q.real<8 and abs(q.imag)<2.6: return park()
    err=speed-car.v
    return VehicleControl(gear=GearMode.DRIVE,steering=car.steer,
        throttle=min(.32,max(0,.30*err+.02)) if err>=-.05 else 0,
        brake=min(.45,max(0,-.32*(err+.05))))

class Record:
    def __init__(self):
        self.rows=io.StringIO()
        self.csv=csv.writer(self.rows)
        self.csv.writerow('时间,车辆,车辆ID,阶段,任务,信号数,X,Y,航向,速度kmh,车道段,挡位,油门,刹车,转向,等待原因,环岛占用者'.split(','))
        self.changes=[]
        self.events=[]
        self.last=None
        self.logtime=-10
        self.start=time.monotonic()
        self.data={}
        self.signal_log={}
    def note(self,*args):
        self.changes.append([round(time.monotonic()-self.start,3),*args])
        print(*args,flush=True)
    def sample(self,fleet,st,commands,obs):
        t=round(time.monotonic()-self.start,3)
        for a in fleet:
            c=commands[a.id]
            self.csv.writerow([t,a.label,a.id,st.phase,a.mode,st.verified_signal_count,
                round(a.p.real,4),round(a.p.imag,4),round(-math.degrees(cmath.phase(a.nose)),3),
                round(a.v*3.6,3),a.lane,c.gear.name,round(c.throttle,4),round(c.brake,4),
                round(c.steering,4),a.reason,st.intersection_owner])
        summary=[st.phase,st.verified_signal_count,st.intersection_owner,[(o.object_type,o.object_id,
                 o.state,str(pt(o)) if o.position else '') for o in st.shared_task_objects]]
        if self.last!=summary:
            self.last=summary
            self.changes.append([t,'任务',summary])
        for a in fleet:
            for light in obs[a.id].traffic_signals:
                key=(a.id,str(light.road_id))
                if self.signal_log.get(key)!=light.color:
                    self.changes.append([t,a.label,"灯色",str(light.road_id),light.color,light.seconds_until_change])
                    self.signal_log[key]=light.color
            for o in obs[a.id].visible_objects:
                if o.position and (moving_kind(o) or o.object_type in ('signal','berth')):
                    self.changes.append([t,a.label,o.object_type,o.object_id,round(pt(o).real,3),round(pt(o).imag,3),getattr(o,"state",""),round(motion(o).real,3),round(motion(o).imag,3)])
        if t-self.logtime>3:
            self.logtime=t
            print(f'{t:.1f}s {st.phase} 信号 {st.verified_signal_count}/3',
                  ' | '.join(f'{a.label} {a.mode} {a.p.real:.1f},{a.p.imag:.1f} {a.reason}' for a in fleet),flush=True)
    def save(self):
        path=Path(__file__).resolve().with_name('scene2_r7_run_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.zip')
        with zipfile.ZipFile(path,'x',compression=zipfile.ZIP_DEFLATED) as z:
            z.writestr('车辆数据.csv',self.rows.getvalue().encode('utf-8-sig'))
            for name,data in [('任务与观测',self.changes),('裁判事件',self.events),('场景',self.data)]:
                z.writestr(name+'.json',json.dumps(data,ensure_ascii=False,default=str).encode())
        print('本局记录',path,flush=True)

def run(api,task,rec):
    ids=[o.vehicle_id for o in task.vehicles]
    if len(set(ids))!=4 or sorted(o.role for o in task.vehicles)!=['Cargo','Cargo','Patrol','Patrol']:
        raise SystemExit('需要两辆 Cargo 和两辆 Patrol')
    for _ in range(20):
        if set(api.get_vehicle_ids())==set(ids):break
        time.sleep(.2)
    else:raise SystemExit('在线车辆未齐，请重启练习场景')
    api.stop_vehicles(ids)
    scene=dump(api.get_scene_static_data(),by_alias=True)
    rec.data=scene
    g=World(scene)
    initial={v.vehicle_id:v for v in api.get_vehicle_states()}
    fleet=[Car(o,initial[o.vehicle_id]) for o in task.vehicles]
    lead,follow=sorted([a for a in fleet if a.cargo],key=lambda a:a.p.real)
    west,east=sorted([a for a in fleet if not a.cargo],key=lambda a:a.p.real)
    trucks=[lead,follow]
    for a,x in zip([west,lead,follow,east],[-245,-165,-11.67,68.33]):
        if abs(a.p-complex(x,100))>4 or abs(a.nose+1j)>.25:
            raise SystemExit('起点不同，请重新开始练习场景')
    objects={o.object_id:o for o in task.shared_task_objects}
    def group(kind):
        return sorted([o for o in objects.values() if o.object_type==kind],key=lambda o:o.display_name)
    signals=group('signal')
    ring,=group('intersection')
    cp,=group('checkpoint')
    if len(signals)!=3 or abs(pt(cp)+83.33+333.33j)>2:raise SystemExit('任务点与 v2 快照不符')
    loop=ring_path(g,pt(ring))
    backpath=dense([complex(-81.58-c_offset(y),y) for y in range(-190,-228,-1)]
                   +[-88.21-228.45j+6.63*cmath.exp(-1j*math.pi*k/64) for k in range(33)]
                   +[-97.4-235.08j])
    backshort=dense([complex(-85.08,-256),complex(-85.08,-244.5)])
    # 扫码前停在上一个灯控口以前。禁止在两轮车行驶的 101、88 号路上长期排队。
    staging=complex(-165.08,-101.0)
    second=complex(-165.08,-85.2)
    pocket=complex(-142,-134.55)
    entry=complex(-111.35,-131.21)
    stopx=sum(xy(p).real for p in g.roads['88']['stopLine'])/2
    if not -107<stopx<-106:raise SystemExit('环岛停止线变化，请核对采集包')
    for a in trucks:
        a.front=next(o.length_m for o in task.vehicles if o.vehicle_id==a.id)/2
        a.first=a==lead
        a.held=None
        a.approved=False
        a.confirmed=False
    targets=[33.33-131.67j,-205-126.67j,-85-200j] # 只用于定位搜索路段，仍须实车观测。
    east.start(g,'A',A,complex(targets[0].real+.3,-131.68))
    west.start(g,'B_stage',B,B_ENTRY)
    b_path=b_reverse(targets[1].real)
    reset_path=dense([B_STAGE-4j,complex(-245.08,-118.2)])
    for a in trucks:a.start(g,'wait')
    gate=BikeGate()
    prev=None
    scanned=False
    assigned=False
    last={}
    seen={}
    paused={}
    def act(car,obj,action,payload=None):
        key=car.id,action,obj.object_id
        if now-last.get(key,-1e6)<.75:return False
        last[key]=now
        try:
            result=api.interact(car.id,obj.object_id,action,payload)
        except ScenarioCommandError as exc:
            rec.note(car.label,action,str(exc))
            if 'mission has ended' in str(exc).lower():raise
            return False
        rec.note(car.label,action,obj.object_id,result.granted,result.object_state,result.message)
        return result.granted and result.object_state.lower() not in ('pending','waiting','in_progress','dwelling')
    while True:
        now=time.monotonic()
        st=api.get_task_state()
        phase=st.phase.lower()
        if phase in ('failed','completed','finished','terminated','timeout','timedout','timed_out'):
            rec.note('本局结束',st.phase)
            return
        states={x.vehicle_id:x for x in api.get_vehicle_states()}
        for a in fleet:a.update(states[a.id])
        obs={a.id:api.get_observation(a.id) for a in fleet}
        cmd={a.id:park() for a in fleet}
        n=st.verified_signal_count
        objects.update((o.object_id,o) for o in st.shared_task_objects)
        for o in st.shared_task_objects:
            if o.object_type=='closed_road' or (o.object_type=='roadblock' and o.state.lower()=='blocked'):
                g.closed.update(map(str,getattr(o,'road_ids',[]) or []))
        for a in fleet:
            for o in obs[a.id].visible_objects:
                if o.object_type=='signal' and o.position and o.object_id not in seen:
                    seen[o.object_id]=pt(o)
                    rec.note('发现',o.object_id,str(pt(o)))
        def drive(car,cap=4.94):
            cmd[car.id]=car.drive(g,obs[car.id],fleet,cap)
        # Signal C 确认后立即进入扫码阶段。提前让两辆车停稳，禁止扫码中继续前进。
        queued=all(t.v<.09 and abs(t.p-q)<2 for t,q in zip(trucks,(staging,second)))
        if n<3:
            for j,car,seq in [(0,east,A),(1,west,B),(2,west,C_TURN)]:
                if j<n:continue
                if j==2 and n<2:continue
                if j==2:
                    if west.mode=='B':
                        west.start(g,'B_exit',B_EXIT,B_STAGE)
                    if west.mode=='B_exit':
                        if not b_ready(west,B_STAGE):
                            drive(west)
                            continue
                        rec.note('换挡准备',west.mode,str(west.p),'纵向误差米',round((west.p-B_STAGE).imag,3))
                        west.steer=0.
                        west.start(g,'B_reset')
                    if west.mode=='B_reset':
                        u=reverse(west,reset_path,obs[west.id])
                        if u is not None:
                            cmd[west.id]=u
                            continue
                        west.steer=0.
                        west.start(g,'C_wait',C_APPROACH,C_STOP)
                    if west.mode=='C_wait':
                        gate.update(obs[west.id],now)
                        if abs(west.p-C_STOP)>1.1 or west.v>=.09:
                            drive(west)
                            continue
                        west.steer=0.
                        if not queued or not gate.ready(now,now-rec.start):
                            west.reason='等待两辆运输车停稳' if not queued else '弯前等待两轮车通过'
                            continue
                        rec.note('弯前放行',str(west.p),str(gate.tracks))
                        west.start(g,'C',C_TURN,c_goal(targets[2]))
                if j==1 and west.mode=='B_stage':
                    if not b_ready(west,B_ENTRY):
                        drive(west)
                        continue
                    rec.note('换挡准备',west.mode,str(west.p),'纵向误差米',round((west.p-B_ENTRY).imag,3))
                    west.steer=0.
                    west.start(g,'B_in')
                sig=signals[j]
                hit=next((o for o in obs[car.id].visible_objects if o.object_id==sig.object_id),None)
                if hit and hit.position and not getattr(car,'adjusted_'+str(j),False):
                    z=pt(hit)
                    if j==2:
                        end=c_goal(z)
                    elif j==1:
                        if not (-218<z.real<-198 and abs(z.imag-B_Y)<1.8):
                            raise SystemExit(f'信号 B 超出护栏西侧取码范围 {z}')
                        b_path=b_reverse(z.real)
                        end=b_path[-1]-.8
                    elif abs(z-targets[j])<13:
                        end=complex(z.real+.3,-131.68)
                    else:
                        raise SystemExit(f'信号 {sig.display_name} 与规划路段不符 {z}')
                    if j==0 or (j==2 and abs(end-c_goal(targets[2]))>.12):
                        car.start(g,car.mode,seq,end)
                    rec.note('校准停车点',sig.display_name,str(z),str(end))
                    setattr(car,'adjusted_'+str(j),True)
                if j==1:
                    if west.mode=='B_in':
                        if g.closed.intersection(B_EXIT.split()):
                            raise SystemExit('B 点同侧车道已封闭')
                        u=reverse(west,b_path,obs[west.id])
                        if u is not None:
                            cmd[west.id]=u
                            continue
                        west.steer=0.
                        west.start(g,'B')
                        rec.note('B 同侧停车',str(west.p))
                    west.reason='等待信号 B 验证码'
                if j==2 and car.p.imag>targets[2].imag+9:
                    raise SystemExit('到达 153 号路搜索边界，停止继续接近锥桶')
                if (n==j and car.v<.16 and (j!=2 or queued) and hit
                        and hit.distance_m<=6.9 and getattr(hit,'hint','')):
                    key=re.split(r'(?:key|验证码)\s*[:：=]\s*',hit.hint.strip(),flags=re.I)[-1].split()
                    if key and act(car,hit,'submit_key',{'key':key[0]}):
                        if j==0:
                            car.mode='park_A'
                            if west.mode=='B_stage':drive(west)
                        break
                if j!=1:drive(car)
        roadblocks=[o for o in group('roadblock') if o.position]
        mark=roadblocks[0] if roadblocks else None
        moving=next((pt(o) for o in obs[west.id].visible_objects if o.object_type=='roadblock' and o.position),None)
        if n==3 and not scanned and west.mode=='C' and mark and west.v<.09 and phase=='scan':
            if abs(pt(mark)+81.67+261.67j)>2:raise SystemExit('黄标位置发生变化')
            west.start(g,'back')
        if west.mode in ('back','retreat'):
            u=reverse(west,backpath if west.mode=='back' else backshort,obs[west.id])
            if u is None:
                west.steer=0.
                if west.mode=='back':west.start(g,'scan_wait','456 156',-85.08-244.35j)
                else:west.start(g,'park_C' if scanned else 'gap')
            else:cmd[west.id]=u
        elif west.mode=='scan_wait':
            if abs(west.p+85.08+244.35j)<1.1 and west.v<.11:
                west.start(g,'gap')
            else:drive(west,2.12)
        elif west.mode=='gap' and moving is not None and prev is not None and mark:
            rel=moving-pt(mark)
            if 2.6<rel.real<7.8 and rel.imag>8 and moving.real>prev.real+.025 and abs(moving-west.p)>8:
                west.start(g,'scan_in','456 156',pt(mark)+6.3j)
                approach=now
        elif west.mode=='scan_in':
            if moving is None or abs(moving-west.p)<6.2 or now-approach>12:
                west.start(g,'brake_back')
            elif mark and abs(west.p-pt(mark))<=9.65:
                if west.v>.09:cmd[west.id]=west.command(0,0)
                elif act(west,mark,'scan'):
                    scanned=True
                    west.start(g,'brake_back')
            else:drive(west,2.15)
        elif west.mode=='brake_back' and west.v<.10:
            west.start(g,'retreat')
        prev=moving
        if west.mode=='brake_back' and west.v>.09:
            cmd[west.id]=west.command(0,0)
        if not assigned and n==3:
            berths=[o for o in group('berth') if o.position]
            if len(berths)==2:
                lead.dest,follow.dest=sorted(berths,key=lambda o:pt(o).real)
                for a,x in zip(trucks,[-243.33,-163.33]):
                    if abs(pt(a.dest)-complex(x,-356))>7:raise SystemExit('泊位与 v2 预案不同，已记录坐标')
                    rec.note('分配',a.label,a.dest.object_id,str(pt(a.dest)))
                assigned=True
        allowed=scanned and phase not in ('scan','signals','') and assigned
        for a in trucks:
            if phase=='scan' or (n>=3 and not allowed):continue
            if a.mode=='wait':
                if a==lead and west.p.imag<45 and east.p.imag<45:
                    a.start(g,'queue',NORTH+' 34 48',staging)
                if a==follow and lead.p.imag<45:
                    a.start(g,'queue',EAST+' 34',second)
            if a.mode=='queue':
                bay=staging if a==lead else second
                if abs(a.p-bay)<1.6 and a.v<.09:
                    a.start(g,'hold')
                    a.held=a.p
                    rec.note('上游等候',a.label,str(a.p))
                else:drive(a)
            elif a.mode=='hold':
                a.reason='等待扫码和前车释放'
                if abs(a.p-a.held)>2:
                    raise SystemExit(f'{a.label} 等候时出现异常位移，停止放行')
                if allowed and a==lead and not st.intersection_owner:
                    a.start(g,'entry',QUEUE,entry)
                elif allowed and a==follow and lead.mode in ('entry','cross','south','deliver','done'):
                    a.start(g,'pocket',QUEUE,pocket)
            elif a.mode=='pocket':
                # 同一轮绿灯依次过 282。停在 100 号路，先让头车驶过环岛远端。
                if abs(a.p-pocket)>1.2 or a.v>=.09:
                    drive(a,1.45 if a.p.real>-148 else 4.94)
                else:
                    a.reason='右侧等候前车通过环岛'
                    a.steer=0.
                    near_exit=(lead.mode=='cross' and lead.confirmed and st.intersection_owner==lead.id
                               and lead.p.real>-71)
                    if near_exit or lead.mode in ('south','deliver','done'):
                        a.start(g,'entry',QUEUE,entry)
            elif a.mode=='entry':
                if not allowed:continue
                gap=stopx-a.p.real-a.front
                if gap<1.35:
                    raise SystemExit(f'{a.label} 未授权时过于接近停止线，已制动')
                if a.p.real < entry.real-.52:
                    # 远处正常按灯色行驶。最后一段只允许低速向申请点靠近。
                    drive(a,1.25 if a.p.real>-118 else 4.94)
                elif a.v>.07:
                    cmd[a.id]=a.command(0,0)
                elif (abs(a.p.imag-entry.imag)<1 and not st.intersection_owner
                      and act(a,ring,'request_entry')):
                    a.approved=True
                    a.start(g,'cross')
                    a.steer=0.
                    a.grant=now
            elif a.mode=='cross':
                a.lane='94' if a.p.real < -83.33 else '92'
                # 必须同时持有本车申请成功回执和最新任务状态中的本车通行权。
                if not a.approved or st.intersection_owner!=a.id:
                    a.reason='等待授权确认'
                    if a.confirmed or now-a.grant>3:raise SystemExit(f'{a.label} 环岛通行权未确认或中途丢失')
                    continue
                a.confirmed=True
                if g.closed.intersection(CIRCLE.split()):raise SystemExit('环岛路线已封闭')
                if abs(a.p-loop[-1])<1.5:
                    if a.v>.085:cmd[a.id]=a.command(0,0)
                    elif act(a,ring,'release'):
                        a.approved=a.confirmed=False
                        a.start(g,'south',SOUTH,pt(cp))
                else:cmd[a.id]=cross(a,loop,obs[a.id])
            elif a.mode=='south':
                if abs(a.p-pt(cp))<2.25:
                    dst=pt(a.dest)
                    a.start(g,'deliver','379 149 233 294 '+(TO_B if a==lead else TO_A))
                    end=a.path[-1][0]
                    a.path=[(q+(dst.real-end.real)*smooth(1-abs(q-end)/12),i) for q,i in a.path]
                    for q in dense([a.path[-1][0],dst])[1:]:
                        a.dist.append(a.dist[-1]+abs(q-a.path[-1][0]))
                        a.path.append((q,a.path[-1][1]))
                drive(a)
            elif a.mode=='deliver':
                if abs(a.p-pt(a.dest))<1.55:
                    if a.v>.085:
                        cmd[a.id]=a.command(0,0)
                        a.dwell=None
                    else:
                        if a.dwell is None:a.dwell=now
                        if now-a.dwell>=1.3 and act(a,a.dest,'deliver'):
                            a.start(g,'done')
                            if all(t.mode=='done' for t in trucks):
                                rec.note('两个泊位均已交付')
                                return
                else:
                    a.dwell=None
                    drive(a)
        # 下发前独立检查未授权车辆的车头余量，防止掉帧时继续给油。
        for a in trucks:
            if a.mode not in ('wait','queue','hold','pocket','entry','cross'):continue
            clear=a.approved and a.confirmed and st.intersection_owner==a.id
            if not clear and abs(a.p.imag-entry.imag)<4 and -131<a.p.real<stopx+4:
                margin=stopx-a.p.real-a.front
                if margin<1.65+.35*a.v+a.v*a.v/3.2:
                    cmd[a.id]=park() if a.v<.09 else a.command(0,0)
                    a.reason='未授权停车保护'
        rec.sample(fleet,st,cmd,obs)
        for a in fleet:
            if a.v>.1 or a.mode in ('done','park_A','park_C','wait','hold') or (a.cargo and not allowed):paused[a.id]=now
            if now-paused.setdefault(a.id,now)>55:
                rec.note('长时间等待',a.label,a.mode,a.reason,str(a.p))
                paused[a.id]=now
        if time.monotonic()-now>.75:
            rec.note('本帧通信过慢，暂停车辆')
            api.stop_vehicles(ids)
        else:api.set_vehicle_controls(cmd)
        time.sleep(max(0,now+.10-time.monotonic()))

def main():
    api=ScenarioTaskAPI(listen=True,timeout=8)
    rec=Record()
    try:
        api.start_listening()
        print('场景 2 四车练习版 R7 已监听 127.0.0.1:9100，请启动厂仓物流协同运输 v2。',flush=True)
        with api:
            rec.start=time.monotonic()
            task=api.announced_task
            if not task or task.scenario_id.strip().lower()!='v2' or task.scenario_name.strip()!='厂仓物流协同运输':
                raise SystemExit('场景不匹配，请选择厂仓物流协同运输 v2')
            try:
                run(api,task,rec)
            except (Exception,SystemExit,KeyboardInterrupt) as exc:
                rec.note('退出',str(exc))
                try:
                    if api.peer_address:api.stop_vehicles([a.vehicle_id for a in task.vehicles])
                except Exception:pass
                if 'mission has ended' not in str(exc).lower():raise
            finally:
                try:
                    if api.peer_address:
                        rec.events=dump(api.get_events(0),by_alias=True)
                        for e in rec.events:print(e.get('elapsed_seconds'),e.get('message'))
                except Exception as exc:rec.note('读取裁判事件失败',str(exc))
    except KeyboardInterrupt:print('已手动停止')
    finally:
        api.close()
        if rec.data or rec.changes:rec.save()

if __name__=='__main__':main()
