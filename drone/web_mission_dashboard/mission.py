"""Synthetic 2D warehouse. Grid coordinates use half metres, ENU in snapshots."""
from clearance import StaticMap, hits_box
from telemetry import Recorder
from flight import FlightInterface, MockFlight, Profile, turn

import asyncio
import heapq
import math
import time
from typing import Literal

from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field

POINTS = [(2, 2), (2, 8), (20, 8), (20, 2)]
STAGES = ["起飛與懸停", "巡檢 A 區", "前往 B 區", "返回降落區", "精準降落"]
SIZES = {"rack": (2, 2), "box": (1, 1), "wall": (4, 1), "zone": (2,2)}
MARGIN = .65


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)


class Waypoint(Strict):
    x: float = Field(ge=.5, le=21.5, multiple_of=.5)
    y: float = Field(ge=.5, le=9.5, multiple_of=.5)
    z: float = Field(default=1.5, ge=.5, le=6)
    speed: float = Field(default=.6, ge=.1, le=3)
    yaw: float = Field(default=0., ge=-180, le=180)
    wait: float = Field(default=0., ge=0, le=120)
    action: Literal["巡檢", "拍照", "懸停", "通過"] = "巡檢"


def defaults():
    return [Waypoint(x=x, y=y) for x,y in POINTS[1:-1]]


class Obstacle(Strict):
    kind: Literal["rack", "box", "wall", "zone"]
    x: float = Field(ge=0, le=22)
    y: float = Field(ge=0, le=10)
    turned: bool = False
    width: float | None = Field(default=None, ge=.25, le=22)
    depth: float | None = Field(default=None, ge=.25, le=10)
    height: float | None = Field(default=None, ge=.1, le=8)
    z: float = Field(default=0., ge=0, le=8)
    angle: float = Field(default=0., ge=-360, le=360)

    def dimensions(self):
        w,h = SIZES[self.kind]
        w,h = float(self.width or w), float(self.depth or h)
        return (h,w) if self.turned else (w,h)

    def corners(self, margin=0.):
        w,h = self.dimensions()
        a = math.radians(self.angle)
        c,s = math.cos(a), math.sin(a)
        return [(self.x+c*u-s*v,self.y+s*u+c*v)
                for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]
                for u,v in [(i*(w/2+margin),j*(h/2+margin))]]

    def bounds(self):
        x,y = zip(*self.corners())
        return min(x),min(y),max(x),max(y)


# Separating axes of the two rectangles. Touching edges are permitted.
def intersects(a,b):
    for p in (a,b):
        for (x,y),(u,v) in zip(p[:2],p[1:3]):
            def project(poly):
                return [(v-y)*i-(u-x)*j for i,j in poly]
            m,n = project(a),project(b)
            if max(m)<=min(n)+1e-9 or max(n)<=min(m)+1e-9:
                return False
    return True


class Vertex(Strict):
    x: float = Field(ge=0,le=22)
    y: float = Field(ge=0,le=10)


class Scene(Strict):
    version: Literal[1] = 1
    obstacles: list[Obstacle] = Field(max_length=60)
    zones: list[list[Vertex]] = Field(default_factory=list,max_length=10)
    waypoints: list[Waypoint] = Field(default_factory=defaults,max_length=24)
    moving: bool = True
    speed: float = Field(ge=.1, le=1.5, multiple_of=.1)

    def polygons(self):
        return [[(p.x,p.y) for p in zone] for zone in self.zones]

    def static_cells(self):
        return StaticMap(self,MARGIN).cells()


class Edit(Strict):
    revision: int
    scene: Scene


def default_scene():
    return Scene(obstacles=[Obstacle(kind="rack", x=x, y=y)
                            for x in (5, 17) for y in (2, 5)], speed=.3)


def overlaps(a, b):
    return a[0] < b[2] and a[2] > b[0] and a[1] < b[3] and a[3] > b[1]


def near(point, rect):
    x, y = point
    return overlaps((x-MARGIN, y-MARGIN, x+MARGIN, y+MARGIN), rect)


def truck(y):
    return 10.25, y-1.25, 11.75, y+1.25


def occupancy(rects):
    cells = set()
    for l, b, r, t in rects:
        for i in range(math.floor(2*(l-MARGIN))+1, math.ceil(2*(r+MARGIN))):
            for j in range(math.floor(2*(b-MARGIN))+1, math.ceil(2*(t+MARGIN))):
                cells.add((i, j))
    return cells


def runs(start, points):
    """Yield the last index of each straight portion of a grid path."""
    direction = None
    for i, point in enumerate(points):
        if point == start:
            continue
        heading = tuple((v>u)-(v<u) for u,v in zip(start,point))
        if direction and (heading != direction or (heading[0] and start[0] in (9.5,12.5))):
            yield i-1
        direction, start = heading, point
    if direction:
        yield len(points)-1


def astar(start, goal, blocked, clear):
    # Begin at either end of the current grid edge, without snapping the drone.
    end = tuple(round(v*2) for v in goal)
    queue, cost, prev = [], {}, {}

    def offer(p, parent, dist):
        i, j = p
        if not (1 <= i <= 43 and 1 <= j <= 19) or p in blocked:
            return
        if dist >= cost.get(p, math.inf):
            return
        origin = start if parent is None else (parent[0]/2,parent[1]/2)
        if not clear(origin,(i/2,j/2)):
            return
        cost[p], prev[p] = dist, parent
        h = abs(i-end[0]) + abs(j-end[1])
        heapq.heappush(queue, (dist+h, h, dist, p))

    a, b = (round(v*2, 8) for v in start)
    for i in {math.floor(a), math.ceil(a)}:
        for j in {math.floor(b), math.ceil(b)}:
            offer((i, j), None, abs(a-i)+abs(b-j))
    while queue:
        _, _, dist, p = heapq.heappop(queue)
        if p == end:
            points = []
            while p is not None:
                points.append((p[0]/2, p[1]/2))
                p = prev[p]
            return points[::-1]
        if dist == cost[p]:
            i, j = p
            for q in ((i+1,j), (i-1,j), (i,j+1), (i,j-1)):
                offer(q, p, dist+1)
    return []


class Forklift:
    def reset(self):
        self.y, self.direction = 1.5, 1

    def move(self, dt, speed, drone, reserved=None):
        y = min(8.5, max(1.5, self.y + speed*self.direction*dt))
        l,b,r,t = truck(y)
        if hits_box(drone,reserved or drone,(l-MARGIN,b-MARGIN,r+MARGIN,t+MARGIN)):
            return
        self.y = y
        if y in (1.5, 8.5):
            self.direction *= -1


class Demo:
    @property
    def ty(self):
        return self.forklift.y

    def __init__(self, scene=None, revision=0, forklift=None, landing_gate=None,
                 flight: FlightInterface | None = None, recording=True):
        self.flight = flight if flight is not None else MockFlight()
        self.hold()
        self.fault = None
        self.awaiting = False
        self.landing_gate = landing_gate
        self.scene = scene or default_scene()
        self.revision = revision
        self.t = self.z = self.velocity = self.travel = 0.
        self.xy = POINTS[0]
        self.trail = [self.xy]
        self.stage = 0
        self.skipped = []
        self.wait = None
        self.yaw = 0.
        self.track = [(*self.xy,0.)]
        self.configure()
        self.forklift = forklift or Forklift()
        self.forklift.reset()
        self.state = "ready"
        self.events = [[0, "示範場景已載入"]]
        self.history = self.events.copy()
        self.last = time.monotonic()
        self.blocked = False
        self.plan()
        self.recorder = Recorder()
        self.recorder.enabled = recording
        self.recorder.capture(self)

    def log(self, msg):
        self.history = [[self.t,msg], *self.history[:499]]
        if self.events and msg==self.events[0][1]:
            self.events[0] = [self.t,msg]
        else:
            self.events = [[self.t, msg], *self.events[:4]]

    def configure(self, geometry=None):
        self.points = [POINTS[0],*((w.x,w.y) for w in self.scene.waypoints),POINTS[-1]]
        self.stages = [STAGES[0],*(f"{w.action} {chr(65+i)} 區"
                       for i,w in enumerate(self.scene.waypoints)),*STAGES[-2:]]
        self.final = len(self.points)
        geometry = geometry or StaticMap(self.scene,MARGIN)
        self.static = geometry.cells()
        self.clear = geometry.clear
        self.legs = [Waypoint(x=2.,y=2.),*self.scene.waypoints,Waypoint(x=20.,y=2.)]

    def safe(self, a, b):
        l,y,r,t = truck(self.ty)
        return (not hits_box(a,b,(l-MARGIN,y-MARGIN,r+MARGIN,t+MARGIN))
                and (self.clear(a,b) if a<=b else self.clear(b,a)))

    def plan(self):
        started = time.perf_counter()
        self.truck_cells = occupancy([truck(self.ty)])
        self.cells = self.truck_cells | self.static
        start = self.xy
        prefix = []
        if self.reserved is not None:
            prefix = self.next_path[:self.next_path.index(self.reserved)+1]
        self.route = []
        self.altitudes = []
        self.next_path = []
        self.failure = None
        distance = 0.
        height = self.z if self.stage else 1.5
        seconds = Profile.build(abs(height-self.z),.5).duration
        yaw = self.yaw
        for idx in range(max(1,self.stage),self.final):
            goal = self.points[idx]
            if prefix:
                tail = astar(prefix[-1],goal,self.cells,self.safe)
                segment = prefix + tail[1:]
                prefix = []
                if not tail:
                    self.failure = self.stages[idx]
            else:
                segment = astar(start, goal, self.cells, self.safe)
            if not segment:
                self.failure = self.stages[idx]
                break
            if not self.route:
                self.next_path = segment.copy()
            leg = self.legs[idx]
            length = sum(math.dist(a,b) for a,b in zip([start,*segment],segment))
            previous = start
            for index in runs(start,segment):
                seconds += Profile.build(math.dist(previous,segment[index]),leg.speed).duration
                previous = segment[index]
            seconds += Profile.build(abs(height-leg.z),.5).duration + leg.wait
            seconds += Profile.build(abs(turn(yaw,leg.yaw)),90.,180.,720.).duration
            yaw = leg.yaw
            height = leg.z
            distance += length
            self.route.extend(segment)
            self.altitudes.extend([leg.z]*len(segment))
            if self.failure:
                break
            start = goal
        self.estimate = [round(distance,1),round(seconds+Profile.build(height,.5).duration,1)]
        blocked = bool(self.failure and not self.route)
        if self.blocked != blocked:
            self.log("無可行路徑，等待通道開放" if blocked else "路徑恢復")
        self.blocked = blocked
        self.plan_ms = (time.perf_counter()-started)*1000

    def edit(self, edit, geometry=None):
        self.tick(time.monotonic())
        if edit.revision != self.revision:
            raise HTTPException(409, "其他分頁已更新場景，請重新操作")
        scene = edit.scene
        geometry = self.validate(scene,geometry)
        self.hold()
        self.scene = scene
        self.configure(geometry)
        self.revision += 1
        self.log("場景更新 · A* 重新規劃")
        self.plan()
        self.recorder.capture(self)

    def validate(self, scene, geometry=None):
        if self.state!="ready" and scene.waypoints!=self.scene.waypoints:
            raise HTTPException(409,"請先重設任務再變更航點")
        points = [POINTS[0],*((w.x,w.y) for w in scene.waypoints),POINTS[-1],self.xy]
        rects = []
        lane = [(10.25,0),(11.75,0),(11.75,10),(10.25,10)]
        for obj in scene.obstacles:
            r = obj.corners()
            if any(not (-1e-8<=x<=22.00000001 and -1e-8<=y<=10.00000001) for x,y in r):
                raise HTTPException(422,"障礙物超出倉庫範圍")
            if obj.kind!="zone":
                if intersects(r,lane):
                    raise HTTPException(422,"請避開橘色堆高機車道")
                if any(intersects(r,other) for other in rects):
                    raise HTTPException(422,"障礙物重疊")
                rects.append(r)
        for zone in scene.polygons():
            if not 3<=len(zone)<=32 or len(set(zone))!=len(zone):
                raise HTTPException(422,"禁飛區需要 3–32 個不同頂點")
            edges = list(zip(zone,zone[1:]+zone[:1]))
            def cross(a,b,p):
                return (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])
            if (abs(sum(a*d-b*c for (a,b),(c,d) in edges))<.01 or
                any(cross(a,b,c)*cross(a,b,d)<=0 and cross(c,d,a)*cross(c,d,b)<=0
                    and all(max(min(a[k],b[k]),min(c[k],d[k]))<=min(max(a[k],b[k]),max(c[k],d[k])) for k in (0,1))
                    for a,b in edges for c,d in edges if len({a,b,c,d})==4)):
                raise HTTPException(422,"禁飛區不可交叉或退化為直線")
        geometry = geometry or StaticMap(scene,MARGIN)
        if any(not geometry.clear(p,p) for p in points):
            raise HTTPException(422,"障礙物或禁飛區距離無人機或任務點太近")
        return geometry

    def action(self, op):
        self.tick(time.monotonic())
        if op == "reset" and self.state in ("paused", "done", "aborted", "fault"):
            Demo.__init__(self, self.scene, self.revision+1, self.forklift, self.landing_gate, self.flight, self.recorder.enabled)
            return
        if op=="start" and self.failure:
            raise HTTPException(409,"航線受阻："+self.failure)
        if op == "return" and self.state in ("running","paused") and 0 < self.stage < self.final:
            if self.stage == self.final-1:
                return  # Duplicate request, possibly from another tab.
            self.hold()
            self.skipped = list(range(self.stage + int(self.wait is not None),self.final-1))
            self.stage = self.final-1
            self.wait = None
            self.state = "running"
            self.plan()
            self.log("取消剩餘巡檢，返回降落區")
            self.recorder.capture(self)
            return
        actions = {("ready","start"): ("running", STAGES[0]),
                   ("running","pause"): ("paused","任務暫停"),
                   ("paused","resume"): ("running","繼續巡檢"),
                   ("running","land"): ("landing","提前降落"),
                   ("paused","land"): ("landing","提前降落")}
        if (self.state, op) not in actions:
            raise HTTPException(409, "此狀態無法執行操作")
        self.state, msg = actions[self.state, op]
        if op in ("pause","land"):
            self.hold()
            self.awaiting = False
        self.log(msg)
        self.recorder.capture(self)

    def advance(self):
        self.stage += 1
        self.wait = None
        self.log(self.stages[self.stage])
        self.plan()

    @property
    def phase(self):
        if self.state != "running":
            return self.state
        if self.stage == 0:
            return "takeoff"
        if self.stage == self.final:
            return "approval" if self.awaiting else "descent"
        if self.blocked:
            return "blocked"
        if self.wait is not None:
            return "dwell"
        return "return" if self.stage == self.final-1 else "cruise"

    def hold(self):
        self.reserved = None
        self.flight.hold()
        self.rates = (0.,0.,0.,0.)
        self.velocity = 0.

    def fail(self, reason):
        self.hold()
        self.fault = reason
        self.state = "fault"
        self.log(reason)
        self.recorder.capture(self)

    def fly(self, target, speed, dt):
        pose = (*self.xy,self.z,self.yaw)
        try:
            sample = self.flight.advance(pose,target,speed,dt)
            x,y,z,yaw = sample.pose
            vx,vy,vz,omega = sample.rates
        except (ValueError, TypeError, TimeoutError, ConnectionError):
            self.fail("模擬飛控回覆異常")
            return False
        distance = math.dist(self.xy,(x,y))
        if (not all(map(math.isfinite,(*sample.pose,*sample.rates)))
                or not (.5<=x<=21.5 and .5<=y<=9.5 and 0<=z<=6)
                or math.hypot(vx,vy,vz)>speed+1e-8 or abs(omega)>90.000001
                or math.hypot(distance,z-self.z)>speed*dt+1e-8
                or abs(turn(self.yaw,yaw))>90*dt+1e-8
                or not self.safe(self.xy,(x,y))):
            self.fail("模擬飛控資料超限或路徑不安全")
            return False
        self.travel += distance
        self.xy,self.z,self.yaw = (x,y),z,(yaw+180)%360-180 if yaw != target[3] else yaw
        self.rates = sample.rates
        self.velocity = math.hypot(vx,vy,vz)
        return sample.pose == target

    def step(self, dt):
        if self.state not in ("running","landing") or dt <= 0:
            return
        self.t += dt
        if self.scene.moving and self.state == "running":
            self.forklift.move(dt, self.scene.speed, self.xy, self.reserved)
            if occupancy([truck(self.ty)]) != self.truck_cells:
                self.plan()
        if self.state == "landing" or self.stage == self.final:
            self.awaiting = bool(self.state == "running" and self.landing_gate and not self.landing_gate())
            if self.awaiting:
                self.rates = (0.,)*4
                self.velocity = 0.
                return
            if self.fly((*self.xy,0.,self.yaw),.5,dt):
                self.state = "aborted" if self.state == "landing" else "done"
                self.log("已提前降落" if self.state == "aborted" else "巡檢完成")
        elif self.stage == 0:
            if self.fly((*self.xy,1.5,self.yaw),.5,dt):
                self.advance()
        elif self.blocked:
            self.hold()
        elif self.wait is not None:
            self.wait -= dt
            if self.wait<=0:
                self.advance()
        else:
            leg = self.legs[self.stage]
            if self.yaw != leg.yaw:
                self.fly((*self.xy,self.z,leg.yaw),.5,dt)
                return
            if self.z != leg.z:
                self.fly((*self.xy,leg.z,self.yaw),.5,dt)
                return
            end = (self.next_path.index(self.reserved) if self.reserved is not None
                   else next(runs(self.xy,self.next_path),None))
            if end is not None:
                goal = self.next_path[end]
                origin = self.xy
                if not self.safe(origin,goal):
                    self.hold()
                    self.plan()
                    return
                self.reserved = goal
                arrived = self.fly((*goal,self.z,self.yaw),leg.speed,dt)
                if self.state == "fault":
                    return
                # Keep the reserved endpoint until the profile has come to rest,
                # even if floating-point rounding reaches its coordinates early.
                while self.next_path and (arrived or self.next_path[0] != goal) and (
                        math.dist(origin,self.next_path[0]) <= math.dist(origin,self.xy)):
                    point = self.next_path.pop(0)
                    self.route.pop(0)
                    self.altitudes.pop(0)
                    if point != self.trail[-1]:
                        self.trail = [*self.trail[-299:],point]
                if not arrived:
                    return
                self.reserved = None
                if self.xy != self.points[self.stage]:
                    self.plan()
                    return
            else:
                if self.xy != self.points[self.stage]:
                    self.plan()
                    return
                del self.route[:len(self.next_path)]
                del self.altitudes[:len(self.next_path)]
                self.next_path.clear()
            if self.stage < self.final-1:
                self.log(f"抵達 {chr(64+self.stage)} · {leg.action}（模擬）")
            if leg.wait:
                self.wait = leg.wait
            else:
                self.advance()

    def tick(self, now):
        # Stop instead of integrating a long scheduling gap.
        dt = now-self.last
        self.last = now
        remaining = dt
        if dt > .3 and self.state in ("running","landing"):
            self.fail("模擬更新逾時，已停止")
            return
        while remaining > 0 and self.state in ("running", "landing"):
            self.step(min(.05, remaining))
            remaining -= .05
            if self.stage == self.final and self.landing_gate:
                remaining = 0.  # One approval per ROS update, at most 50 ms.
            point = (*self.xy,self.z)
            if math.dist(point,self.track[-1])>=.15:
                self.track = [*self.track[-999:],point]
            self.recorder.capture(self)

    async def spin(self):
        while True:
            self.tick(time.monotonic())
            await asyncio.sleep(.05)

    def snapshot(self, layers=None):
        layers = {"path", "trail", "cells", "track"} if layers is None else layers
        return dict(source="demo", phase=self.phase, fault=self.fault, state=self.state, t=self.t, pos=(*self.xy,self.z),
                    speed=self.velocity if self.state in ("running","landing") else 0,
                    events=self.events, skipped=self.skipped, stage=self.stage, stages=self.stages, points=self.points,
                    track=[*self.track,(*self.xy,self.z)] if "track" in layers else [], yaw=self.yaw,
                    altitudes=self.altitudes.copy() if "path" in layers else [],
                    cells=sorted(self.cells) if "cells" in layers else [], failure=self.failure, estimate=self.estimate,
                    scene=self.scene.model_dump(), revision=self.revision, truck=self.ty,
                    blocked=self.blocked, route=[self.xy,*self.route] if "path" in layers else [],
                    trail=[*self.trail,self.xy] if "trail" in layers else [])
