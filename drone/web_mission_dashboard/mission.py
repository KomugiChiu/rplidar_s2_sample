"""Synthetic 2D warehouse. Grid coordinates use half metres, ENU in snapshots."""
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


def inside(point, poly):
    x,y = point
    odd = False
    for (a,b),(c,d) in zip(poly,poly[1:]+poly[:1]):
        if (b>y)!=(d>y) and x < (c-a)*(y-b)/(d-b)+a:
            odd = not odd
    return odd


def forbidden(point, poly, margin):
    if inside(point,poly):
        return True
    x,y = point
    for (a,b),(c,d) in zip(poly,poly[1:]+poly[:1]):
        u,v = c-a,d-b
        t = max(0,min(1,((x-a)*u+(y-b)*v)/(u*u+v*v or 1)))
        if math.hypot(x-a-t*u,y-b-t*v)<margin:
            return True
    return False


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
        shapes = [o.corners(MARGIN) for o in self.obstacles]
        zones = self.polygons()
        return {(i,j) for i in range(1,44) for j in range(1,20)
                for p in [(i/2,j/2)]
                if any(inside(p,r) for r in shapes) or any(forbidden(p,r,MARGIN) for r in zones)}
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


def astar(start, goal, blocked):
    # Begin at either end of the current grid edge, without snapping the drone.
    end = tuple(round(v*2) for v in goal)
    queue, cost, prev = [], {}, {}

    def offer(p, parent, dist):
        i, j = p
        if not (1 <= i <= 43 and 1 <= j <= 19) or p in blocked:
            return
        if dist >= cost.get(p, math.inf):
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

    def move(self, dt, speed, drone):
        y = min(8.5, max(1.5, self.y + speed*self.direction*dt))
        if near(drone, truck(y)):
            return
        self.y = y
        if y in (1.5, 8.5):
            self.direction *= -1


class Demo:
    @property
    def ty(self):
        return self.forklift.y

    def __init__(self, scene=None, revision=0, forklift=None, landing_gate=None):
        self.landing_gate = landing_gate
        self.scene = scene or default_scene()
        self.revision = revision
        self.t = self.z = self.velocity = self.travel = 0.
        self.xy = POINTS[0]
        self.trail = [self.xy]
        self.stage = 0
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

    def log(self, msg):
        self.history = [[self.t,msg], *self.history[:499]]
        if self.events and msg==self.events[0][1]:
            self.events[0] = [self.t,msg]
        else:
            self.events = [[self.t, msg], *self.events[:4]]

    def configure(self):
        self.points = [POINTS[0],*((w.x,w.y) for w in self.scene.waypoints),POINTS[-1]]
        self.stages = [STAGES[0],*(f"{w.action} {chr(65+i)} 區"
                       for i,w in enumerate(self.scene.waypoints)),*STAGES[-2:]]
        self.final = len(self.points)
        self.static = self.scene.static_cells()
        self.legs = [Waypoint(x=2.,y=2.),*self.scene.waypoints,Waypoint(x=20.,y=2.)]

    def plan(self):
        self.truck_cells = occupancy([truck(self.ty)])
        self.cells = self.truck_cells | self.static
        start = self.xy
        self.route = []
        self.altitudes = []
        self.next_path = []
        self.failure = None
        distance = 0.
        height = self.z if self.stage else 1.5
        seconds = (height-self.z)*2
        for idx in range(max(1,self.stage),self.final):
            goal = self.points[idx]
            segment = astar(start, goal, self.cells)
            if not segment:
                self.failure = self.stages[idx]
                break
            if not self.route:
                self.next_path = segment.copy()
            leg = self.legs[idx]
            length = sum(math.dist(a,b) for a,b in zip([start,*segment],segment))
            seconds += length/leg.speed + abs(height-leg.z)*2 + leg.wait
            height = leg.z
            distance += length
            self.route.extend(segment)
            self.altitudes.extend([leg.z]*len(segment))
            start = goal
        self.estimate = [round(distance,1),round(seconds+height*2,1)]
        blocked = bool(self.failure and not self.route)
        if self.blocked != blocked:
            self.log("無可行路徑，等待通道開放" if blocked else "路徑恢復")
        self.blocked = blocked

    def edit(self, edit):
        self.tick(time.monotonic())
        if edit.revision != self.revision:
            raise HTTPException(409, "其他分頁已更新場景，請重新操作")
        scene = edit.scene
        self.validate(scene)
        self.scene = scene
        self.configure()
        self.revision += 1
        self.log("場景更新 · A* 重新規劃")
        self.plan()

    def validate(self, scene):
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
            if any(inside(p,obj.corners(MARGIN)) for p in points):
                raise HTTPException(422,"距離無人機或任務點太近")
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
            if any(forbidden(p,zone,MARGIN) for p in points):
                raise HTTPException(422,"禁飛區太靠近無人機或任務點")

    def action(self, op):
        self.tick(time.monotonic())
        if op == "reset" and self.state in ("paused", "done", "aborted"):
            Demo.__init__(self, self.scene, self.revision+1, self.forklift, self.landing_gate)
            return
        if op=="start" and self.failure:
            raise HTTPException(409,"航線受阻："+self.failure)
        actions = {("ready","start"): ("running", STAGES[0]),
                   ("running","pause"): ("paused","任務暫停"),
                   ("paused","resume"): ("running","繼續巡檢"),
                   ("running","land"): ("landing","提前降落"),
                   ("paused","land"): ("landing","提前降落")}
        if (self.state, op) not in actions:
            raise HTTPException(409, "此狀態無法執行操作")
        self.state, msg = actions[self.state, op]
        self.log(msg)

    def advance(self):
        self.stage += 1
        self.wait = None
        self.log(self.stages[self.stage])
        self.plan()

    def step(self, dt):
        self.t += dt
        if self.scene.moving and self.state == "running":
            self.forklift.move(dt, self.scene.speed, self.xy)
            if occupancy([truck(self.ty)]) != self.truck_cells:
                self.plan()
        if self.state == "landing" or self.stage == self.final:
            if self.state == "running" and self.landing_gate and not self.landing_gate():
                return
            self.z = max(0., self.z-.5*dt)
            if self.z == 0:
                self.state = "aborted" if self.state == "landing" else "done"
                self.log("已提前降落" if self.state == "aborted" else "巡檢完成")
        elif self.stage == 0:
            self.z = min(1.5, self.z+.5*dt)
            if self.z == 1.5:
                self.advance()
        elif not self.blocked:
            leg = self.legs[self.stage]
            self.yaw = leg.yaw
            if self.z != leg.z:
                self.z += max(-.5*dt,min(.5*dt,leg.z-self.z))
                return
            if self.wait is not None:
                self.wait -= dt
                if self.wait<=0:
                    self.advance()
                return
            budget = leg.speed*dt
            while self.next_path and budget > 0:
                dest = self.next_path[0]
                distance = math.dist(self.xy, dest)
                self.travel += min(budget, distance)
                if distance <= budget:
                    self.xy = self.next_path.pop(0)
                    self.route.pop(0)
                    self.altitudes.pop(0)
                    if self.xy != self.trail[-1]:
                        self.trail = [*self.trail[-299:], self.xy]
                    budget -= distance
                else:
                    self.xy = tuple(a+(b-a)*budget/distance for a,b in zip(self.xy,dest))
                    break
            if not self.next_path:
                if self.stage < self.final-1:
                    self.log(f"抵達 {chr(64+self.stage)} · {leg.action}（模擬）")
                if leg.wait:
                    self.wait = leg.wait
                else:
                    self.advance()

    def tick(self, now):
        # Limit catch-up after process suspension.
        dt = min(.5, now-self.last)
        self.last = now
        remaining = dt
        old = self.travel, self.z
        while remaining > 0 and self.state in ("running", "landing"):
            self.step(min(.05, remaining))
            remaining -= .05
            point = (*self.xy,self.z)
            if math.dist(point,self.track[-1])>=.15:
                self.track = [*self.track[-999:],point]
        if dt > 0:
            self.velocity = math.dist(old, (self.travel,self.z))/dt

    async def spin(self):
        while True:
            self.tick(time.monotonic())
            await asyncio.sleep(.05)

    def snapshot(self):
        return dict(source="demo", state=self.state, t=self.t, pos=(*self.xy,self.z),
                    speed=self.velocity if self.state in ("running","landing") else 0,
                    events=self.events, stage=self.stage, stages=self.stages, points=self.points,
                    track=[*self.track,(*self.xy,self.z)], yaw=self.yaw,
                    altitudes=self.altitudes.copy(),
                    cells=sorted(self.cells), failure=self.failure, estimate=self.estimate,
                    scene=self.scene.model_dump(), revision=self.revision, truck=self.ty,
                    blocked=self.blocked, route=[self.xy,*self.route], trail=[*self.trail,self.xy])
