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
SIZES = {"rack": (2, 2), "box": (1, 1), "wall": (4, 1)}
MARGIN = .65


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)


class Obstacle(Strict):
    kind: Literal["rack", "box", "wall"]
    x: float = Field(ge=0, le=22, multiple_of=.5)
    y: float = Field(ge=0, le=10, multiple_of=.5)
    turned: bool = False

    def bounds(self):
        w, h = SIZES[self.kind]
        if self.turned:
            w, h = h, w
        return self.x-w/2, self.y-h/2, self.x+w/2, self.y+h/2


class Scene(Strict):
    version: Literal[1] = 1
    obstacles: list[Obstacle] = Field(max_length=60)
    moving: bool = True
    speed: float = Field(ge=.1, le=1.5, multiple_of=.1)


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


class Demo:
    def __init__(self, scene=None, revision=0):
        self.scene = scene or default_scene()
        self.revision = revision
        self.t = self.z = self.velocity = self.travel = 0.
        self.xy = POINTS[0]
        self.trail = [self.xy]
        self.stage = 0
        self.ty, self.direction = 1.5, 1
        self.state = "ready"
        self.events = [[0, "示範場景已載入"]]
        self.last = time.monotonic()
        self.blocked = False
        self.plan()

    def log(self, msg):
        self.events = [[self.t, msg], *self.events[:4]]

    def plan(self):
        self.truck_cells = occupancy([truck(self.ty)])
        cells = self.truck_cells | occupancy(o.bounds() for o in self.scene.obstacles)
        start = self.xy
        self.route = []
        blocked = False
        self.next_path = []
        for goal in POINTS[max(1, self.stage):]:
            segment = astar(start, goal, cells)
            if not segment:
                blocked = not self.route
                break
            if not self.route:
                self.next_path = segment.copy()
            self.route.extend(segment)
            start = goal
        if self.blocked != blocked:
            self.log("無可行路徑，等待通道開放" if blocked else "路徑恢復")
        self.blocked = blocked

    def edit(self, edit):
        self.tick(time.monotonic())
        if edit.revision != self.revision:
            raise HTTPException(409, "其他分頁已更新場景，請重新操作")
        rects = []
        for obj in edit.scene.obstacles:
            r = obj.bounds()
            if r[0] < 0 or r[1] < 0 or r[2] > 22 or r[3] > 10:
                raise HTTPException(422, "障礙物超出倉庫範圍")
            if overlaps(r, (10.25, 0, 11.75, 10)):
                raise HTTPException(422, "請避開橘色堆高機車道")
            if any(near(p, r) for p in [*POINTS, self.xy]):
                raise HTTPException(422, "距離無人機或任務點太近")
            if any(overlaps(other, r) for other in rects):
                raise HTTPException(422, "障礙物重疊")
            rects.append(r)
        self.scene = edit.scene
        self.revision += 1
        self.log("場景更新 · A* 重新規劃")
        self.plan()

    def action(self, op):
        self.tick(time.monotonic())
        if op == "reset" and self.state in ("paused", "done", "aborted"):
            self.__init__(self.scene, self.revision+1)
            return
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
        self.log(STAGES[self.stage])
        self.plan()

    def step(self, dt):
        self.t += dt
        if self.scene.moving and self.state == "running":
            y = min(8.5, max(1.5, self.ty + self.scene.speed*self.direction*dt))
            if not near(self.xy, truck(y)):
                self.ty = y
                if y in (1.5, 8.5):
                    self.direction *= -1
                if occupancy([truck(y)]) != self.truck_cells:
                    self.plan()
        if self.state == "landing" or self.stage == 4:
            self.z = max(0., self.z-.5*dt)
            if self.z == 0:
                self.state = "aborted" if self.state == "landing" else "done"
                self.log("已提前降落" if self.state == "aborted" else "巡檢完成")
        elif self.stage == 0:
            self.z = min(1.5, self.z+.5*dt)
            if self.z == 1.5:
                self.advance()
        elif not self.blocked:
            budget = .6*dt
            while self.next_path and budget > 0:
                dest = self.next_path[0]
                distance = math.dist(self.xy, dest)
                self.travel += min(budget, distance)
                if distance <= budget:
                    self.xy = self.next_path.pop(0)
                    self.route.pop(0)
                    if self.xy != self.trail[-1]:
                        self.trail = [*self.trail[-299:], self.xy]
                    budget -= distance
                else:
                    self.xy = tuple(a+(b-a)*budget/distance for a,b in zip(self.xy,dest))
                    break
            if not self.next_path:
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
        if dt > 0:
            self.velocity = math.dist(old, (self.travel,self.z))/dt

    async def spin(self):
        while True:
            self.tick(time.monotonic())
            await asyncio.sleep(.05)

    def snapshot(self):
        return dict(source="demo", state=self.state, t=self.t, pos=(*self.xy,self.z),
                    speed=self.velocity if self.state in ("running","landing") else 0,
                    events=self.events, stage=self.stage, stages=STAGES,
                    scene=self.scene.model_dump(), revision=self.revision, truck=self.ty,
                    blocked=self.blocked, route=[self.xy,*self.route], trail=[*self.trail,self.xy])
