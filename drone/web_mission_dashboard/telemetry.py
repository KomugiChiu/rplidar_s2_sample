"""Bounded local mission recording and on-demand dashboard process statistics."""
import math
import time
from collections import deque
from pathlib import Path
from uuid import uuid4

from clearance import distance2


class ProcessStats:
    def __init__(self):
        self.last = time.monotonic()
        self.cpu = time.process_time()
        self.values = {}

    def read(self):
        now = time.monotonic()
        elapsed = now - self.last
        if elapsed >= .5 or not self.values:
            cpu = time.process_time()
            usage = round(100*(cpu-self.cpu)/elapsed, 1) if elapsed >= .1 else None
            self.last, self.cpu = now, cpu
            try:
                status = Path('/proc/self/status').read_text()
                rss = int(status.split('VmRSS:')[1].split()[0])
            except (OSError, ValueError, IndexError):
                rss = None
            self.values = dict(cpu=usage, rss=round(rss/1024,1) if rss is not None else None)
        return self.values


def layout(demo):
    shapes = [dict(kind=o.kind,points=o.corners()) for o in demo.scene.obstacles]
    shapes.extend(dict(kind='zone',points=p) for p in demo.scene.polygons())
    return dict(shapes=shapes,points=demo.points)


class Recorder:
    """Keep static geometry once per revision. Never send recordings on the main WS."""
    def __init__(self, capacity=6000, max_scenes=32):
        self.session = uuid4().hex
        self.capacity, self.max_scenes = capacity, max_scenes
        self.frames = deque()
        self.scenes = {}
        self.enabled = True
        self.gap = False
        self.serial = 0
        self.last_key = None

    def switch(self, demo, enabled):
        if self.enabled == enabled:
            return
        self.enabled = enabled
        self.last_key = None
        self.gap = enabled
        if enabled:
            self.capture(demo)

    def capture(self, demo):
        if not self.enabled:
            return
        key = demo.revision, demo.phase, demo.stage
        last = self.frames[-1] if self.frames else None
        if last and key == self.last_key and demo.t-last['t'] < .099:
            return
        self.last_key = key
        if demo.revision not in self.scenes:
            self.scenes[demo.revision] = layout(demo)
            self.edges = []
            for shape in self.scenes[demo.revision]['shapes']:
                points = shape['points']
                self.edges.extend(zip(points,points[1:]+points[:1]))

        # Centre-to-footprint distance in XY, before the planner's safety margin.
        x,y = demo.xy
        gap2 = max(0.,abs(x-11.)-.75)**2 + max(0.,abs(y-demo.ty)-1.25)**2
        for a,b in self.edges:
            gap2 = min(gap2,distance2(demo.xy,a,b))
        velocity = demo.rates[:3]
        dt = demo.t-last['t'] if last else 0.
        acceleration = math.dist(velocity,self.velocity)/dt if dt>1e-6 and not self.gap else None
        self.velocity = velocity
        self.serial += 1
        self.frames.append(dict(id=self.serial,t=demo.t,rev=demo.revision,phase=demo.phase,
                                stage=demo.stages[demo.stage],pos=(*demo.xy,demo.z),
                                speed=demo.velocity,acc=acceleration,yaw=demo.yaw,
                                gap=math.sqrt(gap2),truck=demo.ty, resumed=self.gap))
        self.gap = False
        while len(self.frames)>self.capacity or len(self.scenes)>self.max_scenes:
            old = self.frames.popleft()
            if old['rev'] != self.frames[0]['rev']:
                del self.scenes[old['rev']]

    def read(self, session, after):
        first = self.frames[0]['id'] if self.frames else 1
        reset = session != self.session or not first-1 <= after <= self.serial
        if reset:
            after = first-1
        # Only walk the new tail on successive polls.
        frames = []
        for frame in reversed(self.frames):
            if frame['id'] <= after:
                break
            frames.append(frame)
        frames.reverse()
        revisions = {frame['rev'] for frame in frames}
        if not reset and after >= first:
            revisions.discard(self.frames[after-first]['rev'])
        return dict(enabled=self.enabled,session=self.session,reset=reset,first=first,frames=frames,
                    scenes={rev:self.scenes[rev] for rev in revisions})
