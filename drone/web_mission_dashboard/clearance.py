"""Closed segment tests for the warehouse planner and simulation."""
import math
from collections import defaultdict
from functools import lru_cache


def hits_box(a, b, bounds):
    lo, hi = 0., 1.
    for start,end,left,right in zip(a,b,bounds[:2],bounds[2:]):
        delta = end-start
        if abs(delta) < 1e-12:
            if start < left-1e-10 or start > right+1e-10:
                return False
        else:
            t,u = (left-start)/delta, (right-start)/delta
            lo,hi = max(lo,min(t,u)),min(hi,max(t,u))
            if lo > hi+1e-10:
                return False
    return True


def distance2(p,a,b):
    x,y = p[0]-a[0],p[1]-a[1]
    u,v = b[0]-a[0],b[1]-a[1]
    t = max(0.,min(1.,(x*u+y*v)/(u*u+v*v or 1.)))
    return (x-t*u)**2+(y-t*v)**2


def close_edges(a,b,c,d,r):
    def side(p,q,s):
        return (q[0]-p[0])*(s[1]-p[1])-(q[1]-p[1])*(s[0]-p[0])
    if side(a,b,c)*side(a,b,d)<0 and side(c,d,a)*side(c,d,b)<0:
        return True
    return min(distance2(a,c,d),distance2(b,c,d),
               distance2(c,a,b),distance2(d,a,b)) <= r*r+1e-10


def inside(point, poly):
    x,y = point
    odd = False
    for (a,b),(c,d) in zip(poly,poly[1:]+poly[:1]):
        if (b>y)!=(d>y) and x < (c-a)*(y-b)/(d-b)+a:
            odd = not odd
    return odd


def bins(p,q):
    # A segment can cross several bins after merging straight grid runs.
    for i in range(math.floor(min(p[0],q[0])), math.floor(max(p[0],q[0]))+1):
        for j in range(math.floor(min(p[1],q[1])), math.floor(max(p[1],q[1]))+1):
            yield i,j


def box_test(corners):
    a,b,_,d = corners
    axes = [(p[0]-a[0],p[1]-a[1]) for p in (b,d)]
    bounds = (0.,0.,*(x*x+y*y for x,y in axes))

    def local(point):
        return tuple((point[0]-a[0])*x+(point[1]-a[1])*y for x,y in axes)

    return lambda p,q: hits_box(local(p),local(q),bounds)


def polygon_test(poly, margin):
    edges = list(zip(poly,poly[1:]+poly[:1]))

    def blocked(p,q):
        if inside(p,poly):
            return True
        if p == q:
            return any(distance2(p,a,b) <= margin**2+1e-10 for a,b in edges)
        return any(close_edges(p,q,a,b,margin) for a,b in edges)
    return blocked


class StaticMap:
    """Index immutable scene geometry once, independent of the moving forklift."""
    def __init__(self, scene, margin):
        index = defaultdict(set)

        def add(points, pad, test):
            x,y = zip(*points)
            pad += 1e-8
            for cell in bins((min(x)-pad,min(y)-pad),(max(x)+pad,max(y)+pad)):
                index[cell].add(test)

        for obj in scene.obstacles:
            corners = obj.corners(margin)
            add(corners,0.,box_test(corners))
        for poly in scene.polygons():
            add(poly,margin,polygon_test(poly,margin))

        @lru_cache(maxsize=8192)
        def clear(p,q):
            candidates = set()
            for cell in bins(p,q):
                candidates.update(index.get(cell,()))
            return not any(test(p,q) for test in candidates)
        self.clear = clear
        self.blocked = None

    def cells(self):
        if self.blocked is None:
            self.blocked = {(i,j) for i in range(1,44) for j in range(1,20)
                            for p in [(i/2,j/2)] if not self.clear(p,p)}
        return self.blocked

    def prepare(self):
        # Precompute the static part of A* off the HTTP/mission event loop.
        blocked = self.cells()
        for i in range(1,44):
            for j in range(1,20):
                if (i,j) in blocked:
                    continue
                for u,v in ((i+1,j),(i,j+1)):
                    if u<=43 and v<=19 and (u,v) not in blocked:
                        self.clear((i/2,j/2),(u/2,v/2))
        return self
