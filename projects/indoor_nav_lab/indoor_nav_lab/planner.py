"""Small deterministic, four-connected A* planner for indoor occupancy grids."""
from heapq import heappush, heappop
from math import hypot

def inflate(grid, radius=0):
    if not grid or not grid[0] or radius < 0:
        raise ValueError("invalid grid/radius")
    h,w=len(grid),len(grid[0])
    if any(len(row)!=w for row in grid):
        raise ValueError("ragged grid")
    bad={(x,y) for y,row in enumerate(grid) for x,v in enumerate(row) if v<0 or v>=50}
    return {(x,y) for y in range(h) for x in range(w)
            if x<radius or y<radius or x>=w-radius or y>=h-radius
            or any((x+dx,y+dy) in bad for dx in range(-radius,radius+1)
                   for dy in range(-radius,radius+1) if hypot(dx,dy)<=radius)}

def astar(grid,start,goal,radius=0):
    blocked=inflate(grid,radius)
    h,w=len(grid),len(grid[0])
    def valid(p):
        return 0<=p[0]<w and 0<=p[1]<h and p not in blocked
    if not valid(start) or not valid(goal):
        return []
    def heuristic(p): return abs(p[0]-goal[0])+abs(p[1]-goal[1])
    q=[(heuristic(start),0,start)]
    cost={start:0}
    prev={}
    while q:
        _,g,p=heappop(q)
        if g != cost[p]: continue
        if p==goal:
            path=[p]
            while p!=start:
                p=prev[p];path.append(p)
            return list(reversed(path))
        for dx,dy in ((1,0),(0,1),(-1,0),(0,-1)):
            n=(p[0]+dx,p[1]+dy)
            if valid(n) and g+1<cost.get(n,float("inf")):
                cost[n]=g+1;prev[n]=p
                heappush(q,(g+1+heuristic(n),g+1,n))
    return []

def plan_if_fresh(grid,start,goal,map_age,pose_age,timeout=1.0,radius=0):
    """Empty path signals a hold, never a fallback to an old route."""
    if not (0<=map_age<=timeout and 0<=pose_age<=timeout):
        return [],"stale_input"
    path=astar(grid,start,goal,radius)
    return path, "route" if path else "no_route"
