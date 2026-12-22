"""Discrete-cell experiment, not robot dynamics or Gazebo."""
import argparse,json
from .planner import plan_if_fresh,inflate

def run(case):
    grid=[[0]*14 for _ in range(10)]
    for y in range(9): grid[y][6]=100
    start,goal=(1,1),(12,1)
    if case=="blocked":
        grid[9][6]=100
    pos=start
    holds=steps=collisions=replans=0
    history=[]
    for tick in range(100):
        if pos==goal:break
        if case=="dynamic" and tick==3: grid[9][6]=100;grid[3][6]=0
        stale=case=="sensor_dropout" and 3<=tick<=7
        # Both snapshot and position ages are synthetic elapsed seconds.
        path,status=plan_if_fresh(grid,pos,goal,2.0 if stale else 0,0)
        replans+=1
        if not path:
            holds+=1
            history.append(status)
            if status=="no_route":break
            continue
        nxt=path[1]
        if nxt in inflate(grid): collisions+=1;break
        pos=nxt;steps+=1
        history.append(status)
    return dict(case=case,goal_reached=pos==goal,steps=steps,hold_ticks=holds,
                collisions=collisions,replan_attempts=replans,
                stale_holds=history.count("stale_input"),no_route_holds=history.count("no_route"))
def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--json",action="store_true")
    args=parser.parse_args()
    rows=[run(case) for case in ("nominal","dynamic","sensor_dropout","blocked")]
    print(json.dumps(rows,indent=2))
if __name__=="__main__":main()
