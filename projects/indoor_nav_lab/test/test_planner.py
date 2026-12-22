import unittest
from indoor_nav_lab.planner import astar,inflate,plan_if_fresh
from indoor_nav_lab.benchmark import run

class Tests(unittest.TestCase):
    def test_shortest(self):
        self.assertEqual(len(astar([[0]*4 for _ in range(4)],(0,0),(3,3))),7)
    def test_obstacle(self):
        grid=[[0,100,0],[0,0,0]]
        self.assertEqual(len(astar(grid,(0,0),(2,0))),5)
    def test_unknown(self):
        self.assertEqual(astar([[0,-1,0]],(0,0),(2,0)),[])
    def test_inflation(self):
        grid=[[0]*5 for _ in range(5)];grid[2][2]=100
        self.assertIn((2,3),inflate(grid,1))
        self.assertIn((0,2),inflate(grid,1))
    def test_stale_map(self):
        self.assertEqual(plan_if_fresh([[0,0]],(0,0),(1,0),2,0),([],"stale_input"))
    def test_stale_pose(self):
        self.assertEqual(plan_if_fresh([[0,0]],(0,0),(1,0),0,2),([],"stale_input"))
    def test_bad_grid(self):
        with self.assertRaises(ValueError):astar([[0],[0,0]],(0,0),(0,0))
    def test_nominal_dynamic(self):
        for case in ("nominal","dynamic"):
            result=run(case);self.assertTrue(result["goal_reached"]);self.assertEqual(result["collisions"],0)
        self.assertLess(run("dynamic")["steps"],run("nominal")["steps"])
    def test_dropout(self):
        r=run("sensor_dropout")
        self.assertTrue(r["goal_reached"]);self.assertEqual(r["stale_holds"],5)
        self.assertEqual(r["steps"],run("nominal")["steps"]);self.assertEqual(r["collisions"],0)
    def test_blocked(self):
        r=run("blocked")
        self.assertFalse(r["goal_reached"]);self.assertEqual(r["no_route_holds"],1);self.assertEqual(r["steps"],0)
