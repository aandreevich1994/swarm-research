import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/swarm_tools/scripts'))
from local_avoidance import decision,direction,closest

class PolicyTests(unittest.TestCase):
    def test_closest(self):
        self.assertAlmostEqual(closest((-5,0),(1,0),(0,-5),(0,1),10)[0],0)
    def run_crossing(self, starts, goals, enabled=True):
        p=[list(x) for x in starts]; v=[(0,0,0)]*len(p); waits=[0]*len(p); md=100
        for k in range(800):
            t=k*.1; msgs={str(i):dict(position_ned=x[:],velocity_ned=v[i],goal_ned=goals[i],phase='MOVING' if math.dist(x,goals[i])>.1 else 'ARRIVED',sampled_at_s=t) for i,x in enumerate(p)}
            blocks=[decision(str(i),x,goals[i],{j:m for j,m in msgs.items() if j!=str(i)},t) if enabled else None for i,x in enumerate(p)]
            v=[(*direction(x,goals[i]),0) if b is None else (0,0,0) for i,(x,b) in enumerate(zip(p,blocks))]
            for i,x in enumerate(p):
                waits[i]+=blocks[i] is not None
                for j in range(2): x[j]+=v[i][j]*.1
            md=min(md,*[math.dist(a,b) for i,a in enumerate(p) for b in p[i+1:]])
            if all(math.dist(x,g)<.15 for x,g in zip(p,goals)): return md,waits
        self.fail('did not finish')
    def test_crossing_and_control(self):
        starts=[(-7,0,-3),(0,-7,-3)]; goals=[(7,0,-3),(0,7,-3)]
        d,w=self.run_crossing(starts,goals); self.assertGreaterEqual(d,2.5);self.assertGreater(w[1],0);self.assertEqual(w[0],0)
        d,_=self.run_crossing(starts,goals,False);self.assertLess(d,.2)
    def test_changed_start_changes_order(self):
        d,w=self.run_crossing([(-8,0,-3),(0,-6,-3)],[(8,0,-3),(0,8,-3)])
        self.assertGreaterEqual(d,2.5);self.assertGreater(w[0],0);self.assertEqual(w[1],0)
    def test_three(self):
        d,w=self.run_crossing([(-7,0,-3),(0,-7,-3),(7,7,-3)],[(7,0,-3),(0,7,-3),(-7,-7,-3)])
        self.assertGreaterEqual(d,2.5)
