"""SITL mission lifecycle regression tests using real runner methods, mocked transport."""
import ast, json, math, sys, time, unittest
from pathlib import Path
from types import SimpleNamespace as NS
SCRIPTS=Path(__file__).resolve().parents[1]/'ros2_ws/src/swarm_tools/scripts'
sys.path.insert(0,str(SCRIPTS))
from aruco_camera import MissionCameras
from local_avoidance import decision,direction,landing_blocker,leg_priority

# Extract the actual methods, without importing unavailable ROS/PX4 modules.
source=ast.parse((SCRIPTS/'run_fleet_scenario.py').read_text())
cls=next(n for n in source.body if isinstance(n,ast.ClassDef) and n.name=='FleetMission')
methods={'agent_phase','neighbors','set_blocker','tick_mission','waypoint_marker','shared','search_frame'}
cls=ast.ClassDef(name='Mission',bases=[],keywords=[],decorator_list=[],body=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in methods])
env=dict(json=json,math=math,time=time,decision=decision,direction=direction,landing_blocker=landing_blocker,leg_priority=leg_priority,VehicleStatus=NS(NAVIGATION_STATE_OFFBOARD=14))
exec(compile(ast.fix_missing_locations(ast.Module(body=[cls],type_ignores=[])),str(SCRIPTS/'run_fleet_scenario.py'),'exec'),env)
Mission=env['Mission']

def drone(ident,x):
    d=NS(ident=ident,phase='WAYPOINT',armed=True,armed_seen=True,status=NS(nav_state=14),position=NS(x=x,y=0,z=-3),goal=[10,0,-3],origin=[0,0,0],route=[[0,0,-3],[10,0,-3]],wp_index=1,wp_completed=1,wp_since=0,inside_since=1,blocker=None,command_goal=None,priority=5,wait_s=0,yield_count=0,blocked_since=None,deadlock_reported=False,deadlock_count=0,completed=False,finished_at=None,phase_since=0,events=[])
    d.event=lambda *a:d.events.append(a)
    d.set_phase=lambda phase:setattr(d,'phase',phase)
    d.land=lambda:setattr(d,'phase','LAND')
    return d

class LifecycleTests(unittest.TestCase):
    def test_search_records_first_visual_match_during_sweep(self):
        mission = Mission()
        agent = drone('a', 4)
        mission.drones = [agent]
        mission.cameras = NS(topics={'a': '/a/image'})
        mission.scenario = {'search': {'target_id': 0}}
        mission.search_result = None
        mission.informed = set()
        mission.marker_evidence = {}
        mission.start_time = time.monotonic()
        agent.wp_index = 0
        mission.search_frame('a', {0})
        agent.wp_index = 1
        mission.search_frame('a', {7})
        self.assertIsNone(mission.search_result)
        mission.search_frame('a', {0, 7})
        mission.search_frame('a', {0})
        self.assertEqual(mission.informed, {'a'})
        self.assertEqual(mission.search_result['marker_id'], 0)
        self.assertEqual(len(mission.marker_evidence['a']), 1)
    def test_first_lands_while_second_still_moves(self):
        m=Mission(); a=drone('a',10); b=drone('b',4)
        m.drones=[a,b];m.fleet={'agents':[{'spawn':[0,0,0]},{'spawn':[0,5,0]}]};m.scenario={'avoidance':False,'hold_s':1,'tolerance_m':.35};m.comm=None;m.comm_error=None;m.cameras=None;m.local_rules=None;m.start_time=0;m.last_policy=1;m.done=False;m.abort=lambda why:self.fail(why)
        m.tick_mission(2)
        self.assertEqual(a.phase,'LAND'); self.assertFalse(b.completed);self.assertGreater(b.command_goal[0],4); self.assertFalse(m.done)
        a.armed=False;m.tick_mission(3)
        self.assertEqual(a.phase,'DONE');self.assertEqual(a.finished_at,3);self.assertFalse(m.done)
        b.position.x=10;m.tick_mission(4);m.tick_mission(5)
        self.assertEqual(b.phase,'LAND'); b.armed=False;m.tick_mission(6);self.assertTrue(m.done)
    def test_marker_is_required_and_must_be_fresh_and_from_own_camera(self):
        mission = Mission()
        agent = drone('a', 10)
        mission.drones = [agent]
        mission.fleet = {'agents': [{'spawn': [0, 0, 0]}]}
        mission.scenario = {
            'hold_s': 1, 'tolerance_m': .35,
            'routes': {'a': [{}, {'aruco_id': 7}]},
        }
        mission.cameras = MissionCameras.__new__(MissionCameras)
        mission.cameras.topics = {'a': '/a/image', 'b': '/b/image'}
        mission.cameras.latest = {'a': (.9, {7}), 'b': (1.8, {7})}
        mission.marker_evidence = {}
        mission.local_rules = None
        mission.start_time = 0
        mission.last_policy = 1
        mission.abort = self.fail
        mission.tick_mission(2)
        self.assertFalse(agent.completed)
        mission.cameras.latest['a'] = (2, {12})
        mission.tick_mission(2.1)
        self.assertFalse(agent.completed)
        mission.cameras.latest['a'] = (2.2, {7})
        mission.tick_mission(2.3)
        self.assertTrue(agent.completed)
        self.assertEqual(agent.phase, 'LAND')
        self.assertEqual(mission.marker_evidence['a'][0]['marker_id'], 7)

    def test_landing_clearance(self):
        m=dict(sampled_at_s=1,position_ned=(8,0,-3),velocity_ned=(0,0,0),phase='MOVING')
        self.assertIsNone(landing_blocker((0,0,-3),{'b':m},1))
        m['position_ned']=(1,0,-3)
        self.assertEqual(landing_blocker((0,0,-3),{'b':m},1),'b')
    def test_rank(self):
        a=leg_priority(0,(-7,0),(7,0)); b=leg_priority(0,(0,-6),(0,6));self.assertGreater(a,b)
        msg=dict(sampled_at_s=0,position_ned=(0,-6,-3),velocity_ned=(0,1,0),phase='MOVING',goal_ned=(0,6,-3),priority=b)
        self.assertEqual(decision('a',(-4,0,-3),(7,0,-3),{'b':msg},0,priority=a,horizon=8),'b')
    def test_prolonged_block_logged(self):
        m=Mission();d=drone('a',0)
        m.set_blocker(d,'b',1,.1);m.set_blocker(d,'b',6,.1)
        self.assertEqual(m.agent_phase(d),'BLOCKED');self.assertEqual(d.deadlock_count,1)
        m.set_blocker(d,None,7,.1);self.assertEqual(m.agent_phase(d),'MOVING')
