import json
import sys
import tempfile
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/swarm_tools/scripts'))
from swarm_agents import AgentState, SwarmManager, validate_config

class ChannelTests(unittest.TestCase):
    def test_observation_only_visible_after_delivery(self):
        with tempfile.TemporaryDirectory() as directory:
            m = SwarmManager(['a','b'], dict(latency_ms=300, jitter_ms=0, loss_probability=0), Path(directory))
            states = {i: AgentState(i,(0,0,0),(0,0,0),'MOVING',1,0,
                                    found_marker=23 if i=='a' else None) for i in 'ab'}
            m.tick(0, states)
            self.assertFalse(m.agents['b'].neighbors)
            m.tick(.4, states)
            self.assertEqual(m.agents['b'].neighbors['a']['found_marker'], 23)
            m.close()
    def run_channel(self, ids, positions, **config):
        with tempfile.TemporaryDirectory() as directory:
            m=SwarmManager(ids,dict(period_s=1,latency_ms=0,jitter_ms=0,loss_probability=0,**config),Path(directory))
            states={i:AgentState(i,p,(0,0,0),'TEST',0,0) for i,p in zip(ids,positions)}
            m.tick(0,states); m.tick(.5,states)
            result=m.close()
            self.assertEqual(result['attempted'],sum(result[k] for k in ('delivered','out_of_range','random_loss','expired','pending_at_end','unavailable')))
            return result
    def test_radius(self):
        r=self.run_channel(['a','b','c'],[(0,0,0),(5,0,0),(50,0,0)],range_m=10)
        self.assertEqual((r['attempted'],r['delivered'],r['out_of_range']),(6,2,4))
    def test_single(self):
        r=self.run_channel(['a'],[(0,0,0)])
        self.assertEqual(r['attempted'],0); self.assertIsNone(r['delivery_ratio'])
    def test_ring(self):
        r=self.run_channel(list('abcd'),[(i,0,0) for i in range(4)],topology='ring')
        self.assertEqual(r['delivered'],8); self.assertEqual(r['neighbors']['a'],['b','d'])
    def test_loss(self):
        with tempfile.TemporaryDirectory() as directory:
            m=SwarmManager(['a','b'],dict(loss_probability=1),Path(directory))
            m.tick(0,{i:AgentState(i,(0,0,0),(0,0,0),'TEST',0,0) for i in 'ab'})
            self.assertEqual(m.close()['random_loss'],2)
    def test_pending_and_expiry(self):
        for elapsed,expected in [(0.5,'pending_at_end'),(2,'expired')]:
            with tempfile.TemporaryDirectory() as directory:
                m=SwarmManager(['a','b'],dict(latency_ms=1000,jitter_ms=0,loss_probability=0,ttl_s=.2,period_s=10),Path(directory))
                states={i:AgentState(i,(0,0,0),(0,0,0),'TEST',0,0) for i in 'ab'}
                m.tick(0,states);m.tick(elapsed,states)
                self.assertEqual(m.close()[expected],2)
    def test_invalid(self):
        for config in [{'loss_probability':2},{'seed':1.5},{'range_m':float('nan')}]:
            with self.assertRaises(ValueError): validate_config(config)
if __name__=='__main__': unittest.main()
