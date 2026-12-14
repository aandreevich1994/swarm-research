import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/swarm_tools/scripts"))
from survey_log import SurveyLog


class SurveyLogTests(unittest.TestCase):
    def test_repeated_frames_and_two_observers(self):
        agents = [{"id": ident, "spawn": [x, 0, 0]} for ident, x in [("a", 0), ("b", 2)]]
        route = [{"offset_ned": p} for p in [[0, 0, -3], [0, 0, -3], [2, 0, -3], [0, 0, -3]]]
        scenario = {"allocation": "survey", "survey": {"east_m": [0, 2], "north_m": [0, 2]},
                    "routes": {"a": route, "b": route}}
        with tempfile.TemporaryDirectory() as tmp:
            log = SurveyLog(Path(tmp), scenario, {"agents": agents})
            for t, ident in enumerate(["a", "a", "b"]):
                log.frame(ident, t+1, 1, 1, 3, 0, 2)
            result = log.close()
            records = [json.loads(s) for s in (Path(tmp)/"survey.jsonl").read_text().splitlines()]
        self.assertEqual([r["task_id"] for r in records if r["event"]=="task_assigned"], ["lane_1", "lane_2"])
        self.assertEqual([len(r["new_cells"]) for r in records if r["event"]=="camera_frame"], [8,0,0])
        self.assertEqual(result["coverage_pct"], 100)
        self.assertEqual(result["observed_by_multiple_agents_m2"], 8)
        self.assertEqual(result["agents"]["a"]["frames"], 2)
