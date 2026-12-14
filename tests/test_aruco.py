"""Verify the demo's image geometry and the camera-to-agent mapping."""
import json
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/swarm_tools/scripts'))
sys.path.insert(0, str(ROOT / 'app'))

from aruco import ArucoDetector, vision_config
from aruco_camera import gazebo_image_bridges
from mission_pads import marker_visuals


class ArucoTests(unittest.TestCase):
    def test_demo_camera_bridge_uses_original_px4_instance_index(self):
        scenario = json.loads((ROOT / 'ros2_ws/experiments/scenarios/aruco_pads.json').read_text())
        fleet = json.loads((ROOT / 'library/fleets/default.json').read_text())
        source, topics = vision_config(scenario)
        self.assertEqual(source, 'gazebo')
        self.assertEqual(len(topics), 3)
        bridge = gazebo_image_bridges('swarm_test', fleet, {'drone_2': topics['drone_2']})[0]
        self.assertEqual(bridge['ros_topic_name'], '/drone_2/camera/image_raw')
        self.assertEqual(bridge['gz_topic_name'],
                         '/world/swarm_test/model/x500_mono_cam_down_1/link/camera_link/sensor/imager/image')

    def test_opencv_recognizes_the_rendered_marker_geometry(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.skipTest('OpenCV is installed in the ROS container')
        detector = ArucoDetector()
        for marker_id in (0, 7, 12, 23, 49):
            template = np.full((8, 8), 255, dtype=np.uint8)
            visuals = ET.fromstring('<visuals>' + marker_visuals(detector.grid(marker_id)) + '</visuals>')
            for visual in visuals:
                x, y, *_ = map(float, visual.findtext('pose').split())
                row, col = round(2.5 - y / .2), round(2.5 + x / .2)
                template[row + 1, col + 1] = 0
            image = cv2.resize(template, (400, 400), interpolation=cv2.INTER_NEAREST)
            self.assertEqual(detector.ids(image), {marker_id})
        self.assertEqual(detector.ids(np.full((400, 400), 255, dtype=np.uint8)), set())
