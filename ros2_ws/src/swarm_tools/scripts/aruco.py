"""OpenCV marker recognition and the JSON contract shared by SITL experiments."""
import argparse
import json
import math
import re

DICTIONARY = 'DICT_4X4_50'
IMAGE_TOPIC = re.compile(r'/(?:[A-Za-z_][A-Za-z0-9_]*/)*[A-Za-z_][A-Za-z0-9_]*')
MAX_AGE_S = 1.0


def valid_id(value):
    return type(value) is int and 0 <= value < 50


def vision_config(scenario):
    """Validate marker requirements and return (source, ROS topic per agent)."""
    routes = scenario.get('routes') or {}
    marked = {}
    for agent_id, route in routes.items():
        for index, point in enumerate(route):
            if 'aruco_id' not in point:
                continue
            if scenario['type'] != 'fleet_mission' or index == 0 or not valid_id(point['aruco_id']):
                raise ValueError(f'{agent_id} point {index}: aruco_id must be 0–49 on a fleet_mission point after takeoff')
            marked[agent_id] = route
    if 'search' in scenario:
        search = scenario['search']
        if (scenario['type'] != 'fleet_mission' or marked or not isinstance(search, dict)
                or set(search) != {'target_id'} or not valid_id(search['target_id'])):
            raise ValueError('search requires a target_id (0–49) and unmarked fleet_mission routes')
        marked = routes
    if 'scene_markers' in scenario:
        markers = scenario['scene_markers']
        if 'search' not in scenario or not isinstance(markers, list) or len(markers) > 50:
            raise ValueError('scene_markers requires a search mission and up to 50 markers')
        for marker in markers:
            if (not isinstance(marker, dict) or not valid_id(marker.get('id'))
                    or not isinstance(marker.get('xy'), list) or len(marker['xy']) != 2
                    or not all(type(v) in (int, float) and math.isfinite(v) and abs(v) <= (100 if scenario.get("world") == "swarm_field" else 15) for v in marker['xy'])):
                raise ValueError('Invalid scene marker ID or Gazebo XY position')
    if not marked:
        if 'aruco' in scenario:
            raise ValueError('aruco configuration requires a waypoint with aruco_id')
        return None, {}
    config = scenario.get('aruco', {})
    if not isinstance(config, dict) or config.keys() - {'source', 'topics'}:
        raise ValueError('aruco accepts source and topics')
    source = config.get('source', 'ros')
    if source not in ('ros', 'gazebo'):
        raise ValueError('aruco.source must be ros or gazebo')
    topics = config.get('topics', {})
    if not isinstance(topics, dict) or topics.keys() - marked.keys():
        raise ValueError('aruco.topics must map marked agents to ROS image topics')
    if source == 'gazebo':
        for agent_id, route in marked.items():
            if any('aruco_id' in point for point in route[:-1]):
                raise ValueError(f'{agent_id}: automatic marker placement is supported on the final pad only')
    resolved = {agent: topics.get(agent, f'/{agent}/camera/image_raw') for agent in marked}
    if any(not isinstance(topic, str) or not IMAGE_TOPIC.fullmatch(topic) for topic in resolved.values()):
        raise ValueError('ArUco camera topics must be absolute ROS 2 topic names')
    if len(set(resolved.values())) != len(resolved):
        raise ValueError('Provide a distinct ArUco camera topic for each agent')
    return source, resolved


class ArucoDetector:
    def __init__(self):
        import cv2

        self.cv2 = cv2
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, DICTIONARY))
        self.detector = cv2.aruco.ArucoDetector(self.dictionary) if hasattr(cv2.aruco, 'ArucoDetector') else None

    def ids(self, image):
        if image.ndim == 3:
            image = self.cv2.cvtColor(image, self.cv2.COLOR_BGR2GRAY)
        if self.detector is None:
            _, ids, _ = self.cv2.aruco.detectMarkers(image, self.dictionary)
        else:
            _, ids, _ = self.detector.detectMarkers(image)
        return set() if ids is None else set(map(int, ids.flatten()))

    def grid(self, marker_id):
        if not valid_id(marker_id):
            raise ValueError('ArUco marker ID must be 0–49')
        if hasattr(self.cv2.aruco, 'generateImageMarker'):
            return self.cv2.aruco.generateImageMarker(self.dictionary, marker_id, 6)
        return self.cv2.aruco.drawMarker(self.dictionary, marker_id, 6)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--image', help='Read an image and print its marker IDs')
    group.add_argument('--grids', type=int, nargs='+', help='Print marker grids as JSON')
    args = parser.parse_args()
    detector = ArucoDetector()
    if args.image:
        image = detector.cv2.imread(args.image)
        if image is None:
            parser.error(f'Cannot read {args.image}')
        print(json.dumps(sorted(detector.ids(image))))
    else:
        print(json.dumps({ident: detector.grid(ident).tolist() for ident in args.grids}))


if __name__ == '__main__':
    main()
