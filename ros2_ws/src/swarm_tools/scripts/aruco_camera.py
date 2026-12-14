"""Read ROS 2 camera frames and optionally bridge the PX4 SITL camera."""
import json
from pathlib import Path
import subprocess
import tempfile
import time

from aruco import ArucoDetector, MAX_AGE_S


class MissionCameras:
    def __init__(self, node, topics, on_markers, on_frame=None):
        from cv_bridge import CvBridge
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Image

        self.node = node
        self.detector = ArucoDetector()
        self.detector.cv2.setNumThreads(1)
        self.bridge = CvBridge()
        self.topics = topics
        self.on_markers = on_markers
        self.on_frame = on_frame
        self.latest = {}
        self.last_attempt = {}
        self.errors = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [
            node.create_subscription(Image, topic, lambda msg, agent=agent: self.receive(agent, msg), qos)
            for agent, topic in topics.items()
        ]

    def receive(self, agent, msg):
        now = time.monotonic()
        if now - self.last_attempt.get(agent, float('-inf')) < 0.2:
            return
        self.last_attempt[agent] = now
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            ids = self.detector.ids(image)
        except Exception as exc:
            if agent not in self.errors:
                self.node.get_logger().warning(f'ArUco {agent}: {exc}')
            self.errors[agent] = str(exc)
            self.latest.pop(agent, None)
            return
        previous = self.fresh_frame(agent, now)
        self.latest[agent] = (now, ids)
        self.errors.pop(agent, None)
        if ids and (previous is None or ids != previous[1]):
            self.on_markers(agent, sorted(ids))
        if self.on_frame:
            self.on_frame(agent, ids)

    def ready(self, now):
        return all(self.fresh_frame(agent, now) is not None for agent in self.topics)

    def fresh_frame(self, agent, now):
        frame = self.latest.get(agent)
        return frame if frame and 0 <= now - frame[0] <= MAX_AGE_S else None

    def confirms(self, agent, marker_id, since, now):
        frame = self.fresh_frame(agent, now)
        return frame is not None and frame[0] >= since and marker_id in frame[1]


def gazebo_image_bridges(world, fleet, topics):
    return [
        dict(
            gz_topic_name=f'/world/{world}/model/x500_mono_cam_down_{index}/link/camera_link/sensor/imager/image',
            ros_topic_name=topics[agent['id']],
            gz_type_name='gz.msgs.Image',
            ros_type_name='sensor_msgs/msg/Image',
            direction='GZ_TO_ROS',
        )
        for index, agent in enumerate(fleet['agents']) if agent['id'] in topics
    ]


def start_gazebo_bridge(config):
    # JSON is valid YAML and preserves the one-way mappings and topic names.
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as handle:
        json.dump(config, handle)
    config_path = Path(handle.name)
    try:
        process = subprocess.Popen([
            '/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge',
            '--ros-args', '-p', f'config_file:={config_path}', '-r', '__node:=swarm_aruco_bridge',
        ])
    except OSError as exc:
        config_path.unlink()
        raise RuntimeError('Install the updated ROS 2 image to use the Gazebo camera bridge') from exc
    return process, config_path


def stop_gazebo_bridge(process, config_path):
    try:
        if process.poll() is None:
            process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    finally:
        config_path.unlink(missing_ok=True)
