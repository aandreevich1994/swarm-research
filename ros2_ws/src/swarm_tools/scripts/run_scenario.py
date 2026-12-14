#!/usr/bin/env python3
"""Run a single PX4 v1.16 SITL mission from a JSON scenario (ROS 2 Jazzy).

Position coordinates are PX4 local NED: +x north, +y east, +z down.
The controller emits OffboardControlMode and TrajectorySetpoint at 10Hz.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus, VehicleCommandAck)

SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


def stamp_us():
    return time.time_ns() // 1000


def validate(cfg):
    if cfg.get('version') != 1:
        raise ValueError('scenario.version must equal 1')
    mission = cfg.get('mission', {})
    if mission.get('type') != 'waypoints':
        raise ValueError('Only mission.type=waypoints is implemented')
    points = mission.get('points', [])
    if not points:
        raise ValueError('mission.points must not be empty')
    for i, p in enumerate(points):
        if not (isinstance(p.get('ned'), list) and len(p['ned']) == 3 and
                all(isinstance(v, (int, float)) and math.isfinite(v) for v in p['ned'])):
            raise ValueError(f'points[{i}].ned must be three finite numbers')
        if p['ned'][2] > -0.5:
            raise ValueError('Every target must be at least 0.5 m above local origin (negative NED z)')
    for key, default in [('tolerance_m', 0.45), ('hold_s', 2.0), ('timeout_s', 45.0)]:
        if float(mission.get(key, default)) <= 0:
            raise ValueError(f'mission.{key} must be positive')
    if cfg.get('world', 'swarm_test') not in ('swarm_test','swarm_field'):
        raise ValueError('Unsupported world')
    if cfg.get('vehicle', 'x500_0') != 'x500_0':
        raise ValueError('Only vehicle x500_0 is supported by this prototype')


class Mission(Node):
    def __init__(self, cfg, output_dir):
        super().__init__('swarm_scenario_runner')
        self.cfg = cfg
        self.m = cfg['mission']
        self.points = self.m['points']
        self.tol = float(self.m.get('tolerance_m', 0.45))
        self.hold = float(self.m.get('hold_s', 2.0))
        self.wp_timeout = float(self.m.get('timeout_s', 45.0))
        self.output_dir = output_dir
        self.position = None
        self.status = None
        self.last_position = 0.0
        self.phase = 'WAIT_TELEMETRY'
        self.phase_start = time.monotonic()
        self.goal = None
        self.index = 0
        self.inside_since = None
        self.last_request = 0.0
        self.started = time.monotonic()
        self.done = False
        self.failed = False
        self.request_count = 0
        self.tick_count = 0
        self.last_log = 0.0
        self.last_ack = None
        self.events = open(output_dir / 'events.csv', 'w', encoding='utf-8', newline='')
        self.eventwriter = csv.writer(self.events)
        self.eventwriter.writerow(['wall_utc', 'elapsed_s', 'event', 'detail'])
        self.track = open(output_dir / 'trajectory.csv', 'w', encoding='utf-8', newline='')
        self.trackwriter = csv.writer(self.track)
        self.trackwriter.writerow(['elapsed_s', 'phase', 'x_north_m', 'y_east_m', 'z_down_m', 'vx_mps', 'vy_mps', 'vz_mps', 'goal_x', 'goal_y', 'goal_z'])
        self.cmd = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.ctrl = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.sp = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.on_position, SENSOR_QOS)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, SENSOR_QOS)
        self.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack', self.on_ack, SENSOR_QOS)
        self.create_timer(0.1, self.tick)
        self.event('start', cfg.get('name', 'unnamed'))

    def event(self, name, detail=''):
        self.eventwriter.writerow([datetime.now(timezone.utc).isoformat(), round(time.monotonic()-self.started, 3), name, detail])
        self.events.flush()
        self.get_logger().info(f'{name}: {detail}')

    def change(self, phase):
        self.phase = phase
        self.phase_start = time.monotonic()
        self.inside_since = None
        self.event('phase', phase)

    def on_position(self, msg):
        self.position = msg
        self.last_position = time.monotonic()

    def on_status(self, msg):
        self.status = msg

    def on_ack(self, msg):
        self.last_ack = msg
        self.event('command_ack', f'command={msg.command} result={msg.result}')

    def send_command(self, command, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.timestamp = stamp_us()
        m.command = command
        m.param1 = float(p1)
        m.param2 = float(p2)
        m.target_system = 1
        m.target_component = 1
        m.source_system = 1
        m.source_component = 191
        m.from_external = True
        self.cmd.publish(m)
        self.event('command_sent', f'{command} p1={p1} p2={p2}')

    def offboard_setpoint(self):
        if self.goal is None:
            return
        m = OffboardControlMode()
        m.timestamp = stamp_us()
        m.position = True
        m.velocity = m.acceleration = m.attitude = m.body_rate = False
        self.ctrl.publish(m)
        p = TrajectorySetpoint()
        p.timestamp = stamp_us()
        p.position = [float(v) for v in self.goal]
        p.velocity = [float('nan')] * 3
        p.acceleration = [float('nan')] * 3
        p.yaw = float('nan')
        p.yawspeed = float('nan')
        self.sp.publish(p)

    def fail(self, reason):
        self.failed = True
        self.event('failure', reason)
        if self.status is not None and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED:
            self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.change('LAND_FAILSAFE')
        else:
            self.done = True

    def tick(self):
        if self.done:
            return
        now = time.monotonic()
        if now - self.last_log >= 0.2 and self.position is not None:
            p = self.position
            self.trackwriter.writerow([round(now-self.started, 3), self.phase, p.x, p.y, p.z, p.vx, p.vy, p.vz, *(self.goal or ('', '', ''))])
            self.track.flush()
            self.last_log = now
        if self.phase == 'WAIT_TELEMETRY':
            if self.position is not None and self.status is not None and self.position.xy_valid and self.position.z_valid and self.position.v_xy_valid:
                if self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED:
                    return self.fail('Vehicle is already armed. Start from disarmed state.')
                self.goal = [float(v) for v in self.points[0]['ned']]
                self.change('PREROLL')
            elif now - self.phase_start > 15:
                self.fail('No valid fresh telemetry or vehicle status within 15s')
            return
        if self.position is None or now-self.last_position > 2.0:
            return self.fail('Lost position telemetry for >2s')
        if self.phase not in ('LAND', 'LAND_FAILSAFE'):
            self.offboard_setpoint()  # 10 Hz heartbeat and stable position target
        if self.phase == 'PREROLL':
            if now-self.phase_start >= 2.0:
                self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
                self.change('WAIT_OFFBOARD')
        elif self.phase == 'WAIT_OFFBOARD':
            if self.status and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
                self.change('WAIT_ARM')
            elif now-self.phase_start > 6:
                self.fail('Offboard mode not confirmed')
        elif self.phase == 'WAIT_ARM':
            if self.status and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED:
                self.change('WAYPOINT')
            elif now-self.phase_start > 8:
                self.fail('Arm not confirmed')
        elif self.phase == 'WAYPOINT':
            if not self.status or self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                return self.fail('Unexpected disarm before mission completion')
            if self.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                return self.fail('Offboard mode lost')
            p = self.position
            distance = math.dist((p.x, p.y, p.z), self.goal)
            if distance <= self.tol:
                if self.inside_since is None:
                    self.inside_since = now
                elif now-self.inside_since >= self.hold:
                    self.event('waypoint_reached', f'index={self.index} distance={distance:.3f}m')
                    self.index += 1
                    if self.index >= len(self.points):
                        self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                        self.change('LAND')
                    else:
                        self.goal = [float(v) for v in self.points[self.index]['ned']]
                        self.change('WAYPOINT')
            else:
                self.inside_since = None
            if now - self.phase_start > self.wp_timeout:
                self.fail(f'Waypoint {self.index} timeout, distance={distance:.2f}m')
        elif self.phase in ('LAND', 'LAND_FAILSAFE'):
            if self.status and self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                self.event('landed_disarmed', self.phase)
                self.done = True
            elif now-self.phase_start > 45:
                self.event('landing_timeout', 'Check Gazebo/QGroundControl; landing not confirmed')
                self.failed = True
                self.done = True
        if now-self.started > 300:
            self.fail('Global mission timeout')

    def close(self):
        self.events.close()
        self.track.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', required=True)
    parser.add_argument('--results', default='/workspace/ros2_ws/experiments/results')
    parser.add_argument('--execute', action='store_true', help='Actually send commands to PX4')
    args = parser.parse_args()
    cfg = json.loads(Path(args.scenario).read_text(encoding='utf-8'))
    validate(cfg)
    world=os.environ.get('SWARM_WORLD','swarm_test')
    if world not in ('swarm_test','swarm_field') or cfg.get('world','swarm_test') not in ('swarm_test',world):
        raise ValueError('Scenario incompatible with active world')
    cfg['world']=world
    print(json.dumps(cfg, indent=2, ensure_ascii=False))
    if not args.execute:
        print('DRY RUN: valid scenario; no commands sent. Add --execute to fly in SITL.')
        return 0
    output_dir = Path(args.results) / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ') + '_' + cfg.get('name', 'scenario'))
    output_dir.mkdir(parents=True, exist_ok=False)
    (output_dir/'scenario.json').write_text(json.dumps(cfg, indent=2, ensure_ascii=False), encoding='utf-8')
    rclpy.init()
    node = Mission(cfg, output_dir)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.15)
    except KeyboardInterrupt:
        node.fail('Operator interrupted mission')
        deadline = time.monotonic()+45
        while rclpy.ok() and not node.done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.15)
    finally:
        result = {'success': node.done and not node.failed, 'scenario': cfg.get('name'), 'completed_waypoints': node.index, 'total_waypoints': len(node.points)}
        (output_dir/'summary.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        node.close()
        node.destroy_node()
        rclpy.shutdown()
        print(f'Results: {output_dir}')
        print(f'Result: {result}')
    return 0 if result['success'] else 1


if __name__ == '__main__':
    sys.exit(main())
