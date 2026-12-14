#!/usr/bin/env python3
"""Swarm Lab v0.5: coordinated, per-namespace PX4 SITL hover mission.

Single ROS 2 executor, independent per-agent streams, target_system=index+1.
Hard rule: do not use on physical aircraft. Only run against known Docker SITL.
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

from aruco import vision_config
from aruco_camera import MissionCameras, gazebo_image_bridges, start_gazebo_bridge, stop_gazebo_bridge
from local_avoidance import direction, leg_priority
from local_rules import select_local_rules
from survey_log import SurveyLog
from planning import resolve_routes
from swarm_agents import AgentState, SwarmManager, validate_config
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus, VehicleCommandAck)

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        history=HistoryPolicy.KEEP_LAST, depth=5)
IDENT = re.compile(r'^[a-z][a-z0-9_]{1,47}$')

def stamp_us():
    return time.time_ns() // 1000


def verify(fleet, scenario):
    if fleet.get('version') != 1 or fleet.get('world') not in ('swarm_test','swarm_field'):
        raise ValueError('Only fleet.version=1 and supported worlds are allowed')
    limit_xy = 100 if fleet.get("world") == "swarm_field" else 15
    max_offset = 200 if limit_xy == 100 else 15
    agents = fleet.get('agents')
    if not isinstance(agents, list) or not 1 <= len(agents) <= 5:
        raise ValueError('Fleet flight requires 1–5 agents')
    ids = set()
    for a in agents:
        if not isinstance(a, dict) or not isinstance(a.get('id'), str) or not IDENT.fullmatch(a['id']):
            raise ValueError('Invalid agent ID')
        if a['id'] in ids or a.get('vehicle') != 'px4_x500':
            raise ValueError('Duplicate agent ID or unsupported profile (requires px4_x500)')
        ids.add(a['id'])
        v = a.get('spawn')
        if not isinstance(v, list) or len(v) != 3 or not all(type(x) in (float, int) and math.isfinite(x) for x in v):
            raise ValueError('Invalid spawn coordinates')
        if any(math.dist(v, b['spawn']) < 2.5 for b in agents[:agents.index(a)]):
            raise ValueError('Spawn locations must be separated by >=2.5m in 3D')
    if scenario.get('version') != 2 or scenario.get('type') not in ('fleet_hover', 'fleet_waypoints', 'fleet_mission'):
        raise ValueError('Supported v2 types: fleet_hover, fleet_waypoints, fleet_mission')
    if scenario.get('world') != fleet['world']:
        raise ValueError('Scenario world does not match fleet world')
    if scenario.get('required_agents') != len(agents):
        raise ValueError(f'Scenario requires {scenario.get("required_agents")} agents; fleet has {len(agents)}')
    if scenario['type'] == 'fleet_hover':
        h = scenario.get('height_m')
        hold = scenario.get('hold_s')
        if type(h) not in (int,float) or not math.isfinite(h) or not 1 <= h <= 5:
            raise ValueError('height_m must be 1–5m')
        if type(hold) not in (int,float) or not math.isfinite(hold) or not 2 <= hold <= 30:
            raise ValueError('hold_s must be 2–30s')
    else:
        routes=scenario.get('routes')
        if not isinstance(routes,dict) or set(routes) != ids:
            raise ValueError('routes must contain exactly all fleet agent IDs')
        hold=scenario.get('hold_s',1.0)
        tolerance=scenario.get('tolerance_m',0.55)
        timeout=scenario.get('waypoint_timeout_s',45)
        if type(hold) not in (int,float) or not math.isfinite(hold) or not 0.5<=hold<=15:
            raise ValueError('hold_s must be 0.5–15s')
        if type(tolerance) not in (int,float) or not math.isfinite(tolerance) or not 0.2<=tolerance<=1:
            raise ValueError('tolerance_m must be 0.2–1m')
        if type(timeout) not in (int,float) or not math.isfinite(timeout) or not 15<=timeout<=90:
            raise ValueError('waypoint_timeout_s must be 15–90s')
        for ident, route in routes.items():
            if not isinstance(route,list) or not 1<=len(route)<=12:
                raise ValueError(f'{ident}: route needs 1–12 waypoints')
            for idx,p in enumerate(route):
                if not isinstance(p,dict) or not isinstance(p.get('offset_ned'),list):
                    raise ValueError(f'{ident} point {idx}: expected offset_ned list')
                xyz=p['offset_ned']
                if len(xyz)!=3 or not all(type(x) in (int,float) and math.isfinite(x) for x in xyz):
                    raise ValueError(f'{ident} point {idx}: invalid offset_ned')
                if abs(xyz[0])>max_offset or abs(xyz[1])>max_offset or not -5<=xyz[2]<=-1:
                    raise ValueError(f'{ident} point {idx}: max horizontal offset={max_offset}m, height=1..5m')
        # Conservative plan check: all waypoints and connecting line segments of
        # different agents must remain >= 2.5m apart in projected Gazebo XY.
        # This assumes aligned N/E directions, not yet calibrated by ground truth.
        def points_on_route(agent):
            spawn=agent['spawn']; route=routes[agent['id']]
            coords=[(spawn[0]+p['offset_ned'][0],spawn[1]+p['offset_ned'][1]) for p in route]
            result=list(coords)
            for a,b in zip(coords,coords[1:]):
                length=math.dist(a,b)
                for k in range(max(1,math.ceil(length/0.2))+1):
                    u=k/max(1,math.ceil(length/0.2))
                    result.append((a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1])))
            return result
        for i,a in enumerate(agents) if scenario['type']=='fleet_waypoints' else []:
            for b in agents[i+1:]:
                A,B=points_on_route(a),points_on_route(b)
                if min(math.dist(x,y) for x in A for y in B) < 2.5:
                    raise ValueError(f'Routes {a["id"]}/{b["id"]} too close in projected XY (<2.5m)')
    if scenario['type']=='fleet_mission':
        if not isinstance(scenario.get('name'),str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}',scenario['name']): raise ValueError('Invalid mission name')
        if type(scenario.get('avoidance')) is not bool:
            raise ValueError('avoidance must be boolean')
        if any(abs(a['spawn'][2])>0.01 for a in agents):
            raise ValueError('Mission requires ground-level spawn')
        pads=[]
        for a in agents:
            r=scenario['routes'][a['id']]; e,n,_=a['spawn']
            if len(r)<2 or max(abs(e),abs(n))>limit_xy: raise ValueError('Mission needs a pad and starts inside map')
            if any(max(abs(e+p['offset_ned'][1]),abs(n+p['offset_ned'][0]))>limit_xy for p in r): raise ValueError('Waypoint outside map')
            if r[0]['offset_ned'] != [0,0,-3]: raise ValueError('First waypoint must be vertical takeoff to 3m')
            if any(p['offset_ned'][2]!=-3 for p in r): raise ValueError('Mission flight height must be 3m')
            x,y,_=r[-1]['offset_ned']; pads.append((e+y,n+x))
        if scenario.get("allocation") != "survey" and any(math.dist(a,b)<3 for i,a in enumerate(pads) for b in pads[i+1:]): raise ValueError('Pads must be >=3m apart')
        if any(math.dist(p,(5,3))<2 for p in pads) and fleet['world']=='swarm_test': raise ValueError('Pad near test obstacle')
        if scenario.get('allocation') != 'survey' and any(math.dist(p,a['spawn'][:2])<2 for p in pads for a in agents): raise ValueError('Pads must be >=2m from starts')
        if scenario.get('spawn_snapshot') != {a['id']:a['spawn'] for a in agents}: raise ValueError('Saved mission starts differ from active fleet; restart or save again')
    if scenario['type'] == 'fleet_hover':
        if 'aruco' in scenario:
            raise ValueError('fleet_hover does not accept ArUco configuration')
    else:
        vision_config(scenario)
    select_local_rules(scenario)
    return agents


class Drone:
    def __init__(self, node, ident, system_id, folder):
        self.node, self.ident, self.system_id = node, ident, system_id
        self.prefix = f'/{ident}/fmu'
        self.position = None
        self.status = None
        self.pos_received = 0.0
        self.status_received = 0.0
        self.last_ack = None
        self.goal = None
        self.command_goal = None
        self.blocker = None
        self.wait_s = 0.0
        self.yield_count = 0
        self.priority = None
        self.blocked_since = None
        self.deadlock_reported = False
        self.deadlock_count = 0
        self.finished_at = None
        self.origin = None
        self.route = []
        self.wp_index = 0
        self.wp_completed = 0
        self.wp_since = 0.0
        self.phase = 'WAIT_TELEMETRY'
        self.phase_since = time.monotonic()
        self.inside_since = None
        self.armed_seen = False
        self.completed = False
        self.failed = False
        self.failure_reason = ''
        folder.mkdir(parents=True, exist_ok=True)
        self.events_file = (folder / 'events.csv').open('w', encoding='utf-8', newline='')
        self.track_file = (folder / 'trajectory.csv').open('w', encoding='utf-8', newline='')
        self.events = csv.writer(self.events_file)
        self.track = csv.writer(self.track_file)
        self.events.writerow(['wall_utc', 'elapsed_s', 'event', 'detail'])
        self.track.writerow(['elapsed_s', 'phase', 'x_north_m', 'y_east_m', 'z_down_m',
                             'vx_mps', 'vy_mps', 'vz_mps', 'goal_x', 'goal_y', 'goal_z'])
        self.cmd_pub = node.create_publisher(VehicleCommand, self.prefix+'/in/vehicle_command', 10)
        self.mode_pub = node.create_publisher(OffboardControlMode, self.prefix+'/in/offboard_control_mode', 10)
        self.sp_pub = node.create_publisher(TrajectorySetpoint, self.prefix+'/in/trajectory_setpoint', 10)
        node.create_subscription(VehicleLocalPosition, self.prefix+'/out/vehicle_local_position', self._position, SENSOR_QOS)
        node.create_subscription(VehicleStatus, self.prefix+'/out/vehicle_status_v1', self._status, SENSOR_QOS)
        node.create_subscription(VehicleCommandAck, self.prefix+'/out/vehicle_command_ack', self._ack, SENSOR_QOS)
        self.event('initialized', f'system_id={system_id} namespace={ident}')

    def event(self, key, detail=''):
        msg = f'{self.ident}: {key} {detail}'
        self.node.get_logger().info(msg)
        self.events.writerow([datetime.now(timezone.utc).isoformat(),
                              round(time.monotonic()-self.node.start_time, 3), key, detail])
        self.events_file.flush()
        self.node.group_event(self.ident, key, detail)

    def set_phase(self, phase):
        self.phase = phase
        self.phase_since = time.monotonic()
        self.event('phase', phase)

    def _position(self, msg):
        self.position = msg
        self.pos_received = time.monotonic()

    def _status(self, msg):
        self.status = msg
        self.status_received = time.monotonic()
        if msg.arming_state == VehicleStatus.ARMING_STATE_ARMED:
            self.armed_seen = True

    def _ack(self, msg):
        self.last_ack = (msg.command, msg.result)
        self.event('command_ack', f'command={msg.command} result={msg.result}')

    @property
    def armed(self):
        return self.status is not None and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def ready(self):
        now = time.monotonic()
        return (self.position is not None and self.status is not None and
                now-self.pos_received < 1.5 and now-self.status_received < 1.5 and
                self.position.xy_valid and self.position.z_valid and self.position.v_xy_valid and
                not self.armed and bool(self.status.pre_flight_checks_pass))

    def readiness_details(self):
        """Describe which prerequisite is actually missing (never arm on partial state)."""
        now = time.monotonic()
        problems = []
        if self.position is None:
            problems.append('no vehicle_local_position')
        else:
            if now - self.pos_received >= 1.5:
                problems.append(f'position stale {now-self.pos_received:.1f}s')
            for flag in ('xy_valid', 'z_valid', 'v_xy_valid'):
                if not getattr(self.position, flag, False):
                    problems.append(f'{flag}=false')
        if self.status is None:
            problems.append('no vehicle_status')
        else:
            if now - self.status_received >= 1.5:
                problems.append(f'status stale {now-self.status_received:.1f}s')
            if self.armed:
                problems.append('already armed')
            if not self.status.pre_flight_checks_pass:
                problems.append('pre_flight_checks_pass=false')
        return ', '.join(problems) or 'ready'

    def command(self, cmd, p1=0., p2=0.):
        m = VehicleCommand()
        m.timestamp = stamp_us()
        m.command = cmd
        m.param1 = float(p1)
        m.param2 = float(p2)
        m.target_system = self.system_id
        m.target_component = 1
        m.source_system = 255  # companion sender, not an additional PX4 system
        m.source_component = 191
        m.from_external = True
        self.cmd_pub.publish(m)
        self.event('command_sent', f'{cmd} target_system={self.system_id} p1={p1} p2={p2}')

    def heartbeat(self):
        if self.goal is None:
            return
        m = OffboardControlMode()
        m.timestamp = stamp_us()
        m.position = True
        m.velocity = m.acceleration = m.attitude = m.body_rate = False
        self.mode_pub.publish(m)
        p = TrajectorySetpoint()
        p.timestamp = stamp_us()
        p.position = [float(v) for v in (self.command_goal or self.goal)]
        p.velocity = [float('nan')]*3
        p.acceleration = [float('nan')]*3
        p.yaw = float('nan')
        if self.position is not None and self.phase == 'WAYPOINT' and not self.blocker:
            dn, de = self.goal[0]-self.position.x, self.goal[1]-self.position.y
            if math.hypot(dn, de) > 0.5:
                p.yaw = math.atan2(de, dn)
        p.yawspeed = float('nan')
        self.sp_pub.publish(p)

    def sample(self):
        if self.position is None:
            return
        p = self.position
        self.track.writerow([round(time.monotonic()-self.node.start_time, 3), self.phase,
                             p.x, p.y, p.z, p.vx, p.vy, p.vz, *(self.goal or ('', '', ''))])
        self.track_file.flush()

    def fail(self, reason):
        if not self.failed:
            self.failed = True
            self.failure_reason = reason
            self.event('failure', reason)

    def land(self, reason='LAND'):
        if self.phase in ('LAND', 'LAND_FAILSAFE', 'DONE'):
            return
        if self.armed:
            self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.set_phase(reason)
        else:
            self.completed = True
            self.set_phase('DONE')

    def finish(self):
        data = {'success':self.completed and not self.failed,
                'completed_waypoints':self.wp_completed,
                'total_waypoints':len(self.route), 'phase':self.phase, 'failure_reason':self.failure_reason,
                'armed_seen':self.armed_seen}
        (self.folder/'summary.json').write_text(json.dumps(data, indent=2), encoding='utf-8')
        self.events_file.close()
        self.track_file.close()
        return data


class FleetMission(Node):
    def __init__(self, fleet, scenario, outdir, comm_config=None, image_topics=None):
        super().__init__('swarm_fleet_runner')
        self.start_time = time.monotonic()
        self.fleet = fleet
        self.scenario = scenario
        self.outdir = outdir
        self.is_route = scenario['type'] in ('fleet_waypoints','fleet_mission')
        self.is_mission = scenario['type']=='fleet_mission'
        self.local_rules = select_local_rules(scenario)
        self.marker_evidence = {}
        self.search_result = None
        self.informed = set()
        self.min_separation = None
        self.close_samples = 0
        self.conflicts = 0
        self.was_close = False
        self.last_live = 0.0
        self.last_policy = time.monotonic()
        self.phase = 'WAIT_TELEMETRY'
        self.phase_since = time.monotonic()
        self.abort_reason = None
        self.done = False
        self.launch_origin = None
        self.group_events_file = (outdir/'events.csv').open('w', newline='', encoding='utf-8')
        self.group_events = csv.writer(self.group_events_file)
        self.group_events.writerow(['wall_utc','elapsed_s','event','detail'])
        self.drones = []
        for idx, a in enumerate(fleet['agents']):
            drone = Drone(self, a['id'], idx+1, outdir/'agents'/a['id'])
            drone.folder = outdir/'agents'/a['id']
            self.drones.append(drone)
        self.survey_log = SurveyLog(outdir, scenario, fleet) if scenario.get("allocation") == "survey" else None
        self.cameras = MissionCameras(self, image_topics, self.markers_seen, self.camera_frame) if image_topics else None
        self.comm = None
        self.comm_error = None
        config = validate_config(comm_config or {})
        if config['enabled']:
            try:
                self.comm = SwarmManager([d.ident for d in self.drones], config, outdir)
                self.create_timer(0.1, self.communication_tick)
            except Exception as exc:
                self.comm_error = str(exc)
                self.get_logger().error('Communication initialization: '+str(exc))
        self.create_timer(0.1, self.tick)
        self.event('start', scenario.get('name','fleet_hover'))

    def markers_seen(self, agent, ids):
        self.group_event(agent, 'aruco_seen', json.dumps(ids))

    def camera_frame(self, agent, ids):
        if self.survey_log and self.scenario.get('aruco', {}).get('source') == 'gazebo':
            drone, config = next((d, a) for d, a in zip(self.drones, self.fleet['agents']) if d.ident == agent)
            now = time.monotonic()
            if (drone.phase == 'WAYPOINT' and 0 < drone.wp_index < len(drone.route)-1
                    and drone.position is not None and now-drone.pos_received < 1
                    and drone.position.xy_valid and drone.position.z_valid):
                north, east, down = self.shared(drone, config)
                self.survey_log.frame(agent, now-self.start_time, east, north, -down,
                                      drone.position.heading, drone.wp_index)
        self.search_frame(agent, ids)

    def search_frame(self, agent, ids):
        search = self.scenario.get('search')
        if not search or search['target_id'] not in ids:
            return
        drone = next(d for d in self.drones if d.ident == agent)
        if drone.phase != 'WAYPOINT' or drone.wp_index == 0 or agent in self.informed:
            return
        evidence = dict(agent=agent, marker_id=search['target_id'], topic=self.cameras.topics[agent],
                        waypoint_index=drone.wp_index, elapsed_s=round(time.monotonic()-self.start_time, 3))
        self.marker_evidence.setdefault(agent, []).append(evidence)
        self.informed.add(agent)
        if self.search_result is None:
            self.search_result = evidence
        drone.event('target_found', json.dumps(evidence))

    def communication_tick(self):
        if self.comm is None or self.comm_error or self.done:
            return
        try:
            now = time.monotonic()
            elapsed = now-self.start_time
            states = {}
            for d, cfg in zip(self.drones, self.fleet['agents']):
                p = d.position
                if d.origin is None or p is None or now-d.pos_received>=1.5 or not (p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid):
                    continue
                # Gazebo spawn ENU -> shared NED, plus PX4 local displacement from mission origin.
                e,n,u = cfg['spawn']
                pos = (n+p.x-d.origin[0], e+p.y-d.origin[1], -u+p.z-d.origin[2])
                vel = (p.vx,p.vy,p.vz)
                if all(math.isfinite(v) for v in (*pos,*vel)):
                    goal = (n+d.goal[0]-d.origin[0],e+d.goal[1]-d.origin[1],-u+d.goal[2]-d.origin[2]) if d.goal else None
                    phase = self.agent_phase(d) if self.is_mission else d.phase
                    found = self.scenario['search']['target_id'] if d.ident in self.informed else None
                    states[d.ident] = AgentState(d.ident,pos,vel,phase,d.wp_index,elapsed,goal,d.priority,found)
            self.comm.tick(elapsed,states)
            if 'search' in self.scenario:
                target = self.scenario['search']['target_id']
                for ident, agent in self.comm.agents.items():
                    if ident not in self.informed and any(s.get('found_marker') == target for s in agent.neighbors.values()):
                        self.informed.add(ident)
                        self.group_event(ident, 'target_report_received', str(target))
        except Exception as exc:
            self.comm_error = str(exc)
            self.get_logger().error('Communication disabled: '+str(exc))

    def group_event(self, ident, key, detail):
        self.group_events.writerow([datetime.now(timezone.utc).isoformat(),
            round(time.monotonic()-self.start_time,3), key, f'{ident}: {detail}'])
        self.group_events_file.flush()

    def event(self, key, detail=''):
        self.get_logger().info(f'FLEET: {key} {detail}')
        self.group_event('fleet',key,detail)

    def change(self, phase):
        self.phase = phase
        self.phase_since = time.monotonic()
        self.event('phase', phase)

    def abort(self, why):
        if self.abort_reason is not None:
            return
        self.abort_reason = why
        self.event('failure', why)
        for d in self.drones:
            if d.armed:
                d.fail('group abort: '+why)
                d.land('LAND_FAILSAFE')
        self.change('ABORT_LANDING')

    def tick(self):
        now = time.monotonic()
        if now-self.start_time > (900 if self.scenario.get("allocation") == "survey" else 180) and not self.abort_reason:
            self.abort('global mission timeout')
        if self.phase == 'ABORT_LANDING':
            self.track_all()
            if all(not d.armed for d in self.drones):
                self.done=True
            elif now-self.phase_since > 60:
                self.event('landing_timeout', 'Some vehicles still armed; inspect PX4')
                self.done=True
            return
        if self.done:
            return
        if self.phase == 'WAIT_TELEMETRY':
            if all(d.ready() for d in self.drones) and (self.cameras is None or self.cameras.ready(now)):
                # Capture true local origin per drone. No coordinate convergence across vehicles.
                for d in self.drones:
                    p=d.position
                    d.origin = [p.x, p.y, p.z]
                    if self.is_route:
                        d.route = [list(point['offset_ned']) for point in self.scenario['routes'][d.ident]]
                    else:
                        d.route = [[0.0,0.0,-float(self.scenario['height_m'])]]
                    d.wp_index = 0
                    d.wp_completed = 0
                    d.wp_since = now
                    d.goal = [d.origin[j]+d.route[0][j] for j in range(3)]
                    d.set_phase('PREROLL')
                self.change('PREROLL')
            elif now-self.phase_since > 25:
                details = '; '.join(f'{d.ident}: {d.readiness_details()}' for d in self.drones)
                if self.cameras is not None:
                    missing = [topic for agent, topic in self.cameras.topics.items()
                               if self.cameras.fresh_frame(agent, now) is None]
                    if missing:
                        details += ' | Missing usable camera frames: ' + ', '.join(missing)
                self.abort('Preflight inputs not ready in 25s | ' + details)
            return
        self.track_all()
        if self.phase not in ('LAND','ABORT_LANDING'):
            for d in self.drones:
                if self.is_mission and d.phase=='DONE': continue
                if now-d.pos_received > 2 or now-d.status_received > 2:
                    self.abort(f'{d.ident}: stale telemetry >2s')
                    return
                if not self.is_mission or d.phase not in ('LAND','LAND_FAILSAFE','DONE'):
                    d.heartbeat()  # 10Hz only while controlling the agent
        if self.phase == 'PREROLL':
            if now-self.phase_since >= 2.5:
                for d in self.drones:
                    d.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,1,6)
                    d.set_phase('WAIT_OFFBOARD')
                self.change('WAYPOINT' if self.is_mission else 'WAIT_OFFBOARD')
        elif self.phase == 'WAIT_OFFBOARD':
            if all(d.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD for d in self.drones):
                for d in self.drones:
                    d.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,1)
                    d.set_phase('WAIT_ARM')
                self.change('WAIT_ARM')
            elif now-self.phase_since > 8:
                self.abort('Offboard not confirmed for all vehicles')
        elif self.phase == 'WAIT_ARM':
            if all(d.armed for d in self.drones):
                for d in self.drones:
                    d.set_phase('WAYPOINT')
                self.change('WAYPOINT')
            elif now-self.phase_since > 12:
                self.abort('Arming not confirmed for all vehicles')
        elif self.phase == 'WAYPOINT':
            if self.is_mission:
                self.tick_mission(now)
                return
            # Independent waypoint index, goal, hold timer and timeout per agent.
            tol = float(self.scenario.get('tolerance_m', 0.5))
            hold = float(self.scenario.get('hold_s', 5))
            limit = float(self.scenario.get('waypoint_timeout_s', 60 if self.is_route else 65))
            for d in self.drones:
                if not d.armed or d.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                    self.abort(f'{d.ident}: disarmed or lost Offboard')
                    return
                if d.completed:
                    continue
                if now-d.wp_since > limit:
                    self.abort(f'{d.ident}: waypoint {d.wp_index} timeout ({limit}s)')
                    return
                if d.blocker:
                    d.inside_since=None
                    continue
                p=d.position
                distance=math.dist((p.x,p.y,p.z),d.goal)
                if distance <= tol:
                    if d.inside_since is None:
                        d.inside_since=now
                    elif now-d.inside_since >= hold:
                        index=d.wp_index
                        d.wp_completed += 1
                        d.event('waypoint_reached',f'index={index} distance={distance:.3f}m')
                        d.wp_index += 1
                        d.inside_since = None
                        if d.wp_index < len(d.route):
                            d.goal=[d.origin[j]+d.route[d.wp_index][j] for j in range(3)]
                            d.wp_since=now
                            d.command_goal=[p.x,p.y,d.goal[2]] if self.is_mission else None
                            d.event('next_waypoint',f'index={d.wp_index} goal={d.goal}')
                        else:
                            d.completed=True
                            # Continue holding position until other agents finish.
                else:
                    d.inside_since=None
            if all(d.completed for d in self.drones):
                for d in self.drones:
                    d.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                    d.set_phase('LAND')
                self.change('LAND')
        elif self.phase == 'LAND':
            for d in self.drones:
                if not d.armed and d.armed_seen and d.phase != 'DONE':
                    d.event('landed_disarmed', 'LAND')
                    d.set_phase('DONE')
            if all(not d.armed for d in self.drones):
                self.done=True
            elif now-self.phase_since > 55:
                self.abort('Landing not complete within 55s')

    def agent_phase(self,d):
        if d.phase=='DONE': return 'LANDED'
        if d.phase in ('LAND','LAND_FAILSAFE'): return 'LANDING'
        if d.phase!='WAYPOINT': return d.phase
        if d.wp_index==0: return 'TAKEOFF'
        if d.deadlock_reported: return 'BLOCKED'
        return 'YIELDING' if d.blocker else 'MOVING'

    def neighbors(self,d):
        if self.comm is None or self.comm_error: return None
        return self.comm.agents[d.ident].neighbors

    def set_blocker(self,d,blocker,now,dt):
        if blocker!=d.blocker:
            if d.blocker: d.event('yield_end',d.blocker)
            if blocker:
                d.command_goal=[d.position.x,d.position.y,d.goal[2]]
                d.yield_count+=1
                d.event('yield_start',blocker)
            d.blocked_since=now if blocker else None
            d.deadlock_reported=False
        if blocker:
            d.wait_s+=dt
            if d.blocked_since is not None and now-d.blocked_since>=5 and not d.deadlock_reported:
                d.deadlock_reported=True; d.deadlock_count+=1
                d.event('blocked_5s',blocker)
        d.blocker=blocker

    def waypoint_marker(self, drone):
        return self.scenario['routes'][drone.ident][drone.wp_index].get('aruco_id') if self.cameras else None

    def tick_mission(self,now):
        # Only mission scenarios use the asynchronous lifecycle.
        dt=min(.3,max(0.,now-self.last_policy)); self.last_policy=now
        tol=float(self.scenario.get('tolerance_m',.5))
        hold=float(self.scenario.get('hold_s',1))
        limit=float(self.scenario.get('waypoint_timeout_s',60))
        for d,cfg in zip(self.drones,self.fleet['agents']):
            if d.phase=='DONE': continue
            if d.phase=='WAIT_OFFBOARD':
                if d.status.nav_state==VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                    d.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,1)
                    d.set_phase('WAIT_ARM')
                elif now-d.phase_since>8:
                    self.abort(f'{d.ident}: Offboard not confirmed'); return
                continue
            if d.phase=='WAIT_ARM':
                if d.armed:
                    d.wp_since=now
                    d.set_phase('WAYPOINT')
                elif now-d.phase_since>12:
                    self.abort(f'{d.ident}: arming not confirmed'); return
                continue
            if d.phase=='LAND':
                if not d.armed and d.armed_seen:
                    d.finished_at=now-self.start_time
                    d.set_phase('DONE'); d.event('landed_disarmed','individual')
                elif now-d.phase_since>55:
                    self.abort(f'{d.ident}: individual landing timeout'); return
                continue
            if not d.armed or d.status.nav_state!=VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.abort(f'{d.ident}: disarmed or lost Offboard'); return
            if now-d.wp_since>limit:
                marker_id = self.waypoint_marker(d)
                marker_note = f', required ArUco={marker_id}' if marker_id is not None else ''
                self.abort(f'{d.ident}: waypoint {d.wp_index} timeout ({limit}s), blocker={d.blocker}{marker_note}')
                return
            p=d.position
            if ('search' in self.scenario and d.ident in self.informed
                    and 0 < d.wp_index < len(d.route)-1):
                d.wp_index = len(d.route)-1
                d.goal = [d.origin[j]+d.route[-1][j] for j in range(3)]
                d.wp_since = now
                d.inside_since = None
                d.priority = leg_priority(now-self.start_time, (p.x,p.y), d.goal)
                d.event('search_finished', 'Proceeding to assigned landing pad')
            distance=math.dist((p.x,p.y,p.z),d.goal)
            final=d.wp_index==len(d.route)-1
            near=distance<=tol
            shared=self.shared(d,cfg); e,n,u=cfg['spawn']
            goal=(n+d.goal[0]-d.origin[0],e+d.goal[1]-d.origin[1],-u+d.goal[2]-d.origin[2])
            if d.wp_index==0:
                d.command_goal=None
                blocker=None
            elif self.local_rules and len(self.drones)>1:
                neighbors = self.neighbors(d)
                ttl = self.comm.config['ttl_s'] if self.comm is not None else 0.
                blocker = self.local_rules.blocker(
                    d.ident, shared, goal, neighbors, now-self.start_time,
                    ttl=ttl, priority=d.priority, landing=final and near,
                )
            else: blocker=None
            self.set_blocker(d,blocker,now,dt)
            if blocker:
                d.inside_since=None
                continue
            if d.wp_index>0:
                v=direction((p.x,p.y),d.goal,1.)
                d.command_goal=[p.x+v[0],p.y+v[1],d.goal[2]]
            if not near:
                d.inside_since=None; continue
            if d.inside_since is None:
                d.inside_since=now; continue
            if now-d.inside_since<hold: continue
            marker_id = self.waypoint_marker(d)
            if marker_id is not None:
                if not self.cameras.confirms(d.ident, marker_id, d.inside_since, now):
                    continue
                evidence = dict(waypoint_index=d.wp_index, marker_id=marker_id,
                                topic=self.cameras.topics[d.ident], elapsed_s=round(now-self.start_time, 3))
                self.marker_evidence.setdefault(d.ident, []).append(evidence)
                d.event('aruco_confirmed', json.dumps(evidence))
            d.wp_completed+=1; d.event('waypoint_reached',f'index={d.wp_index} distance={distance:.3f}m')
            d.wp_index+=1; d.inside_since=None
            if final:
                d.completed=True; d.command_goal=None; d.blocker=None
                d.event('individual_landing','own destination reached')
                d.land(); continue
            d.goal=[d.origin[j]+d.route[d.wp_index][j] for j in range(3)]
            d.wp_since=now
            d.priority=leg_priority(now-self.start_time,(p.x,p.y),d.goal)
            d.command_goal=[p.x,p.y,d.goal[2]]
            d.event('next_waypoint',f'index={d.wp_index} goal={d.goal} priority={d.priority:.3f}')
        if all(d.phase=='DONE' for d in self.drones):
            self.done=True

    def shared(self,d,cfg):
        e,n,u=cfg['spawn']; p=d.position
        return (n+p.x-d.origin[0],e+p.y-d.origin[1],-u+p.z-d.origin[2])

    def track_all(self):
        if not hasattr(self,'last_sample') or time.monotonic()-self.last_sample>=0.2:
            for d in self.drones:
                d.sample()
            self.last_sample=time.monotonic()
            if self.is_mission:
                states={d.ident:dict(position=self.shared(d,c),phase=self.agent_phase(d),blocker=d.blocker,priority=d.priority,waiting_s=round(d.wait_s,2),neighbors=sorted(self.comm.agents[d.ident].neighbors) if self.comm else []) for d,c in zip(self.drones,self.fleet['agents']) if d.origin is not None and d.position is not None}
                vals=list(states.values())
                distances=[math.dist(a['position'],b['position']) for i,a in enumerate(vals) for b in vals[i+1:]]
                if distances:
                    value=min(distances); self.min_separation=value if self.min_separation is None else min(value,self.min_separation)
                    close=value<2.5
                    if close: self.close_samples+=1
                    if close and not self.was_close: self.conflicts+=1
                    self.was_close=close
                live=dict(elapsed_s=self.last_sample-self.start_time,agents=states,min_separation_m=self.min_separation)
                tmp=self.outdir/'live.tmp'; tmp.write_text(json.dumps(live),encoding='utf-8'); tmp.replace(self.outdir/'live.json')
                with (self.outdir/'mission_track.jsonl').open('a',encoding='utf-8') as f: f.write(json.dumps(live)+'\n')

    def close(self):
        # Mark landings confirmed separately from waypoint completion.
        outcomes={}
        for d in self.drones:
            data=d.finish()
            data['success'] = bool(d.completed and d.phase=='DONE' and not d.failed and (self.is_mission or not self.abort_reason))
            if self.is_mission:
                error=math.hypot(d.position.x-d.goal[0],d.position.y-d.goal[1]) if d.position is not None and d.goal is not None and d.completed else None
                data.update(yield_count=d.yield_count,waiting_s=round(d.wait_s,3),landing_xy_error_m=error,blocked_episodes=d.deadlock_count,finished_at_s=d.finished_at) 
            if self.cameras is not None and d.ident in self.cameras.topics:
                data['aruco_confirmations'] = self.marker_evidence.get(d.ident, [])
            (d.folder/'summary.json').write_text(json.dumps(data,indent=2),encoding='utf-8')
            outcomes[d.ident]=data
        summary={'success':all(a['success'] for a in outcomes.values()) and not self.abort_reason,
                 'scenario':self.scenario.get('name'),'completed_waypoints':sum(a['completed_waypoints'] for a in outcomes.values()),
                 'total_waypoints':sum(a['total_waypoints'] for a in outcomes.values()),'agents':outcomes,'abort_reason':self.abort_reason}
        if self.is_mission: summary.update(min_separation_m=self.min_separation,close_samples=self.close_samples,close_episodes=self.conflicts)
        if self.survey_log:
            summary['survey'] = self.survey_log.close()
        if 'search' in self.scenario:
            outcome = 'found' if self.search_result else ('aborted' if self.abort_reason else 'exhausted')
            summary['search'] = dict(target_id=self.scenario['search']['target_id'], outcome=outcome,
                                     detection=self.search_result, informed_agents=sorted(self.informed))
            summary['success'] = bool(summary['success'] and self.search_result)
        if self.comm is not None:
            try:
                summary['communication'] = self.comm.close(self.comm_error)
            except Exception as exc:
                summary['communication_error'] = str(exc)
        elif self.comm_error:
            summary['communication_error'] = self.comm_error
        (self.outdir/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf-8')
        self.group_events_file.close()
        return summary


def convert_legacy(fleet, scenario):
    # Legacy missions are executed via the same namespaced runner, with relative NED targets.
    if len(fleet['agents']) != 1:
        raise ValueError('Legacy waypoint scenario requires exactly one agent')
    m = scenario.get('mission', {})
    if m.get('type') != 'waypoints':
        raise ValueError('Only legacy waypoint missions are supported')
    ident = fleet['agents'][0]['id']
    return dict(version=2, name=scenario['name'], world=scenario['world'],
                type='fleet_waypoints', required_agents=1,
                hold_s=m.get('hold_s', 2), tolerance_m=m.get('tolerance_m', 0.5),
                waypoint_timeout_s=m.get('timeout_s', 45),
                routes={ident: [dict(name=p.get('name','waypoint'), offset_ned=p['ned']) for p in m['points']]})


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--fleet', default='/workspace/fleets/default.json')
    parser.add_argument('--scenario',required=True)
    parser.add_argument('--repeat-of', help='Source result directory name for replay provenance')
    parser.add_argument('--results',default='/workspace/ros2_ws/experiments/results')
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--print-plan', action='store_true', help='Validate and print the resolved scenario as JSON')
    parser.add_argument('--plan-file', help='Execute a scenario snapshot returned by --print-plan')
    parser.add_argument('--communication', default='{}')
    args=parser.parse_args()
    if (args.print_plan and args.execute) or (args.plan_file and not args.execute):
        parser.error('--print-plan is for a dry run; --plan-file requires --execute')
    fleet=json.loads(os.environ.get('SWARM_FLEET_CONFIG') or Path(args.fleet).read_text(encoding='utf-8'))
    scenario=json.loads(Path(args.plan_file or args.scenario).read_text(encoding='utf-8'))
    world=os.environ.get('SWARM_WORLD','swarm_test')
    if world not in ('swarm_test','swarm_field') or fleet.get('world') not in ('swarm_test',world) or scenario.get('world') not in ('swarm_test',world):
        raise ValueError('Scenario or fleet incompatible with active world')
    fleet['world']=scenario['world']=world
    if scenario.get('version') == 1:
        scenario = convert_legacy(fleet, scenario)
    if args.plan_file is None:
        scenario = resolve_routes(fleet, scenario)
    verify(fleet,scenario)
    is_hover = scenario['type'] == 'fleet_hover'
    vision_source, image_topics = (None, {}) if is_hover else vision_config(scenario)
    if vision_source == 'gazebo' and os.environ.get('SWARM_ARUCO_CAMERAS') != '1':
        raise ValueError('Enable X500 cameras and restart the SITL stand before running this scenario')
    comm_config=validate_config(json.loads(args.communication))
    if scenario['type']=='fleet_mission' and scenario['avoidance'] and len(fleet['agents'])>1 and not comm_config['enabled']:
        raise ValueError('Enable communication for local avoidance')
    if args.print_plan:
        print(json.dumps(scenario, ensure_ascii=True))
        return 0
    print(f'FLEET: {len(fleet["agents"])} X500; mission={scenario["name"]}; type={scenario["type"]}',flush=True)
    if not args.execute:
        print('DRY RUN OK: no ROS 2 commands sent',flush=True)
        return 0
    outdir=Path(args.results)/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+scenario['name'])
    outdir.mkdir(parents=True,exist_ok=False)
    experiment = dict(version=1, repeat_of=args.repeat_of, scenario=scenario, fleet=fleet, communication=comm_config,
                      simulator_seed=int(os.environ['SWARM_SIM_SEED']) if 'SWARM_SIM_SEED' in os.environ else None,
                      cameras=os.environ.get('SWARM_ARUCO_CAMERAS') == '1')
    (outdir/'experiment.json').write_text(json.dumps(experiment, ensure_ascii=False, indent=2), encoding='utf-8')
    (outdir/'scenario.json').write_text(json.dumps(scenario,ensure_ascii=False,indent=2),encoding='utf-8')
    (outdir/'fleet.json').write_text(json.dumps(fleet,ensure_ascii=False,indent=2),encoding='utf-8')
    bridge = None
    mission = None
    rclpy.init()
    try:
        if vision_source == 'gazebo':
            bridge = start_gazebo_bridge(gazebo_image_bridges(world, fleet, image_topics))
        mission = FleetMission(fleet, scenario, outdir, comm_config, image_topics)
        while rclpy.ok() and not mission.done:
            rclpy.spin_once(mission,timeout_sec=0.15)
            if bridge and bridge[0].poll() is not None and not mission.done:
                mission.abort(f'Gazebo image bridge exited with code {bridge[0].returncode}')
    except Exception as exc:
        if mission is None:
            failure = dict(success=False, scenario=scenario['name'], agents={}, abort_reason=str(exc))
            (outdir/'summary.json').write_text(json.dumps(failure, indent=2), encoding='utf-8')
        raise
    except KeyboardInterrupt:
        if mission is None:
            raise
        mission.abort('Operator interrupted')
        deadline=time.monotonic()+60
        while rclpy.ok() and not mission.done and time.monotonic()<deadline:
            rclpy.spin_once(mission,timeout_sec=0.15)
    finally:
        try:
            if mission is not None:
                result = mission.close()
                mission.destroy_node()
                print(f'Results: {outdir}', flush=True)
                print(f'Result: {result}', flush=True)
        finally:
            if bridge is not None:
                stop_gazebo_bridge(*bridge)
            if rclpy.ok():
                rclpy.shutdown()
    return 0 if result['success'] else 1

if __name__=='__main__':
    sys.exit(main())
