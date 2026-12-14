"""Resolve task allocation into the existing per-agent waypoint format."""
from collections.abc import Callable
import math

RoutePlanner = Callable[[dict, dict], dict[str, list[dict]]]


def manual_routes(_fleet, scenario):
    return scenario.get('routes')


# A planner returns {agent_id: [waypoint, ...]}; the runner validates its output.
# CBBA can run a simulated consensus session here before handing over routes.
def survey_routes(fleet, scenario):
    agents = sorted(fleet['agents'], key=lambda a: a['spawn'][0])
    survey = scenario.get('survey', {})
    lanes = survey.get('east_m', [])
    ends = survey.get('north_m', [])
    if (not isinstance(lanes, list) or len(lanes) < len(agents)
            or not isinstance(ends, list) or len(ends) != 2
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in lanes + ends)
            or lanes != sorted(set(lanes)) or ends[0] == ends[1]):
        raise ValueError('Survey requires ordered distinct east_m lanes for each agent and two different north_m limits')
    near, far = ends
    routes = {}
    for index, agent in enumerate(agents):
        east, north, _ = agent['spawn']
        points = [[0, 0, -3]]
        assigned = lanes[index*len(lanes)//len(agents):(index+1)*len(lanes)//len(agents)]
        for leg, x in enumerate(assigned):
            for y in ((near, far) if leg % 2 == 0 else (far, near)):
                points.append([y-north, x-east, -3])
        points.append([0, 0, -3])
        routes[agent['id']] = [dict(offset_ned=p) for p in points]
    return routes


PLANNERS: dict[str, RoutePlanner] = {'manual': manual_routes, 'survey': survey_routes}


def resolve_routes(fleet, scenario):
    name = scenario.get('allocation', 'manual')
    if not isinstance(name, str) or name not in PLANNERS:
        raise ValueError(f'Unavailable allocation planner: {name!r}; available: {", ".join(PLANNERS)}')
    if scenario.get('type') == 'fleet_hover':
        if name != 'manual':
            raise ValueError('Allocation planners require a route scenario')
        return scenario
    if name == 'survey':
        scenario = dict(scenario, required_agents=len(fleet['agents']),
                        spawn_snapshot={a['id']: a['spawn'] for a in fleet['agents']})
    # Only the simulator that places the markers should see their positions.
    task = {key: value for key, value in scenario.items() if key != 'scene_markers'}
    return dict(scenario, routes=PLANNERS[name](fleet, task))
