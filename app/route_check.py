"""Pure-python preflight validation for v0.6 fleet routes (no commands sent)."""
import math


def validate_route_with_fleet(fleet, scenario):
    agents = fleet.get('agents', [])
    routes = scenario.get('routes', {})
    if scenario.get('type') != 'fleet_waypoints':
        return
    if len(agents) != scenario.get('required_agents') or {a['id'] for a in agents} != set(routes):
        raise ValueError('Маршруты не соответствуют текущему составу роя')
    sampled = {}
    for a in agents:
        origin = a['spawn']
        points = routes[a['id']]
        if not (1 <= len(points) <= 12):
            raise ValueError('Нужно 1–12 точек у каждого дрона')
        coords = []
        for p in points:
            xyz = p['offset_ned']
            if len(xyz) != 3 or not all(isinstance(v,(float,int)) and not isinstance(v,bool) and math.isfinite(v) for v in xyz):
                raise ValueError('Недопустимые координаты')
            if abs(xyz[0]) > 15 or abs(xyz[1]) > 15 or not -5 <= xyz[2] <= -1:
                raise ValueError('X/Y ≤15 м, высота 1–5 м')
            coords.append((origin[0]+xyz[0], origin[1]+xyz[1]))
        sampled[a['id']] = list(coords)
        for p,q in zip(coords,coords[1:]):
            n=max(1,math.ceil(math.dist(p,q)/0.2))
            sampled[a['id']].extend((p[0]+(q[0]-p[0])*t/n,p[1]+(q[1]-p[1])*t/n) for t in range(n+1))
    ids=list(sampled)
    for i,x in enumerate(ids):
        for y in ids[i+1:]:
            if any(math.dist(a,b)<2.5 for a in sampled[x] for b in sampled[y]):
                raise ValueError(f'Маршруты {x} и {y} ближе 2.5 м (по предполагаемым осям мира)')
