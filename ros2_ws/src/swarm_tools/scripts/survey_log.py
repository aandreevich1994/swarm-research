"""Frame-based survey accounting in local ENU on a level ground plane."""
import json
import math


class SurveyLog:
    def __init__(self, folder, scenario, fleet):
        survey = scenario['survey']
        lanes = survey['east_m']
        spacing = (lanes[-1]-lanes[0])/(len(lanes)-1) if len(lanes)>1 else 4
        self.west = lanes[0]-spacing/2
        self.south, north = sorted(survey['north_m'])
        width = lanes[-1]+spacing/2-self.west
        height = north-self.south
        self.cols, self.rows = math.ceil(width), math.ceil(height)
        self.dx, self.dy = width/self.cols, height/self.rows
        self.seen = set()
        self.shared_cells = set()
        self.by_agent = {a['id']: set() for a in fleet['agents']}
        self.frames = dict.fromkeys(self.by_agent, 0)
        self.file = (folder/'survey.jsonl').open('w', encoding='utf-8', buffering=1)
        self.record('grid', 0, version=1, west=self.west, south=self.south, rows=self.rows,
                    cols=self.cols, cell_width_m=self.dx, cell_height_m=self.dy)
        for agent in fleet['agents']:
            ident = agent['id']
            east, north, _ = agent['spawn']
            route = scenario['routes'][ident]
            for i in range(1, len(route)-1, 2):
                dn, de, _ = route[i]['offset_ned']
                end = route[i+1]['offset_ned']
                self.record('task_assigned', 0, agent=ident, planner=scenario['allocation'],
                            task_id=f"lane_{min(range(len(lanes)), key=lambda j: abs(lanes[j]-(east+de)))+1}",
                            reason='contiguous lanes in east-sorted fleet order', waypoint_indices=[i,i+1],
                            start_en=[east+de,north+dn], end_en=[east+end[1],north+end[0]])

    def record(self, event, elapsed, **fields):
        self.file.write(json.dumps(dict(event=event, elapsed_s=round(elapsed, 3), **fields))+'\n')

    def frame(self, ident, elapsed, east, north, altitude, heading, waypoint):
        if not all(math.isfinite(v) for v in (east,north,altitude,heading)) or altitude <= 0:
            return
        half_width = altitude*math.tan(1.74/2)
        half_height = half_width*360/480
        radius = math.hypot(half_width,half_height)
        c, s = math.cos(heading), math.sin(heading)
        cells = set()
        for row in range(max(0,math.floor((north-radius-self.south)/self.dy)),
                         min(self.rows,math.ceil((north+radius-self.south)/self.dy))):
            dn = self.south+(row+.5)*self.dy-north
            for col in range(max(0,math.floor((east-radius-self.west)/self.dx)),
                             min(self.cols,math.ceil((east+radius-self.west)/self.dx))):
                de = self.west+(col+.5)*self.dx-east
                if abs(de*c-dn*s)<=half_width and abs(dn*c+de*s)<=half_height:
                    cells.add(row*self.cols+col)
        new = cells-self.seen
        self.shared_cells.update((cells-self.by_agent[ident]) & self.seen)
        self.frames[ident] += 1
        self.by_agent[ident].update(cells)
        self.seen.update(cells)
        self.record('camera_frame',elapsed,agent=ident,waypoint=waypoint,position_en=[east,north],
                    height_m=altitude,heading_rad=heading,visible_cells=len(cells),new_cells=sorted(new))

    def close(self):
        self.file.close()
        area = self.dx*self.dy
        return dict(area_m2=self.rows*self.cols*area, observed_m2=len(self.seen)*area,
                    unobserved_m2=(self.rows*self.cols-len(self.seen))*area,
                    observed_by_multiple_agents_m2=len(self.shared_cells)*area,
                    coverage_pct=100*len(self.seen)/(self.rows*self.cols),
                    agents={a:dict(frames=self.frames[a],observed_m2=len(cells)*area)
                            for a,cells in self.by_agent.items()})
