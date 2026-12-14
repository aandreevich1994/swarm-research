"""Read actual experiment results; legacy single-agent and version-2 multi-agent layouts."""
from __future__ import annotations
import csv
import json
import math
from pathlib import Path


def _read_json(path):
    return json.loads(path.read_text(encoding='utf-8')) if path.is_file() else {}


def _csv(path):
    if not path.is_file():
        return []
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def _finite(row, key):
    try:
        val = float(row.get(key, ''))
        return val if math.isfinite(val) else None
    except (ValueError, TypeError):
        return None


def read_track(path):
    track=[]
    for row in _csv(path):
        x,y,z,t=(_finite(row,k) for k in ('x_north_m','y_east_m','z_down_m','elapsed_s'))
        if None in (x,y,z,t):
            continue
        gx,gy,gz=(_finite(row,k) for k in ('goal_x','goal_y','goal_z'))
        error=math.dist((x,y,z),(gx,gy,gz)) if None not in (gx,gy,gz) else None
        track.append({'x':x,'y':y,'z':z,'alt':-z,'t':t,'error':error,
                      'goal_x':gx,'goal_y':gy,'goal_z':gz,'phase':row.get('phase',''),
                      'vx':_finite(row,'vx_mps'),'vy':_finite(row,'vy_mps'),'vz':_finite(row,'vz_mps')})
    return track


def summarize_track(track, events):
    distances=[math.dist((a['x'],a['y'],a['z']),(b['x'],b['y'],b['z'])) for a,b in zip(track,track[1:])]
    active=[r for r in track if r['phase'] in ('WAYPOINT','LAND','LAND_FAILSAFE')] or track
    errors=[r['error'] for r in track if r['phase']=='WAYPOINT' and r['error'] is not None]
    return {
        'max_horizontal_displacement_m':max((math.hypot(r['x']-track[0]['x'],r['y']-track[0]['y']) for r in track),default=None) if track else None,
        'landing_horizontal_displacement_m':math.hypot(track[-1]['x']-track[0]['x'],track[-1]['y']-track[0]['y']) if track else None,
        'samples':len(track),
        'duration_s':(track[-1]['t']-track[0]['t']) if len(track)>1 else None,
        'path_length_m':sum(distances) if track else None,
        'max_altitude_m':max((r['alt'] for r in active),default=None),
        'mean_target_error_m':sum(errors)/len(errors) if errors else None,
        'max_target_error_m':max(errors,default=None),
        'waypoints':sum(e.get('event')=='waypoint_reached' for e in events),
        'landing_confirmed':any(e.get('event')=='landed_disarmed' for e in events),
        'failure_events':[e for e in events if e.get('event') in ('failure','landing_timeout')]
    }


def load_run(folder: Path):
    folder=Path(folder)
    if not (folder/'summary.json').is_file():
        return None
    summary=_read_json(folder/'summary.json')
    scenario=_read_json(folder/'scenario.json')
    events=_csv(folder/'events.csv')
    agent_root=folder/'agents'
    agents={}
    if agent_root.is_dir():
        # Only read from direct subfolders, ignore symlinks/unsafe identifiers.
        for p in sorted(agent_root.iterdir()):
            if not p.is_dir() or p.is_symlink() or not p.name.replace('_','').replace('-','').isalnum():
                continue
            track=read_track(p/'trajectory.csv')
            aevents=_csv(p/'events.csv')
            asummary=_read_json(p/'summary.json')
            agents[p.name]={'id':p.name,'track':track,'events':aevents,'summary':asummary,
                            'statistics':summarize_track(track,aevents)}
    if not agents:
        legacy_id='x500_0'
        track=read_track(folder/'trajectory.csv')
        agents[legacy_id]={'id':legacy_id,'track':track,'events':events,'summary':summary,
                           'statistics':summarize_track(track,events)}
    # Optional metadata may name agents without a track, e.g. failed before startup.
    config=_read_json(folder/'fleet.json')
    for item in config.get('agents',[]) if isinstance(config.get('agents'),list) else []:
        if isinstance(item,dict) and item.get('id') in agents:
            agents[item['id']]['profile']=item.get('vehicle')
    all_tracks=[a['track'] for a in agents.values() if a['track']]
    durations=[a['statistics']['duration_s'] for a in agents.values() if a['statistics']['duration_s'] is not None]
    distances=[a['statistics']['path_length_m'] for a in agents.values() if a['statistics']['path_length_m'] is not None]
    group={'agents_total':len(agents),'agents_with_data':len(all_tracks),
           'duration_s':max(durations,default=None),
           'total_path_length_m':sum(distances) if distances else None,
           'max_altitude_m':max((a['statistics']['max_altitude_m'] for a in agents.values() if a['statistics']['max_altitude_m'] is not None),default=None),
           'communication':_csv(folder/'communication.csv')}
    first=next(iter(agents.values()))
    return {'folder':folder,'summary':summary,'scenario':scenario,'events':events,
            'track':first['track'],'statistics':first['statistics'],
            'agents':agents,'group':group,'fleet':config}
