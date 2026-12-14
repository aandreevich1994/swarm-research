"""Spawn static landing pads in the known Docker Gazebo world, no shell interpolation."""
import json
import math
import re
import engine

MARKER_SCRIPT = '/workspace/ros2_ws/src/swarm_tools/scripts/aruco.py'


def marker_visuals(grid):
    # Six cells include the black border. The white 1.8 m plate is the quiet zone.
    visuals = []
    for row, cells in enumerate(grid):
        for col, white in enumerate(cells):
            if not white:
                x, y = (col - 2.5) * 0.2, (2.5 - row) * 0.2
                visuals.append(
                    f'<visual name="aruco_{row}_{col}"><pose>{x:.2f} {y:.2f} 0.042 0 0 0</pose>'
                    '<cast_shadows>false</cast_shadows><geometry><box><size>0.2 0.2 0.003</size></box></geometry>'
                    '<material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse>'
                    '<specular>0 0 0 1</specular></material></visual>'
                )
    return ''.join(visuals)


COLORS=['0.15 0.35 0.95 1','0.05 0.7 0.35 1','0.65 0.2 0.85 1','0.9 0.55 0.05 1','0.85 0.12 0.12 1']

async def service(world, action, reqtype, request):
    if world not in ('swarm_test','swarm_field'): raise ValueError('Unknown world')
    return await engine.docker('exec','swarm-gazebo','gz','service','-s',f'/world/{world}/{action}', '--reqtype',reqtype,'--reptype','gz.msgs.Boolean','--timeout','5000','--req',request,timeout=12)

async def spawn(world, fleet, scenario):
    if scenario.get('spawn_snapshot')!={a['id']:a['spawn'] for a in fleet['agents']}: raise ValueError('Mission starts differ from active fleet')
    pads=[]
    for a in fleet['agents']:
        r=scenario['routes'][a['id']]; e,n,u=a['spawn']; dn,de,_=r[-1]['offset_ned']; p=(e+de,n+dn)
        if not all(math.isfinite(v) and abs(v)<=(100 if world=="swarm_field" else 15) for v in p): raise ValueError('Pad outside map')
        pads.append(p)
    if scenario.get("allocation") == "survey":
        pads.clear()  # Home is the original ground, no model underneath a spawned drone.
    if any(math.dist(p,q)<3 for i,p in enumerate(pads) for q in pads[i+1:]): raise ValueError('Pads overlap')
    marker_ids = [
        scenario['routes'][a['id']][-1].get('aruco_id') for a in fleet['agents']
    ] if scenario.get('aruco', {}).get('source') == 'gazebo' else [None] * len(pads)
    if not pads:
        marker_ids = []
    names = [f'mission_pad_{i+1}' for i in range(len(pads))]
    if scenario.get('aruco', {}).get('source') == 'gazebo':
        for i, marker in enumerate(scenario.get('scene_markers', [])):
            pads.append(marker['xy'])
            marker_ids.append(marker['id'])
            names.append(f'search_marker_{i}')
    grids = {}
    required = sorted({marker_id for marker_id in marker_ids if marker_id is not None})
    if required:
        output = await engine.docker('exec', 'swarm-ros2', 'python3', MARKER_SCRIPT,
                                     '--grids', *map(str, required))
        grids = json.loads(output)
    existing = await engine.docker('exec', 'swarm-gazebo', 'gz', 'model', '--list')
    cleanup = [f'mission_pad_{i+1}' for i in range(5)]
    cleanup.extend(re.findall(r'(?<!\w)search_marker_\d+\b', existing))
    for name in cleanup:
        # A missing previous pad returns false; that is expected.
        try:
            await service(world,'remove','gz.msgs.Entity',f'name: "{name}" type: MODEL')
        except engine.CommandError:
            pass  # Creation below must succeed with allow_renaming=false.
    for i,(e,n) in enumerate(pads):
        name=names[i]; color=COLORS[i % len(COLORS)]
        marker_id = marker_ids[i]
        if marker_id is not None:
            color = '1 1 1 1'
        # The marker replaces the H only on pads that require visual confirmation.
        emissive = '<emissive>0.75 0.75 0.75 1</emissive>' if marker_id is not None else ''
        sdf=f'<sdf version="1.9"><model name="{name}"><static>true</static><pose>{e} {n} 0.04 0 0 0</pose><link name="pad"><collision name="collision"><geometry><box><size>1.8 1.8 0.08</size></box></geometry></collision><visual name="plate"><geometry><box><size>1.8 1.8 0.08</size></box></geometry><material><ambient>{color}</ambient><diffuse>{color}</diffuse>{emissive}</material></visual>'
        if marker_id is not None:
            sdf += marker_visuals(grids[str(marker_id)])
        else:
            for j,(x,y,w,h) in enumerate([(-.35,0,.12,.9),(.35,0,.12,.9),(0,0,.7,.12)]):
                sdf+=f'<visual name="mark{j}"><pose>{x} {y} 0.042 0 0 0</pose><geometry><box><size>{w} {h} 0.003</size></box></geometry><material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>'
        sdf+='</link></model></sdf>'
        result=await service(world,'create','gz.msgs.EntityFactory','sdf: '+json.dumps(sdf)+' allow_renaming: false')
        if not re.search(r'\bdata:\s*true\b',result): raise RuntimeError('Failed to spawn '+name+': '+result)
