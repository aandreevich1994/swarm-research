"""Import declarative scenarios and inert Gazebo world archives. Never run archive code."""
from __future__ import annotations
import io
import json
import re
import shutil
import stat
import zipfile
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / 'ros2_ws' / 'experiments' / 'scenarios'
WORLDS = ROOT / 'library' / 'worlds'
RESULTS = ROOT / 'ros2_ws' / 'experiments' / 'results'
ID = re.compile(r'^[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}$')
ALLOWED = {'.sdf','.config','.dae','.obj','.mtl','.png','.jpg','.jpeg','.webp','.stl','.json','.txt','.md'}


def paths():
    for p in (SCENARIOS,WORLDS,RESULTS):
        p.mkdir(parents=True, exist_ok=True)


def scenario_items():
    paths()
    found=[]
    for p in sorted(SCENARIOS.glob('*.json')):
        try:
            d=json.loads(p.read_text(encoding='utf-8'))
            found.append((p.name, str(d.get('name',p.stem)), (max((len(v) for v in d.get('routes',{}).values()), default=0) if d.get('type') in ('fleet_waypoints','fleet_mission') else len(d.get('mission',{}).get('points',[])))))
        except (OSError,ValueError,TypeError):
            pass
    return found


def result_items():
    paths()
    return sorted([p for p in RESULTS.iterdir() if p.is_dir()],key=lambda p:p.name,reverse=True)[:40]


def check_scenario(d):
    if d.get('version') == 2:
        import math
        if (d.get('type') not in ('fleet_hover','fleet_waypoints','fleet_mission') or d.get('world') != 'swarm_test'
                or type(d.get('required_agents')) != int or not 1 <= d['required_agents'] <= 5
                ):
            raise ValueError('v2 requires type=fleet_hover/fleet_waypoints, 1–5 agents, world=swarm_test')
        if d['type']=='fleet_hover':
            if type(d.get('height_m')) not in (int,float) or not 1<=d['height_m']<=5 or type(d.get('hold_s')) not in (int,float) or not 2<=d['hold_s']<=30:
                raise ValueError('fleet_hover requires height_m=1..5 and hold_s=2..30')
        else:
            if not isinstance(d.get('routes'),dict) or len(d['routes'])!=d['required_agents']:
                raise ValueError('fleet_waypoints requires routes for every agent')
            for ident,points in d['routes'].items():
                if not ID.fullmatch(ident) or not isinstance(points,list) or not 1<=len(points)<=12:
                    raise ValueError('fleet_waypoints requires 1–12 points per drone')
                for p in points:
                    xyz=p.get('offset_ned') if isinstance(p,dict) else None
                    if not isinstance(xyz,list) or len(xyz)!=3 or not all(type(v) in (int,float) and math.isfinite(v) for v in xyz) or any(abs(v)>15 for v in xyz[:2]) or not -5<=xyz[2]<=-1:
                        raise ValueError('Invalid offset_ned (X/Y ≤15m, height 1–5m)')
        return d
    if d.get('version') != 1 or d.get('world','swarm_test') != 'swarm_test' or d.get('vehicle','x500_0') != 'x500_0':
        raise ValueError('Пока поддерживаются только version=1, swarm_test, x500_0')
    m=d.get('mission',{})
    if m.get('type') != 'waypoints' or not m.get('points') or len(m['points'])>100:
        raise ValueError('Нужен mission.type=waypoints с 1–100 точками')
    for p in m['points']:
        xyz=p.get('ned')
        if not isinstance(xyz,list) or len(xyz)!=3 or not all(isinstance(n,(float,int)) and not isinstance(n,bool) and abs(n)<10000 for n in xyz) or xyz[2]>-0.5:
            raise ValueError('Точка: ned=[x,y,z], z <= -0.5, координаты конечные')
    return d


def import_scenario_json(data:bytes, name:str):
    paths()
    if len(data)>200_000 or not name.lower().endswith('.json'):
        raise ValueError('Допустим JSON до 200 KB')
    filename=Path(name).name
    if not ID.fullmatch(Path(filename).stem):
        raise ValueError('Имя файла: латиница, цифры, дефис или _')
    d=check_scenario(json.loads(data.decode('utf-8')))
    target=SCENARIOS/filename
    if target.exists():
        raise ValueError('Сценарий уже существует: '+filename)
    target.write_text(json.dumps(d,indent=2,ensure_ascii=False),encoding='utf-8')
    return target


def import_world_zip(data: bytes):
    paths()
    if len(data)>30*1024*1024:
        raise ValueError('ZIP больше 30 MB')
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        items=[i for i in z.infolist() if not i.is_dir()]
        if len(items)>300 or sum(i.file_size for i in items)>100*1024*1024:
            raise ValueError('Архив слишком велик')
        for i in items:
            p=PurePosixPath(i.filename)
            if p.is_absolute() or '..' in p.parts or '\\' in i.filename or ':' in i.filename or i.filename.startswith('/'):
                raise ValueError('Недопустимый путь в архиве')
            if stat.S_ISLNK(i.external_attr >> 16):
                raise ValueError('Символические ссылки запрещены')
            if p.suffix.lower() not in ALLOWED:
                raise ValueError('Неизвестный тип ресурса: '+i.filename)
        if 'manifest.json' not in z.namelist():
            raise ValueError('Нет manifest.json в корне ZIP')
        manifest=json.loads(z.read('manifest.json'))
        world_id=manifest.get('id','')
        entry=manifest.get('entrypoint','')
        if manifest.get('type')!='world' or not ID.fullmatch(world_id) or not isinstance(entry,str):
            raise ValueError('manifest: требуются type=world, корректный id и entrypoint')
        if PurePosixPath(entry).suffix.lower()!='.sdf' or entry not in z.namelist():
            raise ValueError('entrypoint должен ссылаться на существующий .sdf')
        target=WORLDS/world_id
        if target.exists():
            raise ValueError('Мир с таким id уже установлен')
        target.mkdir()
        try:
            for info in items:
                dest=target.joinpath(*PurePosixPath(info.filename).parts)
                dest.parent.mkdir(parents=True,exist_ok=True)
                with z.open(info) as src, dest.open('wb') as dst:
                    shutil.copyfileobj(src,dst)
        except Exception:
            shutil.rmtree(target,ignore_errors=True)
            raise
    return world_id
