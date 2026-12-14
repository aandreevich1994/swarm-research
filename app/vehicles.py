"""Declarative model registry and safe model-package import; no arbitrary code execution."""
from __future__ import annotations
import io
import json
import re
import shutil
import stat
import zipfile
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
VEHICLES = ROOT / 'library' / 'vehicles'
FLEETS = ROOT / 'library' / 'fleets'
IDENT = re.compile(r'^[a-z][a-z0-9_]{1,47}$')
EXTENSIONS = {'.json', '.sdf', '.config', '.stl', '.dae', '.obj', '.mtl', '.png', '.jpg', '.jpeg', '.webp', '.txt', '.md'}
DEFAULT_X500 = {
  'schema_version': 1, 'id': 'px4_x500', 'name': 'PX4 X500', 'vehicle_type': 'multirotor',
  'autopilot': {'type': 'px4', 'airframe_id': 4001},
  'simulation': {'engine': 'gazebo', 'model': 'gz_x500', 'built_in': True},
  'capabilities': {'hover': True, 'vertical_takeoff': True, 'waypoint_navigation': True},
  'sensors': ['imu', 'gps', 'barometer', 'magnetometer']
}

def validate_profile(p: dict, *, archive_names=None) -> dict:
    if not isinstance(p, dict) or p.get('schema_version') != 1:
        raise ValueError('Нужен manifest.json со schema_version=1')
    ident = p.get('id')
    if not isinstance(ident, str) or not IDENT.fullmatch(ident):
        raise ValueError('id: строчные латинские буквы/цифры/_, от 2 до 48 символов')
    if not isinstance(p.get('name'), str) or not 1 <= len(p['name']) <= 100:
        raise ValueError('Неверное название модели')
    if p.get('vehicle_type') not in {'multirotor', 'fixed_wing', 'vtol', 'rover'}:
        raise ValueError('Неизвестный vehicle_type')
    autopilot = p.get('autopilot', {})
    if not isinstance(autopilot, dict) or autopilot.get('type') != 'px4' or not isinstance(autopilot.get('airframe_id'), int) or not 1 <= autopilot['airframe_id'] <= 100000:
        raise ValueError('Пока поддерживается только профиль автопилота PX4 с airframe_id')
    sim = p.get('simulation', {})
    if not isinstance(sim, dict) or sim.get('engine') != 'gazebo' or not isinstance(sim.get('model'), str):
        raise ValueError('Нужна simulation.engine=gazebo и model')
    if not re.fullmatch(r'[a-zA-Z0-9_]{2,80}', sim['model']):
        raise ValueError('Недопустимое имя модели Gazebo')
    if not isinstance(sim.get('built_in'), bool):
        raise ValueError('Укажите simulation.built_in')
    if not sim['built_in']:
        path = sim.get('model_file')
        if not isinstance(path, str) or PurePosixPath(path).suffix.lower() != '.sdf' or '..' in PurePosixPath(path).parts or path.startswith('/'):
            raise ValueError('У пользовательской модели требуется безопасный путь model_file (.sdf)')
        if archive_names is not None and path not in archive_names:
            raise ValueError('Не найден model_file: ' + path)
    if not isinstance(p.get('capabilities'), dict) or not all(isinstance(v, bool) for v in p['capabilities'].values()):
        raise ValueError('capabilities должен содержать булевы значения')
    if not isinstance(p.get('sensors'), list) or len(p['sensors']) > 30 or not all(isinstance(x, str) and len(x) <= 40 for x in p['sensors']):
        raise ValueError('Некорректный список sensors')
    return p

def ensure():
    VEHICLES.mkdir(parents=True, exist_ok=True)
    FLEETS.mkdir(parents=True, exist_ok=True)
    dest = VEHICLES / 'px4_x500' / 'manifest.json'
    if not dest.exists():
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(json.dumps(DEFAULT_X500, ensure_ascii=False, indent=2), encoding='utf-8')

def get_profiles():
    ensure()
    result = {}
    for file in sorted(VEHICLES.glob('*/manifest.json')):
        try:
            d = validate_profile(json.loads(file.read_text(encoding='utf-8')))
            if d['id'] == file.parent.name:
                result[d['id']] = d
        except (ValueError, OSError, TypeError):
            pass
    return result

def import_zip(content: bytes) -> str:
    ensure()
    if len(content) > 30 * 1024 * 1024:
        raise ValueError('ZIP не больше 30 МБ')
    with zipfile.ZipFile(io.BytesIO(content)) as z:
        files = [i for i in z.infolist() if not i.is_dir()]
        if len(files) > 300 or sum(i.file_size for i in files) > 100 * 1024 * 1024:
            raise ValueError('Слишком много или слишком большие файлы')
        names = set()
        for info in files:
            path = PurePosixPath(info.filename)
            if path.is_absolute() or '..' in path.parts or '\\' in info.filename or ':' in info.filename or not path.parts or path.suffix.lower() not in EXTENSIONS:
                raise ValueError('Недопустимое имя файла в архиве: ' + info.filename)
            if stat.S_ISLNK(info.external_attr >> 16):
                raise ValueError('Ссылки в ZIP запрещены')
            if info.filename in names:
                raise ValueError('Повторяющееся имя в ZIP')
            names.add(info.filename)
        if 'manifest.json' not in names:
            raise ValueError('Нет manifest.json в корне ZIP')
        manifest = validate_profile(json.loads(z.read('manifest.json')), archive_names=names)
        target = VEHICLES / manifest['id']
        if target.exists():
            raise ValueError('Профиль уже существует: ' + manifest['id'])
        target.mkdir(parents=True)
        try:
            for info in files:
                dest = target.joinpath(*PurePosixPath(info.filename).parts)
                dest.parent.mkdir(parents=True, exist_ok=True)
                with z.open(info) as source, dest.open('wb') as out:
                    shutil.copyfileobj(source, out)
        except Exception:
            shutil.rmtree(target, ignore_errors=True)
            raise
    return manifest['id']

# Fleet is a declaration, not a command to instantiate a vehicle.
def validate_fleet(fleet):
    if not isinstance(fleet, dict) or fleet.get('version') != 1:
        raise ValueError('fleet.version должен быть 1')
    agents = fleet.get('agents')
    if not isinstance(agents, list) or not 1 <= len(agents) <= 5:
        raise ValueError('Допускается 1–5 агентов')
    profiles = get_profiles()
    seen = set()
    for i, agent in enumerate(agents):
        if not isinstance(agent, dict) or not isinstance(agent.get('id'), str) or not IDENT.fullmatch(agent['id']) or agent['id'] in seen:
            raise ValueError('У каждого агента должен быть уникальный корректный id')
        seen.add(agent['id'])
        if agent.get('vehicle') not in profiles:
            raise ValueError('Не установлен профиль: ' + str(agent.get('vehicle')))
        spawn = agent.get('spawn')
        if not isinstance(spawn, list) or len(spawn) != 3 or any(type(v) not in (int,float) or not -10000 <= v <= 10000 for v in spawn):
            raise ValueError('spawn — три числовых координаты')
        if any(sum((a-b)**2 for a,b in zip(spawn[:2],other['spawn'][:2])) < 4 for other in agents[:i]):
            raise ValueError('Стартовые позиции должны быть разнесены хотя бы на 2 м')
    return fleet

def default_fleet():
    return {'version': 1, 'world': 'swarm_test', 'agents': [
        {'id': 'drone_1', 'vehicle': 'px4_x500', 'spawn': [0,0,0]},
        {'id': 'drone_2', 'vehicle': 'px4_x500', 'spawn': [5,0,0]},
        {'id': 'drone_3', 'vehicle': 'px4_x500', 'spawn': [0,5,0]},
    ]}

def save_fleet(fleet):
    ensure()
    validate_fleet(fleet)
    out = FLEETS / 'default.json'
    out.write_text(json.dumps(fleet, ensure_ascii=False, indent=2), encoding='utf-8')
    return out

def read_fleet():
    ensure()
    path = FLEETS / 'default.json'
    if path.exists():
        return validate_fleet(json.loads(path.read_text(encoding='utf-8')))
    return default_fleet()
