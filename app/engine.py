"""Asynchronous, shell-free commands for the known local Docker Compose project."""
from __future__ import annotations
import asyncio
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# GPU is the default rendering backend. Missing override is an explicit error, not silent software fallback.
COMPOSE = ['docker', 'compose', '-f', 'compose.yaml', '-f', 'compose.override.yaml', '-f', 'compose.ros2.yaml', '-f', 'compose.gpu.yaml']
CREATE_FLAGS = getattr(__import__('subprocess'), 'CREATE_NO_WINDOW', 0)

class CommandError(RuntimeError):
    pass

async def cmd(*args: str, timeout: int = 90, env=None):
    proc = await asyncio.create_subprocess_exec(*args, cwd=ROOT,
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
        creationflags=CREATE_FLAGS, env=env)
    try:
        output, _ = await asyncio.wait_for(proc.communicate(), timeout)
    except asyncio.TimeoutError:
        proc.kill()
        await proc.communicate()
        raise CommandError(f'Timeout ({timeout}s): {" ".join(args[:4])}')
    content = output.decode('utf-8', errors='replace').strip()
    if proc.returncode:
        raise CommandError(f'Exit {proc.returncode}: {content[-3500:]}')
    return content

async def compose(*args: str, timeout: int = 90):
    return await cmd(*COMPOSE, *args, timeout=timeout)

async def docker(*args: str, timeout: int = 25):
    return await cmd('docker', *args, timeout=timeout)

def compose_options(world='swarm_test', multi=False):
    if world not in ('swarm_test','swarm_field'):
        raise ValueError('Неизвестный мир')
    opts=COMPOSE.copy()
    if multi:
        opts += ['-f','compose.multi.yaml']
    if world=='swarm_field':
        if not (ROOT/'library/worlds/swarm_field/world.sdf').is_file():
            raise CommandError('Не установлен мир swarm_field')
        opts += ['-f','compose.field.yaml']
    return opts

async def configured_world(container='swarm-gazebo'):
    import json
    raw=await docker('inspect','--format','{{json .Config.Env}}',container,timeout=8)
    value=next((v.split('=',1)[1] for v in json.loads(raw) if v.startswith('SWARM_WORLD=')),'swarm_test')
    if value not in ('swarm_test','swarm_field'):
        raise CommandError('Неизвестный мир контейнера')
    return value

async def active_world():
    world=await configured_world()
    services=await docker('exec','swarm-gazebo','gz','service','-l',timeout=15)
    if '/world/'+world+'/create' not in services.splitlines():
        raise CommandError('Мир Gazebo ещё не готов: '+world)
    if await configured_world('swarm-ros2') != world:
        raise CommandError('ROS 2 и Gazebo настроены на разные миры; перезапустите стенд')
    return world

def fleet_environment(world, fleet=None):
    import json
    import vehicles
    cfg = vehicles.read_fleet() if fleet is None else fleet
    if any(a['vehicle'] != 'px4_x500' for a in cfg['agents']):
        raise CommandError('Запуск поддерживает только px4_x500')
    cfg = dict(cfg, world=world)
    return dict(os.environ, SWARM_FLEET_CONFIG=json.dumps(cfg, ensure_ascii=True, separators=(',', ':')))

async def active_fleet(container='swarm-gazebo'):
    import json
    raw = await docker('inspect','--format','{{json .Config.Env}}',container,timeout=8)
    config = next((v.split('=',1)[1] for v in json.loads(raw) if v.startswith('SWARM_FLEET_CONFIG=')), '')
    if not config:
        raise CommandError('Перезапустите стенд для применения единого режима роя')
    return json.loads(config)

async def start(on_step=lambda _:None, world='swarm_test', aruco_cameras=False, *, fleet=None, seed=42, headless=False):
    opts = compose_options(world, True)
    env = fleet_environment(world, fleet)
    if type(seed) is not int or not 0 <= seed <= 2147483647:
        raise ValueError("Некорректный seed симуляции")
    env["SWARM_SIM_SEED"] = str(seed)
    env['SWARM_HEADLESS'] = '1' if headless else '0'
    env['SWARM_ARUCO_CAMERAS'] = '1' if aruco_cameras else '0'
    if aruco_cameras:
        try:
            ready = await docker('image', 'inspect', '--format',
                                 '{{index .Config.Labels "swarm.aruco.runtime"}}', 'swarm-ros2-jazzy:step3')
        except CommandError:
            ready = ''
        if ready != '1':
            on_step('Собираю образ ROS 2 с поддержкой камер…')
            await cmd(*opts, 'build', 'ros2', timeout=3600, env=env)
    on_step('Запускаю Gazebo + PX4 по сохранённому составу роя…')
    # ROS shares the Gazebo network namespace; remove it before recreating Gazebo.
    await cmd(*opts,'rm','-s','-f','ros2',timeout=90,env=env)
    await cmd(*opts,'up','-d','--no-build','--no-deps','--force-recreate','gazebo',timeout=150,env=env)
    on_step('Пересоздаю ROS 2 в текущем сетевом пространстве Gazebo…')
    await cmd(*opts,'up','-d','--no-build','--no-deps','--force-recreate','ros2',timeout=150,env=env)
    return 'Контейнеры роя запущены; проверьте телеметрию'

async def restart(on_step=lambda _:None, world='swarm_test', aruco_cameras=False, *, seed=42, headless=False):
    return await start(on_step, world, aruco_cameras, seed=seed, headless=headless)

async def stop():
    return await compose('down',timeout=120)

async def wait_dds(on_step=lambda _:None):
    on_step('Ожидаю подключение PX4 к DDS Agent…')
    for _ in range(25):
        try:
            value = await dds_status()
            if 'Running, connected' in value:
                return 'DDS connected'
        except CommandError:
            pass
        await asyncio.sleep(2)
    raise CommandError('DDS не подключился за 50 секунд. Проверьте логи.')

async def dds_status():
    return await docker('exec','swarm-gazebo','sh','-lc',
        'cd /opt/PX4-Autopilot && ./build/px4_sitl_default/bin/px4-uxrce_dds_client status')

async def status():
    names = await docker('ps','--format','{{.Names}}')
    running = set(names.splitlines())
    result = {'gazebo': 'swarm-gazebo' in running, 'ros2': 'swarm-ros2' in running,
              'shared': False, 'dds': False}
    if result['gazebo'] and result['ros2']:
        try:
            a,b = await asyncio.gather(
                docker('exec','swarm-gazebo','readlink','/proc/self/ns/net'),
                docker('exec','swarm-ros2','readlink','/proc/self/ns/net'))
            result['shared'] = (a==b)
            if result['shared']:
                result['dds'] = 'Running, connected' in await dds_status()
        except CommandError:
            pass
    return result

async def logs(service='gazebo', n=100):
    if service not in ('gazebo','ros2'):
        raise ValueError('Unknown service')
    return await compose('logs','--no-color',f'--tail={int(n)}',service,timeout=30)

async def telemetry():
    # --once returns only after a sample; bounded via external timeout from Python.
    return await docker('exec','swarm-ros2','bash','-lc',
       'ros2 topic echo /fmu/out/vehicle_local_position --qos-reliability best_effort --once',timeout=20)

async def run_scenario(name: str, execute: bool):
    # basename only, fixed prefix in the mounted workspace: never a shell-provided path.
    if not name.endswith('.json') or Path(name).name != name:
        raise ValueError('Invalid scenario name')
    script='/workspace/ros2_ws/src/swarm_tools/scripts/run_scenario.py'
    location=f'/workspace/ros2_ws/experiments/scenarios/{name}'
    args=['docker','exec','swarm-ros2','python3',script,'--scenario',location]
    if execute:
        args.append('--execute')
    return await cmd(*args, timeout=360 if execute else 30)
