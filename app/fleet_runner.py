"""Run multi-agent SITL missions with ROS 2 and PX4 overlay activated."""
from __future__ import annotations
from pathlib import Path
import engine
import json
import tempfile
import asyncio

_ROS_COMMAND = (
    'source /opt/ros/jazzy/setup.bash && '
    'source /opt/px4_ws/install/setup.bash && '
    'exec python3 "$@"'
)

def command(name: str, communication):
    if not name.endswith('.json') or Path(name).name != name:
        raise ValueError('Invalid scenario filename')
    script = '/workspace/ros2_ws/src/swarm_tools/scripts/run_fleet_scenario.py'
    location = '/workspace/ros2_ws/experiments/scenarios/' + name
    return [
        'docker', 'exec', 'swarm-ros2',
        'bash', '-lc', _ROS_COMMAND, 'swarm-fleet-runner',
        script, '--scenario', location, '--communication', json.dumps(communication or {}),
    ]


async def plan(name: str, communication):
    args = command(name, communication)
    return json.loads(await engine.cmd(*args, '--print-plan', timeout=30))


async def run(name: str, execute: bool, communication=None, resolved_plan=None, *, repeat_of=None):
    args = command(name, communication)
    if repeat_of is not None:
        args.extend(['--repeat-of', repeat_of])
    if not execute:
        return await engine.cmd(*args, timeout=30)
    if resolved_plan is None:
        return await engine.cmd(*args, '--execute', timeout=360)
    experiments = engine.ROOT / 'ros2_ws' / 'experiments'
    with tempfile.TemporaryDirectory(dir=experiments, prefix='plan-') as folder:
        path = Path(folder) / 'scenario.json'
        path.write_text(json.dumps(resolved_plan, ensure_ascii=False), encoding='utf-8')
        location = f'/workspace/ros2_ws/experiments/{path.parent.name}/{path.name}'
        return await engine.cmd(*args, '--execute', '--plan-file', location, timeout=990 if resolved_plan.get('allocation') == 'survey' else 360)


async def repeat(folder: Path, on_step=print):
    """Reset the local SITL and execute a saved, already allocated plan."""
    import mission_pads
    def read(name):
        return json.loads((folder / name).read_text(encoding='utf-8'))

    if (folder / 'experiment.json').is_file():
        recipe = read('experiment.json')
        if recipe.get('version') != 1:
            raise ValueError('Неизвестная версия описания эксперимента')
        plan, fleet, channel = (recipe[k] for k in ('scenario', 'fleet', 'communication'))
        cameras, seed = recipe['cameras'], recipe['simulator_seed']
    else:
        if not all((folder / name).is_file() for name in ('fleet.json', 'scenario.json', 'communication_config.json')):
            raise ValueError('В результате отсутствуют состав, план или параметры связи для повтора')
        plan, fleet, channel = map(read, ('scenario.json', 'fleet.json', 'communication_config.json'))
        cameras = plan.get('aruco', {}).get('source') == 'gazebo'
        seed = None
    if seed is None:
        seed = channel['seed']
        on_step(f'Исходный seed Gazebo неизвестен. Для нового запуска используется {seed}.')
    if plan.get('aruco', {}).get('source') == 'ros':
        raise ValueError('Для повтора с внешними камерами требуется воспроизведение исходных ROS-кадров')
    world = fleet['world']
    await engine.start(on_step, world, cameras, fleet=fleet, seed=seed, headless=True)
    expected = len(fleet['agents'])
    prefix = 'x500_mono_cam_down' if cameras else 'x500'
    clock = asyncio.get_running_loop()
    deadline = clock.time() + 120
    while clock.time() < deadline:
        try:
            models = await engine.docker('exec', 'swarm-gazebo', 'gz', 'model', '--list', timeout=5)
            names = {line.strip().removeprefix('- ').strip() for line in models.splitlines()}
            if all(f'{prefix}_{i}' in names for i in range(expected)):
                break
        except engine.CommandError as exc:
            if 'is not running' in str(exc):
                raise engine.CommandError('Gazebo остановился при подготовке повтора') from exc
        await asyncio.sleep(1)
    else:
        raise engine.CommandError('Состав роя не появился в Gazebo после перезапуска')
    if plan['type'] == 'fleet_mission':
        await mission_pads.spawn(world, fleet, plan)
    on_step(f"Повтор {folder.name}, seed Gazebo {seed}, seed связи {channel['seed']}")
    return await run('replay.json', True, channel, plan, repeat_of=folder.name)
