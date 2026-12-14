"""Swarm Lab v0.1. A local-only NiceGUI control panel for the existing Docker project."""
from __future__ import annotations
import asyncio
import json
from pathlib import Path
from nicegui import ui
import engine
import fleet_runner
import library
import metrics
import mission_map
import mission_pads
import vehicles

library.paths()
vehicles.ensure()

@ui.page('/')
def index():
    # NiceGUI page content must be created inside the page function.
    ui.colors(primary='#0d9488', secondary='#475569', accent='#0891b2', positive='#059669', negative='#dc2626')
    busy={'value':False}
    mission_busy={'value':False}
    mission_lines=[]
    fleet_rows=[]
    route_rows={}
    route_meta={'scenario':None}
    xy_view={'scale':'5'}
    fleet_current={'world':'swarm_test'}
    mode={'value':'unknown'}
    agent_poll={'running':False}

    ui.add_head_html('''<style>
       body {background:#f3f6f9;} .nicegui-content {max-width:1250px; margin:0 auto;}
       .panel {border:1px solid #e2e8f0; border-radius:15px; background:white; padding:18px;}
       .mono {font-family:Consolas,monospace;white-space:pre-wrap;overflow-wrap:anywhere;}
       .agent-led {width:11px;height:11px;border-radius:50%;flex-shrink:0;display:inline-block;}
       .led-green {background:#16a34a;} .led-red {background:#dc2626;} .led-yellow {background:#eab308;}
       .swarm-upload-hidden {position:absolute!important;left:-9999px!important;top:0!important;width:1px!important;height:1px!important;opacity:0!important;pointer-events:none!important;}
       </style>''')

    def make_file_picker(label, ext, callback):
        # QUploader's own 0B / 0% panel is hidden until real upload begins.
        holder=ui.column().classes('w-full max-w-lg gap-1')
        with holder:
            uploader=ui.upload(auto_upload=True).props(f'accept={ext} max-files=1').classes('w-full swarm-upload-hidden')
            uploader.on('added',lambda:uploader.classes(remove='swarm-upload-hidden'),args=[])
            uploader.on_begin_upload(lambda:uploader.classes(remove='swarm-upload-hidden'))
            uploader.on_rejected(lambda:ui.notify('Файл отклонён: проверьте формат и размер',color='warning'))
            async def process(e):
                try:
                    await callback(e)
                finally:
                    uploader.classes(add='swarm-upload-hidden')
                    uploader.reset()
            uploader.on_upload(process)
            ui.button(label,icon='upload_file',on_click=lambda:uploader.run_method('pickFiles')).props('outline')
        return uploader

    with ui.row().classes('w-full items-center justify-between py-4'):
        with ui.column().classes('gap-0'):
            ui.label('SWARM LAB').classes('text-3xl font-bold tracking-tight text-slate-800')
            ui.label('PX4 · Gazebo Harmonic · ROS 2 Jazzy').classes('text-sm text-slate-500')
        ui.badge('LOCAL · v0.7 · GPU').props('outline color=teal')

    with ui.tabs().classes('w-full').props('inline-label align=left') as tabs:
        tab_control=ui.tab('Стенд',icon='dashboard')
        tab_scenarios=ui.tab('Сценарии',icon='route')
        tab_worlds=ui.tab('Библиотека',icon='inventory_2')
        tab_vehicles=ui.tab('Дроны',icon='flight')
        tab_map=ui.tab('Карта миссии',icon='map')
        tab_comm=ui.tab('Коммуникация',icon='wifi')
        tab_results=ui.tab('Результаты',icon='analytics')
    with ui.tab_panels(tabs,value=tab_control).classes('w-full bg-transparent'):
        with ui.tab_panel(tab_control).classes('px-0'):
            with ui.row().classes('w-full gap-3'):
                with ui.card().classes('flex-1 min-w-64'):
                    ui.label('Gazebo + PX4').classes('font-semibold')
                    gz=ui.label('Проверка…').classes('text-slate-500')
                with ui.card().classes('flex-1 min-w-64'):
                    ui.label('ROS 2').classes('font-semibold')
                    ros=ui.label('Проверка…').classes('text-slate-500')
                with ui.card().classes('flex-1 min-w-64'):
                    ui.label('DDS и сеть').classes('font-semibold')
                    dds=ui.label('Проверка…').classes('text-slate-500')
            with ui.card().classes('w-full'):
                ui.label('Управление стендом').classes('text-lg font-semibold')
                world_select=ui.select({'swarm_test':'swarm_test — тестовый полигон','swarm_field':'swarm_field — поле с препятствиями'},value='swarm_test',label='Мир при следующем запуске').classes('w-full max-w-lg')
                headless=ui.switch('Серверный режим без окна Gazebo', value=False)
                sim_seed=ui.number('Seed Gazebo', value=42, min=0, max=2147483647, step=1)
                aruco_cameras=ui.switch('Камеры X500: вниз и вбок',value=False)
                active_world_label=ui.label('Активный мир: проверка…').classes('text-sm text-slate-600')
                ui.label('Выбор применяется при запуске или перезапуске. Остановите полёт перед сменой мира.').classes('text-xs text-slate-500')
                with ui.row().classes('gap-2 flex-wrap'):
                    start_btn=ui.button('Запустить',icon='play_arrow',color='positive')
                    restart_btn=ui.button('Перезапустить мир',icon='restart_alt')
                    stop_btn=ui.button('Остановить всё',icon='stop',color='negative').props('outline')
                    refresh_btn=ui.button('Обновить статус',icon='refresh').props('outline')
                ui.label('Важно: после старта/перезапуска Gazebo ROS 2 пересоздаётся в его актуальном netns.').classes('text-xs text-slate-500')
                fleet_state=ui.label('Состав при следующем запуске: проверка…').classes('text-sm text-slate-600')
                ui.label('Состав (1–5 аппаратов) настраивается на вкладке «Дроны». GPU используется по умолчанию.').classes('text-xs text-slate-500')
            with ui.card().classes('w-full'):
                with ui.row().classes('w-full items-center justify-between'):
                    ui.label('Состояние аппаратов').classes('text-lg font-semibold')
                    ui.button('Проверить связь',icon='sync',on_click=lambda:refresh_agents()).props('outline size=sm')
                agent_state_info=ui.label('Ожидаю телеметрию…').classes('text-xs text-slate-500')
                agent_state_list=ui.column().classes('w-full gap-2')
                ui.label('Зелёный — получено новое сообщение ROS 2; красный — нет данных за время проверки; жёлтый — проверяется. Обновление примерно раз в 15 секунд.').classes('text-xs text-slate-500')

            with ui.card().classes('w-full'):
                with ui.row().classes('w-full items-center justify-between'):
                    ui.label('Логи и диагностика').classes('text-lg font-semibold')
                    log_target=ui.select({'gazebo':'Gazebo / PX4','ros2':'ROS 2 / DDS'},value='gazebo').classes('w-48')
                    log_btn=ui.button('Показать логи',icon='article').props('outline')
                    smoke_btn=ui.button('Проверить DDS + телеметрию',icon='fact_check').props('outline')
                output=ui.log(max_lines=250).classes('w-full h-72 text-xs bg-slate-950 text-emerald-300 rounded-lg p-3')
                output.push('Swarm Lab запущен. Управление доступно только локально.')

        with ui.tab_panel(tab_scenarios).classes('px-0'):
            with ui.card().classes('w-full'):
                ui.label('Сценарии полёта').classes('text-lg font-semibold')
                ui.label('Все сценарии выполняются в едином режиме роя. Для одиночного сценария сохраните состав из одного аппарата.').classes('text-sm text-slate-500')
                scenario_select=ui.select(options={},label='Выберите сценарий').classes('w-full max-w-xl')
                scenario_card=ui.column().classes('w-full')
                with ui.expansion('Редактировать маршруты дронов (для fleet_waypoints)',icon='edit_route').classes('w-full'):
                    ui.label('NED относительно позиции каждого дрона при запуске сценария. Отрицательный Z означает высоту над стартом.').classes('text-xs text-slate-500')
                    route_cards=ui.column().classes('w-full')
                    route_save_btn=ui.button('Сохранить маршруты',icon='save',color='primary')
                    route_feedback=ui.label('').classes('text-sm text-slate-500')
                with ui.row().classes('gap-2'):
                    validate_btn=ui.button('Проверить сценарий',icon='checklist').props('outline')
                    fly_btn=ui.button('Выполнить в SITL',icon='flight_takeoff',color='negative')
                mission_status=ui.label('Миссия не запущена').classes('text-sm text-slate-500')
                with ui.row().classes('w-full items-center justify-between'):
                    ui.label('Вывод последней операции').classes('text-sm text-slate-500')
                    with ui.row().classes('gap-2'):
                        mission_clear_btn=ui.button('Очистить',icon='delete_sweep').props('outline size=sm')
                        mission_copy_btn=ui.button('Скопировать вывод',icon='content_copy').props('outline size=sm')
                mission_output=ui.log(max_lines=500).classes('w-full h-52 text-xs bg-slate-950 text-emerald-300 rounded-lg p-3')
                ui.separator()
                ui.label('Импорт сценария .json').classes('font-medium')
                scenario_uploader=make_file_picker('Импортировать сценарий (.json)', '.json', lambda e:import_json(e))
                ui.label('Сценарий копируется в ros2_ws/experiments/scenarios — папку, доступную контейнеру.').classes('text-xs text-slate-500')

        with ui.tab_panel(tab_worlds).classes('px-0'):
            with ui.card().classes('w-full'):
                ui.label('Библиотека миров').classes('text-lg font-semibold')
                ui.label('Можно импортировать ZIP с manifest.json, world.sdf и ресурсами. В v0.1 мир сохраняется, но не переключает запущенный Gazebo автоматически.').classes('text-sm text-slate-500')
                world_uploader=make_file_picker('Импортировать мир (ZIP)', '.zip', lambda e:import_world(e))
                world_list=ui.column().classes('w-full')
                ui.button('Обновить список',on_click=lambda:show_worlds(),icon='refresh').props('outline')

        with ui.tab_panel(tab_vehicles).classes('px-0'):
            with ui.card().classes('w-full'):
                ui.label('Библиотека моделей БПЛА').classes('text-lg font-semibold')
                ui.label('Профили описывают тип, модель Gazebo и возможности. Импорт ZIP сохраняет ресурсы, но не запускает произвольную модель автоматически.').classes('text-sm text-slate-500')
                profile_list=ui.column().classes('w-full')
                vehicle_uploader=make_file_picker('Импортировать модель (ZIP)', '.zip', lambda e:import_vehicle(e))
                ui.button('Обновить профили',on_click=lambda:show_profiles(),icon='refresh').props('outline')
            with ui.card().classes('w-full'):
                ui.label('Конфигурация роя').classes('text-lg font-semibold')
                ui.label('Декларация состава роя отделена от сценария. Пока одиночный контроллер умеет летать только на x500_0.').classes('text-sm text-slate-500')
                with ui.row().classes('w-full justify-between items-center'):
                    ui.label('Состав аппаратов').classes('font-medium')
                    fleet_count=ui.badge('3 аппарата').props('outline')
                fleet_cards=ui.column().classes('w-full gap-3')
                with ui.row().classes('gap-2 flex-wrap'):
                    fleet_add_btn=ui.button('Добавить дрон',icon='add').props('outline')
                    fleet_check_btn=ui.button('Проверить состав',icon='fact_check').props('outline')
                    fleet_save_btn=ui.button('Сохранить состав',icon='save',color='primary')
                fleet_feedback=ui.label('Изменения вступают в силу после сохранения и перезапуска роя.').classes('text-xs text-slate-500')
                with ui.expansion('Дополнительно: посмотреть JSON',icon='data_object').classes('w-full'):
                    ui.label('JSON создаётся конструктором автоматически.').classes('text-xs text-slate-500')
                    fleet_json_preview=ui.code('{}',language='json').classes('w-full')

        with ui.tab_panel(tab_map).classes('px-0'):
            with ui.card().classes('w-full'):
                mission_map.mount(lambda name: (show_scenarios(), scenario_select.set_value(name)),
                                  lambda cfg: (render_fleet(cfg['agents']), update_fleet_state()),
                                  lambda: busy['value'] or mission_busy['value'],
                                  lambda: world_select.value)

        with ui.tab_panel(tab_comm).classes('px-0'):
            with ui.card().classes('w-full'):
                ui.label('Модель межагентной связи').classes('text-lg font-semibold')
                ui.label('Параметры применяются при следующем запуске сценария. Канал не передаёт команды PX4. В миссиях с локальным взаимодействием сообщения влияют на решения агентов.').classes('text-sm text-slate-500')
                comm_enabled=ui.switch('Обмен сообщениями между агентами',value=True)
                comm_topology=ui.select({'full':'Полносвязная','radius':'По радиусу','ring':'Кольцевая'},value='radius',label='Топология').classes('w-full max-w-md')
                with ui.row().classes('w-full gap-4 flex-wrap'):
                    comm_range=ui.number('Радиус, м',value=30,min=0.1,max=10000,step=1)
                    comm_loss=ui.number('Потеря пакетов, %',value=5,min=0,max=100,step=1)
                    comm_delay=ui.number('Задержка, мс',value=50,min=0,max=10000,step=10)
                    comm_jitter=ui.number('Джиттер, мс',value=10,min=0,max=10000,step=5)
                with ui.row().classes('w-full gap-4 flex-wrap'):
                    comm_rate=ui.number('Пропускная способность отправителя, байт/с',value=20000,min=1,max=10000000,step=100)
                    comm_period=ui.number('Период отправки, с',value=0.5,min=0.2,max=10,step=0.1)
                    comm_ttl=ui.number('Срок актуальности, с',value=2,min=0.2,max=60,step=0.1)
                    comm_seed=ui.number('Seed связи',value=42,min=0,max=2147483647,step=1)
                ui.label('Полносвязная и кольцевая топологии не ограничены радиусом. Задержка учитывает очередь отправителя; доставка проверяется каждые 100 мс по монотонным часам.').classes('text-xs text-slate-500')
                ui.label('После полёта откройте «Результаты» → все аппараты: статистика доставки и журнал пакетов.').classes('text-sm')
        with ui.tab_panel(tab_results).classes('px-0'):
            with ui.card().classes('w-full'):
                ui.label('Результаты экспериментов').classes('text-lg font-semibold')
                ui.label('Читаем файлы из ros2_ws/experiments/results. Никаких вымышленных метрик.').classes('text-sm text-slate-500')
                with ui.row().classes('w-full items-end gap-3'):
                    result_select=ui.select(options={},label='Выбрать запуск').classes('w-full max-w-xl')
                    repeat_btn=ui.button('Перезапустить стенд и повторить выбранный эксперимент')
                    result_refresh_btn=ui.button('Обновить историю',icon='refresh').props('outline')
                result_details=ui.column().classes('w-full')
                ui.label('Метрики рассчитываются только по существующим CSV. Диагностика PX4 после посадки пока не записывается.').classes('text-xs text-slate-500')

    def log(message):
        output.push(str(message))

    def mission_log(message):
        value=str(message)
        mission_lines.append(value)
        mission_output.push(value)

    def mission_clear():
        mission_lines.clear()
        mission_output.clear()

    async def mission_copy():
        if not mission_lines:
            ui.notify('Вывод пуст',color='warning')
            return
        # Client-side clipboard needs localhost/secure context; NiceGUI serves on localhost.
        await ui.run_javascript('navigator.clipboard.writeText(' + json.dumps('\n'.join(mission_lines), ensure_ascii=False) + ')')
        ui.notify('Вывод скопирован',color='positive')

    def show_worlds():
        world_list.clear()
        with world_list:
            worlds=sorted(library.WORLDS.glob('*/manifest.json'))
            if not worlds:
                ui.label('Пока нет установленных миров').classes('text-slate-500')
            for p in worlds:
                try:
                    obj=json.loads(p.read_text(encoding='utf-8'))
                    with ui.row().classes('w-full items-center gap-4 border-b py-2'):
                        ui.icon('terrain',color='teal')
                        ui.label(obj.get('name',p.parent.name)).classes('font-medium')
                        ui.badge(p.parent.name).props('outline')
                        ui.label('Доступен на вкладке «Стенд»' if p.parent.name=='swarm_field' else 'Установлен, запуск не поддерживается').classes('text-xs text-slate-500')
                except Exception:
                    pass

    def refresh_results(select_latest=False):
        paths=library.result_items()
        choices={p.name:p.name for p in paths}
        previous=result_select.value
        result_select.options=choices
        if select_latest or previous not in choices:
            result_select.value=next(iter(choices), None)
        result_select.update()
        show_result()

    current_result={'data':None}
    active_agent={'id':'all'}

    def show_result():
        result_details.clear()
        selection=result_select.value
        if not selection:
            with result_details: ui.label('Экспериментов пока нет').classes('text-slate-500')
            return
        root=library.RESULTS.resolve()
        folder=(root / selection).resolve()
        if folder.parent!=root:
            with result_details: ui.label('Недопустимый путь').classes('text-red-600')
            return
        try:
            data=metrics.load_run(folder)
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as err:
            with result_details: ui.label('Не удалось прочитать результаты: '+str(err)).classes('text-red-600')
            return
        if data is None:
            with result_details: ui.label('Нет summary.json — неполный эксперимент').classes('text-slate-500')
            return
        current_result['data']=data
        active_agent['id']='all'
        with result_details:
            ui.label('Сводка и выбор аппарата').classes('text-lg font-semibold')
            zoom_selector=ui.select({'auto':'Автоматический','1':'±1 м','5':'±5 м','10':'±10 м'},value=xy_view['scale'],label='Масштаб XY').classes('w-36')
            agent_selector=ui.select({'all':'Весь рой', **{k:k + (' · '+a['profile'] if a.get('profile') else '') for k,a in data['agents'].items()}},value='all',label='Показать результаты').classes('w-full max-w-md')
            agent_content=ui.column().classes('w-full')
            def change_agent(e=None):
                active_agent['id']=agent_selector.value
                render_agent(data,agent_content,active_agent['id'])
            agent_selector.on('update:model-value',change_agent)
            zoom_selector.on('update:model-value',lambda e:(xy_view.update(scale=zoom_selector.value),change_agent()))
            change_agent()
            survey = data['summary'].get('survey')
            if survey:
                ui.label(f"Оценка покрытия: {survey['observed_m2']:.1f} из {survey['area_m2']:.1f} м² ({survey['coverage_pct']:.1f}%)")
                for ident, stats in survey['agents'].items():
                    ui.label(f"{ident}: {stats['frames']} кадров, {stats['observed_m2']:.1f} м²")
                history = folder / 'survey.jsonl'
                if history.is_file():
                    assignments, timeline = [], {0: 0}
                    count = 0
                    with history.open(encoding='utf-8') as stream:
                        for line in stream:
                            record = json.loads(line)
                            if record['event'] == 'grid':
                                cells = record['rows'] * record['cols']
                            elif record['event'] == 'task_assigned':
                                assignments.append(record)
                            elif record['event'] == 'camera_frame':
                                count += len(record['new_cells'])
                                timeline[int(record['elapsed_s'])] = round(100 * count / cells, 1)
                    ui.echart({
                        'title': {'text': 'Покрытие района'},
                        'tooltip': {'trigger': 'axis'},
                        'xAxis': {'type': 'value', 'name': 'с'},
                        'yAxis': {'type': 'value', 'name': '%', 'max': 100},
                        'series': [{'type': 'line', 'step': 'end', 'showSymbol': False,
                                    'data': list(timeline.items())}],
                    }).classes('w-full h-64')
                    with ui.expansion('Назначения на старте').classes('w-full'):
                        for item in assignments:
                            ui.label(f"{item['agent']} · {item.get('task_id', 'проход')} · "
                                     f"{item['start_en']} → {item['end_en']} м (E, N)")
            search = data['summary'].get('search')
            if search:
                detection = search.get('detection')
                result = (f"{detection['agent']}, {detection['elapsed_s']} с от запуска"
                          if detection else 'метка не обнаружена')
                ui.label(f"Поиск ArUco {search['target_id']} · {result}")
            for ident, summary in data['summary'].get('agents', {}).items():
                if 'aruco_confirmations' in summary:
                    ids = ', '.join(str(e['marker_id']) for e in summary['aruco_confirmations'])
                    ui.label(f"{ident} · ArUco: {ids or 'ожидаемая метка не подтверждена'}").classes('text-sm')
            with ui.expansion('Исходный summary.json',icon='data_object').classes('w-full'):
                ui.code(json.dumps(data['summary'],ensure_ascii=False,indent=2),language='json').classes('w-full')
            ui.label('Диагностика PX4 после посадки и статистика радиоканала появятся только при наличии соответствующих записей.').classes('text-xs text-slate-500')

    def render_agent(data, container, agent_id):
        container.clear()
        def fmt(val, unit='', precision=2):
            return '—' if val is None else f'{val:.{precision}f}{unit}'
        def cards(pairs):
            with ui.row().classes('w-full gap-3 flex-wrap'):
                for title,val in pairs:
                    with ui.card().classes('grow min-w-36'):
                        ui.label(title).classes('text-xs text-slate-500')
                        ui.label(str(val)).classes('text-lg font-semibold')
        def xy_points(track,name):
            if not track:
                return []
            # Fleet offsets belong to Gazebo world; PX4 local origin is independent.
            # This is an approximate projection and requires calibration for collision checks.
            cfg=next((a for a in data['fleet'].get('agents',[]) if a.get('id')==name),None)
            sy,sx=(cfg.get('spawn',[0,0,0])[:2] if cfg else (0,0))
            x0,y0=track[0]['x'],track[0]['y']
            return [[round(sx+r['x']-x0,3),round(sy+r['y']-y0,3)] for r in track]
        def xy_series(track,name):
            return {'type':'line','name':name,'data':xy_points(track,name),'showSymbol':False}
        def xy_axes(pairs):
            coords=[p for name,track in pairs for p in xy_points(track,name)]
            if not coords:
                coords=[[0,0]]
            xmin,xmax=min(p[0] for p in coords),max(p[0] for p in coords)
            ymin,ymax=min(p[1] for p in coords),max(p[1] for p in coords)
            cx,cy=(xmin+xmax)/2,(ymin+ymax)/2
            span=max(xmax-xmin,ymax-ymin)
            half=max(0.5,span*0.65) if xy_view['scale']=='auto' else max(float(xy_view['scale']),span/2+0.1)
            return {'xAxis':{'type':'value','name':'Север, м','min':round(cx-half,2),'max':round(cx+half,2)},
                    'yAxis':{'type':'value','name':'Восток, м','min':round(cy-half,2),'max':round(cy+half,2)},
                    'grid':{'left':'13%','top':'15%','width':245,'height':245}}
        def markers(track,name):
            pts=xy_points(track,name)
            if not pts:return []
            return [{'type':'scatter','name':name+' старт','data':[pts[0]],'symbol':'circle','symbolSize':11},
                    {'type':'scatter','name':name+' посадка','data':[pts[-1]],'symbol':'diamond','symbolSize':11}]
        def target_series(track,name):
            cfg=next((a for a in data['fleet'].get('agents',[]) if a.get('id')==name),None)
            sy,sx=(cfg.get('spawn',[0,0,0])[:2] if cfg else (0,0))
            obj=data['scenario'];routes=obj.get('routes',{})
            if name not in routes:return []
            return [{'type':'line','name':name+' план','data':[[sx+p['offset_ned'][0],sy+p['offset_ned'][1]] for p in routes[name]],
                     'lineStyle':{'type':'dashed','width':2},'showSymbol':True,'symbolSize':6}]
        def height_series(track,name):
            return {'type':'line','name':name,'data':[[round(r['t'],2),round(r['alt'],3)] for r in track], 'showSymbol':False}
        with container:
            ui.label('XY показывает отклонения от стартовой позиции; для нескольких дронов добавлены смещения из fleet.json. Это оценка PX4 (EKF2), а не истинная траектория Gazebo.').classes('text-xs text-slate-500')
            if agent_id=='all':
                group=data['group']
                cards([('Статус','Успех' if data['summary'].get('success') else 'Ошибка'),
                       ('Агентов',str(group['agents_total'])),
                       ('С телеметрией',str(group['agents_with_data'])),
                       ('Длительность (макс.)',fmt(group['duration_s'],' с')),
                       ('Путь суммарно',fmt(group['total_path_length_m'],' м')),
                       ('Макс. высота',fmt(group['max_altitude_m'],' м'))])
                ui.label('Общие показатели рассчитаны по всем доступным траекториям; длительность — максимальная из индивидуальных.').classes('text-xs text-slate-500')
                tracks=[(k,a['track']) for k,a in data['agents'].items() if a['track']]
                if tracks:
                    with ui.row().classes('w-full gap-3'):
                        with ui.card().classes('grow min-w-72'):
                            ui.label('Траектории всех дронов (NED), м').classes('font-medium')
                            ui.echart({'animation':False,'legend':{},'tooltip':{'trigger':'item'},**xy_axes(tracks),'series':[s for k,tr in tracks for s in ([xy_series(tr,k)]+markers(tr,k)+target_series(tr,k))]}).classes('w-full h-80')
                        with ui.card().classes('grow min-w-72'):
                            ui.label('Высота каждого дрона, м').classes('font-medium')
                            ui.echart({'animation':False,'legend':{},'tooltip':{'trigger':'axis'},'xAxis':{'type':'value','name':'Время, с'},'yAxis':{'type':'value','name':'Высота, м'},'series':[height_series(tr,k) for k,tr in tracks]}).classes('w-full h-72')
                else:
                    ui.label('Нет траекторий: графики отсутствуют').classes('text-slate-500')
                if data['scenario'].get('type')=='fleet_mission':
                    cards([('Мин. дистанция (оценка)',fmt(data['summary'].get('min_separation_m'),' м')),('Эпизоды <2.5 м',str(data['summary'].get('close_episodes',0))),('Решений уступить',str(sum(a['summary'].get('yield_count',0) for a in data['agents'].values())))])
                channel=data['summary'].get('communication')
                if data['summary'].get('communication_error') or (channel and channel.get('error')):
                    ui.label('Ошибка модели связи: '+str(data['summary'].get('communication_error') or channel['error'])).classes('text-red-600')
                if channel:
                    ratio=channel.get('delivery_ratio')
                    cards([('Попыток',str(channel['attempted'])),('Доставлено',str(channel['delivered'])),
                           ('Доля доставки',f'{ratio*100:.1f} %' if ratio is not None else '—'),
                           ('Средняя задержка',fmt(channel.get('mean_latency_ms'),' мс')),
                           ('Вне радиуса',str(channel['out_of_range'])),('Случайные потери',str(channel['random_loss'])),
                           ('Просрочено',str(channel['expired'])),('Не доставлено к завершению',str(channel['pending_at_end'])),
                           ('Нет телеметрии получателя',str(channel['unavailable']))])
                    ui.label('Соседи на момент завершения: '+json.dumps(channel['neighbors'],ensure_ascii=False)).classes('text-xs text-slate-500')
                comm=group['communication']
                if comm:
                    with ui.expansion(f'Сообщения радиоканала ({len(comm)})',icon='wifi').classes('w-full'):
                        for row in comm[:200]:
                            ui.label(json.dumps(row,ensure_ascii=False)).classes('text-xs font-mono')
                else:
                    ui.label('Нет записей канала связи для этого запуска.').classes('text-xs text-slate-500')
            else:
                agent=data['agents'][agent_id];stats=agent['statistics'];track=agent['track']; summary=agent['summary']
                cards([('Аппарат',agent_id),('Пройденных точек',f"{summary.get('completed_waypoints','?')}/{summary.get('total_waypoints','?')}"),
                       ('Длительность',fmt(stats['duration_s'],' с')),('Путь',fmt(stats['path_length_m'],' м')),
                       ('Макс. высота',fmt(stats['max_altitude_m'],' м')),('Средняя ошибка',fmt(stats['mean_target_error_m'],' м')),('Макс. уход от старта XY',fmt(stats['max_horizontal_displacement_m'],' м')),('Смещение посадки XY',fmt(stats['landing_horizontal_displacement_m'],' м'))])
                if data['scenario'].get('type')=='fleet_mission':
                    cards([('Уступаний',str(summary.get('yield_count',0))),('Ожидание',fmt(summary.get('waiting_s'),' с')),('Ошибка посадки XY',fmt(summary.get('landing_xy_error_m'),' м'))])
                if track:
                    goals=data['scenario'].get('mission',{}).get('points',[])
                    goal_xy=[p['ned'][:2] for p in goals if isinstance(p,dict) and len(p.get('ned',[]))==3]
                    with ui.row().classes('w-full gap-3'):
                        with ui.card().classes('grow min-w-72'):
                            ui.label('Траектория XY (NED), м').classes('font-medium')
                            ui.echart({'animation':False,'tooltip':{'trigger':'item'},**xy_axes([(agent_id,track)]),'series':[xy_series(track,agent_id)]+markers(track,agent_id)+target_series(track,agent_id)+([{'type':'scatter','name':'Точки','data':goal_xy,'symbolSize':9}] if goal_xy else [])}).classes('w-full h-80')
                        with ui.card().classes('grow min-w-72'):
                            ui.label('Высота относительно старта, м').classes('font-medium')
                            ui.echart({'animation':False,'xAxis':{'type':'value','name':'Время, с'},'yAxis':{'type':'value','name':'Высота, м'},'series':[height_series(track,agent_id)]}).classes('w-full h-64')
                    errors=[[round(r['t'],2),round(r['error'],3)] for r in track if r['phase']=='WAYPOINT' and r['error'] is not None]
                    if errors:
                        with ui.card().classes('w-full'):
                            ui.label('Расстояние до заданной точки, м').classes('font-medium')
                            ui.echart({'animation':False,'xAxis':{'type':'value','name':'Время, с'},'yAxis':{'type':'value','name':'Ошибка, м'},'series':[{'type':'line','data':errors,'showSymbol':False}]}).classes('w-full h-64')
                else:
                    ui.label('У этого дрона нет trajectory.csv').classes('text-slate-500')
                with ui.expansion('События этого дрона',icon='list_alt').classes('w-full'):
                    for event in agent['events'][-100:]:
                        ui.label(f"{event.get('elapsed_s','?')} с · {event.get('event','')} · {event.get('detail','')}").classes('text-xs font-mono')

    def show_profiles():
        profile_list.clear()
        with profile_list:
            for key,p in vehicles.get_profiles().items():
                with ui.row().classes('w-full items-center gap-3 border-b py-2'):
                    ui.icon('flight',color='teal')
                    ui.label(p['name']).classes('font-semibold')
                    ui.badge(key).props('outline')
                    ui.label(' · '.join(p.get('sensors',[]))).classes('text-xs text-slate-500')
                    ui.badge('встроенная' if p['simulation']['built_in'] else 'пользовательская').props('outline')

    async def import_vehicle(e):
        try:
            key=vehicles.import_zip(await e.file.read())
            ui.notify('Профиль установлен: '+key,color='positive')
            show_profiles()
        except Exception as err:
            ui.notify(str(err),color='negative',multi_line=True)

    def read_fleet_form():
        agents=[]
        for row in fleet_rows:
            try:
                coords=[float(field.value) for field in row['coords']]
            except (TypeError,ValueError):
                raise ValueError('Координаты должны быть числами')
            agents.append({'id':str(row['id'].value).strip(),
                           'vehicle':row['model'].value,'spawn':coords})
        return vehicles.validate_fleet({'version':1,'world':fleet_current['world'],'agents':agents})

    def snapshot_form():
        result=[]
        for row in fleet_rows:
            try:
                coords=[float(c.value) for c in row['coords']]
            except (TypeError,ValueError):
                coords=[0.,0.,0.]
            result.append({'id':str(row['id'].value or '').strip(), 'vehicle':row['model'].value,'spawn':coords})
        return result

    def render_fleet(agents):
        fleet_cards.clear()
        fleet_rows.clear()
        profiles=vehicles.get_profiles()
        choices={k:v['name'] for k,v in profiles.items()}
        fleet_count.set_text(f'{len(agents)} аппаратов')
        with fleet_cards:
            for idx,agent in enumerate(agents):
                with ui.card().classes('w-full border border-slate-200 shadow-none'):
                    with ui.row().classes('w-full justify-between items-center'):
                        ui.label(f'Аппарат {idx+1}').classes('font-semibold')
                        ui.button(icon='delete_outline',on_click=lambda i=idx:remove_drone(i)).props('flat round size=sm color=negative').tooltip('Удалить дрон')
                    with ui.row().classes('w-full gap-3 items-center flex-wrap'):
                        ident=ui.input(label='ID агента',value=agent.get('id','')).classes('w-44')
                        model=ui.select(choices,value=agent.get('vehicle','px4_x500'),label='Профиль БПЛА').classes('grow min-w-48')
                    with ui.row().classes('w-full gap-3 flex-wrap'):
                        coords=[]
                        for key,val in zip(('X / восток, м','Y / север, м','Z / высота старта, м'),agent.get('spawn',[0,0,0])):
                            coords.append(ui.number(label=key,value=val,step=0.5,format='%.2f').classes('grow min-w-32'))
                    fleet_rows.append({'id':ident,'model':model,'coords':coords})
        fleet_add_btn.set_enabled(len(agents)<5)
        try:
            fleet_json_preview.set_content(json.dumps({'version':1,'world':fleet_current['world'],'agents':agents},ensure_ascii=False,indent=2))
        except Exception:
            pass

    def add_drone():
        agents=snapshot_form()
        if len(agents)>=5:
            ui.notify('Максимум 5 аппаратов',color='warning');return
        numbers=[int(a['id'].split('_')[-1]) for a in agents if a['id'].split('_')[-1].isdigit()]
        seq=max(numbers,default=0)+1
        agents.append({'id':f'drone_{seq}','vehicle':'px4_x500','spawn':[5.0*len(agents),5.0,0.0]})
        render_fleet(agents)

    def remove_drone(index):
        agents=snapshot_form()
        if len(agents)==1:
            ui.notify('Нужен хотя бы один дрон',color='warning');return
        agents.pop(index)
        render_fleet(agents)

    def validate_fleet_editor():
        try:
            fleet=read_fleet_form()
            ui.notify(f"Корректно: {len(fleet['agents'])} аппаратов",color='positive')
            fleet_feedback.set_text('Конфигурация прошла проверку. Для применения нажмите «Сохранить состав».')
        except (ValueError, TypeError) as err:
            ui.notify('Ошибка: '+str(err),color='negative')
            fleet_feedback.set_text('Ошибка: '+str(err))

    def update_fleet_state():
        try:
            fleet_state.set_text(f"Состав при следующем запуске: {len(vehicles.read_fleet()['agents'])} аппаратов")
        except Exception as err:
            fleet_state.set_text('Ошибка состава: '+str(err))

    def save_fleet_editor():
        try:
            cfg=read_fleet_form()
            path=vehicles.save_fleet(cfg)
            update_fleet_state()
            fleet_json_preview.set_content(json.dumps(cfg,ensure_ascii=False,indent=2))
            fleet_feedback.set_text('Сохранено в '+str(path.name)+'. Перезапустите рой для применения.')
            ui.notify('Состав сохранён',color='positive')
        except (ValueError, TypeError, OSError) as err:
            ui.notify('Ошибка: '+str(err),color='negative')

    def describe_scenario(name):
        try:
            obj=json.loads((library.SCENARIOS/name).read_text(encoding='utf-8'))
        except (ValueError,OSError,TypeError):
            return None
        mission=obj.get('mission',{}) if isinstance(obj.get('mission'),dict) else {}
        points=mission.get('points',[]) if isinstance(mission.get('points'),list) else []
        # Existing v1 scenarios always refer to one X500; future scenarios may declare required_agents.
        raw_agents=obj.get('required_agents',obj.get('agents'))
        agents=len(raw_agents) if isinstance(raw_agents,list) else raw_agents if type(raw_agents)==int else 1
        if not 1<=agents<=5: agents=1
        description=obj.get('description')
        if not isinstance(description,str) or not description.strip():
            description=('Зависание и посадка в заданной точке.' if len(points)==1 else
                         'Последовательный облёт заданных точек и посадка.' if points else 'Пользовательский сценарий.')
        route_count = max((len(v) for v in obj.get('routes',{}).values()),default=0) if obj.get('type') in ('fleet_waypoints','fleet_mission') else 0
        return {'name':obj.get('name',name.removesuffix('.json')),'description':description,
                'dynamic':obj.get('allocation')=='survey','agents':agents,'points':route_count if route_count else len(points) if obj.get('version')!=2 else 1,'world':obj.get('world','swarm_test'),
                'vehicle':obj.get('vehicle','x500_0'), 'hold':obj.get('hold_s') if obj.get('version')==2 else mission.get('hold_s'),'timeout':mission.get('timeout_s'),
                'fleet':obj.get('version')==2 and obj.get('type') in ('fleet_hover','fleet_waypoints','fleet_mission'),'route':obj.get('type')=='fleet_waypoints'}

    def render_scenario_card():
        scenario_card.clear()
        selected=scenario_select.value
        if not selected: return
        info=describe_scenario(selected)
        if not info: return
        with scenario_card:
            with ui.card().classes('w-full max-w-3xl shadow-none border border-slate-200'):
                ui.label(info['name']).classes('font-semibold text-base')
                ui.label(info['description']).classes('text-sm text-slate-600')
                with ui.row().classes('gap-2 flex-wrap'):
                    ui.badge("1–5 аппаратов" if info["dynamic"] else f"{info['agents']} {'дрон' if info['agents']==1 else 'дрона' if info['agents']<5 else 'дронов'}").props('outline')
                    ui.badge("Маршрут по составу" if info["dynamic"] else f"{info['points']} точек{' на дрон' if info['route'] else ''}").props('outline')
                    ui.badge('Мир: выбранный на стенде').props('outline')
                    if info['hold'] is not None: ui.badge(f"Удержание: {info['hold']} с").props('outline')
                if info['fleet']:
                    ui.label('Сценарий роя: требуется соответствующий состав аппаратов.').classes('text-xs text-teal-700')
                elif info['agents']!=1:
                    ui.label('Неподдерживаемый многодроновый сценарий.').classes('text-xs text-amber-700')
                else:
                    ui.label('Для запуска нужен состав из одного X500.').classes('text-xs text-slate-500')

    def render_route_editor():
        route_cards.clear()
        route_rows.clear()
        name=scenario_select.value
        if not name or not describe_scenario(name) or not describe_scenario(name)['route']:
            with route_cards: ui.label('Выбери сценарий типа fleet_waypoints для редактирования.').classes('text-slate-500')
            route_save_btn.disable()
            return
        route_save_btn.enable()
        scenario=json.loads((library.SCENARIOS/name).read_text(encoding='utf-8'))
        route_meta['scenario']=name
        with route_cards:
            for ident,points in scenario['routes'].items():
                with ui.card().classes('w-full border shadow-none'):
                    ui.label(ident).classes('font-semibold')
                    route_rows[ident]=[]
                    for i,p in enumerate(points):
                        with ui.row().classes('items-end gap-2 flex-wrap'):
                            ui.label(f'Точка {i+1}').classes('w-16 text-xs')
                            xyz=[]
                            for j,axis in enumerate(['X север','Y восток','Z вниз']):
                                n=ui.number(axis,value=p['offset_ned'][j],step=0.5,format='%.2f').classes('w-28')
                                xyz.append(n)
                            route_rows[ident].append(xyz)
                    ui.label('Чтобы добавить/удалить точки, измени список через кнопки ниже.').classes('text-xs text-slate-500')
                    with ui.row():
                        ui.button('Добавить точку',icon='add',on_click=lambda ident=ident:add_route_point(ident)).props('outline size=sm')
                        ui.button('Удалить последнюю',icon='remove',on_click=lambda ident=ident:remove_route_point(ident)).props('outline size=sm')

    def _current_routes():
        routes={}
        for ident,rows in route_rows.items():
            routes[ident]=[{'name':f'point_{i}', 'offset_ned':[float(inp.value) for inp in xyz]} for i,xyz in enumerate(rows)]
        return routes

    def _rerender_with_routes(routes):
        name=scenario_select.value
        path=library.SCENARIOS/name
        obj=json.loads(path.read_text(encoding='utf-8'))
        obj['routes']=routes
        # Editing only updates the in-memory widgets; disk changes on explicit Save.
        route_cards.clear();route_rows.clear()
        with route_cards:
            for ident,points in routes.items():
                with ui.card().classes('w-full border shadow-none'):
                    ui.label(ident).classes('font-semibold')
                    route_rows[ident]=[]
                    for i,p in enumerate(points):
                        with ui.row().classes('items-end gap-2 flex-wrap'):
                            ui.label(f'Точка {i+1}').classes('w-16 text-xs')
                            xyz=[ui.number(axis,value=p['offset_ned'][j],step=0.5,format='%.2f').classes('w-28') for j,axis in enumerate(('X север','Y восток','Z вниз'))]
                            route_rows[ident].append(xyz)
                    with ui.row():
                        ui.button('Добавить точку',icon='add',on_click=lambda ident=ident:add_route_point(ident)).props('outline size=sm')
                        ui.button('Удалить последнюю',icon='remove',on_click=lambda ident=ident:remove_route_point(ident)).props('outline size=sm')

    def add_route_point(ident):
        routes=_current_routes()
        if len(routes[ident])>=12:
            ui.notify('Максимум 12 точек на дрон',color='warning');return
        previous=list(routes[ident][-1]['offset_ned'])
        routes[ident].append({'name':f'point_{len(routes[ident])}','offset_ned':previous})
        _rerender_with_routes(routes)

    def remove_route_point(ident):
        routes=_current_routes()
        if len(routes[ident])<=1:
            ui.notify('Нужна минимум одна точка',color='warning');return
        routes[ident].pop()
        _rerender_with_routes(routes)

    def save_route_editor():
        try:
            name=scenario_select.value
            if not name or not describe_scenario(name)['route']:
                raise ValueError('Выбери групповой маршрут')
            path=library.SCENARIOS/name
            obj=json.loads(path.read_text(encoding='utf-8'))
            obj['routes']=_current_routes()
            library.check_scenario(obj)
            # Verify fleet separation and goal geometry before persisting.
            import vehicles
            from route_check import validate_route_with_fleet
            validate_route_with_fleet(vehicles.read_fleet(),obj)
            path.write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding='utf-8')
            route_feedback.set_text('Маршруты сохранены. Перед вылетом нажми «Проверить сценарий».')
            render_scenario_card();show_scenarios()
        except Exception as e:
            route_feedback.set_text('Ошибка: '+str(e))
            ui.notify('Маршрут не сохранён: '+str(e),color='negative')

    def show_scenarios():
        options={name:f'{title} · {count if count else 1} точек' for name,title,count in library.scenario_items()}
        scenario_select.options=options
        if scenario_select.value not in options:
            scenario_select.value=next(iter(options),None)
        scenario_select.update()
        render_scenario_card()
        render_route_editor()

    async def import_json(e):
        try:
            f=e.file
            p=library.import_scenario_json(await f.read(),f.name)
            ui.notify('Установлен '+p.name,color='positive')
            show_scenarios()
        except Exception as err:
            ui.notify(str(err),color='negative',multi_line=True)

    async def import_world(e):
        try:
            w=library.import_world_zip(await e.file.read())
            ui.notify('Мир установлен: '+w,color='positive')
            show_worlds()
        except Exception as err:
            ui.notify(str(err),color='negative',multi_line=True)

    async def refresh():
        try:
            s=await engine.status()
            gz.set_text('Запущен' if s['gazebo'] else 'Остановлен')
            ros.set_text('Запущен' if s['ros2'] else 'Остановлен')
            if s['gazebo']:
                try:
                    entry=await engine.docker('inspect','--format','{{json .Config.Entrypoint}}','swarm-gazebo',timeout=8)
                    mode['value']='multi' if 'start-multi.sh' in entry else 'single'
                    active_world_label.set_text('Активный мир (конфигурация): '+await engine.configured_world())
                except Exception:
                    mode['value']='unknown'
                    active_world_label.set_text('Активный мир: неизвестен')
            else:
                mode['value']='stopped'
                active_world_label.set_text('Активный мир: стенд остановлен')
            update_fleet_state()
            if s['gazebo']:
                try:
                    active=await engine.active_fleet()
                    fleet_state.set_text(f"Запущено по конфигурации: {len(active['agents'])} · при следующем запуске: {len(vehicles.read_fleet()['agents'])}")
                except Exception:
                    fleet_state.set_text('Перезапустите стенд для применения единого режима роя')
            dds.set_text('Общая сеть ROS 2 / Gazebo' if s['shared'] and mode['value']=='multi' else
                         'Сеть общая · DDS подключён' if s['dds'] and s['shared'] else
                         'Общая сеть, DDS не подключён' if s['shared'] else 'Не готово')
        except Exception as err:
            gz.set_text('Docker недоступен')
            dds.set_text(str(err)[:100])

    async def refresh_agents():
        if agent_poll['running'] or busy['value']:
            return
        agent_poll['running']=True
        try:
            running=await engine.docker('ps','--format','{{.Names}}',timeout=8)
            active=('swarm-gazebo' in running.splitlines() and 'swarm-ros2' in running.splitlines())
            if active:
                try:
                    entry=await engine.docker('inspect','--format','{{json .Config.Entrypoint}}','swarm-gazebo',timeout=8)
                    fleet_mode='multi' if 'start-multi.sh' in entry else 'single'
                    mode['value']=fleet_mode
                except Exception:
                    fleet_mode='unknown'
            else:
                fleet_mode='stopped'
            if active and fleet_mode=='multi':
                try:
                    cfg=await engine.active_fleet()
                except engine.CommandError:
                    cfg=vehicles.read_fleet()  # legacy container, until first restart
                agents=[a['id'] for a in cfg['agents']]
            elif active and fleet_mode=='single':
                agents=['x500_0']
            else:
                agents=[a['id'] for a in vehicles.read_fleet()['agents']]
            agent_state_list.clear()
            # Display pending immediately, then collect REAL telemetry. Topic existence alone is insufficient.
            with agent_state_list:
                indicators=[]
                for ident in agents:
                    with ui.row().classes('w-full items-center gap-3'):
                        led=ui.html('<span class="agent-led led-yellow"></span>',sanitize=False)
                        ui.label(ident).classes('font-medium w-32')
                        status=ui.label('Проверка…').classes('text-sm text-slate-500')
                        indicators.append((led,status))
            agent_state_info.set_text('Проверка свежих сообщений ROS 2…' if active else 'Стенд не запущен')
            if not active or fleet_mode=='unknown':
                states=[False]*len(agents)
            else:
                async def probe(ident):
                    topic=(f'/{ident}/fmu/out/vehicle_local_position' if fleet_mode=='multi' else '/fmu/out/vehicle_local_position')
                    # No direct access to Gazebo state; receives new actual samples from ROS2 with best-effort QoS.
                    try:
                        text=await engine.docker('exec','swarm-ros2','bash','-lc',
                            f'timeout 7 ros2 topic echo {topic} --qos-reliability best_effort --once',timeout=11)
                        return ('timestamp:' in text or 'xy_valid:' in text or 'z_valid:' in text)
                    except Exception:
                        return False
                states=await asyncio.gather(*(probe(a) for a in agents))
            for (led,status),ok in zip(indicators,states):
                led.set_content(f'<span class="agent-led {"led-green" if ok else "led-red"}"></span>')
                status.set_text('Телеметрия получена' if ok else ('Нет свежей телеметрии' if active else 'Не запущен'))
            agent_state_info.set_text(f'Проверено: {sum(states)}/{len(agents)} аппаратов ответили' if active else 'Стенд остановлен')
        except Exception as err:
            agent_state_info.set_text('Ошибка проверки: '+str(err)[:120])
        finally:
            agent_poll['running']=False

    async def operation(kind):
        if busy['value'] or mission_busy['value']:
            ui.notify('Уже выполняется операция',color='warning')
            return
        busy['value']=True
        for b in (start_btn,restart_btn,stop_btn,world_select,aruco_cameras): b.disable()
        try:
            log('──── '+kind.upper()+' ────')
            action={'start':engine.start,'restart':engine.restart,'stop':engine.stop}[kind]
            if kind != 'stop' and (sim_seed.value is None or sim_seed.value != int(sim_seed.value)):
                raise ValueError('Seed Gazebo должен быть целым числом')
            result=await (action(headless=bool(headless.value),seed=int(sim_seed.value),on_step=log,world=world_select.value,aruco_cameras=bool(aruco_cameras.value)) if kind!='stop' else action())
            log(result or 'Готово')
            ui.notify('Операция завершена',color='positive')
        except Exception as err:
            log('ERROR: '+str(err))
            ui.notify('Ошибка: '+str(err)[:140],color='negative')
        finally:
            busy['value']=False
            for b in (start_btn,restart_btn,stop_btn,world_select,aruco_cameras): b.enable()
            await refresh()
            await refresh_agents()

    async def load_logs():
        try:
            log(await engine.logs(log_target.value,120))
        except Exception as e:
            log('ERROR: '+str(e))

    async def smoke():
        if busy['value']: return
        busy['value']=True
        try:
            s=await engine.status()
            log('STATUS: '+str(s))
            if not s['shared']:
                log('FAIL: сеть не готова')
                return
            cfg=await engine.active_fleet()
            for agent in cfg['agents']:
                ident=agent['id']
                msg=await engine.docker('exec','swarm-ros2','bash','-lc',
                    f'timeout 10 ros2 topic echo /{ident}/fmu/out/vehicle_local_position --qos-reliability best_effort --once',timeout=15)
                ok='xy_valid: true' in msg.lower() and 'z_valid: true' in msg.lower()
                log(ident+': '+('PASS' if ok else 'FAIL'))
        except Exception as e:
            log('FAIL: '+str(e))
        finally:
            busy['value']=False

    async def repeat_experiment():
        if busy['value'] or mission_busy['value'] or not result_select.value:
            return
        root = library.RESULTS.resolve()
        folder = (root / result_select.value).resolve()
        if folder.parent != root:
            return
        mission_busy['value'] = True
        try:
            await fleet_runner.repeat(folder, mission_log)
            ui.notify('Повтор завершён', color='positive')
        except Exception as exc:
            mission_log(str(exc))
            ui.notify(str(exc)[-240:], color='negative')
        finally:
            mission_busy['value'] = False
            refresh_results(select_latest=True)

    async def validate_mission(execute=False):
        if mission_busy['value'] or busy['value']:
            ui.notify('Другая операция уже запущена',color='warning'); return
        name=scenario_select.value
        if not name:
            ui.notify('Не выбран сценарий',color='warning'); return
        if execute:
            with ui.dialog() as dialog,ui.card().classes('w-96'):
                ui.label('Запустить полёт в SITL?').classes('text-lg font-semibold')
                ui.label('Убедитесь, что это Docker PX4 SITL, X500 разоружён и нет другого контроллера. При потере Offboard действует конфигурация failsafe PX4.').classes('text-sm')
                with ui.row():
                    ui.button('Отмена',on_click=lambda:dialog.submit(False)).props('outline')
                    ui.button('Запустить',on_click=lambda:dialog.submit(True),color='negative')
            dialog.open()
            if not await dialog:
                return
        mission_busy['value']=True
        mission_clear()
        validate_btn.disable();fly_btn.disable()
        mission_status.set_text('Выполняется полёт…' if execute else 'Проверка…')
        try:
            info=describe_scenario(name)
            if not info:
                raise RuntimeError('Не удаётся прочитать описание сценария')
            actual_world=await engine.active_world()
            mission_log('Активный мир: '+actual_world)
            active=await engine.active_fleet()
            if active != await engine.active_fleet('swarm-ros2'):
                raise RuntimeError('Конфигурации Gazebo и ROS 2 различаются. Перезапустите стенд.')
            if not info['dynamic'] and len(active['agents'])!=info['agents']:
                raise RuntimeError(f'Сценарий требует {info["agents"]} аппаратов, активный состав — {len(active["agents"])}. Сохраните нужный состав и перезапустите стенд.')
            comm_config=dict(enabled=bool(comm_enabled.value),topology=comm_topology.value,
                range_m=float(comm_range.value),loss_probability=float(comm_loss.value)/100,
                latency_ms=float(comm_delay.value),jitter_ms=float(comm_jitter.value),
                bytes_per_second=float(comm_rate.value),period_s=float(comm_period.value),
                ttl_s=float(comm_ttl.value),seed=int(comm_seed.value))
            if comm_seed.value != comm_config['seed']:
                raise ValueError('Seed должен быть целым числом')
            scenario_data=json.loads((library.SCENARIOS/name).read_text(encoding='utf-8'))
            resolved_plan = None
            if scenario_data.get('type')=='fleet_mission' and execute:
                resolved_plan = await fleet_runner.plan(name, comm_config)
                await mission_pads.spawn(actual_world, active, resolved_plan)
            result = await fleet_runner.run(name, execute, comm_config, resolved_plan)
            mission_log(result[-9000:] or 'Скрипт завершился без вывода')
            mission_status.set_text('Выполнено' if execute else 'Проверка завершена')
            refresh_results(select_latest=execute)
        except Exception as e:
            mission_log('ERROR: '+str(e))
            mission_status.set_text('Ошибка')
        finally:
            # Failed runs also write results; refresh history even on non-zero exit.
            if execute:
                refresh_results(select_latest=True)
            mission_busy['value']=False
            validate_btn.enable();fly_btn.enable()

    fleet_add_btn.on('click',add_drone)
    fleet_check_btn.on('click',validate_fleet_editor)
    fleet_save_btn.on('click',save_fleet_editor)
    scenario_select.on('update:model-value',lambda e:(render_scenario_card(),render_route_editor()))
    route_save_btn.on('click',save_route_editor)
    start_btn.on('click',lambda:operation('start'))
    restart_btn.on('click',lambda:operation('restart'))
    stop_btn.on('click',lambda:operation('stop'))
    refresh_btn.on('click',refresh)
    log_btn.on('click',load_logs)
    smoke_btn.on('click',smoke)
    validate_btn.on('click',lambda:validate_mission(False))
    fly_btn.on('click',lambda:validate_mission(True))
    mission_clear_btn.on('click',mission_clear)
    mission_copy_btn.on('click',mission_copy)
    result_refresh_btn.on('click',refresh_results)
    repeat_btn.on('click',repeat_experiment)
    result_select.on('update:model-value',lambda e:show_result())
    try:
        saved=vehicles.read_fleet()
        fleet_current['world']=saved.get('world','swarm_test')
        render_fleet(saved['agents'])
    except Exception as err:
        fleet_feedback.set_text('Не удалось прочитать fleet.json: '+str(err))
        render_fleet(vehicles.default_fleet()['agents'])
    update_fleet_state()
    show_scenarios();show_worlds();show_profiles();refresh_results()
    ui.timer(8,refresh)
    ui.timer(15,refresh_agents)

if __name__ == '__main__':
    # Only localhost: tool executes docker and must not be reachable from LAN.
    ui.run(host='127.0.0.1',port=8088,title='Swarm Lab',reload=False,show=True)
