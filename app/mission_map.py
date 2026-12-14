"""Local-only visual mission editor; ENU world coordinates in metres."""
import base64
import html
import json
import math
from pathlib import Path
from nicegui import ui
import library
import vehicles

COLORS=['#2563eb','#059669','#9333ea','#d97706','#dc2626']
SIZE=640
SCALE=20
HALF=SIZE/2

def extent(world): return 100 if world == "swarm_field" else 15

def create_scenario(name, fleet, routes, avoidance, world="swarm_test"):
    limit = extent(world)
    if not library.ID.fullmatch(name): raise ValueError('Имя: латиница, цифры, _ или -')
    result={}
    starts=[a['spawn'][:2] for a in fleet['agents']]
    if any(math.dist(p,q)<2.5 for i,p in enumerate(starts) for q in starts[i+1:]): raise ValueError('Стартовые позиции должны быть разнесены на ≥2.5 м')
    for a in fleet['agents']:
        ident=a['id']; e,n,u=a['spawn']; points=routes.get(ident,[])
        if max(abs(e),abs(n))>limit: raise ValueError('Старт вне карты выбранного мира')
        if abs(u)>0.01: raise ValueError('Стартовая высота должна быть 0')
        if not 1<=len(points)<=11: raise ValueError(f'{ident}: 1–11 точек, последняя — посадка')
        if any(not all(math.isfinite(v) and abs(v)<=limit for v in p) for p in points): raise ValueError('Координаты должны находиться в пределах карты выбранного мира')
        result[ident]=[dict(name='takeoff',offset_ned=[0,0,-3])]+[dict(name='pad' if i==len(points)-1 else f'wp_{i+1}',offset_ned=[round(y-n,4),round(x-e,4),-3]) for i,(x,y) in enumerate(points)]
        if any(max(abs(p['offset_ned'][0]),abs(p['offset_ned'][1]))>(200 if world=='swarm_field' else 15) for p in result[ident]): raise ValueError('Максимальное смещение от старта превышено')
    pads=[routes[a['id']][-1] for a in fleet['agents']]
    if any(math.dist(a,b)<3 for i,a in enumerate(pads) for b in pads[i+1:]): raise ValueError('Площадки должны находиться на расстоянии ≥3 м')
    if any(math.dist(p,a['spawn'][:2])<2 for p in pads for a in fleet['agents']): raise ValueError('Площадки должны быть ≥2 м от стартов')
    # The test world's known 1m obstacle at E=5,N=3 is below flight height but must not overlap pads.
    if world=='swarm_test' and any(math.dist(p,(5,3))<2 for p in pads): raise ValueError('Площадка слишком близка к препятствию swarm_test (5,3)')
    return dict(version=2,name=name,description='Интерактивная миссия с посадочными площадками',world=world,type='fleet_mission',required_agents=len(result),hold_s=1.,tolerance_m=.35,waypoint_timeout_s=90.,avoidance=bool(avoidance),spawn_snapshot={a['id']:a['spawn'] for a in fleet['agents']},routes=result)


def mount(on_saved, on_fleet_saved, is_busy, get_world=lambda: "swarm_test"):
    fleet=vehicles.read_fleet(); routes={}; history={}; active={}; latest={'path':None,'lines':0}; display_world={'value':None}
    ui.label('Карта миссии · ENU: X восток, Y север').classes('text-lg font-semibold')
    ui.label('Щёлкните по карте, чтобы разместить старт, промежуточную точку или посадку. Высота перелёта — 3 м. Границы карты зависят от выбранного мира.').classes('text-sm text-slate-600')
    with ui.row().classes('items-center w-full flex-wrap'):
        name=ui.input('Имя миссии',value='mission_crossing').classes('w-52')
        selected=ui.select([a['id'] for a in fleet['agents']],value=fleet['agents'][0]['id'],label='Аппарат')
        mode=ui.radio({'start':'Старт','waypoint':'Промежуточная точка','pad':'Посадка'},value='pad').props('inline')
        avoid=ui.switch('Локальное взаимодействие',value=True)
    status=ui.label('').classes('text-sm')
    background='<svg xmlns="http://www.w3.org/2000/svg" width="640" height="640"><rect width="640" height="640" fill="#e6eddc"/></svg>'
    source='data:image/svg+xml;base64,'+base64.b64encode(background.encode()).decode()
    def scale():
        world = display_world["value"] if follow.value and display_world["value"] else get_world()
        return HALF/100 if world == "swarm_field" else SCALE
    def xy(e,n): return HALF+e*scale(), HALF-n*scale()
    def mouse(e):
        if is_busy() or follow.value: return
        ident=selected.value
        p=[round((e.image_x-HALF)/scale(),1),round((HALF-e.image_y)/scale(),1)]
        if max(map(abs,p))>extent(get_world()): return
        if mode.value=='start':
            next(a for a in fleet['agents'] if a['id']==ident)['spawn']=[*p,0.]
        elif mode.value=='pad':
            r=routes.setdefault(ident,[])
            if r: r[-1]=p
            else: r.append(p)
        else:
            r=routes.setdefault(ident,[])
            if not r: ui.notify('Сначала разместите посадку'); return
            if len(r)>=11: ui.notify('Максимум 11 точек'); return
            if r: r.insert(len(r)-1,p)
            else: r.append(p)
        redraw()
    image=ui.interactive_image(source,on_mouse=mouse,events=['click']).classes('w-full max-w-[640px] border rounded')
    def redraw():
        out=[]
        def line(a,b,attrs): out.append(f'<line x1="{a[0]}" y1="{a[1]}" x2="{b[0]}" y2="{b[1]}" {attrs}/>')
        for i in range(0,SIZE+1,40):
            line((i,0),(i,SIZE),'stroke="#b9c8af" stroke-width="1"'); line((0,i),(SIZE,i),'stroke="#b9c8af" stroke-width="1"')
        line((HALF,0),(HALF,SIZE),'stroke="#869a7a"');line((0,HALF),(SIZE,HALF),'stroke="#869a7a"')
        world=display_world['value'] if follow.value and display_world['value'] else get_world()
        if world=='swarm_test':
            ox,oy=xy(5,3);out.append(f'<rect x="{ox-10}" y="{oy-10}" width="20" height="20" fill="#a34b38"/><text x="{ox+12}" y="{oy-10}" font-size="10">obstacle_1</text>')
        out.append('<text x="625" y="312" text-anchor="end" font-size="12">E +</text><text x="330" y="15" font-size="12">N +</text>')
        for i,a in enumerate(fleet['agents']):
            ident=a['id']; c=COLORS[i]; x,y=xy(*a['spawn'][:2]); pts=[xy(*p) for p in routes.get(ident,[])]
            for p,q in zip([(x,y)]+pts,pts): line(p,q,f'stroke="{c}" stroke-width="2" stroke-dasharray="6 4"')
            out.append(f'<circle cx="{x}" cy="{y}" r="8" fill="{c}"/><text x="{x+10}" y="{y-10}" font-size="12" fill="{c}">{html.escape(ident)}</text>')
            for j,(px,py) in enumerate(pts):
                if j==len(pts)-1: out.append(f'<rect x="{px-12}" y="{py-12}" width="24" height="24" fill="white" stroke="{c}" stroke-width="3"/><text x="{px}" y="{py+5}" text-anchor="middle" fill="{c}" font-size="15">H</text>')
                else: out.append(f'<circle cx="{px}" cy="{py}" r="5" fill="white" stroke="{c}" stroke-width="2"/>')
            trail=history.get(ident,[])
            if len(trail)>1: out.append(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x,y in trail)}" fill="none" stroke="{c}" stroke-width="2.5"/>')
        for ident,state in active.items():
            n,e,_=state['position']; p=xy(e,n)
            for peer in state['neighbors']:
                if peer in active:
                    nn,ee,_=active[peer]['position']; line(p,xy(ee,nn),'stroke="#555" stroke-opacity=".5" stroke-dasharray="2 5"')
            c={'DEADLOCK':'#dc2626','BLOCKED':'#dc2626','YIELDING':'#d97706','LANDING':'#2563eb','LANDED':'#64748b','MOVING':'#059669'}.get(state['phase'],'#111827')
            reason=html.escape(str(state.get('blocker') or ''))
            if reason: out.append(f'<text x="{p[0]+8}" y="{p[1]+27}" font-size="10" fill="{c}">{reason}</text>')
            out.append(f'<circle cx="{p[0]}" cy="{p[1]}" r="7" fill="{c}"/><text x="{p[0]+8}" y="{p[1]+14}" font-size="10" fill="{c}">{html.escape(state["phase"])}</text>')
        image.set_content(''.join(out))
    def example():
        if is_busy() or follow.value: return
        starts=[(-7,0),(0,-7),(7,7),(-11,9),(11,-9)]
        ends=[(7,0),(0,7),(-7,-7),(11,9),(-11,-9)]
        if len(fleet['agents'])>3:
            ui.notify('Для примера пересечения оставьте 2–3 аппарата'); return
        routes.clear(); history.clear(); active.clear()
        for i,a in enumerate(fleet['agents']):
            a['spawn']=[*starts[i],0.];routes[a['id']]=[list(ends[i])]
        redraw()
    def reload_fleet():
        if is_busy() or follow.value: return
        fleet.clear();fleet.update(vehicles.read_fleet());routes.clear();history.clear();active.clear()
        selected.set_options([a['id'] for a in fleet['agents']],value=fleet['agents'][0]['id']);redraw()
    def remove():
        if not is_busy() and not follow.value and routes.get(selected.value): routes[selected.value].pop();redraw()
    def load():
        if is_busy() or follow.value: return
        try:
            d=json.loads((library.SCENARIOS/(name.value+'.json')).read_text(encoding='utf-8')) if library.ID.fullmatch(name.value or '') else None
            if not d or d['type']!='fleet_mission': raise ValueError('Не найдена миссия')
            reload_fleet()
            if set(d['spawn_snapshot'])!={a['id'] for a in fleet['agents']}: raise ValueError('Состав не совпадает')
            for a in fleet['agents']:
                a['spawn']=d['spawn_snapshot'][a['id']]; e,n,_=a['spawn'];routes[a['id']]=[[e+p['offset_ned'][1],n+p['offset_ned'][0]] for p in d['routes'][a['id']][1:]]
            avoid.value=d['avoidance'];redraw()
        except Exception as ex: ui.notify(str(ex),color='negative')
    def save():
        if is_busy() or follow.value: return
        try:
            cfg=vehicles.validate_fleet(fleet)
            d=create_scenario(name.value,cfg,routes,avoid.value,get_world())
            target=library.SCENARIOS/(name.value+'.json')
            if target.exists() and json.loads(target.read_text(encoding='utf-8')).get('type')!='fleet_mission': raise ValueError('Нельзя перезаписать старый сценарий')
            vehicles.save_fleet(cfg); target.write_text(json.dumps(d,ensure_ascii=False,indent=2),encoding='utf-8')
            on_fleet_saved(cfg);on_saved(target.name);status.set_text('Сохранено. Перезапустите стенд, затем запустите миссию на вкладке «Сценарии».')
        except Exception as ex: ui.notify(str(ex),color='negative')
    with ui.row().classes('flex-wrap'):
        ui.button('Пример пересечения',on_click=example).props('outline')
        ui.button('Загрузить состав',on_click=reload_fleet).props('outline')
        ui.button('Загрузить миссию по имени',on_click=load).props('outline')
        ui.button('Удалить последнюю точку',on_click=remove).props('outline')
        ui.button('Сохранить миссию и состав',on_click=save)
    follow=ui.switch('Показывать последний эксперимент',value=False)
    def poll():
        if not follow.value: redraw(); return
        try:
            candidates=[p for p in library.result_items() if (p/'mission_track.jsonl').exists()]
            if not candidates:return
            path=candidates[0]
            if latest['path']!=path:
                run_fleet=json.loads((path/'fleet.json').read_text(encoding='utf-8'))
                run_scenario=json.loads((path/'scenario.json').read_text(encoding='utf-8'))
                display_world['value']=run_scenario.get('world','swarm_test')
                fleet.clear();fleet.update(run_fleet);routes.clear()
                for a in fleet['agents']:
                    e,n,_=a['spawn'];routes[a['id']]=[[e+p['offset_ned'][1],n+p['offset_ned'][0]] for p in run_scenario['routes'][a['id']][1:]]
                selected.set_options([a['id'] for a in fleet['agents']],value=fleet['agents'][0]['id'])
                name.value=run_scenario['name']; avoid.value=run_scenario['avoidance']
                latest.update(path=path,lines=0);history.clear();active.clear()
            lines=(path/'mission_track.jsonl').read_text(encoding='utf-8').splitlines()
            for raw in lines[latest['lines']:]:
                try: sample=json.loads(raw)
                except ValueError: break
                for ident,state in sample['agents'].items():
                    n,e,_=state['position'];history.setdefault(ident,[]).append(xy(e,n))
                latest['lines']+=1
            data=json.loads((path/'live.json').read_text(encoding='utf-8'));active.clear();active.update(data['agents']);redraw()
            status.set_text(f'{path.name} | t={data["elapsed_s"]:.1f} с | минимум: {data["min_separation_m"]} м')
        except (OSError,ValueError,KeyError): pass
    ui.label('Пунктир — план, сплошная линия — оценка траектории PX4, серые связи — полученные актуальные сообщения. Отключите просмотр для редактирования.').classes('text-xs text-slate-500')
    ui.timer(0.5,poll);redraw()
