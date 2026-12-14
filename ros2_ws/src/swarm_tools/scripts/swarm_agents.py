"""Passive application-layer exchange, independent of PX4 command transport."""
from dataclasses import dataclass, field, asdict
import csv
import heapq
import json
import math
from communication import Packet, IdealBackend, DistanceLossBackend

DEFAULT = dict(enabled=True, topology='radius', range_m=30.0, loss_probability=0.05,
               latency_ms=50.0, jitter_ms=10.0, bytes_per_second=20000.0,
               seed=42, period_s=0.5, ttl_s=2.0)

def validate_config(raw):
    if not isinstance(raw, dict) or set(raw)-set(DEFAULT):
        raise ValueError('Invalid communication config keys')
    c = dict(DEFAULT, **raw)
    if type(c['enabled']) is not bool or c['topology'] not in ('full','radius','ring'):
        raise ValueError('Invalid communication mode')
    bounds = dict(range_m=(0.1,10000),loss_probability=(0,1),latency_ms=(0,10000),
                  jitter_ms=(0,10000),bytes_per_second=(1,10000000),period_s=(0.2,10),ttl_s=(0.2,60))
    for k,(lo,hi) in bounds.items():
        v=c[k]
        if type(v) not in (float,int) or not math.isfinite(v) or not lo<=v<=hi:
            raise ValueError('Invalid '+k)
    if type(c['seed']) is not int or not 0<=c['seed']<=2147483647:
        raise ValueError('Invalid seed')
    return c

@dataclass(frozen=True)
class AgentState:
    ident: str
    position_ned: tuple
    velocity_ned: tuple
    phase: str
    waypoint: int
    sampled_at_s: float
    goal_ned: tuple | None = None
    priority: float | None = None
    found_marker: int | None = None

@dataclass
class Agent:
    ident: str
    state: AgentState | None = None
    neighbors: dict = field(default_factory=dict)

    def receive(self, packet):
        message=json.loads(packet.payload)
        if message.get('version') != 1 or message.get('type') != 'state':
            return
        state=message['body']
        previous=self.neighbors.get(packet.sender)
        if previous is None or state['sampled_at_s'] > previous['sampled_at_s']:
            self.neighbors[packet.sender]=state

    def expire(self, now, ttl):
        self.neighbors={k:v for k,v in self.neighbors.items() if now-v['sampled_at_s']<=ttl}

class SwarmManager:
    def __init__(self, ids, config, folder):
        self.config=validate_config(config)
        self.agents={i:Agent(i) for i in ids}
        self.ids=list(ids)
        self.channel=DistanceLossBackend(range_m=self.config['range_m'] if self.config['topology']=='radius' else 1e12,
            loss_probability=self.config['loss_probability'],latency_ms=self.config['latency_ms'],
            jitter_ms=self.config['jitter_ms'],bytes_per_second=self.config['bytes_per_second'],seed=self.config['seed'])
        self.queue=[]
        self.seq=0
        self.next_send=0.0
        self.counts=dict(attempted=0, delivered=0, out_of_range=0, random_loss=0, expired=0, pending_at_end=0, unavailable=0)
        self.latency_sum=0.0
        self.attempted_bytes = 0
        self.delivered_bytes = 0
        self.last_now=0.0
        self.file=(folder/'communication.csv').open('w',newline='',encoding='utf-8')
        self.writer=csv.writer(self.file)
        self.writer.writerow(['elapsed_s','sender','receiver','sent_at_s','status','distance_m','latency_ms','bytes'])
        self.folder=folder
        (folder/'communication_config.json').write_text(json.dumps(self.config,indent=2),encoding='utf-8')

    def linked(self,a,b):
        if a==b: return False
        if self.config['topology']!='ring': return True
        n=len(self.ids); i=self.ids.index(a); j=self.ids.index(b)
        return (i-j)%n in (1,n-1)

    def record(self,now,p,status,distance):
        self.counts[status]+=1
        latency=(now-p.sent_at_s)*1000 if status=='delivered' else ''
        if status=='delivered': self.latency_sum+=latency
        if status=='delivered': self.delivered_bytes += len(p.payload)
        self.writer.writerow([round(now,6),p.sender,p.receiver,round(p.sent_at_s,6),status,round(distance,3) if distance is not None else '',round(latency,3) if latency!='' else '',len(p.payload)])

    def drain(self,now):
        while self.queue and self.queue[0][0]<=now:
            due,_,p,distance=heapq.heappop(self.queue)
            if now-p.sent_at_s>self.config['ttl_s']:
                self.record(now,p,'expired',distance)
            else:
                self.agents[p.receiver].receive(p)
                self.record(now,p,'delivered',distance)
        for a in self.agents.values(): a.expire(now,self.config['ttl_s'])

    def tick(self,now,states):
        self.last_now=now
        for a in self.agents.values(): a.state=states.get(a.ident)
        self.drain(now)
        if now>=self.next_send:
            self.next_send=now+self.config['period_s']
            for a in self.agents.values():
                if a.state is None: continue
                message = dict(version=1, type='state', body=asdict(a.state))
                payload=json.dumps(message,separators=(',',':'),allow_nan=False).encode()
                for b in self.agents.values():
                    if not self.linked(a.ident,b.ident): continue
                    p=Packet(a.ident,b.ident,payload,now)
                    self.counts['attempted']+=1
                    self.attempted_bytes += len(payload)
                    if b.state is None:
                        self.record(now,p,'unavailable',None); continue
                    dist=math.dist(a.state.position_ned,b.state.position_ned)
                    delivery=self.channel.transmit(p,a.state.position_ned,b.state.position_ned)
                    if delivery.dropped_reason: self.record(now,p,delivery.dropped_reason,dist)
                    else:
                        self.seq+=1
                        heapq.heappush(self.queue,(delivery.deliver_at_s,self.seq,p,dist))
            self.drain(now)
        self.file.flush()

    def close(self,error=None):
        while self.queue:
            _,_,p,dist=heapq.heappop(self.queue)
            self.record(self.last_now,p,'pending_at_end',dist)
        self.file.close()
        n=self.counts['attempted']; d=self.counts['delivered']
        result=dict(self.counts, attempted_bytes=self.attempted_bytes, delivered_bytes=self.delivered_bytes,
                    delivery_ratio=d/n if n else None,
                    mean_latency_ms=self.latency_sum/d if d else None,error=error,
                    neighbors={k:sorted(a.neighbors) for k,a in self.agents.items()})
        (self.folder/'communication_summary.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
        return result
