"""Experimental 2-D local yielding policy for Docker SITL only.
No global positions are read by the policy: own state and delivered messages only.
"""
import math


def direction(p, g, speed=1.):
    dx,dy=g[0]-p[0],g[1]-p[1]
    n=math.hypot(dx,dy)
    return (dx*min(1.,speed/n),dy*min(1.,speed/n)) if n>1e-9 else (0.,0.)


def closest(p,v,q,w,horizon):
    r=(p[0]-q[0],p[1]-q[1]); u=(v[0]-w[0],v[1]-w[1])
    n=sum(x*x for x in u)
    t=max(0.,min(horizon,-sum(a*b for a,b in zip(r,u))/n)) if n>1e-9 else 0.
    return math.hypot(r[0]+u[0]*t,r[1]+u[1]*t),t


def cross(a,b): return a[0]*b[1]-a[1]*b[0]


def decision(ident, p, goal, neighbors, now, *, speed=1., separation=2.5, horizon=5., ttl=2., priority=None):
    """Return blocker, or None. Coordinates are shared NED in metres.
    Intent is the nominal direction even while yielding, so stopping cannot erase a conflict.
    """
    v=direction(p,goal,speed)
    for peer,m in sorted(neighbors.items()):
        age=now-m['sampled_at_s']
        if not 0<=age<=ttl: continue
        q0=m['position_ned']; actual=m['velocity_ned']
        q=tuple(q0[k]+actual[k]*age for k in range(3))
        if abs(q[2]-p[2])>1.5: continue
        other_goal=m.get('goal_ned')
        if other_goal is None: continue
        w=direction(q,other_goal,speed) if m.get('phase') in ('MOVING','YIELDING','WAYPOINT','DEADLOCK','BLOCKED') else (0.,0.)
        dist,t=closest(p,v,q,w,horizon)
        # A stopped/arrived neighbor remains a physical obstacle.
        actual_dist,actual_t=closest(p,v,q,actual,horizon)
        if actual_dist<separation and actual_t<1.5:
            return peer
        if dist>=separation: continue
        # A stable, advertised rank per leg prevents cyclic wait decisions
        # caused by changing arrival estimates. Earlier request / shorter leg wins.
        peer_priority=m.get('priority')
        if priority is not None and peer_priority is not None and math.hypot(*w)>=.05:
            if (priority,ident)>(peer_priority,peer): return peer
            continue
        det=cross(v,w)
        if abs(det)>1e-6:
            r=(q[0]-p[0],q[1]-p[1]); ta=cross(r,w)/det; tb=cross(r,v)/det
            # Earlier arrival has priority; near ties resolve by ID.
            if ta>=0 and tb>=0:
                if ta>tb+0.4 or (abs(ta-tb)<=0.4 and ident>peer): return peer
                continue
        # Parallel/head-on or stationary cases: conservative stop or deterministic tie break.
        if math.hypot(*w)<0.05 or ident>peer: return peer
    return None


def leg_priority(now,p,goal):
    return now + math.hypot(goal[0]-p[0],goal[1]-p[1])/2


def landing_blocker(p,neighbors,now,*,ttl=2.,separation=2.5):
    # Landing is a separate local action, not another horizontal waypoint.
    # Conservative projected horizontal clearance for the descent column.
    for peer,m in sorted(neighbors.items()):
        age=now-m['sampled_at_s']
        if not 0<=age<=ttl: continue
        q0=m['position_ned']; vel=m['velocity_ned']
        q=tuple(q0[k]+vel[k]*age for k in range(3))
        if m.get('phase') in ('LANDED','DONE') and abs(q[2]-p[2])>2.: continue
        dist,_=closest(p,(0.,0.),q,vel,2.)
        if dist<separation: return peer
    return None
