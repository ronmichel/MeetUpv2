"""Deterministic paid connectors and strict-car GPS correction; no branch ledger."""
from dataclasses import dataclass
from .csr_graph import STOP,GPS,FWD,BWD,row
from .tile_grid import distance,strictly_covered


@dataclass(frozen=True,slots=True)
class Attachment:
    graph:str
    edge:int
    fraction:float
    point:tuple
    meters:float
    seconds:float


@dataclass(frozen=True,slots=True)
class Source:
    point:tuple
    mode:str
    walking_mps:float
    roots:tuple
    free_radius:float=0.
    competitor_components:tuple=()
    recovered:bool=False
    group:int|None=None


class SnapError(ValueError):
    pass


def safe_walk(network,guard,p,radius,cancel=None,*,nearest_only=False):
    if nearest_only:
        hit=network.walk_index.nearest(p,radius,lambda e,q:guard.permits(p,q),cancel)
        return [Attachment('walk',*hit,0.)] if hit else []
    return sorted((Attachment('walk',e,f,q,d,0.) for e,f,q,d in network.walk_index.radius(p,radius,cancel) if guard.permits(p,q)),key=lambda a:(a.meters,a.edge,a.fraction))


def safe_stops(network,guard,p,radius,cancel=None):
    return sorted((Attachment('car',e,f,q,d,0.) for e,f,q,d in network.car_index.radius(p,radius,cancel)
                   if any(network.car.arc_flags[a]&STOP for a in network.car.arcs(e)) and guard.permits(p,q)),key=lambda a:(a.meters,a.edge,a.fraction))


def strict_car(network,p,radius,wide,*,cancel=None,previous=None):
    car=network.car
    def public(e,q=None):return any(car.arc_flags[a]&GPS for a in car.arcs(e)) and car.gps_components[car.edge_u[e]]>=0
    def rank(e,f,q,d):return (round(d,2),distance(q,previous),d,e,f) if previous is not None else (d,e,f)
    if len(car.component_lengths)==1:
        hit=network.car_index.nearest(p,wide,public,cancel,rank=rank,tie=.011 if previous is not None else 0.)
        if hit is None:raise SnapError('no_public_vehicle_snap')
        e,f,q,d=hit
        return Source(p,'car',0.,(Attachment('car',e,f,q,d,0.),),wide if d>radius else radius,(),d>radius)
    candidates=[]
    for e,f,q,d in network.car_index.radius(p,wide,cancel):
        if public(e):candidates.append((car.gps_components[car.edge_u[e]],d,e,f,q))
    if not candidates:raise SnapError('no_public_vehicle_snap')
    # Compare discovered public network lengths within the bounded domain,
    # not distance to the destination or size of the PBF file.
    c,d,e,f,q=min(candidates,key=lambda x:(-car.component_lengths[x[0]],round(x[1],2) if previous is not None else x[1],distance(x[4],previous) if previous is not None else 0.,x[1],x[2],x[3]))
    competitors=tuple(sorted({x[0] for x in candidates if x[0]!=c}))
    return Source(p,'car',0.,(Attachment('car',e,f,q,d,0.),),wide if d>radius else radius,competitors,d>radius)


def make_source(network,guard,p,mode,walking_mps,radius,car_recovery=500.,*,cancel=None,previous=None):
    from dataclasses import replace
    if not 1/3.6<=walking_mps<=12/3.6:raise ValueError('walking speed outside 1–12 km/h')
    if radius<0 or car_recovery<0:raise ValueError('negative snap radius')
    if mode=='car':return replace(strict_car(network,p,radius,radius+car_recovery,cancel=cancel,previous=previous),walking_mps=walking_mps)
    if mode not in ('walking','taxi'):raise ValueError('invalid mobile mode')
    foot=safe_walk(network,guard,p,radius,cancel,nearest_only=mode=='walking')
    roots=foot[:1]
    if mode=='taxi':
        direct=safe_stops(network,guard,p,min(radius,10.) if foot else radius,cancel)
        roots=foot+[a for a in direct if not foot or a.meters<10.]
    if not roots:raise SnapError('no_safe_walk_snap')
    return Source(p,mode,walking_mps,tuple(replace(a,seconds=a.meters/walking_mps) for a in roots))


def walking_component(network,attachment,coverage,*,limit=None,cancel=None,directed=False,reverse=False):
    """Sealed physical component, or sealed directed snap reachability."""
    g=network.walk;seen=set();a,b=g.endpoints(attachment.edge);f=attachment.fraction;flags=g.edge_flags[attachment.edge]
    stack=[n for n,allowed in ((a,f<=0 or flags&(FWD if reverse else BWD)),(b,f>=1 or flags&(BWD if reverse else FWD))) if allowed] if directed else [a,b]
    while stack:
        if cancel:cancel()
        u=stack.pop()
        if u in seen:continue
        seen.add(u)
        if (limit is not None and len(seen)>limit) or not strictly_covered(g.point(u),coverage.keys):return False,seen
        if directed:stack.extend(v for v,_,_ in g.outgoing(u,reverse))
        else:
            for e in row(g.incidence_offsets,g.incidence_edges,u):
                a,b=g.endpoints(e);stack.append(b if a==u else a)
    return True,seen


def recovery_walk_roots(network,guard,attachment,p,radius,coverage,cancel=None,*,reverse=False):
    """One nearest candidate per sealed component; stop at an open one.

    A normal open component needs map repair, not another speculative snap.
    """
    closed,seen=walking_component(network,attachment,coverage,cancel=cancel,directed=True,reverse=reverse)
    if not closed:return ()
    out=[]
    for a in safe_walk(network,guard,p,radius,cancel):
        if cancel:cancel()
        if a==attachment:continue
        if all(n in seen for n in network.walk.endpoints(a.edge)):continue
        closed,nodes=walking_component(network,a,coverage,cancel=cancel,directed=True,reverse=reverse)
        if closed and nodes<=seen:continue
        seen.update(nodes);out.append(a)
        if not closed:break
    return tuple(out)
