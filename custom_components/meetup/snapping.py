"""Deterministic paid connectors and strict-car GPS correction; no branch ledger."""
from dataclasses import dataclass,replace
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


def _attachments(network,kind,guard,p,radius,cancel,nearest):
    index=getattr(network,kind+'_index')
    def accept(e,q):
        return (kind=='walk' or any(network.car.arc_flags[a]&STOP for a in network.car.arcs(e))) and (guard is None or guard.permits(p,q))
    def fallback(e):
        # A barrier may block the perpendicular connector but not a safe
        # endpoint of the same road. Keep actual distance, never bypass it.
        for f,n in enumerate(index.graph.endpoints(e)):
            q=index.graph.point(n);d=distance(p,q)
            if d<=radius+1e-7 and accept(e,q):yield e,float(f),q,d
    if nearest:
        hit=index.nearest(p,radius,accept,cancel,fallback=fallback if guard is not None and guard.segments else None)
        return [Attachment(kind,*hit,0.)] if hit else []
    hits=(hit for h in index.radius(p,radius,cancel)
          for hit in ((h,) if accept(h[0],h[2]) else fallback(h[0]) if guard is not None and guard.segments else ()))
    return [Attachment(kind,*hit,0.) for hit in sorted(hits,key=snap_rank)]


def safe_walk(network,guard,p,radius,cancel=None,*,nearest_only=False):
    return _attachments(network,'walk',guard,p,radius,cancel,nearest_only)


def safe_stops(network,guard,p,radius,cancel=None,*,nearest_only=False):
    return _attachments(network,'car',guard,p,radius,cancel,nearest_only)


def snap_rank(hit,previous=None):
    e,f,q,d=hit
    return (round(d,2),distance(q,previous),d,e,f) if previous is not None else (d,e,f)


def strict_car(network,p,radius,wide,*,cancel=None,previous=None):
    car=network.car;index=network.car_index
    def component(e):return car.gps_components[car.edge_u[e]]
    def public(e,q=None):return component(e)>=0 and any(car.arc_flags[a]&GPS for a in car.arcs(e))
    def rank(*hit):return snap_rank(hit,previous)
    competitors=()
    if len(car.component_lengths)==1:
        hit=index.nearest(p,wide,public,cancel,rank=rank,tie=.011 if previous is not None else 0.)
    else:
        # Prefer the longest discovered public component, then the snap rank.
        candidates=[h for h in index.radius(p,wide,cancel) if public(h[0])]
        hit=min(candidates,key=lambda h:(-car.component_lengths[component(h[0])],*rank(*h)),default=None)
        if hit:competitors=tuple(sorted({component(h[0]) for h in candidates}-{component(hit[0])}))
    if hit is None:raise SnapError('no_public_vehicle_snap')
    e,f,q,d=hit
    return Source(p,'car',0.,(Attachment('car',e,f,q,d,0.),),wide if d>radius else radius,competitors,d>radius)


def make_source(network,guard,p,mode,walking_mps,radius,car_recovery=500.,*,cancel=None,previous=None):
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
