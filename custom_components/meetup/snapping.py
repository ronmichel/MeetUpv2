"""Deterministic paid connectors and strict-car GPS correction; no branch ledger."""
from dataclasses import dataclass,replace
from math import isfinite,pi
from .csr_graph import STOP,GPS,FWD,BWD,row
from .tile_grid import R,distance,strictly_covered
from .flightlog import traced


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
    position_assumption_uncertain:bool=False


class SnapError(ValueError):
    pass


def _attachments(network,kind,guard,p,radius,cancel,nearest,allowed=None):
    index=getattr(network,kind+'_index')
    def accept(e,q):
        return (allowed is None or allowed(e)) and (kind=='walk' or any(network.car.arc_flags[a]&STOP for a in network.car.arcs(e))) and (guard is None or guard.permits(p,q))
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


def safe_stops(network,guard,p,radius,cancel=None,*,nearest_only=False,allowed=None):
    return _attachments(network,'car',guard,p,radius,cancel,nearest_only,allowed)


def snap_rank(hit,previous=None):
    e,f,q,d=hit
    return (round(d,2),distance(q,previous),d,e,f) if previous is not None else (d,e,f)


def strict_car(network,p,radius,wide,*,cancel=None,previous=None,excluded=(),tried=(),last=False,components=None,batch=False):
    car=network.car;index=network.car_index
    def component(e):return car.gps_components[car.edge_u[e]]
    def rank(*hit):return snap_rank(hit,previous)
    def available(e,q):
        c=component(e)
        if c<0 or components is not None and c not in components or e in tried or not any(car.arc_flags[a]&GPS for a in car.arcs(e)):return False
        if not excluded:return True
        u,v=car.endpoints(e)
        n=u if q==car.point(u) else v if q==car.point(v) else None
        if n is None:return any(a not in excluded for a in car.arcs(e))
        return any(a not in excluded for a in car.outgoing(n)) or not any(
            a in excluded and car.arc_flags[a]&STOP for a in row(car.node_in_offsets,car.node_in_arcs,n))
    competitors=()
    if last or len(car.component_lengths)==1 and not tried and not batch:
        hit=None
        if last and components is None and len(car.component_lengths)>1:
            main=car.main_component_id
            if main>=0 and car.component_lengths[main]>=5000.:hit=index.nearest(p,wide,lambda e,q:component(e)==main and available(e,q),cancel,rank=rank,tie=.011 if previous is not None else 0.)
        if hit is None:hit=index.nearest(p,wide,available,cancel,rank=rank,tie=.011 if previous is not None else 0.)
        hits=[hit] if hit else []
    else:
        hits=[h for h in index.radius(p,wide,cancel) if available(h[0],h[2])]
        if hits:
            hit=min(hits,key=lambda h:(-car.component_lengths[component(h[0])],*rank(*h)))
            competitors=tuple(sorted({component(h[0]) for h in hits}-{component(hit[0])}))
            if not batch:hits=[hit]
    if not hits:raise SnapError('no_public_vehicle_snap')
    d=max(h[3] for h in hits)
    return Source(p,'car',0.,tuple(Attachment('car',*h,0.) for h in hits),max(radius,d) if last else wide if d>radius else radius,
                  competitors,d>radius,position_assumption_uncertain=last or bool(excluded) or bool(tried))


def paid_roots(network,guard,p,mode,radius,cancel,*,broad=False,nearest=False):
    foot=safe_walk(network,guard,p,radius,cancel,nearest_only=nearest or mode=='walking' and not broad)
    if mode=='walking':return foot
    unrestricted=broad or nearest or not foot
    direct=safe_stops(network,guard,p,radius if unrestricted else min(radius,10.),cancel,nearest_only=nearest)
    return foot+[a for a in direct if unrestricted or a.meters<10.]


@traced('make_source')
def make_source(network,guard,p,mode,walking_mps,radius,car_recovery=500.,*,cancel=None,previous=None,accuracy=None,walk_recovery=0.,last_resort=False):
    if not 1/3.6<=walking_mps<=12/3.6:raise ValueError('walking speed outside 1–12 km/h')
    if radius<0 or car_recovery<0:raise ValueError('negative snap radius')
    if mode=='car':
        try:src=strict_car(network,p,radius,radius+car_recovery,cancel=cancel,previous=previous)
        except SnapError:
            if not last_resort:raise
            src=strict_car(network,p,radius,pi*R,cancel=cancel,previous=previous,last=True)
        return replace(src,walking_mps=walking_mps)
    if mode not in ('walking','taxi'):raise ValueError('invalid mobile mode')
    roots=paid_roots(network,guard,p,mode,radius,cancel);uncertain=not roots
    if not roots and accuracy is not None and isfinite(accuracy) and accuracy>0:
        # A plausible GPS position, not a proven crossing of an obstacle.
        roots=paid_roots(network,None,p,mode,min(accuracy,radius),cancel,broad=True)
        if previous is not None:roots.sort(key=lambda a:snap_rank((a.edge,a.fraction,a.point,a.meters),previous))
    if not roots and walk_recovery>0:
        if walk_recovery>radius:roots=paid_roots(network,guard,p,mode,walk_recovery,cancel)
        if not roots:roots=paid_roots(network,None,p,mode,max(radius,walk_recovery),cancel,nearest=True)
    if not roots and last_resort:
        roots=paid_roots(network,None,p,mode,pi*R,cancel,nearest=True)
    if not roots:raise SnapError('no_safe_walk_snap')
    return Source(p,mode,walking_mps,tuple(replace(a,seconds=a.meters/walking_mps) for a in roots),
                  recovered=uncertain,position_assumption_uncertain=uncertain)


@traced('relax_source')
def relax_source(network,guard,src,radius,recovery,accuracy,stage,cancel=None,*,wide=0.):
    """Reuse paid attachment search after an unsuccessful normal solve."""
    if src.mode=='car':return src
    if stage=='gps':
        if accuracy is None or not isfinite(accuracy) or accuracy<=0:return src
        g,r=None,accuracy
    else:g,r=(guard if stage=='guarded' else None),max(radius,recovery)
    roots=paid_roots(network,g,src.point,src.mode,r,cancel,broad=True)
    if src.mode=='taxi' and stage=='guarded' and wide>r and not any(a.graph=='car' for a in (*roots,*src.roots)):
        # Bounded guarded search already ran; a distant paid hypothesis is uncertain.
        roots+=safe_stops(network,None,src.point,wide,cancel,nearest_only=True)
    return extend_roots(src,roots)


def extend_roots(src,roots,*,uncertain=True):
    def key(a):return a.graph,a.edge,a.fraction
    known={key(a) for a in src.roots}
    extra={key(a):replace(a,seconds=0. if src.mode=='car' else a.meters/src.walking_mps) for a in roots if key(a) not in known}
    return replace(src,roots=src.roots+tuple(extra.values()),recovered=True,position_assumption_uncertain=src.position_assumption_uncertain or uncertain,group=None if uncertain else src.group) if extra else src


def walking_component(network,attachment,coverage,*,limit=None,cancel=None,directed=False,reverse=False,seen=None):
    """Sealed physical component, or sealed directed snap reachability."""
    g=network.walk;seen=set() if seen is None else seen;a,b=g.endpoints(attachment.edge);f=attachment.fraction;flags=g.edge_flags[attachment.edge]
    stack=[n for n,allowed in ((a,f<=0 or flags&(FWD if reverse else BWD)),(b,f>=1 or flags&(BWD if reverse else FWD))) if allowed] if directed else [a,b]
    while stack:
        if cancel:cancel()
        u=stack.pop()
        if u in seen:continue
        seen.add(u)
        if (limit is not None and len(seen)>limit) or coverage is not None and not strictly_covered(g.point(u),coverage.keys):return False,seen
        if directed:stack.extend(v for v,_,_ in g.outgoing(u,reverse))
        else:
            for e in row(g.incidence_offsets,g.incidence_edges,u):
                a,b=g.endpoints(e);stack.append(b if a==u else a)
    return True,seen


def recovery_walk_roots(network,guard,attachment,p,radius,coverage,cancel=None,*,reverse=False,max_roots=None):
    """One nearest candidate per sealed component; stop at an open one.

    A normal open component needs map repair, not another speculative snap.
    """
    closed,seen=walking_component(network,attachment,coverage,cancel=cancel,directed=True,reverse=reverse)
    if not closed:return ()
    out=[]
    for a in safe_walk(network,guard,p,radius,cancel):
        if cancel:cancel()
        if (a.edge,a.fraction)==(attachment.edge,attachment.fraction) or all(n in seen for n in network.walk.endpoints(a.edge)):continue
        closed,nodes=walking_component(network,a,coverage,cancel=cancel,directed=True,reverse=reverse)
        if closed and nodes<=seen:continue
        seen.update(nodes);out.append(a)
        if not closed or max_roots is not None and len(out)>=max_roots:break
    return tuple(out)



@traced('last_walk')
def last_walk(network,p,roots,cancel=None,*,reverse=False,guard=None,coverage=None,excluded=None):
    """Nearest new directed entry on an already connected physical network.

    A sealed component may be left only as an explicit paid snap hypothesis.
    An open component still needs map expansion, not a speculative jump.
    """
    g=network.walk;physical=set();reached=set()
    if excluded is not None:
        # The caller already exhausted a sealed directed domain.
        tried={a.edge for a in roots if a.graph=='walk'}
        hit=network.walk_index.nearest(p,pi*R,lambda e,q:e not in tried and all(v not in excluded for v in g.endpoints(e)),cancel)
        return Attachment('walk',*hit,0.) if hit else None
    for a in roots:
        if a.graph!='walk':continue
        walking_component(network,a,None,cancel=cancel,seen=physical)
        walking_component(network,a,None,cancel=cancel,directed=True,reverse=reverse,seen=reached)
    if not physical:return None
    def accept(e,q):
        a,b=g.endpoints(e);f=g.edge_flags[e]
        return a in physical and b in physical and (
            a not in reached and (f&(FWD if reverse else BWD) or q==g.point(a)) or
            b not in reached and (f&(BWD if reverse else FWD) or q==g.point(b)))
    hit=network.walk_index.nearest(p,pi*R,accept,cancel)
    if hit is None and coverage is not None and all(strictly_covered(g.point(v),coverage.keys) for v in physical):
        def outside(e,q):return all(v not in physical for v in g.endpoints(e))
        hit=network.walk_index.nearest(p,pi*R,outside,cancel)
    return Attachment('walk',*hit,0.) if hit else None
