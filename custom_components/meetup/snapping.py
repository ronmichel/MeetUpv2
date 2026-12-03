"""Deterministic paid connectors and strict-car GPS correction; no branch ledger."""
from dataclasses import dataclass
from .csr_graph import STOP,GPS,row
from .tile_grid import SAFETY,distance,strictly_covered
from .connector import ConnectorGuard


@dataclass(frozen=True,slots=True)
class Attachment:
    graph:str
    edge:int
    fraction:float
    point:tuple
    meters:float
    seconds:float
    fallback:bool=False
    assumed_vehicle:bool=False


@dataclass(frozen=True,slots=True)
class Source:
    point:tuple
    mode:str
    walking_mps:float
    roots:tuple
    free_radius:float=0.
    competitor_components:tuple=()
    recovered:bool=False


class SnapError(ValueError):
    pass


def safe_walk(network,guard,p,radius,cancel=None):
    return sorted((Attachment('walk',e,f,q,d,0.) for e,f,q,d in network.walk_index.radius(p,radius,cancel) if guard.permits(p,q)),key=lambda a:(a.meters,a.edge,a.fraction))


def safe_stops(network,guard,p,radius,cancel=None):
    return sorted((Attachment('car',e,f,q,d,0.) for e,f,q,d in network.car_index.radius(p,radius,cancel)
                   if any(network.car.arc_flags[a]&STOP for a in network.car.arcs(e)) and guard.permits(p,q)),key=lambda a:(a.meters,a.edge,a.fraction))


def strict_car(network,p,radius,wide,*,fallback=False,cancel=None,previous=None):
    car=network.car
    candidates=[]
    for e,f,q,d in network.car_index.radius(p,wide,cancel):
        if not any(car.arc_flags[a]&GPS for a in car.arcs(e)):continue
        component=car.gps_components[car.edge_u[e]]
        if component>=0:candidates.append((component,d,e,f,q))
    if not candidates:raise SnapError('no_public_vehicle_snap')
    # Compare discovered public network lengths within the bounded domain,
    # not distance to the destination or size of the PBF file.
    c,d,e,f,q=min(candidates,key=lambda x:(-car.component_lengths[x[0]],round(x[1],2) if previous is not None else x[1],distance(x[4],previous) if previous is not None else 0.,x[1],x[2],x[3]))
    competitors=tuple(sorted({x[0] for x in candidates if x[0]!=c}))
    return Source(p,'car',0.,(Attachment('car',e,f,q,d,0.,fallback),),wide if d>radius else radius,competitors,d>radius)


def make_source(network,guard,p,mode,walking_mps,radius,car_recovery=500.,*,walk_choice=0,cancel=None,previous=None):
    from dataclasses import replace
    if not 1/3.6<=walking_mps<=12/3.6:raise ValueError('walking speed outside 1–12 km/h')
    if radius<0 or car_recovery<0:raise ValueError('negative snap radius')
    if mode=='car':return replace(strict_car(network,p,radius,radius+car_recovery,cancel=cancel,previous=previous),walking_mps=walking_mps)
    if mode not in ('walking','taxi'):raise ValueError('invalid mobile mode')
    foot=safe_walk(network,guard,p,radius,cancel)
    direct=safe_stops(network,guard,p,min(radius,25.),cancel)[:1] if mode=='taxi' else []
    paid=([foot[walk_choice]] if walk_choice<len(foot) else [])+direct
    roots=tuple(replace(a,seconds=a.meters/walking_mps) for a in paid)
    if mode=='taxi':
        try:vehicle=strict_car(network,p,radius,radius,cancel=cancel,previous=previous)
        except SnapError:vehicle=None
        if vehicle is not None:
            a=replace(vehicle.roots[0],assumed_vehicle=True)
            roots+= (a,)
            return Source(p,mode,walking_mps,roots,radius,vehicle.competitor_components,walk_choice>0)
    if roots:
        return Source(p,mode,walking_mps,roots,recovered=walk_choice>0)
    if mode=='taxi' and not foot and not direct:
        stops=safe_stops(network,guard,p,radius+car_recovery,cancel)
        if stops:
            a=stops[0]
            return Source(p,mode,walking_mps,(replace(a,seconds=a.meters/walking_mps,fallback=True),),recovered=True)
    raise SnapError('no_safe_walk_snap')


def walking_component(network,attachment,coverage,*,limit=10000,cancel=None):
    """A closed-component proof uses undirected physical incidence, not one-way reachability."""
    g=network.walk;seen=set();stack=list(g.endpoints(attachment.edge))
    while stack:
        if cancel:cancel()
        u=stack.pop()
        if u in seen:continue
        seen.add(u)
        if len(seen)>limit or not strictly_covered(g.point(u),coverage.keys):return False,seen
        for e in row(g.incidence_offsets,g.incidence_edges,u):
            a,b=g.endpoints(e);stack.append(b if a==u else a)
    return True,seen


def recovery_walk_roots(network,guard,attachment,p,radius,coverage,cancel=None):
    """One nearest candidate per sealed component; stop at an open one.

    A normal open component needs map repair, not another speculative snap.
    """
    closed,seen=walking_component(network,attachment,coverage,cancel=cancel)
    if not closed:return ()
    out=[]
    for a in safe_walk(network,guard,p,radius,cancel):
        if cancel:cancel()
        if any(n in seen for n in network.walk.endpoints(a.edge)):continue
        closed,nodes=walking_component(network,a,coverage,cancel=cancel)
        seen.update(nodes);out.append(a)
        if not closed:break
    return tuple(out)
