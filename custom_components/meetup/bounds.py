"""Separate physical, loaded-model and conditional map-extension bounds.

The full-way premise alone does not establish that a previously unseen
long way cannot intersect a snap ball. Never publish an unconditional
certificate from a selected snap/finite transfer model alone.
"""
from dataclasses import dataclass
from bisect import bisect_right
from math import inf,ceil,isfinite,radians,cos,floor,sqrt,sin
from itertools import combinations
from .tile_grid import CAR_CAP,R,N,SAFETY,distance,interpolate,strictly_covered,point_tile,tile_bbox,vector
from .csr_graph import row


def speed_caps(sources):return tuple(s.walking_mps if s.mode=='walking' else CAR_CAP for s in sources)


def physical_lower(sources,target=None,free_radii=None):
    caps=speed_caps(sources);free=tuple(s.free_radius for s in sources) if free_radii is None else free_radii
    if target is not None:return max(max(0.,distance(s.point,target.point)-r)/v for s,r,v in zip(sources,free,caps))*(1-1e-9)
    lower=max((max(0.,distance(a.point,b.point)-free[i]-free[j])/(caps[i]+caps[j]) for i,a in enumerate(sources) for j,b in enumerate(sources) if i<j),default=0.)*(1-1e-9)
    chords={(i,j):max(0.,2*R*sin(distance(a.point,b.point)/(2*R))-.01)**2 for i,a in enumerate(sources) for j,b in enumerate(sources) if i<j}
    for count in range(3,len(sources)+1):
        for ids in combinations(range(len(sources)),count):
            for power in (0,1,2):
                raw=[(min(caps[i] for i in ids)/caps[j])**power for j in ids];w=[x/sum(raw) for x in raw]
                radii=[free[i]+.01 for i in ids]
                c=sum(w[a]*w[b]*chords[i,j] for a,i in enumerate(ids) for b,j in enumerate(ids) if a<b)-sum(q*r*r for q,r in zip(w,radii))
                if c<=0:continue
                a=sum(q*caps[i]**2 for i,q in zip(ids,w));b=sum(q*caps[i]*r for i,q,r in zip(ids,w,radii))
                lower=max(lower,c/(sqrt(b*b+a*c)+b)-.01/min(caps))
    return lower


def via_lower(sources,caps,free,target,p,radius=0.,*,per_source=False):
    d=[max(0.,distance(s.point,p)-r-radius) for s,r in zip(sources,free)]
    if target is not None:
        tail=max(0.,distance(p,target.point)-radius)
        values=tuple((a+tail)/v*(1-1e-9) for a,v in zip(d,caps))
        return values if per_source else min(values)
    return min(max(d[i]/caps[i],max(((d[i]+d[j])/(caps[i]+caps[j]) for j in range(len(d)) if j!=i),default=0.)) for i in range(len(d)))*(1-1e-9)


def _merge_lower(a,b,per_source):return tuple(map(min,zip(a,b))) if per_source else min(a,b)


def geographic_frontier(sources,target,coverage,free_radii=None,*,per_source=False):
    caps=speed_caps(sources);free=tuple(s.free_radius for s in sources) if free_radii is None else free_radii
    values={};empty=(inf,)*len(sources) if per_source else inf
    for key,a,b in coverage.sides():
        length=R*radians(abs(b[1]-a[1]))*cos(radians(a[0])) if a[0]==b[0] else distance(a,b)
        count=max(1,ceil(length/40));v=empty
        for k in range(count+1):
            f=k/count;p=(a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]))
            v=_merge_lower(v,via_lower(sources,caps,free,target,p,length/(2*count)+SAFETY,per_source=per_source),per_source)
        values[key]=_merge_lower(v,values.get(key,empty),per_source)
    return values


@dataclass(frozen=True)
class OpenIndex:
    walk:tuple
    car:tuple
    @classmethod
    def build(cls,network,coverage,previous=None):
        # Away from tile seams one lookup covers all four margin corners.
        edges=tuple(-tile_bbox((y,0))[2] for y in range(N));keys=coverage.keys
        margin=2e-6+1e-10;xm=margin*N/360
        def covered(lat,lon):
            y=max(0,bisect_right(edges,-lat)-1);xx=((lon+180)%360)/360*N;x=min(N-1,floor(xx))
            if abs(edges[y]+lat)<=margin or y+1<N and abs(edges[y+1]+lat)<=margin or not xm<xx-x<1-xm:
                return strictly_covered((lat,lon),keys)
            return (y,x) in keys
        from itertools import chain
        def scan(kind):
            g=getattr(network,kind)
            indices=range(len(g.lat)) if previous is None else chain(getattr(previous[1],kind),range(len(getattr(previous[0],kind).lat),len(g.lat)))
            return tuple(i for i in indices if not covered(g.lat[i],g.lon[i]))
        return cls(scan('walk'),scan('car'))


def attachment_pair_lower(first,last,cap,horizon,cancel=None):
    """Minimum relaxed prefix + chord + suffix over conservative cell boxes."""
    def group(entries):
        cells={}
        for p,t in entries:
            if t>=horizon:continue
            v=vector(p);k=tuple(floor(x*R/500.) for x in v)
            old=cells.get(k,(inf,v,v));cells[k]=(min(t,old[0]),tuple(map(min,zip(v,old[1]))),tuple(map(max,zip(v,old[2]))))
        return sorted(cells.values())
    right=group(last);best=horizon
    for i,(t,lo,hi) in enumerate(group(first)):
        if cancel and i%64==0:cancel()
        for u,a,b in right:
            if t+u>=best:break
            d=R*sqrt(sum(max(x-y,z-w,0.)**2 for x,y,z,w in zip(lo,b,a,hi)))
            best=min(best,t+u+max(0.,d-1e-5)/cap)
    return best


def outside_graph_lower(network,index,sources,target,*,result=None,max_visits=None,cancel=None,per_source=False,free_radii=None,exit_scores=None):
    """Conditional first-new-incidence relaxation; visits only open rows.

    Include long segment interiors, not just endpoint labels. If the
    bounded scan is incomplete, a partial minimum is NOT a valid bound.
    """
    if target is not None and result is not None:
        from .solver import first_exit_lower
        best=first_exit_lower(network,index,sources,target,result.seconds,max_visits=max_visits,cancel=cancel,per_source=per_source,exit_scores=exit_scores,two_sided=True)
        # A new shared interior transfer can bypass either endpoint. Cover
        # every open-open arc conservatively, including overhanging ways.
        for kind,g,opens in (('walk',network.walk,index.walk),('car',network.car,index.car)):
            opened=set(opens);seen=set()
            for n in opens:
                if cancel:cancel()
                edges=row(g.incidence_offsets,g.incidence_edges,n) if kind=='walk' else (g.arc_edge[a] for a in (*g.outgoing(n),*row(g.node_in_offsets,g.node_in_arcs,n)))
                for e in edges:
                    if e in seen:continue
                    seen.add(e);u,v=g.endpoints(e)
                    if u not in opened or v not in opened:continue
                    p=interpolate(g.point(u),g.point(v),.5)
                    best=_merge_lower(best,via_lower(sources,speed_caps(sources),tuple(s.free_radius for s in sources) if free_radii is None else free_radii,target,p,g.edge_len[e]/2+SAFETY,per_source=per_source),per_source)
        return best,True
    if max_visits is None:max_visits=50000
    caps=speed_caps(sources);free=tuple(s.free_radius for s in sources) if free_radii is None else free_radii
    best=(inf,)*len(sources) if per_source else inf;visits=0;seen=set()
    for kind,g,opens in (('walk',network.walk,index.walk),('car',network.car,index.car)):
        open_set=set(opens)
        for n in opens:
            if cancel and visits%128==0:cancel()
            best=_merge_lower(best,via_lower(sources,caps,free,target,g.point(n),SAFETY,per_source=per_source),per_source)
            edges=row(g.incidence_offsets,g.incidence_edges,n) if kind=='walk' else (g.arc_edge[a] for a in (*g.outgoing(n),*row(g.node_in_offsets,g.node_in_arcs,n)))
            for e in edges:
                visits+=1
                if visits>max_visits:
                    if result is None:return ((0.,)*len(sources) if per_source else 0.),False
                    from .solver import first_exit_lower
                    return first_exit_lower(network,index,sources,target,result.seconds,max_visits=max_visits,cancel=cancel,per_source=per_source),True
                if (kind,e) in seen:continue
                seen.add((kind,e));u,v=g.endpoints(e)
                if u not in open_set or v not in open_set:continue
                a,b=g.point(u),g.point(v)
                # Cover every subarc; tighter than a single long ball.
                parts=min(8,max(1,ceil(g.edge_len[e]/100)))
                for i in range(parts):
                    p=interpolate(a,b,(i+.5)/parts)
                    best=_merge_lower(best,via_lower(sources,caps,free,target,p,g.edge_len[e]/(2*parts)+SAFETY,per_source=per_source),per_source)
    if result is not None and (min(best) if per_source else best)<result.seconds:
        from .solver import first_exit_lower
        relaxed=first_exit_lower(network,index,sources,target,result.seconds,max_visits=max_visits,cancel=cancel,per_source=per_source)
        best=tuple(map(max,zip(best,relaxed))) if per_source else max(best,relaxed)
    return best,True


def snap_covered(network,index,sources,target,coverage,radii):
    if not network.clean:return False
    if any(coverage.clearance(s.point)<=r+SAFETY for s,r in zip(sources,radii)):return False
    if target is not None and coverage.clearance(target.point)<=target.radius+SAFETY:return False
    from .snapping import walking_component
    recovered_walk=[a for s in sources if s.recovered for a in tuple(a for a in s.roots if a.graph=='walk')[:-1]]
    if any(not walking_component(network,a,coverage,directed=True)[0] for a in recovered_walk):return False
    if target is not None and any(not walking_component(network,a,coverage,directed=True,reverse=True)[0] for a in target.walk[:-1]):return False
    competing={c for s in sources for c in s.competitor_components}
    if any(network.car.gps_components[n] in competing for n in index.car):return False
    return True


def outside_for_result(meta,result):
    """Fixed targets have independent source paths; free meetings do not."""
    values=meta.get('outside_source_lower_seconds')
    if values is not None:
        return max(min(t,inf if v is None else v) for t,v in zip(result.individual_seconds,values))
    return inf if meta.get('outside_infinite') else meta.get('outside_lower_seconds') or 0.


def proof(network,index,sources,target,result,coverage,radii,tolerance,cancel=None):
    fixed=target is not None
    free=tuple(r if s.mode=='car' or any(a.fallback for a in s.roots) else 0. for s,r in zip(sources,radii))
    air=physical_lower(sources,target,free);sealed=snap_covered(network,index,sources,target,coverage,radii)
    geo=geographic_frontier(sources,target,coverage,free,per_source=fixed)
    zero=(0.,)*len(sources) if fixed else 0.
    U=result.seconds
    exit_scores={k:[inf]*len(sources) for k in geo} if fixed else None
    geo_min=tuple(min((v[i] for v in geo.values()),default=inf) for i in range(len(sources))) if fixed else min(geo.values(),default=inf)
    sufficient=(max(min(t,v) for t,v in zip(result.individual_seconds,geo_min)) if fixed else geo_min)>=U-tolerance-1e-8
    graph,complete=(zero,True) if sealed and sufficient else outside_graph_lower(network,index,sources,target,result=result,cancel=cancel,per_source=fixed,free_radii=free,exit_scores=exit_scores) if sealed else (zero,False)
    target_frontier=();target_tiles=()
    target_sealed=True
    if fixed:
        from .zone_approach import TargetSnap,Parking
        parkings=tuple(p for p in result.parkings if p) or (Parking((),()),)
        target_sealed=all(TargetSnap.sealed(target,p,coverage) for p in parkings)
        points={p for parking in result.parkings if parking for p in parking.checked_walk+parking.frontier}
        target_frontier=tuple(sorted(p for p in points if not strictly_covered(p,coverage.keys)))
        target_tiles=tuple(sorted({point_tile((p[0]+a,p[1]+b)) for p in target_frontier for a in (-2e-6,2e-6) for b in (-2e-6,2e-6)}&coverage.frontier()))
        target_sealed=target_sealed and not target_frontier
        sealed=sealed and target_sealed
    # Conditional stable attachments and complete-way incidence only.
    if fixed:
        outside_by_source=tuple(map(max,zip(geo_min,graph))) if sealed else zero
        outside=min(outside_by_source)
        conditional=min(U,max(air,max(min(t,o) for t,o in zip(result.individual_seconds,outside_by_source)))) if sealed else min(U,air)
        critical=[i for i,t in enumerate(result.individual_seconds) if t>=U-tolerance-1e-8]
        scores={k:min(v[i] for i in critical) for k,v in geo.items()}
        hints={k:max(scores[k],min(v[i] for i in critical)) for k,v in exit_scores.items() if any(isfinite(v[i]) for i in critical)}
        graph_value=min(graph)
    else:
        outside_by_source=None
        outside=max(min(geo.values(),default=inf),graph) if sealed else 0.
        conditional=min(U,max(air,outside)) if sealed else min(U,air)
        scores=geo;hints={};graph_value=graph
    if result.group_lower is not None:
        # The representative's optimum is a conditional bound, not an
        # exact per-source optimum after grouping.
        conditional=min(conditional,max(air,min(result.group_lower,outside))) if sealed else min(U,air)
    certified=sealed and complete and U-conditional<=tolerance+1e-8
    return dict(lower_bound_seconds=min(U,air),optimality_gap_seconds=max(0.,U-air),
                conditional_lower_seconds=conditional,conditional_gap_seconds=max(0.,U-conditional),
                graph_outside_lower_seconds=graph_value if isfinite(graph_value) else None,graph_outside_complete=complete,
                outside_lower_seconds=outside if isfinite(outside) else None,outside_infinite=not isfinite(outside),
                outside_source_lower_seconds=tuple(v if isfinite(v) else None for v in outside_by_source) if fixed else None,
                snap_covered=sealed,target_snap_sealed=target_sealed,target_frontier=target_frontier,target_frontier_tiles=target_tiles,conditional_map_within_tolerance=certified,
                within_tolerance=certified,global_certified=False,
                proof_scope=('conditional_stable_snap_restriction_model' if network.issues else 'conditional_stable_snap_full_way') if certified else 'physical_lower_only',frontier_scores=scores,frontier_hints=hints)
