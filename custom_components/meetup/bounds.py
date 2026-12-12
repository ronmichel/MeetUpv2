"""Separate physical, loaded-model and conditional map-extension bounds.

The full-way premise alone does not establish that a previously unseen
long way cannot intersect a snap ball. Never publish an unconditional
certificate from a selected snap/finite transfer model alone.
"""
from dataclasses import dataclass
from bisect import bisect_right
from math import inf,ceil,isfinite,radians,cos,floor,sqrt,sin
from itertools import combinations,chain
from functools import cache,lru_cache
from .tile_grid import CAR_CAP,R,N,SAFETY,distance,interpolate,strictly_covered,point_tile,tile_bbox,vector
from .flightlog import traced


def speed_caps(sources,car_cap=CAR_CAP):return tuple(s.walking_mps if s.mode=='walking' else max(s.walking_mps,car_cap) for s in sources)


def physical_lower(sources,target=None,free_radii=None,*,car_cap=CAR_CAP):
    caps=speed_caps(sources,car_cap);free=tuple(s.free_radius for s in sources) if free_radii is None else free_radii
    if target is not None:return max(max(0.,distance(s.point,target.point)-r)/v for s,r,v in zip(sources,free,caps))*(1-1e-9)
    distances={(i,j):distance(a.point,b.point) for i,a in enumerate(sources) for j,b in enumerate(sources) if i<j}
    lower=max((max(0.,d-free[i]-free[j])/(caps[i]+caps[j]) for (i,j),d in distances.items()),default=0.)*(1-1e-9)
    if len(sources)<3:return lower
    chords={k:max(0.,2*R*sin(d/(2*R))-.01)**2 for k,d in distances.items()}
    for count in range(3,len(sources)+1):
        for ids in combinations(range(len(sources)),count):
            for power in (0,1,2):
                raw=[(min(caps[i] for i in ids)/caps[j])**power for j in ids];total=sum(raw);w=[x/total for x in raw]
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


def geographic_frontier(sources,target,coverage,free_radii=None,*,per_source=False,car_cap=CAR_CAP):
    return dict(_geographic_frontier(tuple(sources),target,coverage,tuple(free_radii) if free_radii is not None else None,per_source,car_cap))

@lru_cache(maxsize=4)
def _geographic_frontier(sources,target,coverage,free_radii,per_source,car_cap):
    caps=speed_caps(sources,car_cap);free=tuple(s.free_radius for s in sources) if free_radii is None else free_radii
    values={};empty=(inf,)*len(sources) if per_source else inf
    for key,a,b in coverage.sides():
        length=R*radians(abs(b[1]-a[1]))*cos(radians(a[0])) if a[0]==b[0] else distance(a,b)
        count=max(1,ceil(length/40));v=empty
        for k in range(count+1):
            f=k/count;p=(a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]))
            v=_merge_lower(v,via_lower(sources,caps,free,target,p,length/(2*count)+SAFETY,per_source=per_source),per_source)
        values[key]=_merge_lower(v,values.get(key,empty),per_source)
    return values


@cache
def _latitude_edges():return tuple(-tile_bbox((y,0))[2] for y in range(N))


@dataclass(frozen=True)
class OpenIndex:
    walk:tuple
    car:tuple
    @classmethod
    def build(cls,network,coverage,previous=None):
        # Away from tile seams one lookup covers all four margin corners.
        edges=_latitude_edges();keys=coverage.keys
        margin=2e-6+1e-10;xm=margin*N/360
        def covered(lat,lon):
            y=max(0,bisect_right(edges,-lat)-1);xx=((lon+180)%360)/360*N;x=min(N-1,floor(xx))
            if abs(edges[y]+lat)<=margin or y+1<N and abs(edges[y+1]+lat)<=margin or not xm<xx-x<1-xm:
                return strictly_covered((lat,lon),keys)
            return (y,x) in keys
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
    if not right:return best
    for i,(t,lo,hi) in enumerate(group(first)):
        if t+right[0][0]>=best:break
        if cancel and i%64==0:cancel()
        for u,a,b in right:
            if t+u>=best:break
            d=R*sqrt(sum(max(x-y,z-w,0.)**2 for x,y,z,w in zip(lo,b,a,hi)))
            best=min(best,t+u+max(0.,d-1e-5)/cap)
    return best


def _edge_balls(a,b,length,fraction=1.):
    """Cover a continuous edge prefix, not just its sample points."""
    reach=length*fraction;parts=min(8,max(1,ceil(reach/100.)))
    radius=reach/(2*parts)+SAFETY
    for i in range(parts):yield interpolate(a,b,(i+.5)/parts*fraction),radius


def open_interior_lower(network,index,sources,target,free,per_source,cancel=None):
    """Cover new interior incidences on overhanging full ways."""
    best=(inf,)*len(sources) if per_source else inf;caps=speed_caps(sources,network.max_speed_mps)
    roots=tuple(a for s in sources for a in s.roots)+(target.attachments if target else ())
    root_edges={k:{a.edge for a in roots if a.graph==k} for k in ('walk','car')}
    # TransferOverlay may split the matching edge in the other mode.
    root_edges['walk'].update(network.car_to_walk_edge[e] for e in root_edges['car'] if network.car_to_walk_edge[e]>=0)
    root_edges['car'].update(e for j in root_edges['walk'] for e in network.walk_to_car_edges.get(j,()))
    for kind,g,opens in (('walk',network.walk,index.walk),('car',network.car,index.car)):
        opened=set(opens)
        for e in root_edges[kind]:
            if cancel:cancel()
            u,v=g.endpoints(e)
            if u not in opened or v not in opened:continue
            for p,radius in _edge_balls(g.point(u),g.point(v),g.edge_len[e]):
                best=_merge_lower(best,via_lower(sources,caps,free,target,p,radius,per_source=per_source),per_source)
    return best


def snap_covered(network,index,sources,target,coverage,radii):
    if not network.clean:return False
    if any(coverage.clearance(s.point)<=r+SAFETY for s,r in zip(sources,radii)):return False
    if target is not None and coverage.clearance(target.point)<=target.radius+SAFETY:return False
    from .snapping import walking_component
    recovered_walk=[a for s in sources if s.recovered and s.mode=='walking' for a in s.roots[:-1]]
    if any(not walking_component(network,a,coverage,directed=True)[0] for a in recovered_walk):return False
    if target is not None and any(not walking_component(network,a,coverage,directed=True,reverse=True)[0] for a in target.walk[:-1]):return False
    return True


def domain_distance(p,domains):
    """Chord lower bound to every sealed walking domain."""
    if not domains:return 0.
    v=tuple(R*x for x in vector(p))
    return max((max(0.,sqrt(sum(max(a-x,x-b,0.)**2 for x,a,b in zip(v,lo,hi)))-1e-5) for lo,hi in domains),default=0.)


def closed_walk_lower(network,index,sources,coverage,free,cancel=None,limit=12000,horizon=inf,domains=None):
    """Bound a walker by the directed domain reachable before the witness.

    Even an open component can be sealed for this horizon. A partial edge
    is covered by balls; reaching an open node or a possibly new interior
    incidence invalidates the domain. Exhausted work never certifies it.
    """
    from heapq import heappop,heappush
    from .csr_overlay import TransferOverlay
    walkers=tuple(s for s in sources if s.mode=='walking' and s.roots)
    if not walkers:return 0.
    domains=[] if domains is None else domains
    g=network.walk;opened=set(index.walk);caps=speed_caps(sources,network.max_speed_mps);lower=0.
    overlay=TransferOverlay(network,tuple(a for s in walkers for a in s.roots),cancel=cancel)
    def point(n):return overlay.point('walk',n)
    for src in walkers:
        times={};heap=[];best=horizon;closed=True;settled=0;lo=[inf]*3;hi=[-inf]*3
        def offer(n,t):
            if t<horizon and t<times.get(n,inf):times[n]=t;heappush(heap,(t,n))
        def ball(p,r,t):
            nonlocal best
            value=max(max(0.,distance(s.point,p)-f-r)/v for s,f,v in zip(sources,free,caps))*(1-1e-9)
            best=min(best,max(t,value))
        def cover(p,q):
            a,b=vector(p),vector(q);chord2=sum((x-y)**2 for x,y in zip(a,b))
            sag=R*chord2/(4*(1+sqrt(max(0.,1-chord2/4))))+1e-5
            for i,(x,y) in enumerate(zip(a,b)):
                lo[i]=min(lo[i],R*min(x,y)-sag);hi[i]=max(hi[i],R*max(x,y)+sag)
        for a in src.roots:
            if a.graph!='walk' or any(n in opened for n in g.endpoints(a.edge)):
                closed=False;break
            offer(overlay.node(a),a.seconds)
        while closed and heap:
            t,n=heappop(heap)
            if t!=times[n]:continue
            settled+=1
            if n in opened or settled>limit:closed=False;break
            if cancel and settled%128==0:cancel()
            p=point(n);ball(p,0.,t);cover(p,p)
            for v,e,d,_,_ in overlay.walk_edges(n):
                u,w=g.endpoints(e)
                if u in opened and w in opened:closed=False;break
                fraction=min(1.,max(0.,horizon-t)*src.walking_mps/d)
                q=point(v);cover(p,interpolate(p,q,fraction))
                for center,radius in _edge_balls(p,q,d,fraction):ball(center,radius,t)
                offer(v,t+d/src.walking_mps)
        if closed and isfinite(best):
            lower=max(lower,best)
            if all(isfinite(x) for x in lo+hi):domains.append((tuple(lo),tuple(hi)))
    return lower


def sealed_unreachable(network,index,sources,target,coverage,radii,cancel=None):
    """Conditional failure proof: no participant can leave the loaded graph.

    A relaxed prefix admits every legal mode/transfer and ignores turns.
    Infinity is useful only after complete traversal, not after a work cap.
    """
    from .solver import model_memo
    if cancel:cancel()
    sources=tuple(sources);radii=tuple(radii)
    return model_memo(network,'_sealed_proofs',(index,coverage,sources,target,radii),
                      lambda:_sealed_unreachable(network,index,sources,target,coverage,radii,cancel))


def _sealed_unreachable(network,index,sources,target,coverage,radii,cancel):
    if not sources or target is not None and target.air_fallback or not snap_covered(network,index,sources,target,coverage,radii):return False
    opened={'walk':set(index.walk),'car':set(index.car)}
    for src in sources:
        if not src.roots:return False
        for a in src.roots:
            g=network.walk if a.graph=='walk' else network.car
            if all(n in opened[a.graph] for n in g.endpoints(a.edge)):return False
    from .solver import first_exit_lower
    exits=first_exit_lower(network,index,sources,target,inf,per_source=True,max_visits=50000,cancel=cancel)
    return all(not isfinite(t) for t in exits)


def outside_for_result(meta,result):
    """Fixed targets have independent source paths; free meetings do not."""
    values=meta.get('outside_source_lower_seconds')
    if values is not None:
        return max(min(t,inf if v is None else v) for t,v in zip(result.individual_seconds,values))
    return inf if meta.get('outside_infinite') else meta.get('outside_lower_seconds') or 0.


def snap_metadata(network,index,sources,target,result,coverage,radii):
    fixed=target is not None;sealed=snap_covered(network,index,sources,target,coverage,radii)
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
    return dict(snap_covered=sealed,target_snap_sealed=target_sealed,target_frontier=target_frontier,target_frontier_tiles=target_tiles)


@traced('map_proof',lambda data:{k:v for k,v in data.items() if k not in ('frontier_scores','frontier_hints','target_frontier','target_frontier_tiles')})
def proof(network,index,sources,target,result,coverage,radii,tolerance,cancel=None,*,continuous=None):
    """Memoize a completed certificate on its exact graph and bound inputs."""
    from .solver import model_memo
    if cancel:cancel()
    sources=tuple(sources);radii=tuple(radii)
    # Traffic evidence enters this physical proof only through the lower
    # and upper witnesses. An unchanged bound need not be proved twice.
    witness=result if continuous is None else (result.individual_seconds,result.parkings,result.group_lower)
    lower=(continuous.individual_seconds,continuous.group_lower) if continuous else continuous
    key=(index,coverage,sources,target,radii,tolerance,witness,lower)
    cached=model_memo(network,'_map_proofs',key,lambda:_proof(network,index,sources,target,result,coverage,radii,tolerance,cancel,continuous))
    return dict(cached,frontier_scores=dict(cached['frontier_scores']),frontier_hints=dict(cached['frontier_hints']))


def _proof(network,index,sources,target,result,coverage,radii,tolerance,cancel,continuous):
    from .solver import model_memo
    fixed=target is not None;static_proof=continuous is None
    free=tuple(r if s.mode=='car' else 0. for s,r in zip(sources,radii))
    air=physical_lower(sources,target,free,car_cap=network.max_speed_mps)
    zero=(0.,)*len(sources) if fixed else 0.
    U=result.seconds
    # The finite route is an upper witness. Arbitrary continuous transfer
    # positions need their own loaded-model lower, including junction limits.
    snap=snap_metadata(network,index,sources,target,result,coverage,radii)
    sealed=snap['snap_covered']
    physical_ready=sealed and static_proof and air>=U-tolerance-1e-8 and air<=U+1e-7
    # The physical outside bound does not depend on the loaded-model
    # lower witness. Reuse it across traffic acquisition and certification.
    def outside_bounds():
        # For a fixed goal, any excursion must cross the covered boundary
        # twice. The sum of conservative clearances is a cheap lower bound.
        coarse=tuple((max(0.,coverage.clearance(s.point)-r)+coverage.clearance(target.point))/v*(1-1e-9)
                     for s,r,v in zip(sources,free,speed_caps(sources,network.max_speed_mps))) if fixed and sealed and not physical_ready else ()
        coarse_ready=bool(coarse and max(min(t,c) for t,c in zip(result.individual_seconds,coarse))>=U-tolerance-1e-8)
        geo={} if physical_ready or coarse_ready else geographic_frontier(sources,target,coverage,free,per_source=fixed,car_cap=network.max_speed_mps)
        exit_scores={k:[inf]*len(sources) for k in geo} if fixed else None
        geo_min=coarse if coarse_ready else tuple(min((v[i] for v in geo.values()),default=inf) for i in range(len(sources))) if fixed else min(geo.values(),default=inf)
        sufficient=(max(min(t,v) for t,v in zip(result.individual_seconds,geo_min)) if fixed else geo_min)>=U-tolerance-1e-8
        check_loaded=sealed and not physical_ready
        interior=open_interior_lower(network,index,sources,target,free,fixed,cancel) if check_loaded else zero
        from .solver import first_exit_lower
        domains=[];domain=0.;graph=zero
        if check_loaded and not sufficient:
            forward=result.forward if static_proof else ()
            # A sealed empty frontier or complete reused forward prefixes can
            # already prove the bound. Avoid flooding a second walking domain.
            shortcut=not fixed and (not (index.walk or index.car) or forward and all(v is not None for v in forward[-1]))
            if shortcut:
                graph=first_exit_lower(network,index,sources,target,U,cancel=cancel,forward=forward)
            if not shortcut or min(max(geo_min,graph),interior)<U-tolerance-1e-8:
                if not fixed:domain=closed_walk_lower(network,index,sources,coverage,free,cancel,horizon=U,domains=domains)
                graph=first_exit_lower(network,index,sources,target,U,cancel=cancel,per_source=fixed,exit_scores=exit_scores,two_sided=fixed,forward=forward,domains=domains)
        return geo,exit_scores,geo_min,interior,graph,domain
    outside_key=(index,coverage,sources,target,radii,tolerance,result.individual_seconds,result.parkings,static_proof)
    geo,exit_scores,geo_min,interior,graph,domain=model_memo(network,'_outside_bounds',outside_key,outside_bounds)
    check_loaded=sealed and not physical_ready
    if static_proof and check_loaded:
        from .solver import continuous_relaxation
        continuous=continuous_relaxation(network,sources,target,result,cancel=cancel,coverage=coverage)
    loaded=continuous.group_lower if continuous and continuous.group_lower is not None else continuous.seconds if continuous else 0.
    loaded_times=continuous.individual_seconds if continuous else (0.,)*len(sources)
    # Conditional stable attachments and complete-way incidence only.
    if fixed:
        outside_by_source=tuple(min(max(g,n),a) for g,n,a in zip(geo_min,graph,interior)) if sealed else zero
        outside=min(outside_by_source)
        conditional=min(U,max(air,max(min(t,o) for t,o in zip(loaded_times,outside_by_source)))) if sealed else min(U,air)
        critical=[i for i,t in enumerate(result.individual_seconds) if t>=U-tolerance-1e-8]
        scores={k:min(v[i] for i in critical) for k,v in geo.items()}
        hints={k:max(scores[k],min(v[i] for i in critical)) for k,v in exit_scores.items() if any(isfinite(v[i]) for i in critical)}
        graph_value=min(graph)
    else:
        outside_by_source=None
        outside=max(domain,min(max(geo_min,graph),interior)) if sealed else 0.
        conditional=min(U,max(air,min(loaded,outside))) if sealed else min(U,air)
        scores=geo;hints={};graph_value=graph
    # Representative optima are bounds, not exact individual optima.
    group_bounds=[v for v in (result.group_lower,continuous.group_lower if continuous else None) if v is not None]
    if sealed and group_bounds:conditional=min(conditional,max(air,min(outside,*group_bounds)))
    certified=sealed and air<=U+1e-7 and U-conditional<=tolerance+1e-8
    return dict(lower_bound_seconds=min(U,air),optimality_gap_seconds=max(0.,U-air),
                conditional_lower_seconds=conditional,conditional_gap_seconds=max(0.,U-conditional),
                continuous_loaded_lower_seconds=loaded if continuous else None,
                graph_outside_lower_seconds=graph_value if isfinite(graph_value) else None,graph_outside_complete=sealed,
                outside_lower_seconds=outside if isfinite(outside) else None,outside_infinite=not isfinite(outside),
                outside_source_lower_seconds=tuple(v if isfinite(v) else None for v in outside_by_source) if fixed else None,
                **snap,conditional_map_within_tolerance=certified,
                within_tolerance=certified,global_certified=False,
                proof_scope=('conditional_stable_snap_restriction_model' if network.issues else 'conditional_stable_snap_full_way') if certified else 'physical_lower_only',frontier_scores=scores,frontier_hints=hints)
