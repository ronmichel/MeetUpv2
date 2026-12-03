"""Separate physical, loaded-model and conditional map-extension bounds.

The full-way premise alone does not establish that a previously unseen
long way cannot intersect a snap ball. Never publish an unconditional
certificate from a selected snap/finite transfer model alone.
"""
from dataclasses import dataclass
from math import inf,ceil,isfinite,radians,cos
from .tile_grid import CAR_CAP,R,SAFETY,distance,interpolate,strictly_covered
from .csr_graph import row


def speed_caps(sources):return tuple(s.walking_mps if s.mode=='walking' else CAR_CAP for s in sources)


def physical_lower(sources,target=None,free_radii=None):
    caps=speed_caps(sources);free=tuple(s.free_radius for s in sources) if free_radii is None else free_radii
    if target is not None:return max(max(0.,distance(s.point,target.point)-r)/v for s,r,v in zip(sources,free,caps))*(1-1e-9)
    return max((max(0.,distance(a.point,b.point)-free[i]-free[j])/(caps[i]+caps[j]) for i,a in enumerate(sources) for j,b in enumerate(sources) if i<j),default=0.)*(1-1e-9)


def via_lower(sources,caps,free,target,p,radius=0.):
    d=[max(0.,distance(s.point,p)-r-radius) for s,r in zip(sources,free)]
    if target is not None:
        tail=max(0.,distance(p,target.point)-radius)
        return min((a+tail)/v for a,v in zip(d,caps))*(1-1e-9)
    return min(max(d[i]/caps[i],max(((d[i]+d[j])/(caps[i]+caps[j]) for j in range(len(d)) if j!=i),default=0.)) for i in range(len(d)))*(1-1e-9)


def geographic_frontier(sources,target,coverage,free_radii=None):
    caps=speed_caps(sources);free=tuple(s.free_radius for s in sources) if free_radii is None else free_radii
    values={}
    for key,a,b in coverage.sides():
        length=R*radians(abs(b[1]-a[1]))*cos(radians(a[0])) if a[0]==b[0] else distance(a,b)
        count=max(1,ceil(length/40));v=inf
        for k in range(count+1):
            f=k/count;p=(a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]))
            v=min(v,via_lower(sources,caps,free,target,p,length/(2*count)+SAFETY))
        values[key]=min(v,values.get(key,inf))
    return values


@dataclass(frozen=True)
class OpenIndex:
    walk:tuple
    car:tuple
    @classmethod
    def build(cls,network,coverage):
        return cls(*(tuple(n for n in range(len(g.osm_id)) if not strictly_covered(g.point(n),coverage.keys)) for g in (network.walk,network.car)))


def outside_graph_lower(network,index,sources,target,*,result=None,max_visits=50000,cancel=None):
    """Conditional first-new-incidence relaxation; visits only open rows.

    Include long segment interiors, not just endpoint labels. If the
    bounded scan is incomplete, a partial minimum is NOT a valid bound.
    """
    caps=speed_caps(sources);free=tuple(s.free_radius for s in sources);best=inf;visits=0;seen=set()
    for kind,g,opens in (('walk',network.walk,index.walk),('car',network.car,index.car)):
        open_set=set(opens)
        for n in opens:
            if cancel and visits%128==0:cancel()
            best=min(best,via_lower(sources,caps,free,target,g.point(n),SAFETY))
            edges=row(g.incidence_offsets,g.incidence_edges,n) if kind=='walk' else (g.arc_edge[a] for a in (*g.outgoing(n),*row(g.node_in_offsets,g.node_in_arcs,n)))
            for e in edges:
                visits+=1
                if visits>max_visits:
                    if result is None:return 0.,False
                    from .solver import first_exit_lower
                    return first_exit_lower(network,index,sources,target,result.seconds,max_visits=max_visits,cancel=cancel),True
                if (kind,e) in seen:continue
                seen.add((kind,e));u,v=g.endpoints(e)
                if u not in open_set or v not in open_set:continue
                a,b=g.point(u),g.point(v)
                # Cover every subarc; tighter than a single long ball.
                parts=min(8,max(1,ceil(g.edge_len[e]/100)))
                for i in range(parts):
                    p=interpolate(a,b,(i+.5)/parts)
                    best=min(best,via_lower(sources,caps,free,target,p,g.edge_len[e]/(2*parts)+SAFETY))
    if result is not None and best<result.seconds:
        from .solver import first_exit_lower
        best=max(best,first_exit_lower(network,index,sources,target,result.seconds,max_visits=max_visits,cancel=cancel))
    return best,True


def snap_covered(network,index,sources,target,coverage,radii):
    if not network.clean:return False
    if any(coverage.clearance(s.point)<=r+SAFETY for s,r in zip(sources,radii)):return False
    if target is not None and coverage.clearance(target.point)<=target.radius+SAFETY:return False
    competing={c for s in sources for c in s.competitor_components}
    if any(network.car.gps_components[n] in competing for n in index.car):return False
    return True


def proof(network,index,sources,target,result,coverage,radii,tolerance,cancel=None):
    free=tuple(r if s.mode=='car' or any(a.fallback for a in s.roots) else 0. for s,r in zip(sources,radii))
    air=physical_lower(sources,target,free);sealed=snap_covered(network,index,sources,target,coverage,radii)
    geo=geographic_frontier(sources,target,coverage);graph,complete=outside_graph_lower(network,index,sources,target,result=result,cancel=cancel) if sealed else (0.,False)
    U=result.seconds
    if target is not None:
        clearance=coverage.clearance(target.point)
        horizon=U*max(s.walking_mps for s in sources)
        if horizon>=max(0.,2*clearance-target.radius-2*SAFETY):sealed=False
        for a in target.parking_cuts:
            if not all(strictly_covered(network.car.point(n),coverage.keys) for n in network.car.endpoints(a.edge)):sealed=False;break
    # The geographic and graph minima are lower bounds for the outside
    # alternatives only under stable attachment and full-way assumptions.
    outside=max(min(geo.values(),default=inf),graph) if sealed else 0.
    conditional=min(U,max(air,outside)) if sealed else min(U,air)
    # Certify the finite model plus the conditional full-way extension
    # domain, not unrestricted physical snapping on unseen OSM ways.
    certified=sealed and complete and U-conditional<=tolerance+1e-8
    return dict(lower_bound_seconds=min(U,air),optimality_gap_seconds=max(0.,U-air),
                conditional_lower_seconds=conditional,conditional_gap_seconds=max(0.,U-conditional),
                graph_outside_lower_seconds=graph if isfinite(graph) else None,graph_outside_complete=complete,
                outside_lower_seconds=outside if isfinite(outside) else None,outside_infinite=not isfinite(outside),
                snap_covered=sealed,conditional_map_within_tolerance=certified,
                within_tolerance=certified,global_certified=False,
                proof_scope=('conditional_stable_snap_restriction_model' if network.issues else 'conditional_stable_snap_full_way') if certified else 'physical_lower_only',frontier_scores=geo)
