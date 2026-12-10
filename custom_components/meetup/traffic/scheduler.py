"""Shared lazy lower/nominal/upper witness scheduler for Car and Taxi."""
from dataclasses import dataclass,field,replace
from math import inf,isfinite
from time import monotonic
from .matching import Evidence,Matcher,TrafficCostView,raster_candidate
from ..overpass import FetchDeferred
from ..solver import solve,continuous_relaxation,make_overlay
from ..csr_graph import FWD,GPS,ROADS,STOP
from ..snapping import Attachment,snap_rank
from ..tile_grid import project
from ..flightlog import active,record,traced


class TrafficTimeLimit(RuntimeError):pass


@dataclass(frozen=True)
class TrafficResult:
    nominal:object
    lower:object
    upper:object
    observations:dict
    nominal_views:tuple
    incomplete:bool
    reason:str
    requests:int
    alternative_gap:float=0.


@dataclass
class TrafficSession:
    """One pinned HTTP snapshot and quota across changing graph generations."""
    run:object
    attempted:set=field(default_factory=set)
    exhausted:set=field(default_factory=set)
    preferred:set=field(default_factory=set)
    prefetched:bool=False
    failure:str|None=None
    remaining:object=None
    tried_starts:set=field(default_factory=set)
    on_evidence:object=None

    def fetch(self,client,kind,key,*,cache_only=False,remaining=None):
        left=min(self.remaining() if self.remaining else inf,remaining() if remaining else inf)
        if left<=0:raise FetchDeferred('time_limit')
        return client.fetch(self.run,kind,key,timeout=min(8.,left),cache_only=cache_only)


def verified_route(network,result,nominal,pessimistic):
    # A non-stoppable arrival may rely on a finite legal outgoing
    # arc that is not part of the driven witness. Re-solve that case.
    return result is not None and result.group_lower is None and all(
        v is None or (not r.arcs or network.car.arc_flags[r.arcs[-1]]&STOP) and u.complete(r.arcs)
        and all(v.cost(a)==u.cost(a) and v.pieces.get(a)==u.pieces.get(a) for a in r.arcs)
        for v,u,r in zip(nominal,pessimistic,result.routes))


def route_evidence(network,target,src,route):
    # An arrival on a non-stoppable arc needs a legal outgoing stop.
    driven=route.arcs;arcs=set(driven);c=network.car
    if driven and not c.arc_flags[driven[-1]]&STOP:
        arcs.update(a for a in c.turns(driven[-1]) if c.arc_flags[a]&STOP)
    # A zero-drive free meeting still needs stop evidence.
    if target is None and not arcs and src.mode in ('car','taxi'):
        for a in src.roots:
            if a.graph!='car':continue
            connector=('gps' if src.mode=='car' else 'walk',src.point,a.point,a.meters,None)
            if not route.steps or route.steps[0]==connector or not a.meters and route.steps[0][1]==a.point:arcs.update(network.car.arcs(a.edge))
    return arcs

def reprice_witness(network,sources,target,result,views):
    """Reprice real route geometry in the actual cost view, not its old ETA."""
    c=network.car;routes=[]
    for view,src,route in zip(views,sources,result.routes):
        if view is None:routes.append(route);continue
        seconds=0.
        for mode,p,q,d,a in route.steps:
            if mode=='walk':seconds+=d/src.walking_mps
            elif mode=='car' and d>0:
                if a in view.pieces:
                    u,v=c.point(c.arc_u[a]),c.point(c.arc_v[a])
                    l,r=project(p,u,v)[0],project(q,u,v)[0];seconds+=view.cost(a,min(l,r),max(l,r))
                else:seconds+=view.costs[a]*d/c.arc_len[a]
        if not isfinite(seconds):return None
        if route.arcs and not c.arc_flags[route.arcs[-1]]&STOP and not any(c.arc_flags[a]&STOP and isfinite(view.cost(a)) for a in c.turns(route.arcs[-1])):return None
        if not route.arcs and (stops:=route_evidence(network,target,src,route)) and not any(c.arc_flags[a]&STOP and isfinite(view.cost(a)) for a in stops):return None
        routes.append(replace(route,seconds=seconds))
    return replace(result,routes=tuple(routes),forward=(),group_lower=None)


def revalidate_witness(network,sources,target,flags,traffic,session,client,snapshot,cancel=None):
    """Reprice a feasible witness on the current graph and pinned evidence."""
    if traffic is None or traffic.nominal is None or not snapshot<=session.run.snapshot.keys():return None
    matcher=Matcher.shared(network,client);observations=Evidence()
    used=set().union(*(route_evidence(network,target,s,r) for f,s,r in zip(flags,sources,traffic.nominal.routes) if f))
    for a in used:
        if cancel:cancel()
        observations[a]=matcher.observe(a,session.run)
    view=TrafficCostView(network.car,observations,'nominal');views=tuple(view if f else None for f in flags)
    nominal=reprice_witness(network,sources,target,traffic.nominal,views)
    if nominal is None:return None
    return replace(traffic,nominal=nominal,lower=None,upper=None,observations=observations,nominal_views=views,
                   incomplete=not view.complete(used),requests=session.run.requests,alternative_gap=0.)


@traced('traffic_eval',lambda r:dict(lower=r.lower.seconds if r.lower else None,nominal=r.nominal.seconds if r.nominal else None,upper=r.upper.seconds if r.upper else None,observed_arcs=len(r.observations),reason=r.reason,incomplete=r.incomplete,requests=r.requests))
def evaluate(network,sources,target,flags,client,*,static,tolerance=10.,cache_only=False,cancel=None,max_requests=20,time_budget=None,session=None,coverage=None,on_validated=None,optimization_remaining=None,open_index=None,incumbent=None):
    if len(flags)!=len(sources):raise ValueError('traffic/source dimension')
    session=session or TrafficSession(client.begin());run=session.run
    started=monotonic() if time_budget is not None else None
    fetch_seconds=0.
    def optional_remaining():
        return min(optimization_remaining() if optimization_remaining else inf,
                   time_budget-(monotonic()-started) if started is not None else inf)
    def check():
        if cancel:cancel()
        if optional_remaining()<=0:raise TrafficTimeLimit
    # Arc IDs are generation-local. Rematch the pinned tile payloads after
    # an OSM expansion; never carry old arc observations onto a new CSR.
    matcher=Matcher.shared(network,client);observations=Evidence();reason='optimality_unproven';lower=nominal=upper=None
    strategy=getattr(client,'strategy','vector')
    def views(kind):
        view=TrafficCostView(network.car,observations,kind)
        return tuple(view if f else None for f in flags)
    def same_costs(a,b):
        return next((x.costs==y.costs and x.pieces==y.pieces for x,y in zip(a,b) if x is not None),True)
    strict_fixed=target is not None and not target.meeting_only and any(s.mode=='car' for s in sources)
    static_arcs={a for f,r in zip(flags,static.routes) if f for a in r.arcs}
    def evidence(src,route):return route_evidence(network,target,src,route)
    def arcs_of(*results):
        return {a for result in results if result for f,src,r in zip(flags,sources,result.routes) if f for a in evidence(src,r)}
    def observe(arcs):
        arcs=[a for a in arcs if observations.get(a) is None]
        if not arcs:return
        for a in arcs:
            if cancel:cancel()
            observations[a]=matcher.observe(a,run)
        if active():observation_delta(dict.fromkeys(arcs))
    def refresh():
        nonlocal observations
        before=observations if active() else None
        old=tuple(observations) if strategy!='vector' else ()
        observations=matcher.bulk(run,cancel)
        for a in old:
            if observations.get(a) is None:
                if cancel:cancel()
                observations[a]=matcher.observe(a,run)
        if before is not None:observation_delta({a:before.get(a) for a in observations})
    def observation_delta(before):
        changed=[a for a,o in before.items() if o!=observations[a] and (observations[a].state!='unmonitored' or o is not None and o.state!='unmonitored')]
        if not changed:return
        closed=[a for a in changed if observations[a].state=='closed' or any(n==inf for _,_,_,n,_ in observations[a].pieces)]
        affected=arcs_of(saved[0]) if saved else static_arcs
        record('traffic_observation_delta',changed=len(changed),closed=len(closed),affected_route_arcs=len(affected.intersection(changed)),
               arcs=[dict(arc=a,way=network.car.edge_way[network.car.arc_edge[a]],state=observations[a].state,rate=observations[a].nominal,closed=a in closed) for a in (closed+list(affected.intersection(changed)-set(closed)))[:64]])
    def zero_stop(result):
        return bool(result and target is None and any(f and not r.arcs and evidence(src,r) for f,src,r in zip(flags,sources,result.routes)))
    def finite_domain(v):
        return all(isfinite(v.costs[a]) for a in v.states) and all(isfinite(rate) for rows in v.pieces.values() for _,_,rate in rows)
    def static_usable(vs):
        v=next((v for v in vs if v is not None),None)
        if v is None:return True
        if v.kind=='upper' and (zero_stop(static) or any(f and r.arcs and not network.car.arc_flags[r.arcs[-1]]&STOP for f,r in zip(flags,static.routes))):return False
        if (strict_fixed or v.kind!='upper') and not finite_domain(v):return False
        return all(v.costs[a]==network.car.arc_base_time[a] and
                   all(rate==v.costs[a] for _,_,rate in v.pieces.get(a,())) for a in static_arcs)
    # A new refresh pins fresh tile payloads. Reuse an exact solve only
    # after rematching its entire previously observed arc set.
    memo_key=(tuple(sources),target,tuple(flags),tolerance,matcher.strategy,matcher.zoom)
    key,witnesses=getattr(network,'_traffic_memo',(None,{}))
    old_memo=witnesses.get('complete')
    previous=old_memo[0] if strategy!='vector' and old_memo is not None and key[-2:]==memo_key[-2:] else ()
    if key!=memo_key:
        witnesses={};network._traffic_memo=(memo_key,witnesses)
    uv=None
    def route(costs,role=None,**kwargs):
        # Monotone costs preserve failure, or an exact optimum whose witness
        # and stopping domain are unchanged. Strict parking is a separate objective.
        role=role or next((v.kind for v in costs if v is not None),None)
        reference=kwargs.get('parking_reference')
        prior=witnesses.get(role)
        if prior and prior[3]==reference:
            old,result,old_limit,_=prior;limit=kwargs.get('max_seconds',inf)
            same=same_costs(old,costs)
            valid=limit<=old_limit if result is None else result.seconds<=limit+1e-8 and (result.group_lower is None or
                    role=='nominal' and result.seconds-result.group_lower<=kwargs.get('group_tolerance',0.)+1e-8)
            if valid:
                if same:return result
                if reference is None and not strict_fixed and all(a is None or a.covered==b.covered for a,b in zip(old,costs)):
                    for a,b,r in zip(old,costs,result.routes if result else (None,)*len(costs)):
                        if a is None:continue
                        changed={k for k in a.states.keys()|b.states.keys() if a.costs[k]!=b.costs[k] or a.pieces.get(k)!=b.pieces.get(k)}
                        if any(b.costs[k]<a.costs[k] or a.pieces.get(k)!=b.pieces.get(k) or r is not None and (not isfinite(b.costs[k]) or k in r.arcs) for k in changed):break
                    else:return result
        # A legal nominal route is mandatory; only additional proof work
        # may be interrupted by the refresh budget.
        if role=='nominal' and active():record('nominal_resolve_reason',reason='cost_or_domain_changed' if prior else 'initial_nominal',strict_fixed=strict_fixed)
        callback=cancel if role=='nominal' else check
        if callback:callback()
        overlay=None
        if role=='nominal' and target is None and open_index is not None and any(v is not None and not finite_domain(v) for v in costs):
            overlay=make_overlay(network,sources,target,costs)
            island=overlay.isolated(sources,costs,open_index,cancel=callback)
            if island is not None:
                if active():record('isolated_component',slot=island[0],size=len(island[1]),sealed=True)
                witnesses[role]=(costs,None,kwargs.get('max_seconds',inf),reference);return None
        limit=kwargs.get('max_seconds',inf);bound=limit
        if not strict_fixed and reference is None:
            for candidate in (static,incumbent,prior[1] if prior else None,witnesses.get('checkpoint')):
                if candidate is None:continue
                priced=reprice_witness(network,sources,target,candidate,costs)
                if priced is not None:bound=min(bound,priced.seconds)
        # A previous transfer cut may have disappeared. Only an actual
        # solution within the bound proves the optimum; retry the original
        # horizon on a bounded miss, never cache it as global failure.
        result=None
        if bound<limit:
            result=solve(network,sources,target,cost_views=costs,cancel=callback,coverage=coverage,_overlay=overlay,**dict(kwargs,max_seconds=bound))
        if result is None:result=solve(network,sources,target,cost_views=costs,cancel=callback,coverage=coverage,_overlay=overlay,**kwargs)
        witnesses[role]=(costs,result,limit,reference)
        return result
    saved=None
    def checkpoint(nom,nv):
        nonlocal saved
        if nom is None:return
        if saved is not None and saved[0] is nom and saved[1]==len(run.snapshot):return
        incomplete=any(f and not v.complete(evidence(src,r)) for f,src,v,r in zip(flags,sources,nv,nom.routes))
        saved=(nom,len(run.snapshot),incomplete)
        witnesses['checkpoint']=nom
        matcher.record_history(arcs_of(nom,static),observations,run)
        if on_validated:on_validated(TrafficResult(nom,None,None,observations.copy(),nv,incomplete,'time_limit',run.requests))
        if active():record('validated_traffic_route',seconds=nom.seconds,requests=run.requests,incomplete=incomplete)
    pending_fetch={}
    def can_fetch():
        return not cache_only and (not session.failure or session.failure=='request_budget' and strategy in ('hybrid','raster_first')) and run.requests<max_requests and (saved is None or saved[2] or optional_remaining()>0)
    def evidence_key():
        return (tuple(sorted(run.snapshot.items())),dict(getattr(run,'history',{}))) if strategy=='vector' else observations
    def solve_views():
        nonlocal reason,pending_fetch,uv
        pending_fetch={};memo=witnesses.get('complete')
        if memo is not None and memo[0]==evidence_key() and (strategy=='vector' or all(observations.get(a) is not None for a in arcs_of(memo[1][1]))):
            uv=memo[2];record('traffic_solve_cache_hit');checkpoint(memo[1][1],memo[1][3]);return memo[1]
        witnesses.pop('complete',None)
        while True:
            nv=views('nominal')
            lv=nv if all(o.lo==o.nominal and all(l==n for _,_,l,n,_ in o.pieces) for o in observations.values()) else views('lower')
            same=lv is nv
            # When costs only increase, a static lower remains valid. Strict
            # Car parking selection additionally requires an unchanged domain.
            monotone=static.group_lower is None
            if strict_fixed:
                monotone=monotone and all(v is None or finite_domain(v) for v in nv)
            nom=static if static_usable(nv) else route(nv,group_tolerance=0. if same and not monotone else tolerance)
            lo=nom if same and nom is not None and nom.group_lower is None else static if not same and static.group_lower is None and static_usable(lv) else None
            if strategy=='vector':break
            unseen={a for a in arcs_of(nom) if observations.get(a) is None}
            if not unseen:break
            # Raster still has to observe the used or required stop arcs.
            observe(unseen)
        checkpoint(nom,nv)
        if can_fetch():
            pending_fetch=needs(lo or static,nom)
            if pending_fetch:return lo,nom,None,nv
        # Identical optimistic costs cannot repair a failed nominal solve.
        # Distinct lower costs may still identify evidence worth fetching.
        if nom is None and (same or not can_fetch()):return None,None,None,nv
        up=None
        try:
            if lo is None and not monotone:lo=route(lv,role='lower')
            if can_fetch() and lo is not None:
                pending_fetch=needs(lo)
                if pending_fetch:return lo,nom,None,nv
            if nom is None:return lo,None,None,nv
            uv=views('upper')
            if strict_fixed:
                # Never move a strict-car park point merely because traffic is
                # unknown in the pessimistic view. Verify that same destination.
                reference=tuple(replace(p,nodes=(n,)) if p is not None else None for p,n in zip(nom.parkings,nom.parked_nodes))
                verified=reference and verified_route(network,nom,nv,uv) and all(not f or s.mode!='car' or r.arcs for f,s,r in zip(flags,sources,nom.routes))
                up=replace(nom,parkings=reference,forward=()) if verified else route(uv,parking_reference=reference) if reference else None
            else:
                # A fully verified nominal optimum is also an upper optimum if
                # every used arc has identical pessimistic cost.
                if not zero_stop(nom) and (verified_route(network,nom,nv,uv) or same_costs(nv,uv)):up=nom
                elif lo is not None and same_costs(lv,uv) and not zero_stop(lo):up=lo
                elif static_usable(uv):up=static
                elif target is None:
                    # A verified route beyond nominal optimum + tolerance cannot
                    # close the gap: the optimistic optimum is <= nominal.
                    # Search only that feasible horizon; absence is not a
                    # certificate of global unreachability.
                    up=route(uv,max_seconds=nom.seconds+tolerance,group_tolerance=tolerance)
                else:up=route(uv,group_tolerance=tolerance)
            # A proof-only route is an optimistic traffic witness (and may
            # request evidence), but must never become nominal or upper.
            if lo is None and monotone and up is not None and up.seconds<=static.seconds+tolerance+1e-8 and (not strict_fixed or nom.parked_nodes==static.parked_nodes and nom.parkings==static.parkings):
                floor=continuous_relaxation(network,sources,target,static,cancel=check,coverage=coverage)
                if floor is not None and up.seconds-floor.seconds<=tolerance+1e-8:
                    witnesses['complete']=memo=(evidence_key() if strategy=='vector' else observations.copy(),(floor,nom,up,nv),uv);return memo[1]
            if lo is None:lo=route(lv,role='lower')
            lo=continuous_relaxation(network,sources,target,lo,cost_views=lv,cancel=check,coverage=coverage)
            witnesses['complete']=memo=(evidence_key() if strategy=='vector' else observations.copy(),(lo,nom,up,nv),uv);return memo[1]
        except TrafficTimeLimit:
            reason='time_limit';return None,nom,up,nv
    def needs(*results):
        weights={}
        for result in filter(None,results):
            for f,src,route in zip(flags,sources,result.routes):
                if not f:continue
                for a in evidence(src,route):
                    keys=matcher.tiles(a)
                    raster_first=strategy=='raster_first' or strategy=='hybrid' and ROADS[network.car.arc_road[a]] not in ('motorway','motorway_link','trunk','trunk_link','primary','primary_link')
                    kind='raster' if strategy=='raster' or raster_first and raster_candidate(network,a) and not any(run.get('vector',k) is not None for k in keys) and any(run.get('raster',k) is None for k in keys) else 'vector'
                    if kind in session.exhausted:
                        if strategy in ('hybrid','raster_first') and kind=='vector' and raster_candidate(network,a) and 'raster' not in session.exhausted:kind='raster'
                        elif strategy in ('hybrid','raster_first') and kind=='raster' and 'vector' not in session.exhausted:kind='vector'
                        else:continue
                    for key in keys:
                        if run.get(kind,key) is None and (kind,key) not in session.attempted:weights[kind,key]=max(weights.get((kind,key),0.),route.seconds)
        return weights
    def acquire(needed):
        nonlocal fetch_seconds
        changed=False
        for kind,k in sorted(needed,key=lambda k:(needed[k]<=0.,k[1] not in session.preferred,-needed[k],k))[:max(0,max_requests-run.requests)]:
            if cancel:cancel()
            try:
                session.attempted.add((kind,k))
                start=monotonic()
                try:session.fetch(client,kind,k,cache_only=cache_only,remaining=optional_remaining if saved and not saved[2] else None)
                finally:fetch_seconds+=max(0.,monotonic()-start)
                if run.get(kind,k) is None:raise FetchDeferred('no_tile_progress')
                changed=True
            except FetchDeferred as exc:
                session.failure=str(exc)
                if session.failure=='request_budget':session.exhausted.add(kind)
                break
        if changed and session.on_evidence:session.on_evidence()
        return changed
    # Acquire the first relevant batch before expensive nominal/proof solves.
    if not session.prefetched and not cache_only and run.requests<max_requests:
        session.prefetched=True
        needed=needs(static,witnesses.get('checkpoint'))
        if strategy!='raster' and 'vector' not in session.exhausted:
            for k in session.preferred:
                if run.get('vector',k) is None and ('vector',k) not in session.attempted:needed.setdefault(('vector',k),0.)
        acquire(needed)
    # Rematch previous observations against this run's pinned snapshot;
    # expired/missing/new evidence changes the memo key by value.
    refresh()
    if strategy!='vector':observe(previous)
    # Vector evidence is complete before routing; raster stays witness-lazy.
    while True:
        if cancel:cancel()
        if strategy!='vector':observe(arcs_of(lower or static))
        lower,nominal,upper,nominal_views=solve_views()
        if active():record('traffic_iteration',observed_arcs=len(observations),lower=lower.seconds if lower else None,nominal=nominal.seconds if nominal else None,upper=upper.seconds if upper else None,requests=run.requests)
        if reason=='time_limit':break
        if not pending_fetch:
            if lower is None:reason=session.failure or ('traffic_no_route' if nominal is None else 'optimality_unproven');break
            new_arcs={a for a in arcs_of(lower,nominal) if observations.get(a) is None} if strategy!='vector' else ()
            if new_arcs:observe(new_arcs);continue
            if upper is not None and upper.seconds-lower.seconds<=tolerance+1e-8:reason='local_within_tolerance';break
        needed=pending_fetch or needs(lower,nominal,upper)
        if not needed:reason=session.failure or 'unobserved_or_ambiguous_path';break
        if run.requests>=max_requests:reason='refresh_limit';break
        if optional_remaining()<=0 and saved is not None and not saved[2]:reason='time_limit';break
        if not can_fetch():reason=session.failure or 'cache_only';break
        if acquire(needed):refresh()
        elif session.failure and not can_fetch():reason=session.failure;break
    # Mandatory nominal validation always uses the current pinned evidence.
    if cancel:cancel()
    incomplete=bool(nominal and any(f and not view.complete(evidence(src,r)) for f,src,view,r in zip(flags,sources,nominal_views,nominal.routes)))
    # A verified alternative within the requested gap is preferable to a
    # slightly shorter nominal route whose traffic is still unknown.
    # Require identical nominal/upper costs on its entire real witness.
    alternative_gap=0.
    if incomplete and target is not None and upper is not None and lower is not None and upper.seconds-lower.seconds<=tolerance+1e-8:
        if verified_route(network,upper,nominal_views,uv):
            alternative_gap=max(0.,upper.seconds-lower.seconds)
            nominal=upper;incomplete=False;reason='local_within_tolerance'
    if reason=='local_within_tolerance' and (not nominal or not upper or not lower or incomplete or upper.seconds-lower.seconds>tolerance+1e-8):
        reason='unobserved_or_ambiguous_path'
    if saved is None or saved[0] is not nominal or saved[1]!=len(run.snapshot):matcher.record_history(arcs_of(nominal,static),observations,run)
    if strategy!='vector' and len(observations)>100000:witnesses.pop('complete',None)
    if active():
        from collections import Counter
        used=arcs_of(nominal);states=Counter(o.state if o else 'unknown' for o in map(observations.get,used))
        unresolved=[a for a in sorted(used) if (o:=observations.get(a)) is None or not o.known]
        record('traffic_route_matching',states=dict(states),unresolved=len(unresolved),arcs=[dict(arc=a,way=network.car.edge_way[network.car.arc_edge[a]],state=o.state if o else 'unknown',ambiguous_closure=o.ambiguous_closure if o else False) for a in unresolved[:64] for o in (observations.get(a),)])
        required={k for a in used for k in matcher.tiles(a)}
        missing=sum(run.get('vector',k) is None and run.get('raster',k) is None for k in required)
        now=monotonic();expired=sum(getattr(t,'expires',inf)<=now for t in run.snapshot.values())
        record('traffic_cache_end',pinned=len(run.snapshot),expired_but_pinned=expired,required=len(required),missing=missing,fetch_seconds=fetch_seconds,requests=run.requests)
    return TrafficResult(nominal,lower,upper,observations,nominal_views,incomplete,reason,run.requests,alternative_gap)


def _start_evidence(network,root,matcher,run,probe=None):
    """Only direct, complete vector evidence can prove a blocked/open start."""
    c=network.car
    if root.fraction<=0. or root.fraction>=1.:
        n=c.edge_u[root.edge] if root.fraction<=0. else c.edge_v[root.edge]
        departures=tuple((a,0.) for a in c.outgoing(n))
    else:
        departures=tuple((a,root.fraction if c.arc_flags[a]&FWD else 1-root.fraction) for a in c.arcs(root.edge))
    if probe is not None:probe({key for a,_ in departures for key in matcher.tiles(a)})
    states=[]
    for a,f in departures:
        o=matcher.observe(a,run)
        rate=next((v for l,r,_,v,_ in o.pieces if l<=f<r),o.nominal)
        if o.state=='closed' or any(r>f and v==inf for _,r,_,v,_ in o.pieces):rate=inf
        if not o.known or o.state=='raster_green':states.append('unknown')
        else:states.append('blocked' if rate==inf else 'open')
    return 'open' if 'open' in states else 'blocked' if states and all(x=='blocked' for x in states) else 'unknown'


def distant_car_walk(route,baseline,radius):
    walked=sum(d for mode,_,_,d,_ in route.steps if mode=='walk')
    return walked>radius and (not route.arcs or baseline is not None and
        walked>radius+sum(d for mode,_,_,d,_ in baseline.steps if mode=='walk'))


def recover_blocked(network,sources,target,flags,accuracy,recovery,traffic,session,client,previous=(),cancel=None,*,cache_only=False,max_requests=20,near_radius=100.,baseline=None,open_index=None):
    """Try the GPS accuracy domain first, then a wider confirmed-blockage fallback."""
    matcher=Matcher.shared(network,client);out=list(sources);changed=[]
    c=network.car
    if getattr(client,'strategy','vector')=='raster':return tuple(out),()
    def probe(keys):
        for k in sorted(keys):
            if cancel:cancel()
            if session.run.get('vector',k) is not None or ('vector',k) in session.attempted:continue
            if session.run.requests>=max_requests or 'vector' in session.exhausted or session.failure and session.failure!='request_budget':return
            session.attempted.add(('vector',k))
            try:session.fetch(client,'vector',k,cache_only=cache_only)
            except FetchDeferred as exc:session.failure=str(exc);return
            if session.on_evidence:session.on_evidence()
    stranded=traffic.nominal is None and any(o.state=='closed' or any(n==inf for _,_,_,n,_ in o.pieces) for o in traffic.observations.values())
    for i,(src,flag,acc) in enumerate(zip(sources,flags,accuracy)):
        if cancel:cancel()
        if not flag or src.mode!='car' or recovery<=0:continue
        route=traffic.nominal.routes[i] if traffic.nominal else None
        distant=route is None or distant_car_walk(route,baseline.routes[i] if baseline is not None else None,near_radius)
        if route is not None and not distant and (route.arcs or target is not None):continue
        radius=min(max(0.,acc or 0.),recovery)
        if not radius and not distant:continue
        root=src.roots[0]
        state=_start_evidence(network,root,matcher,session.run,probe)
        if active():record('traffic_start_recovery',slot=i,state=state,root_edge=root.edge,root_meters=root.meters,radius=radius)
        if state=='unknown' or state!='blocked' and not (distant or stranded and radius>0):continue
        # Probe only after a failed or degraded route. A finite pocket is not
        # a failure unless the pinned evidence actually cuts its departures.
        view=TrafficCostView(c,matcher.bulk(session.run,cancel))
        def pocket(a):
            o=make_overlay(network,(),target,(view,),extra=(a,))
            seen=o.directed_reach({('root',o.node(a))},'car',view,open_index=open_index,limit=256,cancel=cancel)
            if seen is None:return set()
            boundary={b for k,v in seen for b in (o.turns(v) if k=='ride' else o.car_out(v) if k=='root' else ()) if not isfinite(o.arc_cost(b,view))}
            goals={o.node(b) for b in target.parking_cuts} if target else set()
            if not boundary or any(k=='stop' and v in goals for k,v in seen):return set()
            return {a.edge}|{c.arc_edge[o.arc(v)[0]] for k,v in seen if k=='ride'}
        dead=pocket(root)
        if state!='blocked' and not dead:continue
        wide=max(near_radius+recovery,acc or 0.) if distant else radius
        prior=previous[i] if previous else None
        candidates=sorted(network.car_index.radius(src.point,wide,cancel),key=lambda h:(h[3]>radius,snap_rank(h,prior)))
        for e,f,p,d in candidates:
            if cancel:cancel()
            if e==root.edge or e in dead or (i,c.edge_way[e],c.point(c.edge_u[e]),c.point(c.edge_v[e])) in session.tried_starts or not any(c.arc_flags[b]&GPS for b in c.arcs(e)):continue
            a=Attachment('car',e,f,p,d,0.);before=len(session.run.snapshot)
            if _start_evidence(network,a,matcher,session.run,probe)!='open':continue
            if len(session.run.snapshot)!=before:view=TrafficCostView(c,matcher.bulk(session.run,cancel))
            trapped=pocket(a)
            if trapped:dead.update(trapped);continue
            uncertain=d>radius
            out[i]=replace(src,roots=(a,),free_radius=max(src.free_radius,wide if uncertain else radius),recovered=True,
                           position_assumption_uncertain=src.position_assumption_uncertain or uncertain)
            if active():record('traffic_start_recovered',slot=i,edge=e,meters=d,wide=uncertain)
            changed.append(i);break
    return tuple(out),tuple(changed)
