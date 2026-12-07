"""Shared lazy lower/nominal/upper witness scheduler for Car and Taxi."""
from contextlib import contextmanager
from dataclasses import dataclass,field,replace
from math import inf,isfinite
from time import monotonic
from .matching import Matcher,TrafficCostView,raster_candidate
from ..overpass import FetchDeferred
from ..solver import solve,continuous_relaxation
from ..csr_graph import FWD,GPS,ROADS,STOP
from ..snapping import Attachment,snap_rank
from ..tile_grid import distance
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
    fetch_seconds:float=0.
    eval_seconds:float=0.
    _eval_started:float|None=None
    _eval_fetch_start:float=0.

    def fetch_remaining(self,time_budget=15.):return time_budget-self.fetch_seconds

    def fetch(self,client,kind,key,*,time_budget=15.,cache_only=False):
        remaining=self.fetch_remaining(time_budget)
        if remaining<=0:raise FetchDeferred('time_limit')
        start=monotonic()
        try:return client.fetch(self.run,kind,key,timeout=min(8.,remaining),cache_only=cache_only)
        finally:self.fetch_seconds+=max(0.,monotonic()-start)

    def elapsed(self):
        current=0. if self._eval_started is None else max(0.,monotonic()-self._eval_started-(self.fetch_seconds-self._eval_fetch_start))
        return self.eval_seconds+current

    @contextmanager
    def evaluation(self):
        self._eval_started=monotonic();self._eval_fetch_start=self.fetch_seconds
        try:yield
        finally:
            self.eval_seconds=self.elapsed();self._eval_started=None

    def remaining(self,time_budget=15.):return time_budget-self.elapsed()

    def check(self,cancel=None,time_budget=15.):
        if cancel:cancel()
        if self.remaining(time_budget)<=0:raise TrafficTimeLimit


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

def revalidate_witness(network,sources,target,flags,traffic,session,client,snapshot,cancel=None):
    """Retain a feasible estimate only when all used/required stop costs agree."""
    if traffic is None or traffic.nominal is None or not snapshot<=session.run.snapshot.keys():return None
    matcher=Matcher.shared(network,client);added=session.run.snapshot.keys()-snapshot
    observations=dict(traffic.observations);used=set();raster_added=any(k[0]=='raster' for k in added)
    for flag,src,route in zip(flags,sources,traffic.nominal.routes):
        if flag:used.update(route_evidence(network,target,src,route))
    # No graph-generation reuse here. Only rematch arcs affected by new tiles.
    for a in used:
        if cancel:cancel()
        if a not in observations or any(k in added for k in (('vector',k) for k in matcher.tiles(a))) or raster_added:
            observations[a]=matcher.observe(a,session.run)
    view=TrafficCostView(network.car,observations,'nominal')
    for flag,src,route,prior in zip(flags,sources,traffic.nominal.routes,traffic.nominal_views):
        if flag and any(prior.costs[a]!=view.costs[a] or prior.pieces.get(a)!=view.pieces.get(a) for a in route_evidence(network,target,src,route)):return None
    views=tuple(view if flag else None for flag in flags)
    return replace(traffic,lower=None,upper=None,observations=observations,nominal_views=views,
                   incomplete=not view.complete(used),reason='time_limit',requests=session.run.requests)


@traced('traffic_eval',lambda r:dict(lower=r.lower.seconds if r.lower else None,nominal=r.nominal.seconds if r.nominal else None,upper=r.upper.seconds if r.upper else None,observed_arcs=len(r.observations),reason=r.reason,incomplete=r.incomplete,requests=r.requests))
def evaluate(network,sources,target,flags,client,*,static,tolerance=10.,cache_only=False,cancel=None,max_requests=20,time_budget=15.,session=None,coverage=None,on_validated=None):
    session=session or TrafficSession(client.begin())
    with session.evaluation():
        return _evaluate(network,sources,target,flags,client,static,tolerance,cache_only,cancel,max_requests,time_budget,session,coverage,on_validated)


def _evaluate(network,sources,target,flags,client,static,tolerance,cache_only,cancel,max_requests,time_budget,session,coverage,on_validated):
    if len(flags)!=len(sources):raise ValueError('traffic/source dimension')
    run=session.run
    timed_out=False
    def check():session.check(cancel,time_budget)
    # Arc IDs are generation-local. Rematch the pinned tile payloads after
    # an OSM expansion; never carry old arc observations onto a new CSR.
    matcher=Matcher.shared(network,client);observations={};reason='optimality_unproven';lower=nominal=upper=None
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
        if not arcs:return
        before={a:observations.get(a) for a in arcs} if active() else None
        for a in arcs:
            if cancel:cancel()
            observations[a]=matcher.observe(a,run)
        if before is not None:observation_delta(before)
    def observation_delta(before):
        changed=[a for a,o in before.items() if o!=observations[a]]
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
        if v.faster or v.kind=='upper' and (zero_stop(static) or any(f and r.arcs and not network.car.arc_flags[r.arcs[-1]]&STOP for f,r in zip(flags,static.routes))):return False
        if (strict_fixed or v.kind!='upper') and not finite_domain(v):return False
        return all(v.costs[a]==network.car.arc_base_time[a] and
                   all(rate==v.costs[a] for _,_,rate in v.pieces.get(a,())) for a in static_arcs)
    # A new refresh pins fresh tile payloads. Reuse an exact solve only
    # after rematching its entire previously observed arc set.
    memo_key=(tuple(sources),target,tuple(flags),static,tolerance,matcher.strategy,matcher.zoom)
    previous=getattr(network,'_traffic_solve_memo',None)
    if previous is not None:
        key=previous[0]
        if key[1:3]!=memo_key[1:3] or key[-2:]!=memo_key[-2:] or len(key[0])!=len(sources) or any(a.mode!=b.mode or distance(a.point,b.point)>100. for a,b in zip(key[0],sources)):previous=None
    memo=previous[1] if previous is not None and previous[0]==memo_key else None
    last_nominal=getattr(network,'_traffic_nominal_witness',None)
    witnesses={}
    def route(costs,**kwargs):
        # A previous exact optimum survives a finite monotone cost
        # increase outside its own route, provided the split and stopping
        # domains are unchanged. Strict parking is a separate objective.
        role=next((v.kind for v in costs if v is not None),None)
        prior=witnesses.get(role)
        if prior and role=='nominal' and not kwargs.get('parking_reference'):
            old,result,old_limit=prior
            if result is not None and result.group_lower is None and result.seconds<=kwargs.get('max_seconds',inf)+1e-8 and same_costs(old,costs):return result
        if not strict_fixed and not kwargs.get('parking_reference') and prior:
            old,result,old_limit=prior
            if result is None and kwargs.get('max_seconds',inf)<=old_limit and same_costs(old,costs):return None
            if result is not None and (result.group_lower is None or role=='nominal' and kwargs.get('group_tolerance',0.)>0. and result.seconds-result.group_lower<=kwargs['group_tolerance']+1e-8):
                valid=True
                for a,b,r in zip(old,costs,result.routes):
                    if a is None:continue
                    changed={k for k in a.states.keys()|b.states.keys()
                             if a.costs[k]!=b.costs[k] or a.pieces.get(k)!=b.pieces.get(k)}
                    if changed.intersection(r.arcs) or any(not isfinite(b.costs[k]) or b.costs[k]<a.costs[k] or a.pieces.get(k)!=b.pieces.get(k) for k in changed):
                        valid=False;break
                if valid and result.seconds<=kwargs.get('max_seconds',inf)+1e-8:return result
        # A legal nominal route is mandatory; only additional proof work
        # may be interrupted by the refresh budget.
        if role=='nominal' and active():record('nominal_resolve_reason',reason='cost_or_domain_changed' if prior else 'initial_nominal',strict_fixed=strict_fixed)
        callback=cancel if role=='nominal' else check
        if callback:callback()
        result=solve(network,sources,target,cost_views=costs,cancel=callback,coverage=coverage,**kwargs)
        witnesses[role]=(costs,result,kwargs.get('max_seconds',inf))
        return result
    saved=None
    def checkpoint(nom,nv):
        nonlocal saved
        if nom is None:return
        if saved is not None and saved[0] is nom and saved[1]==len(run.snapshot):return
        saved=(nom,len(run.snapshot))
        network._traffic_nominal_witness=(memo_key,nom)
        incomplete=any(f and not v.complete(evidence(src,r)) for f,src,v,r in zip(flags,sources,nv,nom.routes))
        if on_validated:on_validated(TrafficResult(nom,None,None,dict(observations),nv,incomplete,'time_limit',run.requests))
        if active():record('validated_traffic_route',seconds=nom.seconds,requests=run.requests,incomplete=incomplete)
    pending_fetch={}
    def can_fetch():
        return not cache_only and (not session.failure or session.failure=='request_budget' and strategy in ('hybrid','raster_first')) and run.requests<max_requests and session.fetch_remaining(time_budget)>0
    def solve_views(*,allow_fetch=True):
        nonlocal memo,timed_out,pending_fetch
        pending_fetch={}
        if memo is not None and memo[0]==observations and not (arcs_of(memo[1][1])-observations.keys()):
            record('traffic_solve_cache_hit');checkpoint(memo[1][1],memo[1][3]);return memo[1]
        prior_nv=None;nom=None
        while True:
            lv,nv,uv=views('lower'),views('nominal'),views('upper')
            # When costs only increase, a static lower remains valid. Strict
            # Car parking selection additionally requires an unchanged domain.
            monotone=static.group_lower is None and all(v is None or not v.faster for v in lv)
            if strict_fixed:
                monotone=monotone and all(v is None or finite_domain(v) for v in nv)
            lo=static if static.group_lower is None and static_usable(lv) else None
            same=same_costs(lv,nv)
            if prior_nv is None or not same_costs(prior_nv,nv) or nom is not None and nom.group_lower is not None and same and not monotone:
                nom=lo if lo is not None and same else static if static_usable(nv) else route(nv,group_tolerance=0. if same and not monotone else tolerance)
            if lo is None and nom is not None and nom.group_lower is None and same:lo=nom
            unseen=arcs_of(nom)-observations.keys()
            if not unseen:break
            # Match every used or required stop arc before accepting a witness.
            prior_nv=nv;observe(unseen)
        checkpoint(nom,nv)
        if allow_fetch and can_fetch():
            pending_fetch=needs(lo or static)
            for k,value in needs(nom).items():pending_fetch[k]=max(pending_fetch.get(k,0.),value)
            if pending_fetch:return lo,nom,None,nv
        up=None
        try:
            if lo is None and not monotone:lo=route(lv)
            if allow_fetch and can_fetch() and lo is not None:
                pending_fetch=needs(lo)
                if pending_fetch:return lo,nom,None,nv
            if strict_fixed:
                # Never move a strict-car park point merely because traffic is
                # unknown in the pessimistic view. Verify that same destination.
                reference=tuple(replace(p,nodes=(n,)) if p is not None else None for p,n in zip(nom.parkings,nom.parked_nodes)) if nom else None
                verified=reference and verified_route(network,nom,nv,uv) and all(not f or s.mode!='car' or r.arcs for f,s,r in zip(flags,sources,nom.routes))
                up=replace(nom,parkings=reference,forward=()) if verified else route(uv,parking_reference=reference) if reference else None
            else:
                # A fully verified nominal optimum is also an upper optimum if
                # every used arc has identical pessimistic cost.
                verified=verified_route(network,nom,nv,uv) and not zero_stop(nom)
                if verified:up=nom
                elif lo is not None and same_costs(lv,uv) and not zero_stop(lo):up=lo
                elif same_costs(nv,uv) and not zero_stop(nom):up=nom
                elif static_usable(uv):up=static
                elif target is None:
                    # A verified route beyond nominal optimum + tolerance cannot
                    # close the gap: the optimistic optimum is <= nominal.
                    # Search only that feasible horizon; absence is not a
                    # certificate of global unreachability.
                    up=route(uv,max_seconds=nom.seconds+tolerance,group_tolerance=tolerance) if nom is not None else None
                else:up=route(uv,group_tolerance=tolerance)
            # A proof-only route is an optimistic traffic witness (and may
            # request evidence), but must never become nominal or upper.
            if lo is None and monotone and up is not None and up.seconds<=static.seconds+tolerance+1e-8 and (not strict_fixed or nom.parked_nodes==static.parked_nodes and nom.parkings==static.parkings):
                floor=continuous_relaxation(network,sources,target,static,cancel=check,coverage=coverage)
                if floor is not None and up.seconds-floor.seconds<=tolerance+1e-8:
                    memo=(dict(observations),(floor,nom,up,nv));return memo[1]
            if lo is None:
                lo=route(lv)
            lo=continuous_relaxation(network,sources,target,lo,cost_views=lv,cancel=check,coverage=coverage)
            memo=(dict(observations),(lo,nom,up,nv));return memo[1]
        except TrafficTimeLimit:
            timed_out=True;return None,nom,up,nv
    def needs(result):
        weights={}
        if result:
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
        changed=set();raster=False;failure=None
        for kind,k in sorted(needed,key=lambda k:(k[1] not in session.preferred,-needed[k],k))[:min(12,max_requests-run.requests)]:
            if cancel:cancel()
            try:
                session.attempted.add((kind,k))
                session.fetch(client,kind,k,time_budget=time_budget,cache_only=cache_only)
                if run.get(kind,k) is None:raise FetchDeferred('no_tile_progress')
                if kind=='raster':raster=True
                else:changed.add(k)
            except FetchDeferred as exc:
                session.failure=str(exc)
                if session.failure=='request_budget':session.exhausted.add(kind)
                failure=session.failure;break
        if changed or raster:
            before=dict(observations) if active() else None
            for a in observations:
                if cancel:cancel()
                if raster or changed&matcher.tiles(a):observations[a]=matcher.observe(a,run)
            if before is not None:observation_delta(before)
        return failure
    # Acquire the first relevant batch before expensive nominal/proof solves.
    warm_failure=None
    if not session.prefetched and not cache_only and run.requests<max_requests and session.fetch_remaining(time_budget)>0:
        session.prefetched=True
        warm=needs(static)
        previous_nominal=memo[1][1] if memo is not None else last_nominal[1] if last_nominal is not None and last_nominal[0]==memo_key else None
        if previous_nominal is not None:
            for k,value in needs(previous_nominal).items():warm[k]=max(warm.get(k,0.),value)
        if warm:warm_failure=acquire(warm)
    # Rematch previous observations against this run's pinned snapshot;
    # expired/missing/new evidence changes the memo key by value.
    if previous is not None:observe(previous[1][0])
    # Evaluate observations lazily only for actual lower/nominal witnesses.
    while True:
        if cancel:cancel()
        observe(arcs_of(lower or static)-observations.keys())
        lower,nominal,upper,nominal_views=solve_views()
        if active():record('traffic_iteration',observed_arcs=len(observations),lower=lower.seconds if lower else None,nominal=nominal.seconds if nominal else None,upper=upper.seconds if upper else None,requests=run.requests)
        if pending_fetch:
            reason=acquire(pending_fetch)
            if not reason:continue
            if reason=='request_budget' and strategy in ('hybrid','raster_first'):continue
            break
        if timed_out:break
        if lower is None:reason=session.failure or ('traffic_no_route' if nominal is None else 'optimality_unproven');break
        new_arcs=arcs_of(lower,nominal)-observations.keys()
        if new_arcs:observe(new_arcs);continue
        if upper is not None and upper.seconds-lower.seconds<=tolerance+1e-8:reason='local_within_tolerance';break
        needed=needs(lower)
        for witness in (nominal,) if upper is nominal else (nominal,upper):
            if witness is not lower and witness is not None:
                for k,v in needs(witness).items():needed[k]=max(needed.get(k,0.),v)
        if not needed:reason=session.failure or 'unobserved_or_ambiguous_path';break
        if warm_failure and (warm_failure!='request_budget' or strategy not in ('hybrid','raster_first')):reason=warm_failure;break
        if session.fetch_remaining(time_budget)<=0:reason='time_limit';break
        if run.requests>=max_requests:reason='refresh_limit';break
        reason=acquire(needed)
        if reason and (reason!='request_budget' or strategy not in ('hybrid','raster_first')):break
    # acquire() already rematched every affected observation, even if a
    # later fetch hit quota. Reuse an unchanged solve.
    if not timed_out:lower,nominal,upper,nominal_views=solve_views(allow_fetch=False)
    # Even at the fetch deadline, a returned route must have been checked
    # against all pinned evidence. Unknown tiles remain free-flow estimates;
    # do not accidentally ignore a pinned closure on a newly chosen arc.
    # Each iteration observes at least one new arc of the finite graph.
    # Do not impose an optional work cap on mandatory route validation.
    # solve_views validates every nominal witness before optional proof work.
    if cancel:cancel()
    if timed_out:reason='time_limit'
    incomplete=bool(nominal and any(f and not view.complete(evidence(src,r)) for f,src,view,r in zip(flags,sources,nominal_views,nominal.routes)))
    # A verified alternative within the requested gap is preferable to a
    # slightly shorter nominal route whose traffic is still unknown.
    # Require identical nominal/upper costs on its entire real witness.
    alternative_gap=0.
    if incomplete and target is not None and upper is not None and lower is not None and upper.seconds-lower.seconds<=tolerance+1e-8:
        uv=views('upper')
        if verified_route(network,upper,nominal_views,uv):
            alternative_gap=max(0.,upper.seconds-lower.seconds)
            nominal=upper;incomplete=False;reason='local_within_tolerance'
    if reason=='time_limit' and nominal and lower and upper and not incomplete and lower.seconds-1e-8<=nominal.seconds<=upper.seconds+1e-8 and upper.seconds-lower.seconds<=tolerance+1e-8:
        reason='local_within_tolerance'
    if reason=='local_within_tolerance' and (not nominal or not upper or not lower or incomplete or upper.seconds-lower.seconds>tolerance+1e-8):
        reason='unobserved_or_ambiguous_path'
    if memo is not None and len(memo[0])<=20000:
        network._traffic_solve_memo=(memo_key,memo)
    if active():
        from collections import Counter
        used=arcs_of(nominal);states=Counter(observations[a].state if a in observations else 'unknown' for a in used)
        unresolved=[a for a in sorted(used) if a not in observations or not observations[a].known]
        record('traffic_route_matching',states=dict(states),unresolved=len(unresolved),arcs=[dict(arc=a,way=network.car.edge_way[network.car.arc_edge[a]],state=observations[a].state if a in observations else 'unknown',ambiguous_closure=observations[a].ambiguous_closure if a in observations else False) for a in unresolved[:64]])
        required={k for a in used for k in matcher.tiles(a)}
        missing=sum(run.get('vector',k) is None and run.get('raster',k) is None for k in required)
        now=monotonic();expired=sum(getattr(t,'expires',inf)<=now for t in run.snapshot.values())
        record('traffic_cache_end',pinned=len(run.snapshot),expired_but_pinned=expired,required=len(required),missing=missing,fetch_seconds=session.fetch_seconds,eval_seconds=session.elapsed(),requests=run.requests)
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
        if o.state not in ('vector','vector_fallback','unmonitored','closed') or rate is None:states.append('unknown')
        else:states.append('blocked' if rate==inf else 'open')
    return 'open' if 'open' in states else 'blocked' if states and all(x=='blocked' for x in states) else 'unknown'


def recover_blocked(network,sources,target,flags,accuracy,recovery,traffic,session,client,previous=(),cancel=None,*,cache_only=False,max_requests=20,time_budget=15.,near_radius=100.):
    """A single conditional public-road GPS correction; never charge a walk."""
    matcher=Matcher.shared(network,client);out=list(sources);changed=[]
    c=network.car
    if getattr(client,'strategy','vector')=='raster':return tuple(out),()
    def probe(keys):
        for k in sorted(keys):
            if cancel:cancel()
            if session.run.get('vector',k) is not None or ('vector',k) in session.attempted:continue
            remaining=session.fetch_remaining(time_budget)
            if session.run.requests>=max_requests or remaining<=0 or 'vector' in session.exhausted or session.failure and session.failure!='request_budget':return
            session.attempted.add(('vector',k))
            try:session.fetch(client,'vector',k,time_budget=time_budget,cache_only=cache_only)
            except FetchDeferred as exc:session.failure=str(exc);return
    for i,(src,flag,acc) in enumerate(zip(sources,flags,accuracy)):
        if cancel:cancel()
        if not flag or src.mode!='car' or not acc or acc<=0 or recovery<=0:continue
        # Keep a genuine local zero-drive egress; a distant all-walk
        # result is a fallback, not evidence that recovery is unnecessary.
        if traffic.nominal is not None:
            route=traffic.nominal.routes[i]
            if route.arcs or target is not None and route.seconds*src.walking_mps<=near_radius:continue
        root=src.roots[0]
        state=_start_evidence(network,root,matcher,session.run,probe)
        if active():record('traffic_start_recovery',slot=i,state=state,root_edge=root.edge,root_meters=root.meters,radius=min(acc,recovery))
        stranded=traffic.nominal is None and any(o.state=='closed' or any(n==inf for _,_,_,n,_ in o.pieces) for o in traffic.observations.values())
        if state!='blocked' and not (state=='open' and stranded):continue
        component=c.gps_components[c.edge_u[root.edge]]
        prior=previous[i] if previous else None
        candidates=sorted(network.car_index.radius(src.point,min(acc,recovery),cancel),key=lambda h:snap_rank(h,prior))
        for e,f,p,d in candidates:
            if cancel:cancel()
            if (state=='open' and e==root.edge) or c.gps_components[c.edge_u[e]]!=component or not any(c.arc_flags[a]&GPS for a in c.arcs(e)):continue
            a=Attachment('car',e,f,p,d,0.)
            if _start_evidence(network,a,matcher,session.run,probe)!='open':continue
            out[i]=replace(src,roots=(a,),free_radius=max(src.free_radius,min(acc,recovery)),recovered=True)
            if active():record('traffic_start_recovered',slot=i,edge=e,meters=d)
            changed.append(i);break
    return tuple(out),tuple(changed)
