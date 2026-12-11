"""Shared lazy lower/nominal/upper witness scheduler for Car and Taxi."""
from dataclasses import dataclass,field,replace
from math import inf,isfinite
from time import monotonic
from .matching import Evidence,Matcher,TrafficCostView,raster_candidate
from ..overpass import FetchDeferred
from ..solver import solve,continuous_relaxation,make_overlay,route_evidence,reprice_witness,moved_witness,_boarding_exceptions
from ..csr_graph import ROADS,STOP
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
    island:tuple|None=None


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
    on_evidence:object=None
    tile_failures:set=field(default_factory=set)

    def fetch(self,client,kind,key,*,cache_only=False,remaining=None):
        left=min(self.remaining() if self.remaining else inf,remaining() if remaining else inf)
        if left<=0:raise FetchDeferred('time_limit')
        return client.fetch(self.run,kind,key,timeout=min(8.,left),cache_only=cache_only)

    def acquire(self,client,keys,*,cache_only=False,max_requests=20,cancel=None,remaining=None):
        changed=False;seconds=0.
        for kind,k in keys:
            if cancel:cancel()
            if self.run.get(kind,k) is not None or (kind,k) in self.attempted:continue
            if self.run.requests>=max_requests:break
            if kind in self.exhausted:continue
            self.attempted.add((kind,k));start=monotonic()
            try:
                self.fetch(client,kind,k,cache_only=cache_only,remaining=remaining)
                if self.run.get(kind,k) is None:raise FetchDeferred('no_tile_progress')
                changed=True
            except FetchDeferred as exc:
                if str(exc)=='no_tile_progress':self.tile_failures.add((kind,k));continue
                self.failure=str(exc)
                if self.failure=='request_budget':self.exhausted.add(kind)
                break
            finally:seconds+=max(0.,monotonic()-start)
        if changed and self.on_evidence:self.on_evidence()
        return changed,seconds


def verified_route(network,result,nominal,pessimistic):
    # A non-stoppable arrival may rely on a finite legal outgoing
    # arc that is not part of the driven witness. Re-solve that case.
    return result is not None and result.group_lower is None and all(
        v is None or (not r.arcs or network.car.arc_flags[r.arcs[-1]]&STOP) and u.complete(r.arcs)
        and all(v.cost(a)==u.cost(a) and v.pieces.get(a)==u.pieces.get(a) for a in r.arcs)
        for v,u,r in zip(nominal,pessimistic,result.routes))


def revalidate_witness(network,sources,target,flags,traffic,session,client,snapshot,cancel=None):
    """Reprice a feasible witness on the current graph and pinned evidence."""
    if traffic is None or traffic.nominal is None or not snapshot<=session.run.snapshot.keys():return None
    matcher=Matcher.shared(network,client);observations=Evidence()
    used=set().union(*(route_evidence(network,target,s,r) for f,s,r in zip(flags,sources,traffic.nominal.routes) if f))
    for a in used:
        if cancel:cancel()
        observations[a]=matcher.observe(a,session.run)
    checked=any(v is not None and v.kind=='checked' for v in traffic.nominal_views)
    view=TrafficCostView(network.car,observations,'checked' if checked else 'nominal');views=tuple(view if f else None for f in flags)
    overlay=make_overlay(network,sources,target,views,cancel=cancel) if checked and any(s.mode=='taxi' for s in sources) else None
    nominal=reprice_witness(network,sources,target,traffic.nominal,views,overlay)
    if nominal is None:return None
    return replace(traffic,nominal=nominal,lower=None,upper=None,observations=observations,nominal_views=views,
                   incomplete=not checked and not view.complete(used),requests=session.run.requests,alternative_gap=0.,island=None)


@traced('traffic_eval',lambda r:dict(lower=r.lower.seconds if r.lower else None,nominal=r.nominal.seconds if r.nominal else None,upper=r.upper.seconds if r.upper else None,observed_arcs=len(r.observations),reason=r.reason,incomplete=r.incomplete,requests=r.requests))
def evaluate(network,sources,target,flags,client,*,static=None,tolerance=10.,cache_only=False,cancel=None,max_requests=20,session=None,coverage=None,on_validated=None,optimization_remaining=None,open_index=None,incumbents=(),prove=True):
    if len(flags)!=len(sources):raise ValueError('traffic/source dimension')
    session=session or TrafficSession(client.begin());run=session.run
    fetch_seconds=0.
    optional_remaining=optimization_remaining or (lambda:inf)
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
    static_arcs={a for f,r in zip(flags,static.routes if static is not None else ()) if f for a in r.arcs}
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
    def static_usable(vs):
        if static is None:return False
        v=next((v for v in vs if v is not None),None)
        if v is None:return True
        if v.kind=='upper' and (zero_stop(static) or any(f and r.arcs and not network.car.arc_flags[r.arcs[-1]]&STOP for f,r in zip(flags,static.routes))):return False
        if (strict_fixed or v.kind!='upper') and v.has_closures:return False
        return all(v.costs[a]==network.car.arc_base_time[a] and
                   all(rate==v.costs[a] for _,_,rate in v.pieces.get(a,())) for a in static_arcs)
    def priced_upper(nom,lo,uv):
        # A known route to the same legal stop is a pessimistic witness.
        # Do not replace an exact upper solve if the price may prevent a certificate.
        if nom.group_lower is not None or any(f and (not r.arcs or not network.car.arc_flags[r.arcs[-1]]&STOP or not v.complete(r.arcs)) for f,v,r in zip(flags,uv,nom.routes)):return None
        limit=nom.seconds+(0. if prove else tolerance)
        if lo is not None and not any(s.mode=='taxi' for s in sources):
            limit=max(limit,(lo.group_lower if lo.group_lower is not None else lo.seconds)+tolerance)
        priced=reprice_witness(network,sources,target,nom,uv)
        return priced if priced is not None and priced.seconds<=limit+1e-8 else None
    # A new refresh pins fresh tile payloads. Reuse an exact solve only
    # after rematching its entire previously observed arc set.
    memo_key=(tuple(sources),target,tuple(flags),tolerance,matcher.strategy,matcher.zoom)
    key,witnesses=getattr(network,'_traffic_memo',(None,{}))
    old_memo=witnesses.get('complete')
    previous=old_memo[0] if strategy!='vector' and old_memo is not None and key[-2:]==memo_key[-2:] else ()
    warm=moved_witness(network,(key[0],witnesses['nominal'][1]),sources) if key and key!=memo_key and target is None and key[1] is None and key[2]==tuple(flags) and 'nominal' in witnesses else None
    if key!=memo_key:
        witnesses={};network._traffic_memo=(memo_key,witnesses)
    uv=None;island=None
    def route(costs,role=None,**kwargs):
        nonlocal island
        # Monotone costs preserve failure, or an exact optimum whose witness
        # and stopping domain are unchanged. Strict parking is a separate objective.
        role=role or next((v.kind for v in costs if v is not None),None)
        if role=='nominal':island=None
        reference=kwargs.get('parking_reference')
        prior=witnesses.get(role)
        if prior and prior[3]==reference:
            old,result,old_limit,_=prior;limit=kwargs.get('max_seconds',inf)
            same=same_costs(old,costs)
            valid=limit<=old_limit if result is None else result.seconds<=limit+1e-8 and (result.group_lower is None or
                    role=='nominal' and result.seconds-result.group_lower<=kwargs.get('group_tolerance',0.)+1e-8)
            if valid:
                if same:return result
                if reference is None and not strict_fixed and (role!='upper' or all(a is None or a.covered==b.covered for a,b in zip(old,costs))):
                    for a,b,r in zip(old,costs,result.routes if result else (None,)*len(costs)):
                        if a is None:continue
                        changed={k for k in a.states.keys()|b.states.keys() if a.costs[k]!=b.costs[k] or a.pieces.get(k)!=b.pieces.get(k)}
                        # New cuts cannot improve an exact continuous optimum
                        # when every pointwise rate increases and no legal stop is lost.
                        continuous=role=='nominal' and result is not None and result.group_lower is None and (not any(s.mode=='taxi' for s in sources) or not _boarding_exceptions(network))
                        for k in changed:
                            pieces=b.pieces.get(k,())
                            if b.costs[k]<a.costs[k] or r is not None and not isfinite(b.costs[k]):break
                            if a.pieces.get(k)!=b.pieces.get(k) and not (continuous and k not in a.pieces and all(isfinite(t) and t>=a.costs[k] for _,_,t in pieces)):break
                            if r is not None and k in r.arcs and (b.costs[k]!=a.costs[k] or any(t!=a.costs[k] for _,_,t in pieces)):break
                        else:continue
                        break
                    else:
                        witnesses[role]=(costs,result,limit,reference);return result
        # A legal nominal route is mandatory; only additional proof work
        # may be interrupted by the refresh budget.
        if role=='nominal' and active():record('nominal_resolve_reason',reason='cost_or_domain_changed' if prior else 'initial_nominal',strict_fixed=strict_fixed)
        callback=cancel if role=='nominal' else check
        if callback:callback()
        overlay=None
        if role=='nominal' and target is None and open_index is not None and any(v is not None and v.has_closures for v in costs):
            overlay=make_overlay(network,sources,target,costs,cancel=callback)
            island=overlay.isolated(sources,costs,open_index,cancel=callback)
            if island is not None:
                if active():record('isolated_component',slot=island[0],size=len(island[1]),sealed=True)
                witnesses[role]=(costs,None,kwargs.get('max_seconds',inf),reference);return None
        result=solve(network,sources,target,cost_views=costs,cancel=callback,coverage=coverage,_overlay=overlay,
                     incumbents=(static,*incumbents,prior[1] if prior else None,saved[0] if saved else None,warm),**kwargs)
        witnesses[role]=(costs,result,kwargs.get('max_seconds',inf),reference)
        return result
    saved=None
    def checkpoint(nom,nv):
        nonlocal saved
        if nom is None:return
        if saved is not None and saved[0] is nom and saved[1]==len(run.snapshot):return
        incomplete=any(f and not v.complete(evidence(src,r)) for f,src,v,r in zip(flags,sources,nv,nom.routes))
        saved=(nom,len(run.snapshot),incomplete)
        matcher.record_history(arcs_of(nom,static),observations,run)
        if on_validated:on_validated(TrafficResult(nom,None,None,observations.copy(),nv,incomplete,'time_limit',run.requests))
        if active():record('validated_traffic_route',seconds=nom.seconds,requests=run.requests,incomplete=incomplete)
    pending_fetch={}
    def can_fetch():
        return not cache_only and (not session.failure or session.failure=='request_budget' and strategy in ('hybrid','raster_first')) and run.requests<max_requests and (saved is None or saved[2] or optional_remaining()>0)
    def evidence_key():
        return (tuple(sorted(run.snapshot.items())),dict(getattr(run,'history',{}))) if strategy=='vector' else observations
    def solve_views():
        nonlocal reason,pending_fetch,uv,island
        island=None;pending_fetch={};memo=witnesses.get('complete')
        if memo is not None and memo[0]==evidence_key() and (strategy=='vector' or all(observations.get(a) is not None for a in arcs_of(memo[1][1]))):
            uv=memo[2];record('traffic_solve_cache_hit');checkpoint(memo[1][1],memo[1][3]);return memo[1]
        witnesses.pop('complete',None)
        while True:
            nv=views('nominal')
            lv=nv if all(o.lo==o.nominal and all(l==n for _,_,l,n,_ in o.pieces) for o in observations.values()) else views('lower')
            same=lv is nv
            # When costs only increase, a static lower remains valid. Strict
            # Car parking selection additionally requires an unchanged domain.
            static_exact=static is not None and static.group_lower is None
            monotone=static_exact and (not strict_fixed or all(v is None or not v.has_closures for v in nv))
            nom=static if static_usable(nv) else route(nv,group_tolerance=0. if prove and same and not monotone else tolerance)
            lo=nom if same and nom is not None and nom.group_lower is None else static if not same and static_exact and static_usable(lv) else None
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
            if lo is None and not monotone and (prove or not same and can_fetch()):lo=route(lv,role='lower')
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
                if verified:up=replace(nom,parkings=reference,forward=())
                elif reference and (priced:=priced_upper(nom,lo,uv)) is not None:up=replace(priced,parkings=reference)
                elif reference and prove:up=route(uv,parking_reference=reference)
            else:
                # A fully verified nominal optimum is also an upper optimum if
                # every used arc has identical pessimistic cost.
                if not zero_stop(nom) and (verified_route(network,nom,nv,uv) or same_costs(nv,uv)):up=nom
                elif lo is not None and same_costs(lv,uv) and not zero_stop(lo):up=lo
                elif static_usable(uv):up=static
                elif (priced:=priced_upper(nom,lo,uv)) is not None:up=priced
                elif not prove:up=None
                elif target is None:
                    # A verified route beyond nominal optimum + tolerance cannot
                    # close the gap: the optimistic optimum is <= nominal.
                    # Search only that feasible horizon; absence is not a
                    # certificate of global unreachability.
                    up=route(uv,max_seconds=nom.seconds+tolerance,group_tolerance=tolerance)
                else:up=route(uv,group_tolerance=tolerance)
            if not prove:
                return lo if not any(s.mode=='taxi' for s in sources) or not _boarding_exceptions(network) else None,nom,up,nv
            if up is None and not can_fetch() and any(s.mode=='taxi' for s in sources) and _boarding_exceptions(network):return None,nom,None,nv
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
    def needs(*results,failed=False):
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
                        if run.get(kind,key) is None and ((kind,key) not in session.attempted or failed and (kind,key) in session.tile_failures):weights[kind,key]=max(weights.get((kind,key),0.),route.seconds)
        return weights
    def acquire(needed):
        nonlocal fetch_seconds
        keys=sorted(needed,key=lambda k:(needed[k]<=0.,k[1] not in session.preferred,-needed[k],k))
        changed,seconds=session.acquire(client,keys,cache_only=cache_only,max_requests=max_requests,cancel=cancel,
                                        remaining=optional_remaining if saved and not saved[2] else None)
        fetch_seconds+=seconds;return changed
    # Acquire the first relevant batch before expensive nominal/proof solves.
    if not session.prefetched and not cache_only and run.requests<max_requests:
        session.prefetched=True
        needed=needs(static,min(incumbents,key=lambda r:r.seconds,default=None),witnesses.get('nominal',(None,None))[1])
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
            if lower is None and not needs(nominal,upper):reason=session.failure or ('traffic_no_route' if nominal is None else 'optimality_unproven');break
            new_arcs={a for a in arcs_of(lower,nominal) if observations.get(a) is None} if strategy!='vector' else ()
            if new_arcs:observe(new_arcs);continue
            if lower is not None and upper is not None and upper.seconds-lower.seconds<=tolerance+1e-8:reason='local_within_tolerance';break
        needed=pending_fetch or needs(lower,nominal,upper)
        if not needed:reason=session.failure or 'unobserved_or_ambiguous_path';break
        if run.requests>=max_requests:reason='refresh_limit';break
        if optional_remaining()<=0 and saved is not None and not saved[2]:reason='time_limit';break
        if not can_fetch():reason=session.failure or 'cache_only';break
        if acquire(needed):refresh()
        elif session.failure and not can_fetch():reason=session.failure;break
    if reason in ('optimality_unproven','unobserved_or_ambiguous_path','traffic_no_route') and session.tile_failures.intersection(needs(lower,nominal or static,upper,failed=True)):
        reason='no_tile_progress'
    # A finite Taxi lower is not a continuous proof if acquisition stopped early.
    if not prove and any(s.mode=='taxi' for s in sources) and _boarding_exceptions(network) and 'complete' not in witnesses:lower=None
    # Mandatory nominal validation always uses the current pinned evidence.
    if cancel:cancel()
    incomplete=bool(nominal and any(f and not view.complete(evidence(src,r)) for f,src,view,r in zip(flags,sources,nominal_views,nominal.routes)))
    # A verified alternative within the requested gap is preferable to a
    # slightly shorter nominal route whose traffic is still unknown.
    # Require identical nominal/upper costs on its entire real witness.
    alternative_gap=0.
    if prove and incomplete and target is not None and upper is not None and lower is not None and upper.seconds<=nominal.seconds+1e-8 and upper.seconds-lower.seconds<=tolerance+1e-8:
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
    return TrafficResult(nominal,lower,upper,observations,nominal_views,incomplete,reason,run.requests,alternative_gap,island if nominal is None else None)
