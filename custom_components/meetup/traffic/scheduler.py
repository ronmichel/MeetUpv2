"""Shared lazy lower/nominal/upper witness scheduler for Car and Taxi."""
from dataclasses import dataclass,field,replace
from math import inf
from time import monotonic
from .matching import Evidence,Matcher,TrafficCostView,raster_candidate
from ..overpass import FetchDeferred
from ..solver import solve,continuous_relaxation,make_overlay,route_evidence,reprice_witness,_boarding_exceptions,model_memo
from ..csr_graph import ROADS
from ..zone_approach import TargetSnap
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
    optimistic_views:tuple=()
    candidate:object=None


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

    def acquire(self,client,keys,*,cache_only=False,max_requests=inf,cancel=None,remaining=None):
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


def price_observed(network,sources,target,flags,observations,witness,kind,overlay=None):
    """Price a concrete route on its exact evidence domain, without a graph solve."""
    arcs={a for f,src,r in zip(flags,sources,witness.routes) if f for a in route_evidence(network,target,src,r)}
    view=TrafficCostView(network.car,observations,kind,arcs=arcs)
    return reprice_witness(network,sources,target,witness,tuple(view if f else None for f in flags),overlay)


def revalidate_witness(network,sources,target,flags,traffic,session,client,snapshot,cancel=None):
    """Reprice a feasible witness on the current graph and pinned evidence."""
    if traffic is None or traffic.nominal is None or not snapshot<=session.run.snapshot.keys():return None
    matcher=Matcher.shared(network,client);observations=Evidence()
    used=set().union(*(route_evidence(network,target,s,r) for f,s,r in zip(flags,sources,traffic.nominal.routes) if f))
    for a in used:
        if cancel:cancel()
        observations[a]=matcher.observe(a,session.run)
    kind='checked' if any(v is not None and v.kind=='checked' for v in traffic.nominal_views) else 'nominal'
    view=TrafficCostView(network.car,observations,kind);views=tuple(view if f else None for f in flags)
    overlay=make_overlay(network,sources,target,views,cancel=cancel) if kind=='checked' and any(s.mode=='taxi' for s in sources) else None
    nominal=reprice_witness(network,sources,target,traffic.nominal,views,overlay)
    if nominal is None:return None
    return replace(traffic,nominal=nominal,lower=None,upper=None,observations=observations,nominal_views=views,
                   incomplete=kind!='checked' and not view.complete(used),requests=session.run.requests,alternative_gap=0.,island=None,optimistic_views=(),candidate=nominal)


@traced('traffic_eval',lambda r:dict(lower=r.lower.seconds if r.lower else None,nominal=r.nominal.seconds if r.nominal else None,upper=r.upper.seconds if r.upper else None,observed_arcs=len(r.observations),reason=r.reason,incomplete=r.incomplete,requests=r.requests))
def evaluate(network,sources,target,flags,client,*,static=None,tolerance=10.,cache_only=False,cancel=None,max_requests=inf,session=None,coverage=None,on_validated=None,optimization_remaining=None,open_index=None,incumbents=(),prove=True,initial_optimistic=None):
    if len(flags)!=len(sources):raise ValueError('traffic/source dimension')
    session=session or TrafficSession(client.begin());run=session.run
    remaining=optimization_remaining or (lambda:inf)
    matcher=Matcher.shared(network,client);strategy=matcher.strategy
    strict=target is not None and not target.meeting_only and any(s.mode=='car' for s in sources)
    taxi=any(s.mode=='taxi' for s in sources)
    # With uniform free-flow costs, arbitrary on-edge transfers have an
    # endpoint optimum except for the proof-only boarding limits.
    continuous_static=not strict and (not taxi or not _boarding_exceptions(network))
    key=(tuple(sources),target,tuple(flags),matcher.strategy,matcher.zoom,coverage)
    memo=model_memo(network,'_traffic_models',key,dict)
    network._checked_traffic_memo=(key,memo)
    observations=Evidence();best=lower=upper=candidate=None;island=None;reason='optimality_unproven'
    checked=optimistic=tuple(None for _ in flags);seen=set();fetch_seconds=0.
    def arcs_of(*results):
        return {a for result in results if result for f,s,r in zip(flags,sources,result.routes) if f for a in route_evidence(network,target,s,r)}
    def views(kind):
        cache=matcher._routing_views[1]
        if kind not in cache:cache[kind]=TrafficCostView(network.car,observations,kind)
        return tuple(cache[kind] if f else None for f in flags)
    def refresh():
        nonlocal observations
        observations=matcher.bulk(run,cancel)
        if strategy!='vector':
            for a in seen:
                if cancel:cancel()
                if observations.get(a) is None:observations[a]=matcher.observe(a,run)
        cached=getattr(matcher,'_routing_views',None)
        if cached is not None and cached[0]==observations:observations=cached[0]
        else:matcher._routing_views=(observations,{})
    def check():
        if cancel:cancel()
        if best is not None and remaining()<=0:raise TrafficTimeLimit
    def same_costs(a,b):
        return all(x is y or x is not None and y is not None and x.costs==y.costs and x.pieces==y.pieces and (x.kind!='checked' or x.known==y.known and x.covered==y.covered) for x,y in zip(a,b))
    def rank(r):return r.seconds,sum(r.individual_seconds)
    def route(costs,role,**kwargs):
        check()
        stamp=(costs,kwargs.get('parking_reference'),kwargs.get('max_seconds',inf))
        # Compact negative queries outlive the 16 full weighted models.
        domain=next((v for v in costs if v is not None),None) if role=='optimistic' else None
        failure_key=(key,stamp[1:])
        if domain is not None and failure_key in getattr(domain,'_failed_connections',{}):
            return model_memo(domain,'_failed_connections',failure_key,None,capacity=128)
        # One optimum-reuse rule: unchanged model, or a more restrictive
        # model with the old optimum still feasible at the old price.
        for previous in (memo.get(role), (tuple(None for _ in flags),None,inf,static) if static is not None else None):
            if previous is None:continue
            old,reference,horizon,result=previous
            if (reference,horizon)!=stamp[1:]:continue
            if same_costs(old,costs):return result
            free=all(v is None for v in old)
            if free:
                # The interval model cannot make free-flow driving faster.
                view=next((v for v in costs if v is not None),None)
                same_domain=view is not None and not view.pieces and not view.has_closures
                if not (same_domain or continuous_static or strict and not taxi):continue
            else:
                if not all(a is b or a is not None and b is not None and
                        (a.kind!='checked' or a.known==b.known and a.covered==b.covered) and a.pieces.keys()==b.pieces.keys() and
                        all(len(rows)==len(b.pieces[k]) and all(l==x and r==y and t<=u for (l,r,t),(x,y,u) in zip(rows,b.pieces[k])) for k,rows in a.pieces.items()) and
                        all(x<=y for x,y in zip(a.costs,b.costs)) for a,b in zip(old,costs)):continue
                same_domain=not strict or reference is not None
            if result is None:
                if same_domain:memo[role]=(*stamp,None);return None
                continue
            if result.group_lower is not None:continue
            overlay=kwargs.get('_overlay')
            if overlay is None and (taxi or strict):overlay=make_overlay(network,sources,target,costs,cancel=check)
            priced=price(result,costs,overlay)
            if priced is None or any(abs(a-b)>1e-8 for a,b in zip(priced.individual_seconds,result.individual_seconds)):continue
            if strict and reference is None and not same_domain:
                priced=preserve_parking(priced,old,overlay,costs)
                if priced is None:continue
            elif free:priced=result
            memo[role]=(*stamp,priced);return priced
        result=solve(network,sources,target,cost_views=costs,cancel=check,coverage=coverage,**kwargs)
        if result is None and domain is not None:model_memo(domain,'_failed_connections',failure_key,lambda:None,capacity=128)
        memo[role]=(*stamp,result);return result
    def price(result,costs,overlay=None):
        if result is None:return None
        return reprice_witness(network,sources,target,result,costs,overlay)
    def preserve_parking(result,old_costs,overlay,costs):
        # A non-increasing parking domain cannot improve the static optimum.
        # Compare physical identities, not virtual IDs renumbered by traffic.
        if any(p is not None and n is None for p,n in zip(result.parkings,result.parked_nodes)):return None
        base=len(network.car.osm_id)
        old=make_overlay(network,sources,target,old_costs,cancel=cancel)
        mapping={n:overlay.locations[k] for k,n in old.locations.items() if k[0]=='car' and n>=base and k in overlay.locations}
        def mapped(n):return n if n<base else mapping.get(n,-1)
        approach=getattr(overlay,'_target_snap',None)
        if approach is None or approach.target!=target:approach=overlay._target_snap=TargetSnap(overlay,target,cancel)
        approach.cancel=cancel
        parkings=[];stops=[]
        for src,view,p,n in zip(sources,costs,result.parkings,result.parked_nodes):
            if p is None:parkings.append(None);stops.append(None);continue
            current=approach.select(src,view,coverage);stop=mapped(n)
            if stop not in current.nodes or not set(current.nodes)<={mapped(x) for x in p.nodes}:return None
            if abs(current.walk_meters-p.walk_meters)>1e-8:return None
            parkings.append(current);stops.append(stop)
        return replace(result,parkings=tuple(parkings),parked_nodes=tuple(stops))
    def needs(result):
        needed={}
        for a in arcs_of(result):
            o=observations.get(a)
            if o is not None and o.examined and not o.ambiguous_closure:continue
            keys=matcher.tiles(a)
            raster_first=strategy=='raster_first' or strategy=='hybrid' and ROADS[network.car.arc_road[a]] not in ('motorway','motorway_link','trunk','trunk_link','primary','primary_link')
            kind='raster' if strategy=='raster' or raster_first and raster_candidate(network,a) and not any(run.get('vector',k) is not None for k in keys) and any(run.get('raster',k) is None for k in keys) else 'vector'
            if kind in session.exhausted and strategy in ('hybrid','raster_first'):
                if kind=='raster':kind='vector'
                elif raster_candidate(network,a):kind='raster'
            for k in keys:
                if kind not in session.exhausted and run.get(kind,k) is None and (kind,k) not in session.attempted:needed[kind,k]=1
        return sorted(needed,key=lambda k:(k[1] not in session.preferred,k))
    def acquire(keys):
        nonlocal fetch_seconds
        changed,seconds=session.acquire(client,keys,cache_only=cache_only,max_requests=max_requests,cancel=cancel,remaining=remaining if best is not None else None)
        fetch_seconds+=seconds;return changed
    def result(reason,nominal):
        return TrafficResult(nominal,lower,upper,observations.copy(),checked,nominal is None and candidate is not None,reason,run.requests,island=island if candidate is None else None,optimistic_views=optimistic,candidate=candidate)
    # The initial physical optimum is an acquisition witness until checked.
    if initial_optimistic is not None:
        candidate,initial_views=initial_optimistic
        static=None
        optimistic=initial_views
        memo['optimistic']=(initial_views,None,inf,candidate)
    elif static is None and run.snapshot:
        # Recovery already has pinned traffic. A new free-flow solve
        # cannot establish connectivity in the presence of closures.
        static=candidate=None
    else:
        if static is not None and static.group_lower is None:memo['static']=static
        elif 'static' not in memo:memo['static']=solve(network,sources,target,cost_views=tuple(None for _ in flags),cancel=cancel,coverage=coverage)
        static=candidate=memo['static']
    if strategy!='vector':seen.update(arcs_of(candidate))
    refresh()
    first=True;published=None;requested=candidate
    def publish():
        nonlocal published
        if best is not None and (published is None or best!=published[0] or len(run.snapshot)!=published[1]):
            published=best,len(run.snapshot)
            if on_validated:on_validated(result('time_limit',best))
            if active():record('validated_traffic_route',seconds=best.seconds,requests=run.requests,incomplete=False)
    try:
        while candidate is not None or first:
            check()
            keys=needs(requested)
            if first and not session.prefetched and not cache_only:
                session.prefetched=True
                if strategy!='raster':keys+= [('vector',k) for k in sorted(session.preferred) if ('vector',k) not in keys]
            first=False
            if keys and not cache_only and run.requests<max_requests:
                acquire(keys)
                refresh()
            # Both cost views share split IDs for strict parking selection.
            previous_optimistic=optimistic
            optimistic,checked=views('optimistic'),views('checked')
            # Never keep an old price across new evidence, even when the
            # following solve is interrupted. Fixed parking must be reselected.
            lower=upper=None
            previous_best=best;best=None
            overlay=make_overlay(network,sources,target,(*optimistic,*checked),cancel=cancel) if strict or taxi else None
            best=price(previous_best,checked,overlay) if not strict else None
            # Validate the acquisition witness before optional optimization.
            if published is None and candidate is not None and all(v is None or v.complete(route_evidence(network,target,src,r))
                    for src,r,v in zip(sources,candidate.routes,checked)):
                priced=price(candidate,checked,overlay)
                if strict and priced is not None:priced=preserve_parking(priced,previous_optimistic,overlay,optimistic)
                if priced is not None and (best is None or rank(priced)<rank(best)):best=priced
                publish()
            ov=next((v for v in optimistic if v is not None),None)
            if target is None and open_index is not None and ov is not None and ov.has_closures:
                island=model_memo(ov,'_islands',(key,open_index),lambda:make_overlay(
                    network,sources,target,optimistic,cancel=check).isolated(sources,optimistic,open_index,cancel=check))
            else:island=None
            candidate=None if island is not None else route(optimistic,'optimistic',incumbents=(() if strict else (candidate,best,*incumbents)),**({'_overlay':overlay} if strict else {}))
            # No valid optimistic connection: only now may recovery inspect closures.
            if candidate is None:
                best=None;reason=session.failure or 'traffic_no_route';break
            requested=candidate
            if strategy!='vector':
                extra=arcs_of(candidate)-seen
                if extra:
                    seen.update(extra);refresh();continue
            # Reprice every feasible witness against CURRENT checked costs.
            # A fixed Car park must belong to the optimistic parking domain.
            candidates=(candidate,) if strict else (candidate,*incumbents)
            if strict and best is not None and best.parkings!=candidate.parkings:best=None
            best=min((r for r in (best,*(price(c,checked,overlay) for c in candidates)) if r is not None),key=rank,default=None)
            if (best is None or best.seconds>candidate.seconds+1e-8) and (cache_only or session.failure or run.requests>=max_requests or not needs(candidate)):
                # Acquire evidence on the optimistic path before searching
                # the checked graph, unless acquisition cannot progress.
                kwargs={'parking_reference':candidate.parkings,'_overlay':overlay} if strict else {'incumbents':(best,)}
                checked_best=route(checked,'checked',**kwargs)
                if checked_best is not None and (best is None or rank(checked_best)<rank(best)):best=checked_best
            publish()
            if active():record('traffic_iteration',observed_arcs=len(observations),lower=candidate.seconds,nominal=best.seconds if best else None,upper=best.seconds if best else None,requests=run.requests)
            if best is not None and best.seconds<=candidate.seconds+tolerance+1e-8:
                # Preserve the existing conservative interval certificate. A
                # successfully checked but ambiguous speed need not be exact.
                lv=optimistic if all(o.lo==o.nominal and all(l==n for _,_,l,n,_ in o.pieces) for o in observations.values()) else views('lower')
                if candidate is static and continuous_static or same_costs(lv,optimistic):
                    lower=candidate
                elif prove:lower=route(lv,'lower')
                if lower is not None and taxi and not continuous_static and _boarding_exceptions(network):
                    lower=continuous_relaxation(network,sources,target,lower,cost_views=lv,cancel=check,coverage=coverage) if prove else None
                upper=price_observed(network,sources,target,flags,observations,best,'upper',overlay)
                same_parking=not strict or lower is not None and lower.parked_nodes==candidate.parked_nodes and lower.parkings==candidate.parkings
                if upper is not None and lower is not None and same_parking and -1e-8<=upper.seconds-lower.seconds<=tolerance+1e-8:
                    reason='local_within_tolerance';break
                # No optimistic nominal improvement left; only relevant proof evidence remains.
                if lower is not None and needs(lower):requested=lower
                else:break
            if best is not None and remaining()<=0:reason='time_limit';break
            if run.requests>=max_requests:reason='refresh_limit';break
            if cache_only:reason=session.failure or 'cache_only';break
            if session.failure and not (session.failure=='request_budget' and strategy in ('hybrid','raster_first')):
                reason=session.failure;break
            if not needs(requested):
                reason='no_tile_progress' if session.tile_failures else 'unobserved_or_ambiguous_path';break
    except TrafficTimeLimit:
        reason='time_limit'
    # Do not keep an old proof when acquisition has changed its domain.
    if reason!='local_within_tolerance':upper=lower=None
    matcher.record_history(arcs_of(best,static),observations,run)
    if active():record('traffic_cache_end',pinned=len(run.snapshot),fetch_seconds=fetch_seconds,requests=run.requests)
    return result(reason,best)
