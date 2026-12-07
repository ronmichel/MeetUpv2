"""Deterministic GPS sensitivity with a single cooperative 0.5 s deadline."""
from dataclasses import replace
from itertools import combinations
from math import ceil,isfinite
from time import monotonic
from .tile_grid import destination,distance,SAFETY
from .snapping import make_source,SnapError,safe_walk,safe_stops
from .zone_approach import Target,prepare_target,walking_field,EXACT_METERS
from .solver import solve,fixed_car_batch,fixed_taxi_batch,_simple_free,_simple_free_eligible
from .flightlog import traced


class SensitivityBudgetExceeded(RuntimeError):pass


def scenarios(points,accuracy):
    points=tuple(points);rings=[tuple(destination(p,k*45,a) if a else p for k in range(8)) for p,a in zip(points,accuracy)]
    yield points
    for i in range(len(points)):
        for k in range(8):yield tuple(rings[j][k] if j==i else p for j,p in enumerate(points))
    for i,j in combinations(range(len(points)),2):
        for k in range(8):yield tuple(rings[x][k] if x==i else rings[x][(k+4)%8] if x==j else p for x,p in enumerate(points))
    for k in range(8):yield tuple(r[k] for r in rings)


def unavailable(reason):return dict(uncertainty_status=reason,time_uncertainty_seconds=None,optimal_time_uncertainty_seconds=None,meeting_accuracy_m=None)


def exact_target(network,guard,p,cancel=None):
    # The published meeting must remain on the same legal terminal domain.
    walk=tuple(a for a in safe_walk(network,guard,p,EXACT_METERS,cancel) if a.meters<=EXACT_METERS)
    car=tuple(a for a in safe_stops(network,guard,p,EXACT_METERS,cancel) if a.meters<=EXACT_METERS)
    if not walk and not car:raise SnapError('meeting_not_exactly_on_graph')
    return Target(p,0.,walk,car,meeting_only=True)


@traced('sensitivity',lambda data:dict(data))
def estimate(network,guard,coverage,sources,accuracy,target,result,*,radius,car_recovery,cost_views=None,cancel=None,time_budget=.5,clock=monotonic,target_accuracy=0.,center_slack=0.,optimum=None):
    if len(accuracy)!=len(sources) or any(a is None or not isfinite(a) or a<0 for a in tuple(accuracy)+((target_accuracy,) if target is not None else ())):return unavailable('accuracy_unknown')
    deadline=clock()+time_budget;calls=0;fixed_estimate=None
    def check():
        if cancel:cancel()
        if clock()>=deadline:raise SensitivityBudgetExceeded
    def evaluate(srcs,views):
        nonlocal calls
        check();calls+=1;r=solve(network,srcs,cost_views=views,cancel=check,use_potential=False,reuse=False);check()
        if r is None:raise SnapError('incomplete_scenarios')
        return r
    try:
        points=tuple(s.point for s in sources);moving_target=target is not None and target_accuracy>0
        cases=tuple(dict.fromkeys(scenarios(points+(target.point,) if moving_target else points,tuple(accuracy)+(target_accuracy,) if moving_target else accuracy)))
        unique=[set(q[i] for q in cases) for i in range(len(sources))]
        roots={}
        for i,coords in enumerate(unique):
            old=sources[i];r=radius+car_recovery if old.mode=='car' else radius
            clearance=coverage.clearance(old.point)
            for p in sorted(coords):
                check()
                # Clearance is a conservative distance to the map boundary;
                # nearby perturbations can reuse a lower bound from center.
                clear=clearance-distance(old.point,p)
                if clear<=r+SAFETY:clear=coverage.clearance(p)
                if clear<=r+SAFETY:return unavailable('incomplete_scenarios')
                if p==old.point:roots[i,p]=old
                else:roots[i,p]=make_source(network,guard,p,old.mode,old.walking_mps,radius,car_recovery,cancel=check)
                # A perturbed Car snap can require a wider domain than center.
                if clear<=max(r,roots[i,p].free_radius)+SAFETY and coverage.clearance(p)<=max(r,roots[i,p].free_radius)+SAFETY:return unavailable('incomplete_scenarios')
        check();views=tuple(cost_views or (None,)*len(sources));at=[];optimal=[];displacement=0.
        def batch(goal,items):
            nonlocal calls
            memo={}
            # Walkers share the same target-only directed reverse field.
            walkers=[(k,s) for k,s in items.items() if s.mode=='walking']
            if walkers:
                field=walking_field(network,goal,check);calls+=1
                for k,s in walkers:
                    t=min(field.walk_attachment(a,s.walking_mps)[0] for a in s.roots)
                    if not isfinite(t):raise SnapError('incomplete_scenarios')
                    memo[k]=t
            groups={}
            for (i,p),s in items.items():
                if s.mode in ('car','taxi'):groups.setdefault((s.mode,s.walking_mps,id(views[i])),[]).append(((i,p),s))
            for group in groups.values():
                check();i=group[0][0][0]
                router=fixed_car_batch if group[0][1].mode=='car' else fixed_taxi_batch
                times=router(network,tuple(s for _,s in group),goal,views[i],check);calls+=1
                for (k,_),t in zip(group,times):
                    if not isfinite(t):raise SnapError('incomplete_scenarios')
                    memo[k]=t
            return memo
        if target is not None:
            memo=batch(target,roots)
            center=max(memo[i,p] for i,p in enumerate(points))
            if result.group_lower is None and not result.seconds-center_slack-1e-5<=center<=result.seconds+1e-5:return unavailable('nominal_mismatch')
            shifted={}
            if moving_target:
                needed={}
                for q in cases:
                    if q[-1]!=target.point:
                        needed.setdefault(q[-1],{}).update({(i,p):roots[i,p] for i,p in enumerate(q[:-1])})
                for p,items in needed.items():
                    check();goal=prepare_target(network,guard,p,radius,cancel=check,taxi=any(s.mode=='taxi' for s in sources))
                    if goal.air_fallback or coverage.clearance(p)<=goal.radius+SAFETY:raise SnapError('incomplete_scenarios')
                    shifted[p]=batch(goal,items)
                    displacement=max(displacement,distance(target.point,p))
            for q in cases:
                values=shifted[q[-1]] if moving_target and q[-1]!=target.point else memo
                at.append(max(values[i,p] for i,p in enumerate(q[:len(sources)])))
            optimal=at
        else:
            goal=exact_target(network,guard,result.point,check)
            memo=batch(goal,roots)
            center=max(memo[i,p] for i,p in enumerate(points))
            # The exact-point projection can differ by micrometres; a
            # published grouped/held route is a real upper, not necessarily
            # the exact nominal optimum.
            epsilon=2*EXACT_METERS/min(s.walking_mps for s in sources)
            if result.group_lower is None and not result.seconds-center_slack-epsilon<=center<=result.seconds+epsilon:
                return unavailable('nominal_mismatch')
            at=[max(memo[i,p] for i,p in enumerate(q)) for q in cases]
            fixed_estimate=dict(uncertainty_status='fixed_point_estimated',uncertainty_scenarios=len(cases),
                time_uncertainty_seconds=ceil(max(abs(t-result.seconds) for t in at)),
                optimal_time_uncertainty_seconds=None,meeting_accuracy_m=None,
                sampled_earliest_seconds=min(at),sampled_latest_seconds=max(at))
            # Reuse individual fields only in an isolated bounded scratch
            # cache. Perturbations must never replace live routing state.
            dense=_simple_free_eligible(network,sources,views)
            scratch=list(getattr(network,'_free_fields',())) if dense else []
            nominal=optimum or result
            if nominal.group_lower is not None:nominal=evaluate(tuple(replace(s,group=None) for s in sources),views)
            for q,bound in zip(cases,at):
                check()
                if q==points:opt=nominal
                else:
                    srcs=tuple(roots[i,p] for i,p in enumerate(q))
                    if dense and _simple_free_eligible(network,srcs,views):
                        calls+=1;opt=_simple_free(network,srcs,views,None,check,True,field_cache=scratch,values_only=True,upper=bound+epsilon)
                        if opt is None:raise SnapError('incomplete_scenarios')
                    else:opt=evaluate(srcs,views)
                optimal.append(opt.seconds);displacement=max(displacement,distance(result.point,opt.point))
        check()
        return dict(uncertainty_status='estimated',uncertainty_scenarios=len(cases),uncertainty_solves=calls,
                    time_uncertainty_seconds=ceil(max(abs(t-result.seconds) for t in at)),
                    optimal_time_uncertainty_seconds=ceil(max(abs(t-(nominal.seconds if target is None else result.seconds)) for t in optimal)),
                    meeting_accuracy_m=ceil(displacement),sampled_earliest_seconds=min(at),sampled_latest_seconds=max(at))
    except SensitivityBudgetExceeded:
        if fixed_estimate is not None:return dict(fixed_estimate,uncertainty_solves=calls,optimal_uncertainty_status='time_limit')
        return unavailable('time_limit')
    except SnapError:
        if fixed_estimate is not None:return dict(fixed_estimate,uncertainty_solves=calls,optimal_uncertainty_status='incomplete_scenarios')
        return unavailable('incomplete_scenarios')
