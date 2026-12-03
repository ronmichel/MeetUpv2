"""Deterministic GPS sensitivity with a single cooperative 0.5 s deadline."""
from dataclasses import replace
from itertools import combinations
from math import ceil,isfinite
from time import monotonic
from .tile_grid import destination,distance,SAFETY
from .snapping import make_source,Attachment,SnapError,safe_walk,safe_stops
from .zone_approach import Target,prepare_target
from .solver import solve,fixed_car_batch,make_overlay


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
    walk=tuple(a for a in safe_walk(network,guard,p,1e-5,cancel) if a.meters<=1e-5)
    car=tuple(a for a in safe_stops(network,guard,p,1e-5,cancel) if a.meters<=1e-5)
    if not walk and not car:raise SnapError('meeting_not_exactly_on_graph')
    return Target(p,0.,walk,car,(),meeting_only=True)


def estimate(network,guard,coverage,sources,accuracy,target,result,*,radius,car_recovery,cost_views=None,cancel=None,time_budget=.5,clock=monotonic,target_accuracy=0.):
    if len(accuracy)!=len(sources) or any(a is None or not isfinite(a) or a<0 for a in tuple(accuracy)+((target_accuracy,) if target is not None else ())):return unavailable('accuracy_unknown')
    deadline=clock()+time_budget;calls=0
    def check():
        if cancel:cancel()
        if clock()>=deadline:raise SensitivityBudgetExceeded
    def evaluate(srcs,goal,views,prepared=None):
        nonlocal calls
        check();calls+=1;r=solve(network,srcs,goal,cost_views=views,cancel=check,use_potential=False,_prepared=prepared);check()
        if r is None:raise SnapError('incomplete_scenarios')
        return r
    try:
        points=tuple(s.point for s in sources);moving_target=target is not None and target_accuracy>0
        cases=tuple(dict.fromkeys(scenarios(points+(target.point,) if moving_target else points,tuple(accuracy)+(target_accuracy,) if moving_target else accuracy)))
        unique=[set(q[i] for q in cases) for i in range(len(sources))]
        roots={}
        for i,coords in enumerate(unique):
            old=sources[i];r=radius+car_recovery if old.mode=='car' or any(a.fallback for a in old.roots) else radius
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
                # A perturbed fallback can require a wider domain than center.
                if clear<=max(r,roots[i,p].free_radius)+SAFETY and coverage.clearance(p)<=max(r,roots[i,p].free_radius)+SAFETY:return unavailable('incomplete_scenarios')
        check();views=tuple(cost_views or (None,)*len(sources));at=[];optimal=[];displacement=0.
        if target is not None:
            def batch(goal,items):
                nonlocal calls
                memo={}
                # All pure walkers share one directed reverse field and one
                # sparse union of their perturbed start cuts.
                walkers=[(k,s) for k,s in items.items() if s.mode=='walking']
                if walkers:
                    from .csr_overlay import TransferOverlay
                    from .zone_approach import TargetSnap
                    overlay=TransferOverlay(network,goal.attachments+tuple(a for _,s in walkers for a in s.roots))
                    field=TargetSnap(overlay,goal,check);calls+=1
                    for k,s in walkers:
                        t=min(a.seconds+field.walk_time(overlay.node(a),s.walking_mps) for a in s.roots)
                        if not isfinite(t):raise SnapError('incomplete_scenarios')
                        memo[k]=t
                groups={}
                for (i,p),s in items.items():
                    if s.mode=='car':groups.setdefault((s.walking_mps,id(views[i])),[]).append(((i,p),s))
                for group in groups.values():
                    check();i=group[0][0][0]
                    times=fixed_car_batch(network,tuple(s for _,s in group),goal,views[i],check);calls+=1
                    for (k,_),t in zip(group,times):
                        if not isfinite(t):raise SnapError('incomplete_scenarios')
                        memo[k]=t
                taxis=[(k,s) for k,s in items.items() if s.mode=='taxi']
                if taxis:
                    from .zone_approach import TargetSnap
                    overlay=make_overlay(network,tuple(s for _,s in taxis),goal,tuple(views[k[0]] for k,_ in taxis))
                    field=TargetSnap(overlay,goal,check)
                    for k,s in taxis:
                        memo[k]=evaluate((s,),goal,(views[k[0]],),(overlay,field)).seconds
                for (i,p),s in items.items():
                    if (i,p) not in memo:memo[i,p]=evaluate((s,),goal,(views[i],)).seconds
                return memo
            memo=batch(target,roots)
            center=max(memo[i,p] for i,p in enumerate(points))
            if result.group_lower is None and abs(center-result.seconds)>1e-5:return unavailable('nominal_mismatch')
            shifted={}
            if moving_target:
                needed={}
                for q in cases:
                    if q[-1]!=target.point:
                        needed.setdefault(q[-1],{}).update({(i,p):roots[i,p] for i,p in enumerate(q[:-1])})
                for p,items in needed.items():
                    check();goal=prepare_target(network,guard,p,radius,cancel=check)
                    if goal.air_fallback or coverage.clearance(p)<=goal.radius+SAFETY:raise SnapError('incomplete_scenarios')
                    shifted[p]=batch(goal,items)
                    displacement=max(displacement,distance(target.point,p))
            for q in cases:
                values=shifted[q[-1]] if moving_target and q[-1]!=target.point else memo
                at.append(max(values[i,p] for i,p in enumerate(q[:len(sources)])))
            optimal=at
        else:
            goal=exact_target(network,guard,result.point,check);center=evaluate(sources,goal,views).seconds
            if result.group_lower is None and abs(center-result.seconds)>1e-5:return unavailable('nominal_mismatch')
            for q in cases:
                check();srcs=tuple(roots[i,p] for i,p in enumerate(q))
                if q==points:opt=result if result.group_lower is None else evaluate(tuple(replace(s,group=None) for s in sources),None,views);fixed=center
                else:opt=evaluate(srcs,None,views);fixed=evaluate(srcs,goal,views).seconds
                optimal.append(opt.seconds);at.append(fixed);displacement=max(displacement,distance(result.point,opt.point))
        check()
        return dict(uncertainty_status='estimated',uncertainty_scenarios=len(cases),uncertainty_solves=calls,
                    time_uncertainty_seconds=ceil(max(abs(t-result.seconds) for t in at)),
                    optimal_time_uncertainty_seconds=ceil(max(abs(t-result.seconds) for t in optimal)),
                    meeting_accuracy_m=ceil(displacement),sampled_earliest_seconds=min(at),sampled_latest_seconds=max(at))
    except SensitivityBudgetExceeded:return unavailable('time_limit')
    except SnapError:return unavailable('incomplete_scenarios')
