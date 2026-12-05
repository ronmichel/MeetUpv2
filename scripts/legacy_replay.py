"""Test-only replay of comparable, direct calls in the original suite.

Run as a pytest plugin in the pinned legacy checkout, then as a script
in V2. Never substitute a legacy implementation for a V2 assertion.
Only known identical input contracts are compared. Every captured case,
non-comparable call and unexpected result is named in the artifact.
"""
from collections import Counter
from functools import wraps
from inspect import signature
import json
from math import isfinite
import os
from pathlib import Path
import sys

_rows=[]
_current=None


def _record(kind,reason=None,**data):
    if _current is not None:_rows.append(dict(test=_current,kind=kind,reason=reason,**data))


def pytest_collection_modifyitems(items):
    if not os.environ.get('MEETUP_LEGACY_CAPTURE'):return
    from tile_test import routing,driving
    original_walk,original_car=routing.solve,driving.solve_profiles
    aliases={}
    for original in (routing.from_osm,driving.driving_profile):
        def builder(fn):
            @wraps(fn)
            def capture(*args,**kwargs):
                obj=fn(*args,**kwargs)
                # Retain exact original OSM only on full (not delta) builds.
                a=signature(fn).bind(*args,**kwargs).arguments
                if a.get('previous') is None and not a.get('incremental'):
                    obj._replay_raw=a['raw']['elements']
                return obj
            return capture
        aliases[original]=builder(original)

    def raw_walk(g):
        if hasattr(g,'_replay_raw'):return g._replay_raw
        if getattr(g,'connector_guard',None) is not None:return None
        if any(n<0 for n in g.nodes):return None
        if any(abs(e.length-routing.distance(g.nodes[e.u],g.nodes[e.v]))>1e-6 or not (e.forward or e.backward) for e in g.edges):return None
        return [dict(type='node',id=i+1,lat=p[0],lon=p[1]) for i,p in enumerate(g.nodes.values())]+[
            dict(type='way',id=100000+j,nodes=[ids[e.u],ids[e.v]],tags={'highway':'footway','oneway:foot':
                'no' if e.forward and e.backward else 'yes' if e.forward else '-1'})
            for ids in [{n:i+1 for i,n in enumerate(g.nodes)}] for j,e in enumerate(g.edges)]

    def fixture(fn,args,kwargs,car):
        a=signature(fn).bind(*args,**kwargs).arguments
        allowed={'points','speeds','max_snap','trace','capture_route'}
        allowed|={'profiles','modes','connector_speeds','optimize_car_snaps','car_start_walk'} if car else {'graph'}
        if set(a)-allowed:return None,'legacy-specific options'
        points=tuple(a['points']);speeds=tuple(a['speeds'])
        if not 2<=len(points)<=4 or len(points)!=len(speeds) or speeds.count(0)>1:return None,'source dimension'
        modes=tuple(a['modes']) if car else tuple('walking' if v else 'stationary' for v in speeds)
        if any(m not in ('walking','car','stationary') for m in modes):return None,'different mode model'
        if any(m=='walking' and not 1/3.6<=v<=12/3.6 for v,m in zip(speeds,modes)):return None,'different configured speed range'
        if 0 in speeds and any(p==points[speeds.index(0)] for i,p in enumerate(points) if speeds[i]):return None,'coincident fixed target shortcut'
        if car:
            raw=getattr(a['profiles'].get('car'),'_replay_raw',None)
            if raw is None:return None,'abstract or modified car profile'
            # Avoid comparing different parking, GPS and default-speed policies.
            ways=[e for e in raw if e['type']=='way']
            if any(e.get('tags',{}).get('highway') not in ('residential','footway') for e in ways):return None,'different road/stop policy'
            nodes={(e['lat'],e['lon']) for e in raw if e['type']=='node'}
            if any(tuple(p) not in nodes for p in points):return None,'different Car connector policy'
            if any(e.get('tags',{}).get('barrier') for e in raw):return None,'different barrier terminal policy'
            # Require exact source and target positions on stoppable public roads
            # when the source is Car. No private-road component ambiguity.
            road_nodes={n for e in ways if e['tags']['highway']=='residential' and all(k not in e['tags'] for k in ('access','motorcar','motor_vehicle','vehicle','service')) for n in e['nodes']}
            public={(e['lat'],e['lon']) for e in raw if e['type']=='node' and e['id'] in road_nodes}
            if any(tuple(p) not in public for p,m in zip(points,modes) if m in ('car','stationary')):return None,'different parking or GPS domain'
            foot=a.get('connector_speeds') or [5/3.6 if m=='car' else v for m,v in zip(modes,speeds)]
            speeds=tuple(foot[i] if m=='car' else speeds[i] for i,m in enumerate(modes))
        else:
            raw=raw_walk(a['graph'])
            if raw is None:return None,'abstract or modified walking graph'
        return dict(elements=raw,points=points,speeds=speeds,modes=modes,radius=a.get('max_snap',100)),None

    def router(fn,car):
        @wraps(fn)
        def capture(*args,**kwargs):
            caller=sys._getframe(1).f_globals.get('__name__','').rsplit('.',1)[-1]
            direct=_current is not None and caller.startswith('test_')
            kind='car' if car else 'walking'
            data=reason=None
            if direct:
                try:data,reason=fixture(fn,args,kwargs,car)
                except (TypeError,ValueError,AttributeError,KeyError):reason='unsupported fixture shape'
            try:result=fn(*args,**kwargs)
            except Exception as exc:
                if direct:
                    # Only normal input snap failure is comparable; leave
                    # cancellation, input validation etc. to native tests.
                    if data is not None and type(exc).__name__=='SnapError':_record(kind,fixture=data,expected='snap_error')
                    else:_record(kind,reason or 'exception contract')
                raise
            if direct:
                actual=result[0] if car else result
                if data is not None:
                    if actual is None:_record(kind,fixture=data,expected=None)
                    elif isinstance(actual,dict) and 'travel_seconds' in actual:
                        _record(kind,fixture=data,expected=actual['travel_seconds'],point=(actual.get('latitude'),actual.get('longitude')))
                    else:_record(kind,'unrecognised result shape')
                else:_record(kind,reason)
            return result
        return capture
    aliases[original_walk]=router(original_walk,False)
    aliases[original_car]=router(original_car,True)
    # Test modules commonly import direct aliases during collection.
    # Replace only identity-equal functions, not unrelated names.
    modules={item.module for item in items}|{routing,driving}
    for module in modules:
        for name,value in list(vars(module).items()):
            for original,replacement in aliases.items():
                if value is original:setattr(module,name,replacement);break


def pytest_runtest_setup(item):
    global _current
    _current=item.nodeid
    _rows.clear()


def pytest_runtest_logreport(report):
    if report.when=='call' and report.passed and os.environ.get('MEETUP_LEGACY_CAPTURE'):
        with open(os.environ['MEETUP_LEGACY_CAPTURE'],'a') as f:
            for row in _rows:f.write(json.dumps(row,default=list)+'\n')


def replay(path):
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    from custom_components.meetup.csr_graph import compile_network
    from custom_components.meetup.connector import ConnectorGuard
    from custom_components.meetup.snapping import make_source,SnapError
    from custom_components.meetup.solver import solve
    from custom_components.meetup.zone_approach import prepare_target
    from custom_components.meetup.tile_grid import distance
    counts=Counter();passed=set();different=set()
    for line in Path(path).read_text().splitlines():
        row=json.loads(line)
        if row.get('reason'):
            counts['not_comparable:'+row['reason']]+=1;continue
        fixture=row['fixture'];n=compile_network(fixture['elements']);guard=ConnectorGuard(n)
        sources=[];goal=None;expected=row['expected'];actual=None;result=None
        try:
            for p,v,mode in zip(fixture['points'],fixture['speeds'],fixture['modes']):
                p=tuple(p)
                if mode=='stationary':goal=prepare_target(n,guard,p,fixture['radius'])
                else:sources.append(make_source(n,guard,p,mode,v,fixture['radius'],0.))
            result=solve(n,tuple(sources),goal)
            actual=result.seconds if result else None
        except SnapError:actual='snap_error'
        equal=actual==expected or isinstance(actual,(int,float)) and isinstance(expected,(int,float)) and abs(actual-expected)<=1e-5
        # Independently validate geometry on every comparable successful route.
        if result:
            equal=equal and all(isfinite(route.seconds) and (not route.steps or distance(route.steps[-1][2],result.point)<1e-3) for route in result.routes)
        if equal:
            counts['passed']+=1;passed.add(row['test'])
        else:
            counts['different']+=1;different.add(row['test'])
            print('REPLAY_DIFFERENCE',json.dumps(dict(test=row['test'],kind=row['kind'],expected=expected,actual=actual,
                   modes=fixture['modes'],points=fixture['points'],radius=fixture['radius'],elements=fixture['elements'] if len(fixture['elements'])<=100 else 'large fixture')),flush=True)
    print('REPLAY_SUMMARY',json.dumps(dict(counts=counts,passed_tests=len(passed-different),different_tests=sorted(different))),flush=True)
    # Until every discovered discrepancy is triaged, show it explicitly
    # rather than treating a difference as a passing native regression.
    if different:raise SystemExit(1)


if __name__=='__main__':replay(sys.argv[1])
