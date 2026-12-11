"""Paired offline full-refresh benchmark on identical synthetic OSM and traffic.

The old version is pinned by CI. Compare time to each version's *reported*
certificate, not just ETA or routing kernel speed. Different proof scopes
and the deliberately different Taxi snap policies are reported, not equated.
"""
import argparse
import asyncio
import json
from itertools import combinations_with_replacement
from pathlib import Path
import subprocess
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]
PHASES=('cold','unchanged','moved')
TOLERANCE=10.


def cases(people,regional=False,scenario=None,goal='fixed',extended=False):
    if extended:
        mobile=people-int(goal=='fixed')
        for modes in combinations_with_replacement(('walking','car','taxi'),mobile):
            modes=modes+('stationary',) if goal=='fixed' else modes
            for traffic in (False,True) if any(m in ('car','taxi') for m in modes) else (False,):
                yield modes,traffic
        return
    if regional:
        seen=set()
        for mode in ('walking','car','taxi','mixed'):
            modes=tuple(('walking','car','taxi','car')[i] if mode=='mixed' else mode for i in range(people))
            if goal=='fixed':modes=modes[:-1]+('stationary',)
            for traffic in (False,True) if any(m in ('car','taxi') for m in modes) else (False,):
                if (modes,traffic) not in seen and (scenario is None or scenario==mode+('-traffic' if traffic else '')):
                    seen.add((modes,traffic));yield modes,traffic
        return
    seen=set()
    for fixed in (False,True):
        for mode in ('walking','car','taxi','mixed'):
            modes=tuple(('walking','car','taxi','car')[i] if mode=='mixed' else mode for i in range(people))
            if fixed:modes=modes[:-1]+('stationary',)
            if modes in seen:continue
            seen.add(modes);yield modes,False
            if 'car' in modes or 'taxi' in modes:yield modes,True


def row(modes,traffic,phase,elapsed,result,requests,tiles):
    return dict(modes=modes,traffic=traffic,phase=phase,seconds=elapsed,
                eta=result.get('travel_seconds'),status=result.get('status'),
                certified=bool(result.get('within_tolerance')),
                scope=result.get('proof_scope',result.get('bound_scope')),
                gap=result.get('conditional_gap_seconds',result.get('optimality_gap_seconds')),
                pending=result.get('search_pending'),traffic_status=result.get('traffic_status'),
                traffic_requests=requests,loaded_tiles=tiles,
                uncertainty_status=result.get('uncertainty_status'),uncertainty_seconds=result.get('time_uncertainty_seconds'),
                sampled_earliest_seconds=result.get('sampled_earliest_seconds'),sampled_latest_seconds=result.get('sampled_latest_seconds'),
                uncertainty_scenarios=result.get('uncertainty_scenarios'),uncertainty_planned=result.get('uncertainty_scenarios_planned'),
                optimal_uncertainty_seconds=result.get('optimal_time_uncertainty_seconds'),meeting_accuracy_m=result.get('meeting_accuracy_m'),
                individual_seconds=result.get('individual_seconds'),path_km=result.get('path_km') or [m/1000 for m in result.get('individual_m',())],
                route_geometry_present=bool(result.get('paths') or result.get('route_geometry')),traffic_incomplete=result.get('traffic_data_incomplete'),traffic_reason=result.get('traffic_reason'),
                latitude=result.get('latitude'),longitude=result.get('longitude'))


def car_audit(result,elements):
    """Independently price the published road geometry on this fixture.

    Audit outside measured refresh time. Dijkstra uses raw OSM directions
    and maxspeed, without either routing implementation or snap selection.
    """
    from math import radians,sin,cos,asin,sqrt,inf
    from heapq import heappush,heappop
    from collections import defaultdict
    def dist(a,b):
        x,y=map(radians,a);u,v=map(radians,b)
        return 2*6371008.8*asin(min(1.,sqrt(sin((u-x)/2)**2+cos(x)*cos(u)*sin((v-y)/2)**2)))
    nodes={x['id']:(x['lat'],x['lon']) for x in elements if x['type']=='node'}
    coords={tuple(round(v,10) for v in p):i for i,p in nodes.items()}
    edges={};incident=defaultdict(list);adj=defaultdict(list)
    for way in elements:
        if way['type']!='way':continue
        u,v=way['nodes'];t=way['tags'];length=dist(nodes[u],nodes[v]);speed=float(t['maxspeed'])/3.6
        e=(u,v,length,speed,t['highway'],t.get('oneway')!='-1',t.get('oneway')!='yes')
        edges[u,v]=e;edges[v,u]=e;incident[u].append(e);incident[v].append(e)
        if e[5]:adj[u].append((v,length/speed))
        if e[6]:adj[v].append((u,length/speed))
    def node(p):return coords.get(tuple(round(x,10) for x in p))
    def match(a,b):
        u,v=node(a),node(b)
        candidates=(edges[u,v],) if (u,v) in edges else incident.get(u if u is not None else v,())
        for e in candidates:
            x,y,d,_,_,_,_=e
            if all(abs(dist(nodes[x],p)+dist(p,nodes[y])-d)<.03 for p in (a,b)):
                return e,dist(nodes[x],a)/d,dist(nodes[x],b)/d
        return None
    geometry=result.get('paths') or result.get('route_geometry')
    def features(obj):
        if isinstance(obj,dict):
            if obj.get('type')=='Feature':yield obj
            else:
                for v in obj.get('features',()):yield from features(v)
        elif isinstance(obj,(list,tuple)):
            for v in obj:yield from features(v)
    by_road=defaultdict(float);seconds=0.;walking=0.;unmatched=illegal=0;first=last=None;start=end=None
    for f in features(geometry):
        mode=f['properties'].get('mode')
        points=[(y,x) for x,y in f['geometry']['coordinates']]
        for a,b in zip(points,points[1:]):
            if mode!='car':
                if mode!='gps' and f['properties'].get('charged',True):walking+=dist(a,b)/ (5/3.6)
                continue
            hit=match(a,b)
            if hit is None:unmatched+=1;continue
            e,l,h=hit;u,v,d,speed,road,forward,backward=e
            if h>l and not forward or h<l and not backward:illegal+=1
            by_road[road]+=dist(a,b);seconds+=dist(a,b)/speed
            if first is None:first=(e,l);start=a
            last=(e,h);end=b
    reference=None
    if first and last and not unmatched and not illegal:
        def endpoints(p,hit,reverse=False):
            e,f=hit;u,v,d,speed,_,forward,backward=e
            n=node(p)
            if n is not None:return [(n,0.)]
            return [(v,(1-f)*d/speed) for _ in (0,) if (backward if reverse else forward)]+[(u,f*d/speed) for _ in (0,) if (forward if reverse else backward)]
        ends=dict(endpoints(end,last,True));values={};heap=[];best=inf
        for n,t in endpoints(start,first):values[n]=t;heappush(heap,(t,n))
        while heap:
            t,n=heappop(heap)
            if t!=values[n]:continue
            if t>=best:break
            if n in ends:best=min(best,t+ends[n])
            for v,cost in adj[n]:
                if t+cost<values.get(v,inf):values[v]=t+cost;heappush(heap,(t+cost,v))
        if best<inf:reference=best
    return dict(repriced_drive_seconds=seconds,walking_seconds=walking,road_meters=dict(by_road),
                independent_drive_optimum=reference,unmatched_segments=unmatched,illegal_segments=illegal,
                start=start,end=end,eta_minus_repriced=(result.get('travel_seconds') or 0.)-seconds-walking)


def regional_fixture(side,spacing,people,goal='fixed',route_km=None):
    """Regional multi-tile grid with local roads, arterials and one-way links."""
    from tile_test.tile_grid import point_tile
    from tile_test.routing import distance,bbox_area
    from tile_test.tile_grid import tile_bbox
    from tile_test.uncertainty import offset_point
    from test_car_profile import raw
    base=(48.1,11.3);h=(side-1)/2
    points=[offset_point(offset_point(base,abs(j-h)*spacing,90 if j>=h else 270),abs(i-h)*spacing,0 if i>=h else 180)
            for i in range(side) for j in range(side)]
    if route_km is None:lo=side//10;hi=side-1-lo
    else:
        # Nominal longest grid path (two orthogonal legs), with margin
        # for GPS perturbation. Measure actual published lengths separately.
        span=max(1,int((route_km*1000-100)/(2*spacing)))
        if span>=side-2:raise ValueError('route distance exceeds grid')
        lo=(side-1-span)//2;hi=lo+span
    ways=[];features=[];tiles={}
    for i in range(side):
        for j in range(side):
            k=i*side+j+1
            for horizontal,b in ((True,k+1),(False,k+side)):
                if horizontal and j+1==side or not horizontal and i+1==side:continue
                line=i if horizontal else j
                tags={'highway':'primary' if line%20==0 else 'secondary' if line%10==0 else 'residential',
                      'maxspeed':'80' if line%20==0 else '50' if line%10==0 else '30'}
                if line%20 not in (0,10) and (line%11==3):tags['oneway']='yes' if line%2 else '-1'
                ways.append(((k,b),tags))
                traffic_here=(abs(i-lo)<=2 and abs(j-lo)<=2) if route_km is None else any(abs(i-y)<=2 and abs(j-x)<=2 for y,x in ((lo,lo),(lo,hi),(hi,lo),(hi,hi),((lo+hi)//2,(lo+hi)//2)))
                if traffic_here:
                    features.append((points[k-1],points[b-1],tags['highway'],float(tags['maxspeed'])/2))
    data=raw(points,ways);nodes=data['elements'][:len(points)];keys=[point_tile(p) for p in points]
    for way in data['elements'][len(points):]:
        a,b=way['nodes'];y,x=keys[a-1];v,u=keys[b-1]
        for iy in range(min(y,v),max(y,v)+1):
            for ix in range(min(x,u),max(x,u)+1):
                bucket=tiles.setdefault((iy,ix),{})
                for n in (nodes[a-1],nodes[b-1],way):bucket[n['type'],n['id']]=n
    indices=[(lo,lo),(lo,hi),(hi,lo)][:people-1]+[(hi,hi)]
    starts=[points[i*side+j] for i,j in indices];moved=starts.copy()
    starts[0]=offset_point(starts[0],4.,42.);moved[0]=offset_point(starts[0],35.,65.)
    area=sum(bbox_area(tile_bbox(k)) for k in tiles)
    meta=dict(regional=True,tiles=[[k,list(v.values())] for k,v in sorted(tiles.items())],area=area,
              starts=starts,moved=moved,features=features,goal=goal,accuracy=[12.]*(people-1)+[0. if goal=='fixed' else 12.],
              nodes=len(points),roads=len(ways),tile_count=len(tiles),span_km=distance(starts[0],starts[-1])/1000,
              nominal_route_km=2*(hi-lo)*spacing/1000,requested_route_km=route_km)
    return data,meta


def legacy_worker(old,side,people,output,regional=False,spacing=140.,scenario=None,goal='fixed',route_km=None):
    sys.path[:0]=[str(old/'scripts'),str(old/'tests')]
    from benchmark_full_refresh import grid,record,get_coordinator,CoordinatorProximityTests,init_modes,KEY
    from test_traffic import FakeClient,Feature
    from tile_test.tile_grid import xyz
    if regional:
        raw,meta=regional_fixture(side,spacing,people,goal,route_km);starts,moved=meta['starts'],meta['moved']
        print('FIXTURE',json.dumps({k:v for k,v in meta.items() if k not in ('tiles','starts','moved','features')}),flush=True)
    else:raw,starts,moved=grid(side,12.,people);meta={}
    # Both versions receive the same speed observation on one directed road.
    nodes={x['id']:(x['lat'],x['lon']) for x in raw['elements'] if x['type']=='node'}
    start_node=min(nodes,key=lambda i:sum((a-b)**2 for a,b in zip(nodes[i],starts[0])))
    edge=next(x['nodes'] for x in raw['elements'] if x['type']=='way' and start_node in x['nodes'])
    feature=tuple(nodes[i] for i in edge)
    if edge[0]!=start_node:feature=feature[::-1]
    if regional:
        feature_tiles={}
        for a,b,road,speed in meta['features']:
            for k in {xyz(a),xyz(b)}:feature_tiles.setdefault(('vector',k),[]).extend((Feature((a,b),road,.5,speed,False,True),Feature((b,a),road,.5,speed,False,True)))
    rows=[]
    async def run():
        for modes,traffic in cases(people,regional,scenario,goal,route_km is not None):
            with tempfile.TemporaryDirectory() as td:
                points=list(starts)
                c=init_modes(CoordinatorProximityTests().coordinator(td,points,meta.get('accuracy',[5.]*people),raw),people)
                c.trackers=[f'benchmark_{i+1}' for i in range(people)]
                c.settings.update(max_area=meta.get('area',0),max_snap=100 if regional else 20,car_gps_recovery_m=500,
                                  optimization_tolerance=TOLERANCE,movement=5,traffic_strategy='vector')
                for i,tracker in enumerate(c.trackers):
                    c.settings[f'tracker_{i+1}']=tracker;c.settings[f'speed_{i+1}']=5.
                    c.set_travel_mode(i,modes[i])
                    if traffic and modes[i] in ('car','taxi'):c.set_traffic(i,True)
                if traffic:c.traffic_client=FakeClient(feature_tiles if regional else {('vector',xyz(feature[0])):(Feature(feature,'residential',.5,15.,False,True),)})
                if regional:
                    from tile_test.prepared import PreparedDisk
                    c.prepared_disk=PreparedDisk(Path(td)/'prepared')
                    keys=[tuple(k) for k,_ in meta['tiles']]
                    for k,elements in meta['tiles']:c.tile_disk.write(tuple(k),record(tuple(k),elements,when=time.time()))
                    async def load_all(*args):
                        if not c.active_records:await c.activate(await c.read_tiles(keys))
                    c.load_cache=load_all
                else:c.tile_disk.write(KEY,record(KEY,raw['elements'],when=time.time()))
                c.next_fetch=time.time()+3600
                async def offline(box):
                    c.calls.append(box);raise get_coordinator().FetchDeferred('benchmark offline')
                c.download_tile=offline
                uncertainty=c.uncertainty;timing={}
                async def measured_uncertainty(*args,**kwargs):
                    start=time.perf_counter()
                    try:return await uncertainty(*args,**kwargs)
                    finally:timing['sensitivity_seconds']=time.perf_counter()-start
                c.uncertainty=measured_uncertainty
                save=c.save_active
                async def measured_save(*args,**kwargs):
                    timing['proof_ready_seconds']=time.perf_counter()-before
                    return await save(*args,**kwargs)
                c.save_active=measured_save
                for phase in PHASES:
                    if phase=='moved':points[:]=moved
                    previous_requests=len(c.traffic_client.calls) if traffic else 0
                    timing.clear();before=time.perf_counter()
                    try:
                        result=await c._calculate()
                        elapsed=time.perf_counter()-before
                        rows.append(dict(row(modes,traffic,phase,elapsed,result,
                                    len(c.traffic_client.calls)-previous_requests if traffic else 0,len(c.active_records)),
                                    loaded_edges=len(c.graph.edges) if c.graph is not None else 0,map_requests=len(c.calls),
                                    routing_seconds=elapsed-timing.get('sensitivity_seconds',0.),**timing))
                    except Exception as exc:
                        rows.append(dict(modes=modes,traffic=traffic,phase=phase,error=repr(exc)))
                    if regional and modes==('car','stationary') and not traffic and 'error' not in rows[-1]:
                        rows[-1]['car_audit']=car_audit(result,raw['elements'])
                    if regional:print('LEGACY',json.dumps(rows[-1]),flush=True)
    asyncio.run(run())
    output.write_text(json.dumps(dict(raw=raw if not regional else None,starts=starts,moved=moved,key=KEY,feature=feature,rows=rows,**{'region':meta})))


def real_route_audit(result,positions,engine):
    """Check current GPS, complete geometry and paid mobile roots, outside timing."""
    from math import isfinite
    from custom_components.meetup.tile_grid import distance
    ok=bool(result.get('route_available'));errors=[]
    if ok:
        times=result.get('individual_seconds') or ()
        paths=result.get('paths') or ()
        point=(result.get('latitude'),result.get('longitude'))
        if len(times)!=len(positions) or not all(isfinite(t) and t>=0 for t in times):
            errors.append('invalid_times')
        elif abs(max(times)-result['travel_seconds'])>1e-6:errors.append('invalid_minimax_eta')
        if len(paths)!=len(positions):errors.append('missing_paths')
        if result.get('source_points')!=[p.point for p in positions]:errors.append('stale_gps')
        for i,(p,path) in enumerate(zip(positions,paths)):
            if p.stationary:continue
            features=path.get('features',()) if path else ()
            if not features:
                if i>=len(times) or times[i]>1e-6:errors.append(f'missing_geometry:{i}')
                continue
            start=tuple(reversed(features[0]['geometry']['coordinates'][0]))
            end=tuple(reversed(features[-1]['geometry']['coordinates'][-1]))
            if distance(start,p.point)>.1:errors.append(f'stale_start:{i}')
            if distance(end,point)>.1:errors.append(f'wrong_destination:{i}')
            if p.mode!='car' and any(f['properties']['mode']=='gps' for f in features):
                errors.append(f'free_vehicle_snap:{i}')
        for _,src in engine.source_memo.values():
            if src.position_assumption_uncertain and not result.get('position_assumption_uncertain'):
                errors.append('missing_uncertain_position_flag')
            if src.mode!='car' and (src.free_radius or any(a.seconds+1e-7<a.meters/src.walking_mps for a in src.roots)):
                errors.append('unpaid_connector')
        if result.get('position_assumption_uncertain') and (not result.get('estimate') or
                result.get('within_tolerance') or result.get('conditional_map_within_tolerance')):
            errors.append('certified_uncertain_position')
    return dict(route_available=ok,estimate=result.get('estimate'),map_reason=result.get('map_reason'),
                position_assumption_uncertain=result.get('position_assumption_uncertain'),
                snap_recovered=result.get('snap_recovered'),audit_errors=errors)


def offline_map_failure(row):
    """Only proven missing remote tiles in an offline PBF run are expected."""
    return bool(row.get('route_available') is False and row.get('status')=='waiting_for_osm_tiles'
                and row.get('map_reason')=='osm_unavailable' and row.get('pending') is True
                and row.get('offline_missing_tiles') and not row.get('offline_other_tile_errors')
                and not row.get('error') and not row.get('audit_errors') and not row.get('certification_timeout'))


class ReplayDeadline(BaseException):
    """Test-only deadline, not swallowed by routing or the coordinator."""


def replay_accepted(result):
    return bool(result.get('route_available') and (result.get('within_tolerance') is True or
                result.get('position_assumption_uncertain') is True and result.get('estimate') is True and result.get('uncertainty_status')=='position_assumption_uncertain'))


def replay_until_certified(coordinator,seconds,progress):
    import signal
    from time import monotonic,sleep
    def expired(*_):raise ReplayDeadline()
    deadline=monotonic()+seconds;attempts=0;last=None
    handler=signal.signal(signal.SIGALRM,expired)
    signal.setitimer(signal.ITIMER_REAL,seconds)
    try:
        while True:
            attempts+=1
            last=asyncio.run(coordinator._async_update_data());coordinator.data=last
            progress(attempts,last)
            if replay_accepted(last):return last,attempts,False
            # Explicitly retry the exact input even if normal stillstand/proof-stall
            # heuristics would reuse an uncertified route. Keep graph and traffic caches.
            coordinator._last_input=None
            coordinator._manual_generation=coordinator._generation
            sleep(min(15.,max(0.,deadline-monotonic())))
    except ReplayDeadline:
        return last,attempts,True
    finally:
        signal.setitimer(signal.ITIMER_REAL,0.)
        signal.signal(signal.SIGALRM,handler)


def same_evidence_audit(run):
    """Diagnostic only: equal graph, roots, parking domain and pinned traffic.

    The unrestricted nominal solve reproduces the old coverage semantics,
    not a separate Main implementation. Never publish that witness.
    """
    from custom_components.meetup.traffic.matching import Matcher,TrafficCostView
    from custom_components.meetup.solver import solve,make_overlay,route_evidence
    from time import monotonic
    network=run.engine.network;flags=run.enabled;src=run.sources;goal=run.target
    if not run.session or not run.result:return None
    deadline=monotonic()+60.
    def check():
        if monotonic()>=deadline:raise TimeoutError('evidence_audit_deadline')
    try:
        rows=Matcher.shared(network,run.engine.client).bulk(run.session.run,check)
        nominal=TrafficCostView(network.car,rows,'nominal')
        checked=TrafficCostView(network.car,rows,'checked')
        nv=tuple(nominal if f else None for f in flags);cv=tuple(checked if f else None for f in flags)
        strict=goal is not None and not goal.meeting_only and any(s.mode=='car' for s in src)
        overlay=make_overlay(network,src,goal,(*nv,*cv),cancel=check) if strict else None
        a=solve(network,src,goal,cost_views=nv,coverage=run.coverage,cancel=check,reuse=False,_overlay=overlay)
        b=solve(network,src,goal,cost_views=cv,coverage=run.coverage,cancel=check,reuse=False,_overlay=overlay,
                parking_reference=a.parkings if a is not None and strict else None)
        def summary(result):
            if result is None:return None
            return dict(eta=result.seconds,individual_seconds=result.individual_seconds,
                        unchecked_arcs=[sum(not checked.complete((arc,)) for arc in route_evidence(network,goal,s,r)) if f else 0
                                        for s,r,f in zip(src,result.routes,flags)])
        return dict(nominal=summary(a),checked=summary(b),published=summary(run.result),
                    traffic_tiles=len(run.session.run.snapshot),map_tiles=len(run.engine.records),same_parking_domain=strict)
    except TimeoutError:return dict(error='evidence_audit_deadline')


def modern(data,people,scenario=None):
    sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
    from custom_components.meetup.proximity import Position
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.tile_grid import tile_area
    from custom_components.meetup.traffic.mvt import Feature
    from test_traffic import FakeClient
    from test_coordinator_performance import load_coordinator
    from pytest import MonkeyPatch
    from types import SimpleNamespace
    from threading import RLock
    from time import monotonic
    key=tuple(data['key']);rows=[];region=data.get('region',{});regional=bool(region)
    for modes,traffic in cases(people,regional,scenario,region.get('goal','fixed'),region.get('requested_route_km') is not None):
        with tempfile.TemporaryDirectory() as td:
            disk=TileDisk(td)
            tiles=region.get('tiles',[(key,data['raw']['elements'] if data['raw'] else ())])
            if not data.get('cold_pbf'):
                for k,elements in tiles:disk.write(TileRecord(tuple(k),tuple(elements),time.time(),'benchmark'))
            feature=tuple(map(tuple,data['feature']))
            client=FakeClient((Feature(feature,'residential',.5,15.,False),)) if traffic else None
            if regional and traffic and 'traffic_seed' not in data:
                from custom_components.meetup.tile_grid import point_tile
                feature_tiles={}
                for a,b,road,speed in region['features']:
                    a,b=tuple(a),tuple(b)
                    for y,x in {point_tile(a),point_tile(b)}:
                        feature_tiles.setdefault((13,x,y),[]).extend((Feature((a,b),road,.5,speed,False),Feature((b,a),road,.5,speed,False)))
                # Match production: one request budget per refresh, with a
                # shared, unexpired cache and a freshly pinned snapshot.
                from test_traffic import FakeRun
                def begin():
                    old=client.run;client.run=FakeRun()
                    client.run.snapshot.update(old.snapshot)
                    return client.run
                def fetch(run,kind,k,**kwargs):
                    if (kind,k) not in run.snapshot:
                        run.requests+=1;run.snapshot[kind,k]=tuple(feature_tiles.get(k,()))
                    return run.snapshot[kind,k]
                client.begin=begin;client.fetch=fetch
            pbf=None
            if data.get('cold_pbf'):
                from custom_components.meetup.pbf import PBFIndex
                pbf_path=Path(data['cold_pbf']);pbf=PBFIndex(pbf_path,pbf_path.with_suffix('.sqlite'))
                assert pbf.ready(),'fixture PBF index not ready'
            overpass=None
            if data.get('live_overpass'):
                from custom_components.meetup.overpass import Budget,OverpassPool,overpass_endpoints
                overpass=OverpassPool(overpass_endpoints(),Budget(Path(data['overpass_budget']),12,24*1024*1024))
            engine=SearchEngine(TileProvider(disk,overpass=overpass,pbf=pbf),PreparedDisk(td),client)
            if traffic and 'traffic_seed' in data:
                from simulated_traffic import SimulatedTraffic
                client=engine.client=SimulatedTraffic(engine,data['traffic_seed'])
            with MonkeyPatch.context() as patch:
                missing_remote=set();other_tile_errors=set()
                offline=pbf is not None and overpass is None and data.get('audit_routes')
                if offline:
                    from custom_components.meetup.tile_grid import tile_bbox
                    get_many=engine.provider.get_many
                    def audited_tiles(*args,**kwargs):
                        batch=get_many(*args,**kwargs)
                        for k,record,error in batch:
                            if record is not None:
                                missing_remote.discard(k);other_tile_errors.discard(k)
                            elif error=='osm_unavailable' and not pbf.covers(tile_bbox(k)):
                                missing_remote.add(k)
                            elif error:
                                other_tile_errors.add(k)
                        return batch
                    patch.setattr(engine.provider,'get_many',audited_tiles)
                module=load_coordinator(patch);c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
                c._engine=engine;c._engine_lock=RLock();c._closed=False;c._generation=0
                if regional:
                    c._engine=None
                    def build():
                        if not data.get('cold_pbf') and not data.get('live_overpass'):engine.records={tuple(k):disk.read(tuple(k)) for k,_ in tiles}
                        return engine
                    c._build=build
                c._last_input=None;c._last_calculated=monotonic();c.data={}
                c.count=people;c.slots=tuple(f'benchmark_{i+1}' for i in range(people))
                c.settings=dict(movement_m=5.,max_snap=100. if regional else 20.,car_gps_recovery_m=500.,max_area=region.get('area',tile_area(key))+1e-6,
                                optimization_tolerance=TOLERANCE,traffic_refresh_stationary=False)
                if data.get('flight_directory'):
                    from custom_components.meetup import flightlog
                    directory=Path(data['flight_directory']);directory.mkdir(parents=True,exist_ok=True)
                    patch.setattr(flightlog,'_MEDIA',directory)
                if 'flight_limits' in data:c.settings.update(zip(('log_first_route_seconds','log_optimal_route_seconds'),data['flight_limits']))
                async def executor(fn,*args):return fn(*args)
                c.hass=SimpleNamespace(async_add_executor_job=executor,config=SimpleNamespace(path=lambda p:str(Path(td)/p)))
                from custom_components.meetup import solver,search,uncertainty
                from custom_components.meetup.traffic import scheduler
                timing={};work={};phase_name='setup';depth=0
                def measured(fn):
                    def run(*args,**kwargs):
                        nonlocal depth
                        outer=depth==0;depth+=1
                        try:result=fn(*args,**kwargs)
                        finally:depth-=1
                        if outer:
                            counters=work.setdefault(phase_name,[0,0]);counters[0]+=1
                            if result is not None:counters[1]+=result.settled_phase1+result.settled_phase2
                        return result
                    return run
                for name in ('solve','_simple_free'):
                    if not hasattr(solver,name):continue
                    fn=measured(getattr(solver,name))
                    for mod in (solver,search,uncertainty,scheduler):
                        if hasattr(mod,name):patch.setattr(mod,name,fn)
                # Test-only timings, independent of production logging.
                def timed(fn,name):
                    def run(*args,**kwargs):
                        nonlocal phase_name
                        old=phase_name;phase_name=name;start=time.perf_counter()
                        if name=='sensitivity':timing.setdefault('proof_ready_seconds',start-before)
                        try:return fn(*args,**kwargs)
                        finally:
                            timing[name]=timing.get(name,0.)+time.perf_counter()-start;phase_name=old
                    return run
                for owner,name,label in ((search.SearchEngine,'activate','graph_activation'),
                    (search.SearchEngine,'_acquire','map_acquisition'),
                    (search.SearchEngine,'_route_positions' if hasattr(search.SearchEngine,'_route_positions') else '_static','static_routing'),
                    (search.SearchEngine,'_route_model' if hasattr(search.SearchEngine,'_route_model') else '_last_resort','map_recovery'),(search,'proof','map_proof'),
                    (search,'evaluate','traffic_routing'),(search,'estimate','sensitivity')):
                    patch.setattr(owner,name,timed(getattr(owner,name),label))
                captured=[]
                if data.get('evidence_audit') and traffic:
                    finalize=search._SearchRun._finalize
                    def capture(run):
                        result=finalize(run);captured[:]=[run];return result
                    patch.setattr(search._SearchRun,'_finalize',capture)
                flags=tuple(data.get('traffic_flags',tuple(traffic and m in ('car','taxi') for m in modes)))
                for phase in data.get('position_phases',PHASES):
                    points=data['position_phases'][phase] if 'position_phases' in data else data['moved'] if phase=='moved' else data['starts']
                    accuracy=data.get('phase_accuracy',{}).get(phase,region.get('accuracy',[5.]*people))
                    speeds=data.get('walking_speeds',[5.]*people);zones=data.get('zone_indices',())
                    positions=tuple(Position(tuple(p),mode,speed/3.6,a,i in zones)
                                    for i,(p,mode,a,speed) in enumerate(zip(points,modes,accuracy,speeds)))
                    c.snapshot=lambda:(positions,flags)
                    previous_run=client.run if client else None
                    previous_requests=previous_run.requests if previous_run else 0
                    timing.clear();work.clear();missing_remote.clear();other_tile_errors.clear();phase_name='setup';before=time.perf_counter()
                    try:
                        attempts=1;timed_out=False
                        if data.get('replay_deadline'):
                            def progress(attempt,result):
                                print('REPLAY_REFRESH',json.dumps(dict(phase=phase,attempt=attempt,seconds=time.perf_counter()-before,
                                      route_available=result.get('route_available'),certified=bool(result.get('within_tolerance')),status=result.get('status'),
                                      map_reason=result.get('map_reason'),traffic_reason=result.get('traffic_reason'),loaded_tiles=result.get('loaded_tiles'))),flush=True)
                            result,attempts,timed_out=replay_until_certified(c,data['replay_deadline'],progress)
                            if result is None:result=dict(route_available=False,status='replay_deadline')
                        else:result=asyncio.run(c._async_update_data());c.data=result
                        elapsed=time.perf_counter()-before
                        rows.append(dict(row(modes,traffic,phase,elapsed,result,
                                        (client.run.requests-(previous_requests if client.run is previous_run else 0)) if client else 0,result.get('loaded_tiles')),
                                        loaded_edges=len(engine.network.walk.edge_len) if engine.network is not None and engine.network.walk.edge_len else len(engine.network.car.edge_len) if engine.network is not None else 0,
                                        routing_seconds=elapsed-timing.get('sensitivity',0.),sensitivity_seconds=timing.get('sensitivity',0.),proof_ready_seconds=timing.get('proof_ready_seconds',elapsed),phases={k:v for k,v in timing.items() if k!='proof_ready_seconds'},solver_work=dict(work)))
                    except Exception as exc:
                        rows.append(dict(modes=modes,traffic=traffic,phase=phase,error=repr(exc)))
                    if data.get('flight_directory') and directory.is_dir():rows[-1]['flight_logs']=[p.name for p in sorted(directory.glob('meetup-*.json'))]
                    if data.get('audit_routes') and 'error' not in rows[-1]:
                        rows[-1].update(real_route_audit(result,positions,engine))
                        if offline:rows[-1].update(offline_missing_tiles=sorted(missing_remote),offline_other_tile_errors=sorted(other_tile_errors))
                        if data.get('evidence_audit') and captured and phase in ('cold','restored'):
                            rows[-1]['same_evidence_audit']=same_evidence_audit(captured[0])
                    if data.get('replay_deadline') and 'error' not in rows[-1]:
                        rows[-1].update(refresh_attempts=attempts,certification_timeout=timed_out,replay_accepted=replay_accepted(result) and not timed_out)
                        if timed_out:
                            print('MODERN',json.dumps(rows[-1]),flush=True)
                            return rows
                    if regional and not data.get('audit_routes') and modes==('car','stationary') and not traffic and 'error' not in rows[-1]:
                        elements={(e['type'],e['id']):e for _,part in tiles for e in part}
                        rows[-1]['car_audit']=car_audit(result,elements.values())
                    if data.get('audit_routes') and 'error' not in rows[-1] and 'route_available' not in rows[-1]:
                        raise AssertionError('missing real-route audit')
                    if regional:print('MODERN',json.dumps(rows[-1]),flush=True)
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--old',type=Path,required=True)
    parser.add_argument('--baseline',type=Path,help='Optional pre-cleanup V2 checkout; compare the identical captured fixture in a separate process')
    parser.add_argument('--side',type=int,default=13)
    parser.add_argument('--people',type=int,nargs='+',choices=(2,3,4),default=[2,4])
    parser.add_argument('--legacy-worker',type=Path)
    parser.add_argument('--regional',action='store_true')
    parser.add_argument('--scenario',choices=('walking','car','car-traffic','taxi','taxi-traffic','mixed','mixed-traffic'))
    parser.add_argument('--regional-goal',choices=('fixed','free'),default='fixed')
    parser.add_argument('--route-km',type=float,choices=(5.,15.,30.),help='Exercise all unordered mode combinations on a regional graph at this nominal maximum path length')
    parser.add_argument('--strict',action='store_true',help='Fail on any slower row, invalid route, or loss of proof/uncertainty')
    parser.add_argument('--spacing',type=float,default=140.)
    args=parser.parse_args()
    if args.route_km is not None and (not args.regional or args.scenario or args.baseline):parser.error('--route-km requires --regional without --scenario or --baseline')
    if args.legacy_worker:
        legacy_worker(args.old,args.side,args.people[0],args.legacy_worker,args.regional,args.spacing,args.scenario,args.regional_goal,args.route_km);return
    errors=0;paired=[]
    for people in args.people:
        with tempfile.TemporaryDirectory() as td:
            output=Path(td)/'fixture.json'
            command=[sys.executable,__file__,'--old',str(args.old.resolve()),'--side',str(args.side),
                     '--people',str(people),'--legacy-worker',str(output),'--spacing',str(args.spacing)]
            if args.regional:command.extend(('--regional','--regional-goal',args.regional_goal))
            if args.scenario:command.extend(('--scenario',args.scenario))
            if args.route_km is not None:command.extend(('--route-km',str(args.route_km)))
            subprocess.run(command,check=True)
            data=json.loads(output.read_text());region=data.get('region',{})
            if region:print('REGIONAL',json.dumps({k:v for k,v in region.items() if k not in ('tiles','starts','moved','features')}),flush=True)
            baseline=None
            if args.baseline:
                baseline_output=Path(td)/'baseline.json'
                worker='import json,sys; from pathlib import Path; sys.path.insert(0,str(Path(sys.argv[1])/"scripts")); from compare_legacy import modern; rows=modern(json.loads(Path(sys.argv[2]).read_text()),int(sys.argv[3]),sys.argv[4] or None); Path(sys.argv[5]).write_text(json.dumps(rows))'
                subprocess.run([sys.executable,'-c',worker,str(args.baseline.resolve()),str(output),str(people),args.scenario or '',str(baseline_output)],check=True)
                baseline=json.loads(baseline_output.read_text())
            new=modern(data,people,args.scenario)
            if baseline is not None:
                for prior,current in zip(baseline,new,strict=True):
                    assert tuple(prior['modes'])==current['modes'] and prior['traffic']==current['traffic'] and prior['phase']==current['phase']
                    errors+=int('error' in prior)
                    print('CLEANUP',json.dumps(dict(people=people,before=prior,after=current,full_speedup=prior['seconds']/current['seconds'] if 'error' not in prior and 'error' not in current and current['seconds'] else None)),flush=True)
            for old,current in zip(data['rows'],new,strict=True):
                assert tuple(old['modes'])==current['modes'] and old['traffic']==current['traffic'] and old['phase']==current['phase']
                comparable=old.get('certified') and current.get('certified')
                ratio=old['seconds']/current['seconds'] if comparable and current['seconds'] else None
                proof_ratio=old.get('proof_ready_seconds',old.get('routing_seconds',0.))/current['proof_ready_seconds'] if comparable and current.get('proof_ready_seconds') else None
                errors+=int('error' in old or 'error' in current)
                pair=dict(people=people,legacy=old,modern=current,reported_certificate_speedup=ratio,proof_ready_speedup=proof_ratio)
                paired.append(pair);print('PAIRED',json.dumps(pair),flush=True)
    valid=[(p['legacy'],p['modern']) for p in paired if 'error' not in p['legacy'] and 'error' not in p['modern']]
    def counts(rows):
        return dict(cases=len(rows),full_faster=sum(b['seconds']<a['seconds'] for a,b in rows),
                    routing_faster=sum(b.get('routing_seconds',b['seconds'])<a.get('routing_seconds',a['seconds']) for a,b in rows))
    report=dict(counts(valid),execution_errors=errors,
                legacy_certified=sum(bool(a.get('certified')) for a,b in valid),v2_certified=sum(bool(b.get('certified')) for a,b in valid),
                legacy_full_uncertainty=sum(a.get('uncertainty_status')=='estimated' for a,b in valid),
                v2_full_uncertainty=sum(b.get('uncertainty_status')=='estimated' for a,b in valid),
                v2_fixed_point_uncertainty=sum(b.get('uncertainty_status')=='fixed_point_estimated' for a,b in valid),
                both_certified=counts([(a,b) for a,b in valid if a.get('certified') and b.get('certified')]),
                both_certified_and_full_uncertainty=counts([(a,b) for a,b in valid if a.get('certified') and b.get('certified') and a.get('uncertainty_status')==b.get('uncertainty_status')=='estimated']),
                lost_certificate=sum(bool(a.get('certified') and not b.get('certified')) for a,b in valid),
                lost_full_uncertainty=sum(a.get('uncertainty_status')=='estimated' and b.get('uncertainty_status')!='estimated' for a,b in valid),
                slower=[dict(modes=b['modes'],traffic=b['traffic'],phase=b['phase'],legacy_s=a['seconds'],v2_s=b['seconds'],
                             legacy_routing_s=a.get('routing_seconds'),v2_routing_s=b.get('routing_seconds'),
                             legacy_uncertainty=a.get('uncertainty_status'),v2_uncertainty=b.get('uncertainty_status'))
                        for a,b in valid if b['seconds']>a['seconds']])
    invalid_routes=[dict(modes=b['modes'],traffic=b['traffic'],phase=b['phase'],status=b.get('status')) for a,b in valid if b.get('eta') is None or not b.get('route_geometry_present') or not b.get('path_km')]
    report['invalid_routes']=invalid_routes
    report['max_published_route_km']=max((max(b.get('path_km') or [0.]) for _,b in valid),default=0.)
    print('PERFORMANCE_SUMMARY',json.dumps(report),flush=True)
    if errors:raise SystemExit(f'{errors} paired benchmark rows failed')
    if args.strict and (report['full_faster']!=report['cases'] or report['lost_certificate'] or report['lost_full_uncertainty'] or invalid_routes):
        raise SystemExit('Strict end-to-end performance or correctness gate failed; see PERFORMANCE_SUMMARY')


if __name__=='__main__':main()
