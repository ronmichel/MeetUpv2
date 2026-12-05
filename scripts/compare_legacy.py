"""Paired offline full-refresh benchmark on identical synthetic OSM and traffic.

The old version is pinned by CI. Compare time to each version's *reported*
certificate, not just ETA or routing kernel speed. Different proof scopes
and the deliberately different Taxi snap policies are reported, not equated.
"""
import argparse
import asyncio
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]
PHASES=('cold','unchanged','moved')
TOLERANCE=10.


def cases(people,regional=False,scenario=None):
    if regional:
        for mode in ('walking','car','taxi'):
            modes=(mode,)*(people-1)+('stationary',)
            for traffic in (False,True) if mode!='walking' else (False,):
                if scenario is None or scenario==mode+('-traffic' if traffic else ''):yield modes,traffic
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
                uncertainty_scenarios=result.get('uncertainty_scenarios'),uncertainty_planned=result.get('uncertainty_scenarios_planned'),
                optimal_uncertainty_seconds=result.get('optimal_time_uncertainty_seconds'),meeting_accuracy_m=result.get('meeting_accuracy_m'),
                individual_seconds=result.get('individual_seconds'),path_km=result.get('path_km') or [m/1000 for m in result.get('individual_m',())],
                route_geometry_present=bool(result.get('paths') or result.get('route_geometry')),traffic_incomplete=result.get('traffic_data_incomplete'),traffic_reason=result.get('traffic_reason'),
                latitude=result.get('latitude'),longitude=result.get('longitude'))


def regional_fixture(side,spacing,people):
    """Regional multi-tile grid with local roads, arterials and one-way links."""
    from tile_test.tile_grid import point_tile
    from tile_test.routing import distance,bbox_area
    from tile_test.tile_grid import tile_bbox
    from tile_test.uncertainty import offset_point
    from test_car_profile import raw
    base=(48.1,11.3);h=(side-1)/2
    points=[offset_point(offset_point(base,abs(j-h)*spacing,90 if j>=h else 270),abs(i-h)*spacing,0 if i>=h else 180)
            for i in range(side) for j in range(side)]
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
                if abs(i-side//10)<=2 and abs(j-side//10)<=2:
                    features.append((points[k-1],points[b-1],tags['highway'],float(tags['maxspeed'])/2))
    data=raw(points,ways);nodes=data['elements'][:len(points)];keys=[point_tile(p) for p in points]
    for way in data['elements'][len(points):]:
        a,b=way['nodes'];y,x=keys[a-1];v,u=keys[b-1]
        for iy in range(min(y,v),max(y,v)+1):
            for ix in range(min(x,u),max(x,u)+1):
                bucket=tiles.setdefault((iy,ix),{})
                for n in (nodes[a-1],nodes[b-1],way):bucket[n['type'],n['id']]=n
    lo=side//10;hi=side-1-lo
    indices=[(lo,lo),(lo,hi),(hi,lo)][:people-1]+[(hi,hi)]
    starts=[points[i*side+j] for i,j in indices];moved=starts.copy()
    starts[0]=offset_point(starts[0],4.,42.);moved[0]=offset_point(starts[0],35.,65.)
    area=sum(bbox_area(tile_bbox(k)) for k in tiles)
    meta=dict(regional=True,tiles=[[k,list(v.values())] for k,v in sorted(tiles.items())],area=area,
              starts=starts,moved=moved,features=features,accuracy=[12.]*(people-1)+[0.],
              nodes=len(points),roads=len(ways),tile_count=len(tiles),span_km=distance(starts[0],starts[-1])/1000)
    return data,meta


def legacy_worker(old,side,people,output,regional=False,spacing=140.,scenario=None):
    sys.path[:0]=[str(old/'scripts'),str(old/'tests')]
    from benchmark_full_refresh import grid,record,get_coordinator,CoordinatorProximityTests,init_modes,KEY
    from test_traffic import FakeClient,Feature
    from tile_test.tile_grid import xyz
    if regional:
        raw,meta=regional_fixture(side,spacing,people);starts,moved=meta['starts'],meta['moved']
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
        for modes,traffic in cases(people,regional,scenario):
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
                    if regional:print('LEGACY',json.dumps(rows[-1]),flush=True)
    asyncio.run(run())
    output.write_text(json.dumps(dict(raw=raw if not regional else None,starts=starts,moved=moved,key=KEY,feature=feature,rows=rows,**{'region':meta})))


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
    for modes,traffic in cases(people,regional,scenario):
        with tempfile.TemporaryDirectory() as td:
            disk=TileDisk(td)
            tiles=region.get('tiles',[(key,data['raw']['elements'] if data['raw'] else ())])
            for k,elements in tiles:disk.write(TileRecord(tuple(k),tuple(elements),time.time(),'benchmark'))
            feature=tuple(map(tuple,data['feature']))
            client=FakeClient((Feature(feature,'residential',.5,15.,False),)) if traffic else None
            if regional and traffic:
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
            engine=SearchEngine(TileProvider(disk),PreparedDisk(td),client)
            with MonkeyPatch.context() as patch:
                module=load_coordinator(patch);c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
                c._engine=engine;c._engine_lock=RLock();c._closed=False;c._generation=0
                if regional:
                    c._engine=None
                    def build():
                        engine.records={tuple(k):disk.read(tuple(k)) for k,_ in tiles}
                        return engine
                    c._build=build
                c._last_input=None;c._last_calculated=monotonic();c.data={}
                c.count=people;c.slots=tuple(f'benchmark_{i+1}' for i in range(people))
                c.settings=dict(movement_m=5.,max_snap=100. if regional else 20.,car_gps_recovery_m=500.,max_area=region.get('area',tile_area(key))+1e-6,
                                optimization_tolerance=TOLERANCE,traffic_refresh_stationary=False)
                async def executor(fn,*args):return fn(*args)
                c.hass=SimpleNamespace(async_add_executor_job=executor,config=SimpleNamespace(path=lambda p:str(Path(td)/p)))
                from custom_components.meetup import slowlog
                timing={};mark=slowlog.Trace.mark
                def traced(self,phase):
                    mark(self,phase)
                    if phase in ('prepared_save','finalize') and 'proof_ready_seconds' not in timing:
                        timing['proof_ready_seconds']=time.perf_counter()-before
                    if phase=='finished':timing.update({k:v['seconds'] for k,v in self.phases.items()})
                patch.setattr(slowlog.Trace,'mark',traced)
                flags=tuple(traffic and m in ('car','taxi') for m in modes)
                for phase in PHASES:
                    points=data['moved'] if phase=='moved' else data['starts']
                    positions=tuple(Position(tuple(p),mode,5/3.6,a) for p,mode,a in zip(points,modes,region.get('accuracy',[5.]*people)))
                    c.snapshot=lambda:(positions,flags)
                    previous_run=client.run if client else None
                    previous_requests=previous_run.requests if previous_run else 0
                    timing.clear();before=time.perf_counter()
                    try:
                        result=asyncio.run(c._async_update_data());c.data=result
                        elapsed=time.perf_counter()-before
                        rows.append(dict(row(modes,traffic,phase,elapsed,result,
                                        (client.run.requests-(previous_requests if client.run is previous_run else 0)) if client else 0,result.get('loaded_tiles')),
                                        loaded_edges=len(engine.network.walk.edge_len) if engine.network is not None and engine.network.walk.edge_len else len(engine.network.car.edge_len) if engine.network is not None else 0,
                                        routing_seconds=elapsed-timing.get('sensitivity',0.),sensitivity_seconds=timing.get('sensitivity',0.),proof_ready_seconds=timing.get('proof_ready_seconds',elapsed),phases={k:v for k,v in timing.items() if k!='proof_ready_seconds'}))
                    except Exception as exc:
                        rows.append(dict(modes=modes,traffic=traffic,phase=phase,error=repr(exc)))
                    if regional:print('MODERN',json.dumps(rows[-1]),flush=True)
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--old',type=Path,required=True)
    parser.add_argument('--side',type=int,default=13)
    parser.add_argument('--people',type=int,nargs='+',choices=(2,3,4),default=[2,4])
    parser.add_argument('--legacy-worker',type=Path)
    parser.add_argument('--regional',action='store_true')
    parser.add_argument('--scenario',choices=('walking','car','car-traffic','taxi','taxi-traffic'))
    parser.add_argument('--spacing',type=float,default=140.)
    args=parser.parse_args()
    if args.legacy_worker:
        legacy_worker(args.old,args.side,args.people[0],args.legacy_worker,args.regional,args.spacing,args.scenario);return
    errors=0
    for people in args.people:
        with tempfile.TemporaryDirectory() as td:
            output=Path(td)/'fixture.json'
            command=[sys.executable,__file__,'--old',str(args.old.resolve()),'--side',str(args.side),
                     '--people',str(people),'--legacy-worker',str(output),'--spacing',str(args.spacing)]
            if args.regional:command.append('--regional')
            if args.scenario:command.extend(('--scenario',args.scenario))
            subprocess.run(command,check=True)
            data=json.loads(output.read_text());region=data.get('region',{})
            if region:print('REGIONAL',json.dumps({k:v for k,v in region.items() if k not in ('tiles','starts','moved','features')}),flush=True)
            new=modern(data,people,args.scenario)
            for old,current in zip(data['rows'],new,strict=True):
                assert tuple(old['modes'])==current['modes'] and old['traffic']==current['traffic'] and old['phase']==current['phase']
                comparable=old.get('certified') and current.get('certified')
                ratio=old['seconds']/current['seconds'] if comparable and current['seconds'] else None
                proof_ratio=old.get('proof_ready_seconds',old.get('routing_seconds',0.))/current['proof_ready_seconds'] if comparable and current.get('proof_ready_seconds') else None
                errors+=int('error' in old or 'error' in current)
                print('PAIRED',json.dumps(dict(people=people,legacy=old,modern=current,reported_certificate_speedup=ratio,proof_ready_speedup=proof_ratio)),flush=True)
    if errors:raise SystemExit(f'{errors} paired benchmark rows failed')


if __name__=='__main__':main()
