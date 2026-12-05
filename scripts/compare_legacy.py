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


def cases(people):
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
                traffic_requests=requests,loaded_tiles=tiles)


def legacy_worker(old,side,people,output):
    sys.path[:0]=[str(old/'scripts'),str(old/'tests')]
    from benchmark_full_refresh import grid,record,get_coordinator,CoordinatorProximityTests,init_modes,KEY
    from test_traffic import FakeClient,Feature
    from tile_test.tile_grid import xyz
    raw,starts,moved=grid(side,12.,people)
    # Both versions receive the same speed observation on one directed road.
    nodes={x['id']:(x['lat'],x['lon']) for x in raw['elements'] if x['type']=='node'}
    start_node=min(nodes,key=lambda i:sum((a-b)**2 for a,b in zip(nodes[i],starts[0])))
    edge=next(x['nodes'] for x in raw['elements'] if x['type']=='way' and start_node in x['nodes'])
    feature=tuple(nodes[i] for i in edge)
    if edge[0]!=start_node:feature=feature[::-1]
    rows=[]
    async def run():
        for modes,traffic in cases(people):
            with tempfile.TemporaryDirectory() as td:
                points=list(starts)
                c=init_modes(CoordinatorProximityTests().coordinator(td,points,[5.]*people,raw),people)
                c.trackers=[f'benchmark_{i+1}' for i in range(people)]
                c.settings.update(max_area=0,max_snap=20,car_gps_recovery_m=500,
                                  optimization_tolerance=TOLERANCE,movement=5,traffic_strategy='vector')
                for i,tracker in enumerate(c.trackers):
                    c.settings[f'tracker_{i+1}']=tracker;c.settings[f'speed_{i+1}']=5.
                    c.set_travel_mode(i,modes[i])
                    if traffic and modes[i] in ('car','taxi'):c.set_traffic(i,True)
                if traffic:c.traffic_client=FakeClient({('vector',xyz(feature[0])):(Feature(feature,'residential',.5,15.,False,True),)})
                c.tile_disk.write(KEY,record(KEY,raw['elements'],when=time.time()))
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
                    timing.clear();before=time.perf_counter()
                    try:
                        result=await c._calculate()
                        elapsed=time.perf_counter()-before
                        rows.append(dict(row(modes,traffic,phase,elapsed,result,
                                    len(c.traffic_client.calls) if traffic else 0,1),
                                    routing_seconds=elapsed-timing.get('sensitivity_seconds',0.),**timing))
                    except Exception as exc:
                        rows.append(dict(modes=modes,traffic=traffic,phase=phase,error=repr(exc)))
    asyncio.run(run())
    output.write_text(json.dumps(dict(raw=raw,starts=starts,moved=moved,key=KEY,feature=feature,rows=rows)))


def modern(data,people):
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
    key=tuple(data['key']);rows=[]
    for modes,traffic in cases(people):
        with tempfile.TemporaryDirectory() as td:
            disk=TileDisk(td);disk.write(TileRecord(key,tuple(data['raw']['elements']),time.time(),'benchmark'))
            feature=tuple(map(tuple,data['feature']))
            client=FakeClient((Feature(feature,'residential',.5,15.,False),)) if traffic else None
            engine=SearchEngine(TileProvider(disk),PreparedDisk(td),client)
            with MonkeyPatch.context() as patch:
                module=load_coordinator(patch);c=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
                c._engine=engine;c._engine_lock=RLock();c._closed=False;c._generation=0
                c._last_input=None;c._last_calculated=monotonic();c.data={}
                c.count=people;c.slots=tuple(f'benchmark_{i+1}' for i in range(people))
                c.settings=dict(movement_m=5.,max_snap=20.,car_gps_recovery_m=500.,max_area=tile_area(key),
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
                    positions=tuple(Position(tuple(p),mode,5/3.6,5.) for p,mode in zip(points,modes))
                    c.snapshot=lambda:(positions,flags)
                    timing.clear();before=time.perf_counter()
                    try:
                        result=asyncio.run(c._async_update_data());c.data=result
                        elapsed=time.perf_counter()-before
                        rows.append(dict(row(modes,traffic,phase,elapsed,result,
                                        client.run.requests if client else 0,result.get('loaded_tiles')),
                                        routing_seconds=elapsed-timing.get('sensitivity',0.),sensitivity_seconds=timing.get('sensitivity',0.),proof_ready_seconds=timing.get('proof_ready_seconds',elapsed),phases={k:v for k,v in timing.items() if k!='proof_ready_seconds'}))
                    except Exception as exc:
                        rows.append(dict(modes=modes,traffic=traffic,phase=phase,error=repr(exc)))
    return rows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--old',type=Path,required=True)
    parser.add_argument('--side',type=int,default=13)
    parser.add_argument('--people',type=int,nargs='+',choices=(2,3,4),default=[2,4])
    parser.add_argument('--legacy-worker',type=Path)
    args=parser.parse_args()
    if args.legacy_worker:
        legacy_worker(args.old,args.side,args.people[0],args.legacy_worker);return
    errors=0
    for people in args.people:
        with tempfile.TemporaryDirectory() as td:
            output=Path(td)/'fixture.json'
            subprocess.run([sys.executable,__file__,'--old',str(args.old.resolve()),'--side',str(args.side),
                            '--people',str(people),'--legacy-worker',str(output)],check=True)
            data=json.loads(output.read_text());new=modern(data,people)
            for old,current in zip(data['rows'],new,strict=True):
                assert tuple(old['modes'])==current['modes'] and old['traffic']==current['traffic'] and old['phase']==current['phase']
                comparable=old.get('certified') and current.get('certified')
                ratio=old['seconds']/current['seconds'] if comparable and current['seconds'] else None
                proof_ratio=old.get('proof_ready_seconds',old.get('routing_seconds',0.))/current['proof_ready_seconds'] if comparable and current.get('proof_ready_seconds') else None
                errors+=int('error' in old or 'error' in current)
                print('PAIRED',json.dumps(dict(people=people,legacy=old,modern=current,reported_certificate_speedup=ratio,proof_ready_speedup=proof_ratio)),flush=True)
    if errors:raise SystemExit(f'{errors} paired benchmark rows failed')


if __name__=='__main__':main()
