"""Diagnostic only: paired historical case with immutable OSM and vector traffic."""
import argparse
import hashlib
import json
import pickle
import sys
import tempfile
import time
from pathlib import Path

def digest(value):
    return hashlib.sha256(pickle.dumps(value, protocol=4)).hexdigest()

def imports(root):
    sys.path[:0]=[str(root),str(root/'tests'),str(root/'scripts')]

def prepare(a):
    imports(a.root)
    from custom_components.meetup.pbf import PBFIndex
    from custom_components.meetup.tile_grid import tile_bbox,point_tile
    from custom_components.meetup.tiles import TileRecord
    from simulated_traffic import random_features
    case=None;keys=set();fingerprints={};counts=[]
    for directory in a.logs:
        replay=json.loads((directory/'replay.json').read_text())
        entry=replay['results'][0]
        c=entry['case']
        assert c['seed']==4807693071912540 and c['case']==5,c
        assert case is None or case==c
        case=c
        local=set()
        reports=list(directory.rglob('meetup-*.json'))
        assert reports,'missing historical flightlogs'
        for path in reports:
            log=json.loads(path.read_text())
            assert not log['meta']['dropped_events'],'truncated flightlog'
            for item in log['inputs']['loaded_tiles']:
                k=tuple(item['key']);local.add(k)
                prior=fingerprints.setdefault(k,item['fingerprint'])
                assert prior==item['fingerprint'],k
            for event in log['timeline']:
                if event['kind']=='tile_batch':local.update(map(tuple,event['keys']))
        local.update(point_tile(tuple(p)) for p in case['points']+case['moved'])
        counts.append(len(local));keys.update(local)
    index=PBFIndex(a.pbf,a.pbf.with_suffix('.sqlite'));index.build()
    boxes={tile_bbox(k):k for k in sorted(keys)}
    records=[];unavailable=[]
    for box,raw,_ in index.tile_many(boxes):
        k=boxes[box]
        if raw is None or isinstance(raw,ValueError):
            unavailable.append(k);continue
        row=TileRecord(k,tuple(raw),0.,'frozen')
        if k in fingerprints:assert row.fingerprint.hex()==fingerprints[k],k
        records.append((k,row.elements))
    assert set(fingerprints)<=dict(records).keys()
    assert len(records)>=max(max(row['loaded_tiles'] for row in json.loads((d/'replay.json').read_text())['results'][0]['rows']) for d in a.logs)
    snapshot={('vector',(13,k[1],k[0])):random_features(raw,k,case['traffic_seed']) for k,raw in records}
    meta=dict(case=case,requested_counts=counts,osm_tiles=len(records),unavailable_tiles=unavailable,
              traffic_tiles=len(snapshot),traffic_features=sum(map(len,snapshot.values())),
              osm_sha256=digest(records),traffic_sha256=digest(tuple(sorted(snapshot.items()))))
    a.output.write_bytes(pickle.dumps((case,records,snapshot,meta),protocol=4))
    a.output.with_suffix('.json').write_text(json.dumps(meta,indent=2))
    print('FROZEN_INPUT',json.dumps(meta),flush=True)

def worker(a):
    imports(a.root)
    from custom_components.meetup.search import SearchEngine
    from custom_components.meetup.tiles import TileRecord,TileDisk,TileProvider
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from custom_components.meetup.traffic.matching import Matcher,TrafficCostView
    from test_traffic import FakeRun
    from compare_legacy import real_route_audit
    from pytest import MonkeyPatch
    from test_coordinator_performance import load_coordinator
    case,records,snapshot,meta=pickle.loads(a.fixture.read_bytes())
    assert digest(records)==meta['osm_sha256']
    assert digest(tuple(sorted(snapshot.items())))==meta['traffic_sha256']
    class FrozenClient:
        strategy='vector';zoom=13
        def begin(self):
            self.run=FakeRun();self.run.snapshot.update(snapshot);return self.run
        def fetch(self,*args,**kwargs):raise AssertionError('traffic must not change')
    rows=[]
    with tempfile.TemporaryDirectory() as td, MonkeyPatch.context() as patch:
        module=load_coordinator(patch)
        coordinator=module.MeetingCoordinator.__new__(module.MeetingCoordinator)
        coordinator.data={}
        client=FrozenClient()
        engine=SearchEngine(TileProvider(TileDisk(td)),PreparedDisk(td),client)
        engine.records={k:TileRecord(k,raw,time.time(),'frozen') for k,raw in records}
        original=engine._acquire
        def acquire(keys,**kwargs):
            assert not tuple(keys),'map must not change'
            return original((),**kwargs)
        engine._acquire=acquire
        flags=tuple(case['traffic_flags'])
        for phase,points in [('cold',case['points']),('unchanged',case['points']),('moved',case['moved']),('restored',case['points'])]:
            positions=tuple(Position(tuple(p),mode,speed/3.6,acc,i==case['zone_index'])
                for i,(p,mode,speed,acc) in enumerate(zip(points,case['modes'],case['walking_kmh'],case['accuracy_m'])))
            progress=[];start=time.perf_counter()
            result=engine.calculate(positions,flags,radius=100.,car_recovery=500.,target_recovery=500.,
                max_area=600.,tolerance=10.,cache_only=True,traffic_cache_only=True,max_extensions=0,
                source_ids=tuple('benchmark_'+str(i+1) for i in range(len(positions))),
                on_progress=lambda r:progress.append((time.perf_counter()-start,r.get('travel_seconds'))))
            elapsed=time.perf_counter()-start
            # Audit the real coordinator publication envelope, not the raw engine dict.
            result=coordinator._snapshot_data(result,(positions,flags))
            coordinator.data=result
            assert digest([(k,r.elements) for k,r in engine.records.items()])==meta['osm_sha256']
            assert client.run.snapshot==snapshot and client.run.requests==0
            audit=real_route_audit(result,positions,engine)
            row=dict(phase=phase,seconds=elapsed,first_progress=progress[0] if progress else None,
                eta=result.get('travel_seconds'),individual_seconds=result.get('individual_seconds'),
                point=[result.get('latitude'),result.get('longitude')],status=result.get('status'),
                certified=result.get('within_tolerance'),traffic_incomplete=result.get('traffic_data_incomplete'),
                traffic_reason=result.get('traffic_reason'),map_reason=result.get('map_reason'),
                graph=result.get('graph_evidence'),osm_tiles=len(engine.records),traffic_tiles=len(client.run.snapshot),
                walk_edges=len(engine.network.walk.edge_len),car_arcs=len(engine.network.car.arc_edge),
                **{k:v for k,v in audit.items() if k!='map_reason'})
            rows.append(row);print('FROZEN_RESULT',json.dumps(row),flush=True)
            a.output.write_text(json.dumps(dict(input=meta,rows=rows),indent=2))
            assert result.get('route_available') and not audit['audit_errors'],row
            assert result.get('map_reason')!='map_time_limit',row
        # Independently re-match the fixed payload on the fixed graph, outside measurement.
        network=engine.network;matcher=Matcher(network,zoom=13,strategy='vector')
        evidence=matcher.bulk(client.begin())
        nominal=TrafficCostView(network.car,evidence,'nominal')
        identity=tuple(matcher.road_key(i) for i in range(len(network.car.arc_edge)))
        matched=dict(graph_sha256=digest(identity),observations_sha256=digest((tuple(sorted(evidence.items())),evidence.covered)),
            nominal_cost_sha256=digest((tuple(nominal.costs),tuple(sorted(nominal.pieces.items())))),
            known_arcs=sum(nominal.complete((i,)) for i in range(len(identity))),arcs=len(identity))
        print('FROZEN_MATCHED',json.dumps(matched),flush=True)
    a.output.write_text(json.dumps(dict(input=meta,rows=rows,matched=matched),indent=2))

def compare(a):
    old,new=(json.loads(p.read_text()) for p in a.results)
    assert old['input']==new['input'] and old['matched']==new['matched'],(old['matched'],new['matched'])
    rows=[]
    for x,y in zip(old['rows'],new['rows'],strict=True):
        assert x['phase']==y['phase']
        assert all(x[k]==y[k] for k in ('graph','osm_tiles','traffic_tiles','walk_edges','car_arcs'))
        row=dict(phase=x['phase'],old_eta=x['eta'],new_eta=y['eta'],eta_delta=y['eta']-x['eta'],
            old_seconds=x['seconds'],new_seconds=y['seconds'],old_point=x['point'],new_point=y['point'],
            old_status=x['status'],new_status=y['status'])
        rows.append(row);print('FROZEN_COMPARE',json.dumps(row),flush=True)
    a.output.write_text(json.dumps(dict(input=old['input'],matched=old['matched'],rows=rows),indent=2))
    print('FROZEN_VERIFIED identical map, traffic payload, matched observations and nominal cost vector',flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=('prepare','worker','compare'))
    p.add_argument('--root',type=Path);p.add_argument('--pbf',type=Path)
    p.add_argument('--logs',type=Path,nargs='+');p.add_argument('--fixture',type=Path)
    p.add_argument('--results',type=Path,nargs=2);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();globals()[a.mode](a)
