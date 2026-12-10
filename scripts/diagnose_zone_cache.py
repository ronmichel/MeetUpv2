"""Reproduce the zone regression; isolate the stationary cache decision."""
import json,sys,time
from pathlib import Path
from unittest.mock import patch
from cleanup_ablation import bench
from replay_oberbayern import replay
from custom_components.meetup import search
from custom_components.meetup.pbf import PBFIndex

def main(pbf,fixture,out):
    PBFIndex(pbf,pbf.with_suffix('.sqlite')).build()
    entry=next(x for x in json.loads(fixture.read_text())['cases'] if x['case']['case']==10)
    c=entry['case']
    assert (c['seed'],c['traffic_seed'])==(202612102521,8533109970638150577)
    final=search._SearchRun._finalize
    def variant(name,force):
        root=out/name;root.mkdir()
        reports=[]
        def finish(self):
            before=dict(pending=self.pending,reason=self.reason,optional_stop=self.optional_stop,
                        tiles=len(self.engine.records),area=self.coverage.area,
                        deadline_remaining=self.expansion_deadline-time.monotonic(),
                        current_eta=self.result.seconds if self.result else None,
                        candidates=[dict(eta=w.result.seconds,rank=list(self.rank(w)),incomplete=w.traffic.incomplete if w.traffic else None,
                                         source_roots=[[dict(edge=a.edge,meters=a.meters) for a in s.roots] for s in w.sources])
                                    for w in self.routes.values()])
            data=final(self)
            original_pending=data.get('search_pending')
            # Diagnostic only: force a second refresh on exactly the original
            # coordinates if the first result is not globally proven.
            if force and not reports and data.get('route_available') and not data.get('within_tolerance'):
                data=dict(data,search_pending=True)
            reports.append(dict(before=before,original_pending=original_pending,returned_pending=data.get('search_pending'),
                                eta=data.get('travel_seconds'),map_reason=data.get('map_reason'),traffic_reason=data.get('traffic_reason'),
                                target_snap_sealed=data.get('target_snap_sealed'),snap_covered=data.get('snap_covered'),
                                traffic_incomplete=data.get('traffic_data_incomplete'),target_parking_walk_meters=data.get('target_parking_walk_meters'),
                                roots=[[dict(edge=a.edge,meters=a.meters,point=a.point) for a in s.roots] for s in self.sources]))
            print('ZONE_FINAL',json.dumps(dict(variant=name,call=len(reports),**reports[-1]),default=str),flush=True)
            return data
        original=bench.modern
        def only_two(data,*args,**kwargs):
            data=dict(data,position_phases={k:v for k,v in data['position_phases'].items() if k in ('cold','unchanged')})
            return original(data,*args,**kwargs)
        # Direct benchmark with the original fixture and production deadlines.
        # Avoid replay's mandatory four-phase assertion: compare only the two
        # phases relevant to the stationary cache.
        from custom_components.meetup.tile_grid import point_tile
        points=c['points'];modes=tuple(c['modes']);flags=c['traffic_flags']
        data=dict(raw=None,key=point_tile(points[0]),feature=points[:2],starts=points,cold_pbf=str(pbf),
                  audit_routes=True,walking_speeds=c['walking_kmh'],traffic_seed=c['traffic_seed'],traffic_flags=flags,
                  flight_directory=str(root/'flight'),zone_indices=(c['zone_index'],),
                  position_phases=dict(cold=points,unchanged=points),
                  region=dict(tiles=[],area=600.,goal='fixed',accuracy=c['accuracy_m']))
        with patch.object(search._SearchRun,'_finalize',finish),patch.object(bench,'cases',lambda *a,**kw:iter(((modes,any(flags)),))):
            rows=bench.modern(data,c['people'])
        assert len(rows)==2 and not any(r.get('error') for r in rows),rows
        return dict(rows=rows,finalize=reports)
    report=dict(seed=c['seed'],case=c['case'],traffic_seed=c['traffic_seed'],baseline=variant('baseline',False),forced_refresh=variant('forced_refresh',True))
    print('ZONE_CACHE_DIAGNOSIS',json.dumps(report,default=str),flush=True)
    (out/'zone-diagnosis.json').write_text(json.dumps(report,default=str,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
