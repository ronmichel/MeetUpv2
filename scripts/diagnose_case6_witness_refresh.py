"""Diagnostic only: reprice the exact cold witness on unchanged GPS traffic."""
import json,sys
from pathlib import Path
from unittest.mock import patch
from math import isfinite
import compare_legacy as bench
sys.path[:0]=[str(bench.ROOT),str(bench.ROOT/'tests')]
from custom_components.meetup import search
from custom_components.meetup.traffic.scheduler import revalidate_witness
from custom_components.meetup.traffic.matching import Matcher,TrafficCostView,Evidence
from custom_components.meetup.tile_grid import point_tile,project
from custom_components.meetup.pbf import PBFIndex

class Done(BaseException):pass

def main(pbf,fixture,out):
    PBFIndex(pbf,pbf.with_suffix('.sqlite')).build()
    case=json.loads(fixture.read_text())['results'][0]['case']
    assert (case['seed'],case['case'],case['traffic_seed'])==(4832081269412540,2,6731936424760193808)
    cold={}
    final=search._SearchRun._finalize
    evaluate=search.evaluate
    def capture(self):
        data=final(self)
        if not cold and data.get('route_available'):
            cold.update(network=self.engine.network,records=self.engine._compiled_records,sources=self.sources,target=self.target,
                        result=self.result,traffic=self.traffic,snapshot=frozenset(self.session.run.snapshot),
                        positions=self.positions)
            print('COLD_WITNESS',json.dumps(dict(eta=self.result.seconds,tiles=len(self.engine.records),snapshot=len(cold['snapshot']))),flush=True)
        return data
    def inspect(network,sources,target,flags,client,**kw):
        if not cold or network is not cold['network'] or tuple(s.point for s in sources)!=tuple(s.point for s in cold['sources']):
            return evaluate(network,sources,target,flags,client,**kw)
        session=kw['session']
        orig=kw.get('precheck')
        def precheck(views,overlay):
            snapshot=frozenset(session.run.snapshot)
            old=cold['traffic']
            # No stale tile evidence is reused: observe on the current session.
            missing=cold['snapshot']-snapshot
            matcher=Matcher.shared(network,client)
            used={a for r in cold['result'].routes for a in r.arcs}
            observations=Evidence((a,matcher.observe(a,session.run)) for a in used)
            view=TrafficCostView(network.car,observations,'nominal')
            blocked=[];times=[]
            for i,(src,route) in enumerate(zip(cold['sources'],cold['result'].routes)):
                seconds=0.
                for mode,p,q,d,a in route.steps:
                    if mode=='walk':seconds+=d/src.walking_mps
                    elif mode=='car' and d>0:
                        if a in view.pieces:
                            c=network.car;u,v=c.point(c.arc_u[a]),c.point(c.arc_v[a])
                            l,r=project(p,u,v)[0],project(q,u,v)[0]
                            cost=view.cost(a,min(l,r),max(l,r))
                        else:cost=view.costs[a]*d/network.car.arc_len[a]
                        if not isfinite(cost):
                            blocked.append(dict(slot=i,arc=a,way=network.car.edge_way[network.car.arc_edge[a]],start=p,end=q,
                                                state=observations[a].state,pieces=observations[a].pieces))
                        seconds+=cost
                times.append(seconds if isfinite(seconds) else None)
            witness=revalidate_witness(network,cold['sources'],cold['target'],flags,old,session,client,cold['snapshot'])
            report=dict(cold_eta=cold['result'].seconds,old_snapshot=len(cold['snapshot']),new_snapshot=len(snapshot),
                        missing_old_tiles=len(missing),requests=session.run.requests,old_route_arcs=len(used),
                        new_blocked_steps=blocked,repriced_individual_seconds=times,valid=witness is not None,
                        repriced_eta=witness.nominal.seconds if witness else None,incomplete=witness.incomplete if witness else None)
            print('WITNESS_REFRESH',json.dumps(report,default=str),flush=True)
            (out/'witness-refresh.json').write_text(json.dumps(report,default=str,indent=2))
            raise Done
        kw['precheck']=precheck
        return evaluate(network,sources,target,flags,client,**kw)
    points=case['points']
    config=dict(raw=None,key=point_tile(points[0]),feature=points[:2],starts=points,cold_pbf=str(pbf),
                audit_routes=True,walking_speeds=case['walking_kmh'],traffic_seed=case['traffic_seed'],
                traffic_flags=case['traffic_flags'],flight_directory=str(out/'flight'),zone_indices=(),
                position_phases=dict(cold=points,unchanged=points),
                region=dict(tiles=[],area=600.,goal='free',accuracy=case['accuracy_m']))
    with patch.object(search._SearchRun,'_finalize',capture),patch.object(search,'evaluate',inspect),patch.object(bench,'cases',lambda *a,**kw:iter(((tuple(case['modes']),True),))):
        try:bench.modern(config,4)
        except Done:pass
    assert (out/'witness-refresh.json').exists()
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
