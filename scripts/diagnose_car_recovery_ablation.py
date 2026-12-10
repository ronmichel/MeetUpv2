"""Diagnostic only: compare exact car recovery hypotheses under one pinned traffic domain."""
import json,sys,time
from pathlib import Path
from dataclasses import replace
from math import inf,isfinite
from unittest.mock import patch
from cleanup_ablation import bench
from replay_oberbayern import replay
from custom_components.meetup import search
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.traffic.scheduler import revalidate_witness

class Done(BaseException):pass

def main(pbf,fixture,out):
    PBFIndex(pbf,pbf.with_suffix('.sqlite')).build()
    entry=next(x for x in json.loads(fixture.read_text())['cases'] if x['case']['case']==1)
    assert (entry['case']['seed'],entry['case']['traffic_seed'])==(202612102521,7239241596824218478)
    original=search.SearchEngine._last_resort
    recover=search._SearchRun._recover_closed_traffic
    active=[]
    def wrapper(self,*a,**kw):
        active.append(self)
        try:return recover(self,*a,**kw)
        finally:active.pop()
    def probe(self,sources,target,coverage,cancel,radius,**kw):
        if not active or target is not None or len(sources)!=2 or any(s.mode!='car' for s in sources) or not kw.get('cost_views'):
            return original(self,sources,target,coverage,cancel,radius,**kw)
        run=active[-1];views=kw['cost_views'];seed=kw.get('seed_point')
        closed=frozenset(a for a,o in run.traffic.observations.items() if o.state=='closed' or any(n==inf for _,_,_,n,_ in o.pieces))
        assert seed is not None
        def describe(ss,rr,elapsed):
            tr=revalidate_witness(self.network,ss,target,run.enabled,replace(run.traffic,nominal=rr,reason='optimality_unproven'),run.session,self.client,frozenset(run.session.run.snapshot),run.external_cancel) if rr else None
            return dict(seconds=elapsed,eta=rr.seconds if rr else None,validated_eta=tr.nominal.seconds if tr else None,valid=tr is not None,
                        incomplete=tr.incomplete if tr else None,meeting=list(rr.point) if rr else None,
                        added=[[dict(edge=a.edge,meters=a.meters,point=a.point,fraction=a.fraction,seconds=a.seconds) for a in s.roots if a not in base.roots] for s,base in zip(ss,sources)],
                        individual=list(rr.individual_seconds) if rr else None)
        t=time.monotonic();ss,tt,rr=original(self,sources,target,coverage,cancel,radius,**kw)
        report={'local':describe(ss,rr,time.monotonic()-t)}
        t=time.monotonic()
        old=self._reverse_traffic_recovery(sources,target,views,closed,{},seed,run.external_cancel)
        r=search.solve(self.network,old,target,cancel=run.external_cancel,coverage=coverage,cost_views=views)
        report['reverse']=describe(old,r,time.monotonic()-t)
        t=time.monotonic()
        union=tuple(replace(search.extend_roots(a,tuple(x for x in b.roots if x not in a.roots)),free_radius=max(a.free_radius,b.free_radius)) for a,b in zip(ss,old))
        r=search.solve(self.network,union,target,cancel=run.external_cancel,coverage=coverage,cost_views=views)
        report['union']=describe(union,r,time.monotonic()-t)
        report.update(seed=entry['case']['seed'],case=1,traffic_seed=entry['case']['traffic_seed'],tiles=len(coverage.keys),observations=len(run.traffic.observations),closed=len(closed),pinned=len(run.session.run.snapshot),island=kw['island'][0] if kw.get('island') else None)
        print('CAR_RECOVERY_ABLATION',json.dumps(report,allow_nan=True),flush=True)
        (out/'car-recovery-ablation.json').write_text(json.dumps(report,indent=2))
        raise Done
    with patch.object(search._SearchRun,'_recover_closed_traffic',wrapper),patch.object(search.SearchEngine,'_last_resort',probe):
        try:replay(pbf,entry,out,entry['case']['traffic_seed'],availability_only=True)
        except Done:pass
    assert (out/'car-recovery-ablation.json').exists(),'No targeted traffic recovery reached'
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
