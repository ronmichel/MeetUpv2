"""Diagnostic only: isolate start and destination recovery on the exact four-tile graph."""
import json,sys,time
from pathlib import Path
from unittest.mock import patch
from cleanup_ablation import bench
from replay_oberbayern import replay
from custom_components.meetup import search
from custom_components.meetup.snapping import relax_source
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.tile_grid import distance

class Done(BaseException):pass

def main(pbf,fixture,out):
    PBFIndex(pbf,pbf.with_suffix('.sqlite')).build()
    entry=next(x for x in json.loads(fixture.read_text())['cases'] if x['case']['case']==9)
    c=entry['case']
    assert (c['seed'],c['traffic_seed'])==(202612100541,7039639036134656011)
    assert c['modes']==['walking','walking','stationary','car'] and not any(c['traffic_flags'])
    original=search.SearchEngine._static
    def inspect(self,positions,mobile,anchor,radius,recovery,target_recovery,coverage,cancel,*args,**kw):
        sources,target,result=original(self,positions,mobile,anchor,radius,recovery,target_recovery,coverage,cancel,*args,**kw)
        if result is None:return sources,target,result
        assert len(coverage.keys)==4, 'Expected first route on original four seed tiles'
        normal=tuple(self.source_memo[i][1] for i in mobile)
        initial_target=self.target_memo[1]
        broad=tuple(relax_source(self.network,self.guard,s,radius,recovery,positions[i].accuracy,'guarded') if s.mode=='walking' else s for i,s in zip(mobile,normal))
        def root_info(a,s=None):
            g=self.network.walk if a.graph=='walk' else self.network.car
            return dict(edge=a.edge,way=g.edge_way[a.edge],fraction=a.fraction,point=a.point,meters=a.meters,seconds=a.seconds,
                        guard_permits=self.guard.permits(s.point,a.point) if s else None)
        def describe(ss,tt,rr):
            if rr is None:return dict(found=False,counts=[len(s.roots) for s in ss])
            routes=[]
            for s,r in zip(ss,rr.routes):
                endpoints=[r.steps[0][1],r.steps[0][2]] if r.steps else [s.point]
                matched=[root_info(a,s) for a in s.roots if any(distance(a.point,p)<1e-4 for p in endpoints)]
                routes.append(dict(seconds=r.seconds,meters=r.meters,root_candidates=matched,first_steps=r.steps[:3],last_steps=r.steps[-3:]))
            return dict(found=True,eta=rr.seconds,counts=[len(s.roots) for s in ss],routes=routes,target_roots=len(tt.walk))
        def solve(ss,tt):
            return search.solve(self.network,ss,tt,coverage=coverage)
        result_rows={'production':describe(sources,target,result),
                     'all_guarded':describe(broad,target,solve(broad,target)),
                     'only_target_repaired':describe(normal,target,solve(normal,target)),
                     'only_walker2_guarded':describe((normal[0],broad[1],normal[2]),target,solve((normal[0],broad[1],normal[2]),target)),
                     'only_walker1_guarded':describe((broad[0],sources[1],sources[2]),target,solve((broad[0],sources[1],sources[2]),target))}
        individual=[]
        for i,s in enumerate(normal):
            if s.mode!='walking':continue
            for label,ss in [('normal',s),('guarded',broad[i]),('production',sources[i])]:
                for tlabel,tt in [('original',initial_target),('recovered',target)]:
                    rr=solve((ss,),tt)
                    individual.append(dict(slot=mobile[i],source=label,target=tlabel,**describe((ss,),tt,rr)))
        report=dict(seed=c['seed'],case=9,tiles=sorted(coverage.keys),normal_roots=[[root_info(a,s) for a in s.roots] for s in normal],
                    production_roots=[[root_info(a,s) for a in s.roots] for s in sources],
                    guarded_roots=[[root_info(a,s) for a in s.roots] for s in broad],
                    initial_target_roots=[root_info(a) for a in initial_target.walk],
                    recovered_target_roots=[root_info(a) for a in target.walk],variants=result_rows,individual=individual)
        (out/'walking-zone.json').write_text(json.dumps(report,indent=2))
        print('WALKING_ZONE_DIAGNOSIS',json.dumps(dict(variants=result_rows,individual=individual),default=str),flush=True)
        raise Done
    with patch.object(search.SearchEngine,'_static',inspect):
        try:replay(pbf,entry,out,c['traffic_seed'],availability_only=True)
        except Done:pass
    assert (out/'walking-zone.json').exists()
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
