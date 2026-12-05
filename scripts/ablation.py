"""Paired ablations of PR optimizations. No production feature switches.

Each job removes one coherent optimization from the same head in a temporary
checkout. Main is a separate whole-tree reference, not a compatible library.
Native tests detect regressions; timings are paired on the same runner.
"""
import argparse
import ast
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import tarfile
import tempfile
import time
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
BASE='099ce516a27fe4c2f32178a9344f892a43ef6314'
PKG='custom_components/meetup/'

# A replacement may preserve an interface introduced by another package.
# None of these temporary edits is committed to production.
def disable(root,group):
    def edit(path,old,new):
        p=root/PKG/path;s=p.read_text()
        if old not in s:raise ValueError(f'{group}: missing anchor in {path}: {old}')
        p.write_text(s.replace(old,new,1))
    def restore(path):
        (root/PKG/path).write_bytes(subprocess.check_output(['git','show',BASE+':'+PKG+path],cwd=ROOT))
    def original(path,name):
        p=root/PKG/path;s=p.read_text();base=subprocess.check_output(['git','show',BASE+':'+PKG+path],cwd=ROOT,text=True)
        def locate(code):
            tree=ast.parse(code)
            for part in name.split('.'):
                tree=next(n for n in tree.body if getattr(n,'name',None)==part)
            return min([tree.lineno]+[x.lineno for x in getattr(tree,'decorator_list',[])]),tree.end_lineno
        a,b=locate(s);c,d=locate(base)
        p.write_text(''.join(s.splitlines(True)[:a-1]+base.splitlines(True)[c-1:d]+s.splitlines(True)[b:]))
    if group=='append':
        edit('search.py','if self.network is not None and self.network.profile==profile and self.network.clean and old.keys()<=self.records.keys()', 'if False and self.network is not None and self.network.profile==profile and self.network.clean and old.keys()<=self.records.keys()')
    elif group=='profiles':
        edit('search.py',"profile='walk' if modes=={'walking'} else 'car' if anchor is None and modes=={'car'} else 'both'","profile='both'")
    elif group=='graph-build':
        edit('csr_graph.py','plain=turn_base is None and not rules and not blocked','plain=False')
        edit('csr_graph.py','f=way_direction(tuple(t.items()),mode==\'walk\')','f=directions(t,mode==\'walk\')')
        edit('csr_graph.py','if mode==\'walk\' and profile==\'both\' and road in ROADS:lengths[wid]=ds','if False:lengths[wid]=ds')
        edit('csr_graph.py',"vertices={} if start else [vector(graph.point(n)) for n in range(len(graph.osm_id))] if hasattr(graph,'osm_id') else None","vertices=None")
    elif group=='prepared':
        original('prepared.py','encode')
        original('prepared.py','decode')
    elif group=='connector':
        restore('connector.py')
        edit('connector.py','def __init__(self,network):','def __init__(self,network,previous=None):')
    elif group=='overlay':
        for name in ('arc_cost','stop','reverse_turns','turns'):original('csr_overlay.py','TransferOverlay.'+name)
        edit('csr_overlay.py','return c.arc_v[a] if a<len(c.arc_edge) else self.c_pieces[a-len(c.arc_edge)][2]','return self.arc(a)[2]')
    elif group=='open-index':
        original('bounds.py','OpenIndex.build')
        edit('bounds.py','def build(cls,network,coverage):','def build(cls,network,coverage,previous=None):')
    elif group=='snap-cache':
        edit('search.py','memo=self.source_memo.get(i)','memo=None')
        edit('search.py','if self.target_memo is None or self.target_memo[0]!=target_key:','if True:')
        # Exhaustive nearest is the independent reference, same acceptance.
        edit('csr_graph.py','if self.root<0:return None\n        v=vector(p);best=None;key=None;limit=r;heap=[];visits=0','''best=None;key=None
        for e,f,q,d in self.radius(p,r,cancel):
            for hit in ((e,f,q,d),) if accept(e,q) else fallback(e) if fallback is not None else ():
                k=rank(*hit) if rank else (hit[3],hit[0],hit[1])
                if key is None or k<key:key=k;best=hit
        return best
        if self.root<0:return None
        v=vector(p);best=None;key=None;limit=r;heap=[];visits=0''')
    elif group=='geo-cache':
        for path,anchor in [('bounds.py','@lru_cache(maxsize=4)\ndef _geographic_frontier'),('search.py','@lru_cache(maxsize=4096)\ndef _tile_ball'),('tile_grid.py','@lru_cache(maxsize=4096)\ndef tile_area'),('tile_grid.py','    @lru_cache(maxsize=128)\n    def clearance')]:
            edit(path,anchor,anchor.split('\n')[1])
    elif group=='projection':
        original('tile_grid.py','project')
        edit('tile_grid.py','def project(p,a,b):','def project(p,a,b,*,length=None,pv=None):')
    elif group=='dense':
        edit('solver.py','    if not fixed and not _proof_boarding and _weights is None and _overlay is None and geometric and use_grid and _simple_free_eligible(network,sources,views):','    if False:')
        edit('uncertainty.py','dense=_simple_free_eligible(network,sources,views)','dense=False')
    elif group=='dense-repair':
        edit('solver.py','        changed=()\n        if prior is not None and costs is not None','        prior=None\n        changed=()\n        if prior is not None and costs is not None')
    elif group=='dense-cache':
        edit('solver.py','reuse=reuse and capacity>0','reuse=False')
    elif group=='resume':
        edit('solver.py','memo=cache.get(role) if cacheable else None','memo=None')
        edit('solver.py',"previous=getattr(network,'_free_witness',None) if warm_static else None",'previous=None')
    elif group=='reverse':
        # Compare actual fixed routing to the reverse batches on the same
        # paid roots, restrictions, and traffic; no changed snap policy.
        p=root/PKG/'solver.py';s=p.read_text();tree=ast.parse(s)
        for n in reversed(tree.body):
            if getattr(n,'name','') not in ('fixed_car_batch','fixed_taxi_batch'):continue
            lines=s.splitlines(True);first=n.body[0].lineno-1
            s=''.join(lines[:first])+"""    return tuple(r.seconds if r else inf for src in sources
                 for r in (solve(network,(src,),target,cost_views=(view,),cancel=cancel),))
"""+''.join(lines[n.end_lineno:])
        p.write_text(s)
    elif group=='reverse-rank':
        edit('solver.py','if required and self.rank is None and len(self.overlay.network.car.arc_edge)>=1000:','if False:')
    elif group=='forward-proof':
        edit('bounds.py','forward=result.forward if static_proof else ()','forward=()')
    elif group=='bound-shortcuts':
        edit('bounds.py','physical_ready=sealed and static_proof and air>=U-tolerance-1e-8 and air<=U+1e-7','physical_ready=False')
        edit('bounds.py','coarse_ready=bool(coarse and max(min(t,c) for t,c in zip(result.individual_seconds,coarse))>=U-tolerance-1e-8)','coarse_ready=False')
    elif group=='traffic-memo':
        edit('traffic/scheduler.py',"previous=getattr(network,'_traffic_solve_memo',None)",'previous=None')
        edit('traffic/scheduler.py','prior=witnesses.get(role)','prior=None')
    elif group=='traffic-witness':
        edit('traffic/scheduler.py','        v=next((v for v in vs if v is not None),None)','        return False\n        v=next((v for v in vs if v is not None),None)')
        edit('traffic/scheduler.py','    return result is not None and result.group_lower is None and all(','    return False and result is not None and result.group_lower is None and all(')
    elif group=='matcher':
        edit('traffic/matching.py','other.observations=self.observations.copy()','other.observations.clear()')
    elif group=='pbf-cache':
        original('pbf.py','PBFIndex.covers')
    elif group=='disk-batch':
        restore('tiles.py')
    elif group=='overpass':
        restore('overpass.py');restore('config_flow.py')
    elif group=='sensitivity':
        edit('uncertainty.py','dense=_simple_free_eligible(network,sources,views)','dense=False')
    elif group=='map-scheduling':
        edit('search.py','if result and not mandatory:\n                lower=','if False:\n                lower=')
    elif group=='access':
        # User-defined access policy is a correctness comparison, not a
        # candidate for automatic removal. Revert compatible OSM rules.
        for name in ('accessible','blocked_node','directions','car_restriction'):
            original('csr_graph.py',name)
    elif group=='presentation':
        restore('presentation.py');restore('coordinator.py')
    else:raise ValueError(group)


# Every changed production module has a comparison or a correctness gate.
# Coupled API/model changes are compared as a unit against Main, not by
# constructing an invalid mixture of old and new routing models.
GROUPS={
    'main':('manifest.json','snapping.py','zone_approach.py','ride_adapter.py','solver.py','bounds.py','search.py','tile_grid.py','traffic/scheduler.py','uncertainty.py'),
    'append':('search.py','csr_graph.py','connector.py','bounds.py','traffic/matching.py'),
    'profiles':('search.py','csr_graph.py','prepared.py'),
    'graph-build':('csr_graph.py',), 'prepared':('prepared.py',), 'connector':('connector.py',),
    'overlay':('csr_overlay.py',), 'open-index':('bounds.py',), 'snap-cache':('search.py','snapping.py','csr_graph.py'),
    'geo-cache':('bounds.py','search.py','tile_grid.py'), 'projection':('tile_grid.py',),
    'dense':('solver.py','uncertainty.py'), 'dense-repair':('solver.py',), 'dense-cache':('solver.py',),
    'resume':('solver.py',), 'reverse':('solver.py','zone_approach.py','uncertainty.py'), 'reverse-rank':('solver.py',),
    'forward-proof':('bounds.py','solver.py'), 'bound-shortcuts':('bounds.py',),
    'traffic-memo':('traffic/scheduler.py',), 'traffic-witness':('traffic/scheduler.py','search.py'),
    'matcher':('traffic/matching.py','csr_graph.py'), 'pbf-cache':('pbf.py',), 'disk-batch':('tiles.py',),
    'overpass':('overpass.py','config_flow.py'), 'sensitivity':('uncertainty.py',),
    'map-scheduling':('search.py',), 'access':('csr_graph.py','overpass.py','pbf.py'), 'presentation':('presentation.py','coordinator.py'),
}
INFRA={'append','graph-build','prepared','connector','open-index','snap-cache','geo-cache','projection','matcher','pbf-cache','disk-batch','overpass'}


def fixture(side,goal):
    sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
    from test_core import xy,osm
    from custom_components.meetup.tile_grid import point_tile,tile_area,destination
    spacing=125;points=[xy(j*spacing,i*spacing) for i in range(side) for j in range(side)]
    ways=[((i*side+j+1,b),{'maxspeed':str(50 if (i+j)%7==0 else 30)}) for i in range(side) for j in range(side)
          for b in ([i*side+j+2] if j+1<side else [])+([i*side+j+side+1] if i+1<side else [])]
    raw=osm(points,ways);tiles={};keys=[point_tile(p) for p in points];features=[]
    for w in raw[len(points):]:
        a,b=w['nodes'];y,x=keys[a-1];v,u=keys[b-1]
        for iy in range(min(y,v),max(y,v)+1):
            for ix in range(min(x,u),max(x,u)+1):
                bucket=tiles.setdefault((iy,ix),{})
                for n in (raw[a-1],raw[b-1],w):bucket[n['type'],n['id']]=n
        if a%97==0:features.append((points[a-1],points[b-1],'residential',15.))
    lo=side//5;hi=side-1-lo
    starts=[points[i*side+j] for i,j in ((lo,lo),(lo,hi),(hi,hi))]
    moved=[destination(starts[0],65.,35.),*starts[1:]]
    return dict(raw={'elements':raw},key=keys[0],feature=points[:2],starts=starts,moved=moved,
                region=dict(tiles=[[k,list(v.values())] for k,v in sorted(tiles.items())],area=sum(map(tile_area,tiles)),
                            features=features,goal=goal,accuracy=[12.,12.,0. if goal=='fixed' else 12.],requested_route_km=5.))


def worker(root,fixture_file,output,group):
    # Same benchmark harness in both trees; production imports come only
    # from that tree. Use its own compatible HA test stubs.
    sys.path[:0]=[str(root),str(root/'tests')]
    import compare_legacy as bench
    bench.ROOT=root
    data=json.loads(fixture_file.read_text())
    rows=bench.modern(data,3)
    output.write_text(json.dumps(rows))


def archive(ref,path):
    path.mkdir()
    with tempfile.TemporaryFile() as f:
        subprocess.run(['git','archive',ref],cwd=ROOT,stdout=f,check=True)
        f.seek(0)
        with tarfile.open(fileobj=f) as tar:tar.extractall(path,filter='data')


def suite(root,output):
    run=subprocess.run([sys.executable,'-m','pytest','-q','--junitxml='+str(output)],cwd=root)
    failures=[]
    if output.exists():
        for case in ET.parse(output).iter('testcase'):
            if case.find('failure') is not None or case.find('error') is not None:failures.append(case.get('classname')+'::'+case.get('name'))
    return dict(exit=run.returncode,failures=failures)


def compare(group,runs):
    # Pair by mode, traffic, and refresh phase, then use per-case medians.
    def key(r):return tuple(r['modes']),r['traffic'],r['phase']
    left,right=([dict((key(r),r) for r in trial) for trial in runs[k]] for k in ('head','ablated'))
    for k in left[0]:
        a=[r[k] for r in left];b=[r[k] for r in right]
        if any('error' in r for r in a+b):
            print('ABLATION_ERROR',json.dumps(dict(group=group,case=k,head=a,ablated=b)),flush=True);continue
        quality=lambda r:(r.get('eta') is not None and r.get('route_geometry_present'),r.get('certified'),r.get('uncertainty_status')=='estimated')
        print('ABLATION_CASE',json.dumps(dict(group=group,case=k,head=statistics.median(r['seconds'] for r in a),
              ablated=statistics.median(r['seconds'] for r in b),head_routing=statistics.median(r['routing_seconds'] for r in a),
              ablated_routing=statistics.median(r['routing_seconds'] for r in b),head_quality=[quality(r) for r in a],
              ablated_quality=[quality(r) for r in b],head_eta=[r.get('eta') for r in a],ablated_eta=[r.get('eta') for r in b],
              head_phases=[r.get('phases') for r in a],ablated_phases=[r.get('phases') for r in b])),flush=True)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('group',choices=GROUPS)
    parser.add_argument('--worker',nargs=3,type=Path)
    parser.add_argument('--output',type=Path,default=Path('ablation-results.json'))
    parser.add_argument('--repeat',type=int,default=3)
    args=parser.parse_args()
    if args.worker:worker(*args.worker,args.group);return
    changed=subprocess.check_output(['git','diff','--name-only',BASE,'HEAD','--',PKG],cwd=ROOT,text=True).splitlines()
    missing=set(changed)-{PKG+p for paths in GROUPS.values() for p in paths}
    if missing:raise ValueError(f'unassigned production changes: {missing}')
    with tempfile.TemporaryDirectory() as td:
        tmp=Path(td);head=tmp/'head';other=tmp/'ablated'
        archive('HEAD',head);archive(BASE if args.group=='main' else 'HEAD',other)
        if args.group!='main':disable(other,args.group)
        baseline=suite(head,tmp/'head.xml');ablation=suite(other,tmp/'ablated.xml')
        print('ABLATION_TESTS',json.dumps(dict(group=args.group,head=baseline,ablated=ablation)),flush=True)
        runs={'head':[],'ablated':[]}
        for goal in ('fixed','free'):
            data=tmp/'fixture.json';data.write_text(json.dumps(fixture(41 if args.group in INFRA else 81,goal)))
            trial={'head':[],'ablated':[]}
            for repeat in range(args.repeat):
                for name,root in ((('head',head),('ablated',other)) if repeat%2==0 else (('ablated',other),('head',head))):
                    dest=tmp/f'{name}-{goal}-{repeat}.json'
                    subprocess.run([sys.executable,__file__,args.group,'--worker',str(root),str(data),str(dest)],cwd=root,check=True)
                    trial[name].append(json.loads(dest.read_text()))
            compare(args.group,trial)
            for k in runs:runs[k].append(dict(goal=goal,trials=trial[k]))
        args.output.write_text(json.dumps(dict(group=args.group,base=BASE,head=baseline,ablated=ablation,runs=runs)))
        if baseline['exit']:raise SystemExit('Current PR regression suite failed')


if __name__=='__main__':main()
