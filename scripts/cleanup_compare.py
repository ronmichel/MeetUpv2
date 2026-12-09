"""Paired end-to-end cleanup regression gate on the same runner and fixtures."""
import argparse,json,pickle,statistics,subprocess,sys,tempfile
from pathlib import Path
from cleanup_ablation import real_fixture,synthetic_fixture,quality

ROOT=Path(__file__).resolve().parents[1]
PHASES=('cold','unchanged','moved','restored')


def scenarios(people):
    from itertools import combinations
    modes=('walking','car','taxi')
    for goal in ('free','fixed'):
        mobile=people-int(goal=='fixed')
        patterns=[(m,)*mobile for m in modes]
        if mobile==2:patterns.extend(combinations(modes,2))
        elif mobile>=3:
            patterns.extend((tuple(modes[i%3] for i in range(mobile)),('walking',)+('taxi',)*(mobile-1)))
        for pattern in patterns:
            group=pattern+('stationary',) if goal=='fixed' else pattern
            for traffic in (False,True) if any(m in ('car','taxi') for m in pattern) else (False,):
                yield goal,group,traffic
WORKER="""
import sys,pickle,json
from unittest.mock import patch
sys.path.insert(0,'scripts')
import compare_legacy as bench
with open(sys.argv[1],'rb') as f:data=pickle.load(f)
modes=tuple(sys.argv[2].split(','));traffic=sys.argv[3]=='1'
with patch.object(bench,'cases',lambda *a,**kw:iter(((modes,traffic),))):
    rows=bench.modern(data,len(modes))
print('PAIR_ROWS',json.dumps(rows))
"""


def run(root,fixture,modes,traffic):
    result=subprocess.run([sys.executable,'-c',WORKER,str(fixture),','.join(modes),str(int(traffic))],
                          cwd=root,capture_output=True,text=True,check=False)
    if result.returncode:raise RuntimeError(result.stdout+'\n'+result.stderr)
    return json.loads(next(l[10:] for l in result.stdout.splitlines() if l.startswith('PAIR_ROWS ')))


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--baseline',type=Path,required=True);p.add_argument('--scale',required=True)
    p.add_argument('--pbf',type=Path);p.add_argument('--repeat',type=int,default=3)
    p.add_argument('--people',type=int,choices=(2,3,4),default=3)
    p.add_argument('--flight',choices=('default','enabled','disabled'),default='default')
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    cases=tuple(scenarios(a.people))
    failures=[];results=[]
    with tempfile.TemporaryDirectory() as tmp:
        for goal,modes,traffic in cases:
            data=real_fixture(a.pbf,a.scale,goal,a.people) if a.pbf else synthetic_fixture(a.scale,goal,a.people)
            data['position_phases']=dict(cold=data['starts'],unchanged=data['starts'],moved=data['moved'],restored=data['starts'])
            data['audit_routes']=True
            # Fixed destination cases alternate point/zone semantics across sizes.
            if goal=='fixed' and a.people!=3:data['zone_indices']=(a.people-1,)
            if a.flight!='default':data['flight_limits']=(15.,45.) if a.flight=='enabled' else (0.,0.)
            fixture=Path(tmp)/'fixture.pkl';fixture.write_bytes(pickle.dumps(data))
            pairs=[]
            for i in range(a.repeat):
                pair={}
                roots=(('base',a.baseline),('new',ROOT))
                for label,root in roots if i%2==0 else roots[::-1]:pair[label]=run(root,fixture,modes,traffic)
                pairs.append(pair)
            for phase in PHASES:
                base=[next(r for r in pair['base'] if r['phase']==phase) for pair in pairs]
                new=[next(r for r in pair['new'] if r['phase']==phase) for pair in pairs]
                if any('error' in r for r in base+new):raise RuntimeError(str((base,new)))
                old=statistics.median(r['seconds'] for r in base);now=statistics.median(r['seconds'] for r in new)
                row=dict(scale=a.scale,people=a.people,goal=goal,modes=modes,traffic=traffic,phase=phase,old_seconds=old,new_seconds=now,
                         paired_ratios=[n['seconds']/b['seconds'] for b,n in zip(base,new) if b['seconds']>0],
                         base_quality=list(map(quality,base)),new_quality=list(map(quality,new)))
                reasons=[]
                if now>old*1.10+.05:reasons.append('median_runtime_regression')
                if any(not n.get('route_available') or not n.get('route_geometry_present') for n in new):reasons.append('missing_route')
                if any(n.get('audit_errors') for n in new):reasons.append('route_audit')
                if any(b.get('eta') is not None and n.get('eta') is not None and n['eta']>b['eta']+10.00001 for b,n in zip(base,new)):reasons.append('eta_regression')
                majority=len(pairs)//2+1
                if sum(bool(b.get('certified') and not n.get('certified')) for b,n in zip(base,new))>=majority:reasons.append('lost_certificate')
                if sum(b.get('uncertainty_status')=='estimated' and n.get('uncertainty_status')!='estimated' for b,n in zip(base,new))>=majority:reasons.append('lost_optimal_uncertainty')
                row['failures']=reasons;results.append(row)
                print('LEAN_COMPARE',json.dumps(row),flush=True)
                if reasons:failures.append((modes,phase,reasons))
                a.output.write_text(json.dumps(results))
    import os
    if summary:=os.environ.get('GITHUB_STEP_SUMMARY'):
        with open(summary,'a') as f:
            print(f"### Paired {a.scale}, {a.people} people ({len(cases)} scenarios, {a.repeat} repeats)",file=f)
            print("| Modes | Traffic | Phase | Main s | PR s | Change | Gate |",file=f)
            print("|---|---|---|---:|---:|---:|---|",file=f)
            for row in results:
                old,now=row['old_seconds'],row['new_seconds']
                print(f"| {', '.join(row['modes'])} | {row['traffic']} | {row['phase']} | {old:.3f} | {now:.3f} | {(now/old-1)*100:+.1f}% | {', '.join(row['failures']) or 'pass'} |",file=f)
    if failures:raise SystemExit(str(failures))


if __name__=='__main__':main()
