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


def product_tree(root):
    return subprocess.check_output(['git','rev-parse','HEAD:custom_components/meetup'],cwd=root,text=True).strip()


def phase_rows(pairs,phase):
    return tuple([next(r for r in pair[label] if r['phase']==phase) for pair in pairs] for label in ('base','new'))


def runtime_stats(base,new):
    ratios=[n['seconds']/b['seconds'] for b,n in zip(base,new) if b['seconds']>0]
    # Preserve the existing 10% + 50 ms tolerance, applied to each
    # matched pair rather than to independent medians.
    scores=[n['seconds']/(b['seconds']*1.10+.05) for b,n in zip(base,new)]
    return dict(paired_ratios=ratios,median_paired_ratio=statistics.median(ratios) if ratios else None,
                median_budget_ratio=statistics.median(scores))


def compare_phase(pairs,phase,identical_product):
    base,new=phase_rows(pairs,phase)
    if any('error' in r for r in base+new):raise RuntimeError(str((base,new)))
    stats=runtime_stats(base,new);reasons=[];warnings=[]
    if stats['median_budget_ratio']>1.:
        (warnings if identical_product else reasons).append('median_runtime_regression')
    if any(not n.get('route_available') or not n.get('route_geometry_present') for n in new):reasons.append('missing_route')
    if any(n.get('audit_errors') for n in new):reasons.append('route_audit')
    if any(b.get('eta') is not None and (n.get('eta') is None or n['eta']>b['eta']+10.00001) for b,n in zip(base,new)):reasons.append('eta_regression')
    majority=len(pairs)//2+1
    if sum(bool(b.get('certified') and not n.get('certified')) for b,n in zip(base,new))>=majority:reasons.append('lost_certificate')
    if sum(b.get('uncertainty_status')=='estimated' and n.get('uncertainty_status')!='estimated' for b,n in zip(base,new))>=majority:reasons.append('lost_optimal_uncertainty')
    return dict(old_seconds=statistics.median(r['seconds'] for r in base),new_seconds=statistics.median(r['seconds'] for r in new),
                **stats,base_quality=list(map(quality,base)),new_quality=list(map(quality,new)),
                failures=reasons,warnings=warnings,repeat=len(pairs),identical_product=identical_product)


def paired_trials(roots,fixture,modes,traffic,repeat):
    pairs=[]
    for i in range(repeat):
        pair={}
        for label,root in roots if i%2==0 else roots[::-1]:pair[label]=run(root,fixture,modes,traffic)
        pairs.append(pair)
    initial={phase:compare_phase(pairs,phase,False) for phase in PHASES}
    if any('median_runtime_regression' in row['failures'] for row in initial.values()):
        print('PAIR_REMEASURE',json.dumps(dict(modes=modes,traffic=traffic,extra_pairs=7)),flush=True)
        for i in range(repeat,repeat+7):
            pair={}
            for label,root in roots if i%2==0 else roots[::-1]:pair[label]=run(root,fixture,modes,traffic)
            pairs.append(pair)
    return pairs,initial


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--baseline',type=Path,required=True);p.add_argument('--scale',required=True)
    p.add_argument('--pbf',type=Path);p.add_argument('--repeat',type=int,default=3)
    p.add_argument('--people',type=int,choices=(2,3,4),default=3)
    p.add_argument('--flight',choices=('default','enabled','disabled'),default='default')
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    cases=tuple(scenarios(a.people))
    failures=[];results=[]
    if a.repeat<3:raise ValueError('At least three paired trials required')
    identical_product=product_tree(a.baseline)==product_tree(ROOT)
    print('PAIR_PRODUCT_IDENTICAL',identical_product,flush=True)
    roots=(('base',a.baseline),('new',ROOT))
    with tempfile.TemporaryDirectory() as tmp:
        for goal,modes,traffic in cases:
            data=real_fixture(a.pbf,a.scale,goal,a.people) if a.pbf else synthetic_fixture(a.scale,goal,a.people)
            data['position_phases']=dict(cold=data['starts'],unchanged=data['starts'],moved=data['moved'],restored=data['starts'])
            data['audit_routes']=True
            # Fixed destination cases alternate point/zone semantics across sizes.
            if goal=='fixed' and a.people!=3:data['zone_indices']=(a.people-1,)
            if a.flight!='default':data['flight_limits']=(15.,45.) if a.flight=='enabled' else (0.,0.)
            fixture=Path(tmp)/'fixture.pkl';fixture.write_bytes(pickle.dumps(data))
            pairs,initial=paired_trials(roots,fixture,modes,traffic,a.repeat)
            for phase in PHASES:
                row=dict(scale=a.scale,people=a.people,goal=goal,modes=modes,traffic=traffic,phase=phase,
                         **compare_phase(pairs,phase,identical_product))
                # Additional timing trials must never hide an initial correctness failure.
                row['failures']=list(dict.fromkeys(row['failures']+[r for r in initial[phase]['failures'] if r!='median_runtime_regression']))
                row['initial_median_paired_ratio']=initial[phase]['median_paired_ratio']
                row['initial_median_budget_ratio']=initial[phase]['median_budget_ratio']
                results.append(row)
                print('LEAN_COMPARE',json.dumps(row),flush=True)
                if row['warnings']:print(f"::warning::Identical product timing deviation: {modes} {phase}",flush=True)
                if row['failures']:failures.append((modes,phase,row['failures']))
                a.output.write_text(json.dumps(results))
    import os
    if summary:=os.environ.get('GITHUB_STEP_SUMMARY'):
        with open(summary,'a') as f:
            print(f"### Paired {a.scale}, {a.people} people ({len(cases)} scenarios)",file=f)
            print(f"Identical production tree: {identical_product}. Initial pairs: {a.repeat}; seven extra on timing deviation.",file=f)
            print("| Modes | Traffic | Phase | Pairs | Main s | PR s | Paired change | Gate |",file=f)
            print("|---|---|---|---:|---:|---:|---:|---|",file=f)
            for row in results:
                old,now=row['old_seconds'],row['new_seconds'];ratio=row['median_paired_ratio']
                change=f'{(ratio-1)*100:+.1f}%' if ratio is not None else 'n/a'
                gate=', '.join(row['failures']) or ('warning: '+', '.join(row['warnings']) if row['warnings'] else 'pass')
                print(f"| {', '.join(row['modes'])} | {row['traffic']} | {row['phase']} | {row['repeat']} | {old:.3f} | {now:.3f} | {change} | {gate} |",file=f)
    if failures:raise SystemExit(str(failures))


if __name__=='__main__':main()
