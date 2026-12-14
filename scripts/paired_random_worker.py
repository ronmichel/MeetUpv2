"""Run identical real-OSM fixtures on two checkouts, sequentially on one runner."""
import hashlib
import json
import pickle
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
PHASES=('cold','unchanged','moved','restored')


def worker(root,fixture,modes,flags):
    sys.path[:0]=[str(root/'scripts'),str(root),str(root/'tests')]
    import compare_legacy as bench
    from custom_components.meetup import flightlog,search
    with fixture.open('rb') as f:data=pickle.load(f)
    original_row=bench.row
    original_calculate=search.SearchEngine.calculate
    original_trace=flightlog.Trace
    original_finalize=search._SearchRun._finalize
    state={}
    class Trace(original_trace):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs)
            state['trace']=self
    def calculate(engine,*args,**kwargs):
        state['engine']=engine
        start=time.monotonic()
        progress=kwargs.get('on_progress')
        def publish(result):
            if result.get('route_available'):
                state.setdefault('preview',(time.monotonic()-start,result.get('travel_seconds')))
            if progress:progress(result)
        kwargs['on_progress']=publish
        return original_calculate(engine,*args,**kwargs)
    def finalize(run,*args,**kwargs):
        result=original_finalize(run,*args,**kwargs)
        if isinstance(result,dict) and result.get('route_available'):
            state['attachments']={'sources':[flightlog.snap_summary(s) for s in run.sources],
                                  'target':flightlog.snap_summary(run.target) if run.target else None}
        return result
    def row(modes,traffic,phase,elapsed,result,requests,tiles):
        out=original_row(modes,traffic,phase,elapsed,result,requests,tiles)
        t=state.pop('trace',None)
        preview=state.pop('preview',None)
        e=state.get('engine')
        out['final_attachments']=state.pop('attachments',None)
        available=result.get('route_available')
        out.update(first_route_seconds=t.first if t and t.first is not None else elapsed if available else None,
                   first_static_route_seconds=t.static if t else None,
                   optimal_seconds=t.optimal if t and t.optimal is not None else elapsed if result.get('within_tolerance') else None,
                   first_published_route_seconds=preview[0] if preview else elapsed if available else None,
                   first_published_eta=preview[1] if preview else result.get('travel_seconds') if available else None)
        if e is not None:
            out['map_tile_fingerprints']={str(k):r.fingerprint.hex() for k,r in sorted(e.records.items())}
            snapshot=getattr(getattr(e.client,'run',None),'snapshot',{})
            out['traffic_tile_hashes']={str(k):hashlib.sha256(repr(v).encode()).hexdigest() for k,v in sorted(snapshot.items())}
        return out
    with patch.object(bench,'cases',lambda *a,**kw:iter(((modes,any(flags)),))),patch.object(bench,'row',row),patch.object(search.SearchEngine,'calculate',calculate),patch.object(flightlog,'Trace',Trace),patch.object(search._SearchRun,'_finalize',finalize):
        rows=bench.modern(data,len(modes))
    for r in rows:r['map_failure_accepted']=bench.offline_map_failure(r)
    print('PAIR_ROWS',json.dumps(rows),flush=True)


def paired(baseline,data,modes,flags,output,case,seed):
    roots={'base':baseline.resolve(),'new':ROOT}
    order=['base','new'] if (case+seed)%2==0 else ['new','base']
    pair={}
    for label in order:
        d=dict(data,flight_directory=str(output/'flight'/f'{seed}-{case}'/label))
        fixture=output/f'fixture-{case}-{label}.pkl'
        fixture.write_bytes(pickle.dumps(d))
        print('PAIR_START',json.dumps(dict(seed=seed,case=case,version=label)),flush=True)
        cmd=[sys.executable,str(Path(__file__).resolve()),'worker',str(roots[label]),str(fixture),','.join(modes),''.join('1' if f else '0' for f in flags)]
        result=subprocess.run(cmd,cwd=roots[label],capture_output=True,text=True)
        (output/f'worker-{case}-{label}.log').write_text(result.stdout+'\n'+result.stderr)
        fixture.unlink()
        line=next((x for x in result.stdout.splitlines() if x.startswith('PAIR_ROWS ')),None)
        if result.returncode or line is None:
            pair[label]=[dict(phase=p,error=f'worker_exit_{result.returncode}') for p in PHASES]
            print('PAIR_WORKER_ERROR',label,result.returncode,result.stderr[-2000:],flush=True)
        else:pair[label]=json.loads(line[len('PAIR_ROWS '):])
        for r in pair[label]:
            print('PAIR_VERSION_RESULT',json.dumps(dict(seed=seed,case=case,version=label,result=r)),flush=True)
    comparison=[]
    for phase in PHASES:
        b=next((r for r in pair['base'] if r['phase']==phase),{})
        n=next((r for r in pair['new'] if r['phase']==phase),{})
        bt=b.get('traffic_tile_hashes');nt=n.get('traffic_tile_hashes')
        bm=b.get('map_tile_fingerprints');nm=n.get('map_tile_fingerprints')
        common=set(bt or {}) & set(nt or {})
        row=dict(phase=phase,base_seconds=b.get('seconds'),new_seconds=n.get('seconds'),
                 base_eta=b.get('eta'),new_eta=n.get('eta'),
                 same_map=bm==nm if bm is not None and nm is not None else None,
                 same_traffic=bt==nt if bt is not None and nt is not None else None,
                 common_traffic_payloads_equal=all(bt[k]==nt[k] for k in common) if bt is not None and nt is not None else None,
                 common_traffic_tiles=len(common),base_route=b.get('route_available'),new_route=n.get('route_available'),
                 base_certified=b.get('certified'),new_certified=n.get('certified'),
                 base_traffic_incomplete=b.get('traffic_incomplete'),new_traffic_incomplete=n.get('traffic_incomplete'),
                 base_error=b.get('error'),new_error=n.get('error'))
        comparison.append(row)
        print('RANDOM_PAIR',json.dumps(dict(seed=seed,case=case,**row)),flush=True)
    return dict(**pair,order=order,comparison=comparison)


if __name__=='__main__':
    _,action,root,fixture,modes,flags=sys.argv
    assert action=='worker'
    worker(Path(root),Path(fixture),tuple(modes.split(',')),tuple(f=='1' for f in flags))
