"""Random GPS and traffic on synthetic OSM grids, with full route audits."""
import argparse,json,random
from pathlib import Path
from unittest.mock import patch
from cleanup_ablation import bench
from ablation import fixture
from random_oberbayern import mode_cases
from custom_components.meetup.tile_grid import destination,point_tile


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--side',type=int,required=True);p.add_argument('--people',type=int,choices=(2,3,4),required=True)
    p.add_argument('--seed',type=int,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();rng=random.Random(a.seed);out=[];failures=0
    data=fixture(a.side,'free')
    nodes=[(e['lat'],e['lon']) for e in data['raw']['elements'] if e['type']=='node']
    margin=max(1,a.side//8)
    interior=[nodes[i*a.side+j] for i in range(margin,a.side-margin) for j in range(margin,a.side-margin)]
    for i,(modes,zone) in enumerate(mode_cases(a.people,rng)):
        points=rng.sample(interior,a.people);moved=list(points)
        slot=next(j for j,m in enumerate(modes) if m!='stationary')
        moved[slot]=destination(points[slot],rng.uniform(0,360),rng.uniform(8,30))
        accuracy=[0. if m=='stationary' else rng.choice([None,5.,12.,25.]) for m in modes]
        speeds=[round(rng.uniform(3.,6.),1) for _ in modes]
        flags=[m in ('car','taxi') and (i%2==0 or rng.random()<.5) for m in modes]
        if i%3==1:flags=[False]*len(modes)
        elif i%3==2 and not any(flags):
            eligible=[j for j,m in enumerate(modes) if m in ('car','taxi')]
            if eligible:flags[rng.choice(eligible)]=True
        seed=rng.getrandbits(63)
        case=dict(seed=a.seed,case=i,people=a.people,modes=modes,points=points,moved=moved,move_index=slot,
                  zone_index=zone,accuracy_m=accuracy,walking_kmh=speeds,traffic_seed=seed,traffic_flags=flags)
        run=dict(data,key=point_tile(points[0]),feature=points[:2],starts=points,moved=moved,
                 walking_speeds=speeds,zone_indices=() if zone is None else (zone,),audit_routes=True,
                 traffic_seed=seed,traffic_flags=flags,flight_directory=str(a.output.parent/'flight'/f'{a.seed}-{i}'),
                 position_phases=dict(cold=points,unchanged=points,moved=moved,restored=points),
                 region=dict(data['region'],goal='fixed' if 'stationary' in modes else 'free',accuracy=accuracy))
        with patch.object(bench,'cases',lambda *args,**kw:iter(((modes,any(flags)),))):rows=bench.modern(run,a.people)
        out.append(dict(case=case,rows=rows));print('SYNTHETIC_RESULT',json.dumps(out[-1]),flush=True)
        failures+=sum(bool(r.get('error') or not r.get('route_available') or r.get('audit_errors')) for r in rows)
        a.output.write_text(json.dumps(dict(cases=out,failures=failures)))
    if failures:raise SystemExit(f'{failures} synthetic routing failures')


if __name__=='__main__':main()
