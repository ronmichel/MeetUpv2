"""Synthetic regional CSR build, snapshot and two-phase routing benchmark."""
import argparse,json,resource,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from custom_components.meetup.tile_grid import destination
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.snapping import make_source
from custom_components.meetup.solver import solve
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.prepared import encode,decode
from custom_components.meetup.tiles import TileRecord,records_key
from custom_components.meetup.tile_grid import Coverage,point_tile
from custom_components.meetup.uncertainty import estimate


def main(side,spacing):
    base=(48.1,11.3);h=(side-1)/2
    points=[destination(destination(base,90,(j-h)*spacing),0,(i-h)*spacing) for i in range(side) for j in range(side)]
    elements=[dict(type='node',id=i+1,lat=p[0],lon=p[1]) for i,p in enumerate(points)];wid=1
    for i in range(side):
        for j in range(side):
            k=i*side+j+1
            for b in ([k+1] if j+1<side else [])+([k+side] if i+1<side else []):
                elements.append(dict(type='way',id=wid,nodes=[k,b],tags={'highway':'residential','maxspeed':'60' if i%7==0 else '30'}));wid+=1
    records={(0,0):TileRecord((0,0),tuple(elements),0.,'benchmark')}
    start=time.perf_counter()
    for _ in range(1000):records_key(records)
    print(json.dumps(dict(records_key_ms=(time.perf_counter()-start))),flush=True)
    start=time.perf_counter();n=compile_network(elements);build=time.perf_counter()-start
    start=time.perf_counter();raw=encode(n,b'x'*32);saved=time.perf_counter()-start
    start=time.perf_counter();n=decode(raw,b'x'*32);restored=time.perf_counter()-start
    print(json.dumps(dict(roads=len(n.walk.edge_u),arcs=len(n.car.arc_edge),build_s=build,snapshot_encode_s=saved,snapshot_restore_s=restored,snapshot_bytes=len(raw),max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)),flush=True)
    g=ConnectorGuard(n);center=side//2;starts=[points[(center+i)*side+center+j] for i,j in ((-3,-3),(3,3),(-3,3),(3,-3))]
    for fixed in (False,True):
        for grid in (False,True):
            target=prepare_target(n,g,points[center*side+center],20.) if fixed else None
            sources=tuple(make_source(n,g,p,'taxi',1.4,20.,500.) for p in (starts[:3] if fixed else starts))
            start=time.perf_counter();r=solve(n,sources,target,use_grid=grid,use_potential=grid);elapsed=time.perf_counter()-start
            assert r is not None
            print(json.dumps(dict(fixed=fixed,optimized=grid,seconds=elapsed,eta=r.seconds,phase1=r.settled_phase1,phase2=r.settled_phase2,grid_cells=r.grid_cells)),flush=True)
            if not grid:baseline=r.seconds
            else:assert abs(r.seconds-baseline)<1e-6
    coverage=Coverage(frozenset(point_tile(p) for p in points))
    coverage=Coverage(coverage.keys|coverage.frontier())
    start=time.perf_counter();u=estimate(n,g,coverage,sources,[3.]*len(sources),target,r,radius=20.,car_recovery=500.)
    print(json.dumps(dict(taxi_zone_sensitivity_s=time.perf_counter()-start,sensitivity_status=u['uncertainty_status'],sensitivity_scenarios=u.get('uncertainty_scenarios'))),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--side',type=int,default=101);p.add_argument('--spacing',type=float,default=36.);a=p.parse_args();main(a.side,a.spacing)
