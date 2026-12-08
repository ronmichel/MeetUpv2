"""Paired cold vector matching: 19,800 covered directed urban arcs."""
import hashlib
import json
import sys
import time
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
sys.path.insert(0,str(Path.cwd()/'tests'))
from test_core import osm
from test_traffic import FakeRun
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.tile_grid import tile_bbox,point_tile
from custom_components.meetup.traffic.matching import Matcher
from custom_components.meetup.traffic.mvt import Feature

# A dense, deterministic street grid straddling two Munich vector tiles.
# A separate grid outside both tiles stresses the regional coverage scan.
y,x=point_tile((48.14,11.57));s,w,n,e=tile_bbox((y,x))
points=[];ways=[];features={}
for offset in (0,5):
    start=len(points)+1
    for i in range(100):
        for j in range(100):
            points.append((s+(n-s)*(.15+.7*i/99),w+(e-w)*(1+offset+.8*(j/99-.5))))
    for i in range(100):
        ways.append((tuple(start+i*100+j for j in range(100)),{'oneway':'yes','maxspeed':'36'}))
        ways.append((tuple(start+j*100+i for j in range(100)),{'oneway':'yes','maxspeed':'36'}))
net=compile_network(osm(points,ways))
for nodes,_ in ways[:200]:
    for u,v in zip(nodes,nodes[1:]):
        a,b=points[u-1],points[v-1]
        k=point_tile(((a[0]+b[0])/2,(a[1]+b[1])/2))
        features.setdefault((13,k[1],k[0]),[]).append(Feature((a,b),'residential',.5,18.,False))
run=FakeRun()
for k,f in features.items():run.snapshot['vector',k]=tuple(f)
m=Matcher(net)
t=time.perf_counter();evidence=m.bulk(run);elapsed=time.perf_counter()-t
digest=hashlib.sha256(evidence.covered)
for a,o in sorted(evidence.items()):digest.update(repr((a,o)).encode())
print('DENSE_MATCHING',json.dumps(dict(seconds=elapsed,arcs=len(net.car.arc_u),observed=len(evidence),covered=sum(evidence.covered),tiles=len(features),indices=len(m.indices),estimated_index_bytes=m.size,sha256=digest.hexdigest())),flush=True)
