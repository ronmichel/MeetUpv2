"""Four real dense vector tiles; cold vs warm on identical pinned evidence."""
import json
import sys
import time
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
sys.path.insert(0,str(Path.cwd()/'tests'))
from test_core import osm,src
from test_traffic import FakeClient
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.connector import ConnectorGuard
from custom_components.meetup.tile_grid import tile_bbox,point_tile
from custom_components.meetup.traffic.matching import Matcher
from custom_components.meetup.traffic.mvt import Feature
from custom_components.meetup.traffic.scheduler import evaluate
from custom_components.meetup.zone_approach import prepare_target
from custom_components.meetup.solver import solve

y,x=point_tile((48.14,11.57))
points=[];ways=[];features={}
N=70
for dx,dy in ((0,0),(1,0),(0,1),(1,1)):
    s,w,n,e=tile_bbox((y+dy,x+dx))
    start=len(points)+1
    for i in range(N):
        for j in range(N):
            points.append((s+(n-s)*(.15+.7*i/(N-1)),w+(e-w)*(.15+.7*j/(N-1))))
    tile_ways=[]
    for i in range(N):
        tile_ways.extend((tuple(start+i*N+j for j in range(N)),tuple(start+j*N+i for j in range(N))))
    tile_features=[]
    for nodes in tile_ways:
        ways.append((nodes,{'oneway':'yes','maxspeed':'36'}))
        for u,v in zip(nodes,nodes[1:]):
            tile_features.append(Feature((points[u-1],points[v-1]),'residential',.5,18.,False))
    features[(13,x+dx,y+dy)]=tuple(tile_features)
net=compile_network(osm(points,ways))
sources=(src(net,points[N+1],'car'),)
target=prepare_target(net,ConnectorGuard(net),points[N+4],1.)
static=solve(net,sources,target);assert static
client=FakeClient();client.run.snapshot.update({('vector',k):v for k,v in features.items()})
m=Matcher.shared(net,client)
rows=[]
for phase in ('cold','warm','changed_history','warm'):
    if phase!='cold':
        copy=FakeClient();copy.run.snapshot.update(client.run.snapshot);copy.run.history=dict(getattr(client.run,'history',{}));client=copy
        if phase=='changed_history':client.run.history[m.road_key(static.routes[0].arcs[0])]=((0.,1.,2.),)
    old_indices={k:id(entry[1]) for k,entry in m.indices.items()}
    start=time.perf_counter()
    out=evaluate(net,sources,target,[True],client,static=static,tolerance=.01)
    elapsed=time.perf_counter()-start
    row=dict(phase=phase,seconds=elapsed,eta=out.nominal.seconds if out.nominal else None,requests=client.run.requests,
             observations=len(out.observations),indices=len(m.indices),index_reused=sum(old_indices.get(k)==id(entry[1]) for k,entry in m.indices.items()),memo='complete' in net._traffic_memo[1],reason=out.reason)
    rows.append(row);print('DENSE_WARM',json.dumps(row),flush=True)
assert rows[0]['observations']>20000 and all(r['requests']==0 for r in rows)
assert all(r['eta']==rows[0]['eta'] for r in rows)
if sys.argv[1]=='new':
    assert all(r['indices']==4 and r['memo'] for r in rows),rows
    assert max(r['seconds'] for r in rows if r['phase']=='warm')<.5,rows
    assert rows[2]['index_reused']==4,rows
