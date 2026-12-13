"""Seeded offline vector traffic on actual OSM way segments. No HTTP client."""
from hashlib import blake2b
from time import monotonic
from custom_components.meetup.traffic.mvt import Feature
from custom_components.meetup.csr_graph import ROADS
from custom_components.meetup.tile_grid import tile_bbox,segment_hits_tile
from custom_components.meetup.flightlog import record
from test_traffic import FakeRun


def random_flags(modes,rng,case,seed):
    eligible=[i for i,m in enumerate(modes) if m in ('car','taxi')]
    profile=(case+seed)%3
    selected=eligible if profile==1 else [i for i in eligible if rng.random()<.5] if profile==2 else []
    if profile==2 and eligible and not selected:selected=[rng.choice(eligible)]
    return [i in selected for i in range(len(modes))]


def random_features(elements,tile,seed):
    nodes={e['id']:(e['lat'],e['lon']) for e in elements if e['type']=='node'}
    box=tile_bbox(tile);features=[]
    for way in sorted((e for e in elements if e['type']=='way'),key=lambda e:e['id']):
        road=way.get('tags',{}).get('highway')
        if road not in ROADS:continue
        for a,b in zip(way['nodes'],way['nodes'][1:]):
            if a not in nodes or b not in nodes or a==b:continue
            p,q=nodes[a],nodes[b]
            if not segment_hits_tile(p[::-1],q[::-1],box):continue
            for u,v,x,y in ((a,b,p,q),(b,a,q,p)):
                value=int.from_bytes(blake2b(f'{seed}:{way["id"]}:{u}:{v}'.encode(),digest_size=8).digest(),'big')
                choice=(value>>32)/2**32
                if choice<.008:features.append(Feature((x,y),road,None,None,True))
                elif choice<.12:features.append(Feature((x,y),road,.25+.60*(value&0xffffffff)/2**32,None,False))
    return tuple(features)


class SimulatedTraffic:
    strategy='vector';zoom=13
    def __init__(self,engine,seed):
        self.engine=engine;self.seed=seed;self.run=FakeRun()
    def begin(self):
        previous=self.run;self.run=FakeRun();self.run.snapshot.update(previous.snapshot);return self.run
    def fetch(self,run,kind,key,**kwargs):
        if (kind,key) in run.snapshot:return run.get(kind,key)
        from custom_components.meetup.overpass import FetchDeferred
        if kwargs.get('cache_only'):raise FetchDeferred('cache_only')
        z,x,y=key
        if kind!='vector' or z!=13:raise FetchDeferred('traffic_strategy')
        # Both versions read the independent service from the same immutable PBF.
        row=None if getattr(getattr(self.engine,'provider',None),'pbf',None) is not None else self.engine.records.get((y,x))
        # Traffic is an independent service. Full-way OSM loading and
        # matching halos can require a traffic tile outside the route graph.
        # Read the same pinned PBF tile without expanding the routing graph.
        provider=getattr(self.engine,'provider',None)
        pbf=getattr(provider,'pbf',None)
        start=monotonic()
        if row is None and pbf is None and provider is not None:
            _,row,_=provider.get_many(((y,x),),cache_only=True,
                                                  deadline=start+kwargs.get('timeout',8.))[0]
        if row is None:
            # The synthetic service is defined on all complete way segments
            # in the pinned extract, including ways overhanging its polygon.
            # Unlike OSM routing coverage, its tile need not be fully inside
            # that polygon. Read only the original index, never invented roads.
            from contextlib import closing
            import sqlite3
            from custom_components.meetup.pbf import extract_tile
            if pbf is None:raise FetchDeferred('no_tile_progress')
            version=pbf.version;deadline=start+kwargs.get('timeout',8.)
            def check():
                if monotonic()>=deadline:raise FetchDeferred('time_limit')
            try:
                with closing(sqlite3.connect(f'{pbf.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                    if db.execute('select version from meta').fetchone()!=(version,) or db.execute('select 1 from incomplete limit 1').fetchone():
                        raise FetchDeferred('no_tile_progress')
                    elements=extract_tile(db,tile_bbox((y,x)),check)
                if pbf.version!=version:raise FetchDeferred('no_tile_progress')
            except FetchDeferred:raise
            except (sqlite3.Error,ValueError,OSError) as exc:raise FetchDeferred('no_tile_progress') from exc
        else:elements=row.elements
        payload=random_features(elements,(y,x),self.seed)
        run.requests+=1;run.snapshot[kind,key]=payload
        record('simulated_traffic_request',tile=key,seed=self.seed,features=len(payload),duration_seconds=monotonic()-start)
        return payload
