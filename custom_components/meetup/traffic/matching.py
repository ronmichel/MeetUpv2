"""Evidence and interval cost vectors. Unknown is never a verified upper."""
from array import array
from collections import OrderedDict,defaultdict
from dataclasses import dataclass,replace
from math import inf,isfinite,ceil,cos,radians,degrees,hypot,floor,asinh,tan,pi
from bisect import bisect_right
from functools import lru_cache
from ..csr_graph import ROADS,row
from ..tile_grid import R,point_tile,tile_bbox,interpolate,distance,project

# Carried evidence certifies the five-minute holdover model, not fresh measurements.
KNOWN={'vector','vector_fallback','vector_carried','unmonitored','raster_green'}

@dataclass(frozen=True,slots=True)
class Observation:
    state:str
    lo:float=1.
    nominal:float=1.
    hi:float=inf
    # Fractions along the directed arc; each piece has dimensionless rates.
    pieces:tuple=()
    ambiguous_closure:bool=False
    coverage_checked:bool=False

    def __post_init__(self):
        if self.state not in KNOWN|{'unknown','partial_vector','raster_unknown','raster_estimate','ambiguous','closed'}:raise ValueError('unknown observation state')
        if not 1.<=self.lo<=self.nominal<=self.hi:raise ValueError('invalid traffic interval')
        last=0.
        for a,b,lo,nom,hi in self.pieces:
            if not last<=a<b<=1 or not 1.<=lo<=nom<=hi:raise ValueError('invalid traffic pieces')
            last=b

    @property
    def examined(self):
        """Successful coverage check, independent of cost uncertainty."""
        return self.coverage_checked or self.state in KNOWN or self.state=='closed'

    @property
    def known(self):return (self.state in KNOWN or self.state=='closed' or self.state in ('ambiguous','partial_vector') and isfinite(self.hi)) and all(isfinite(hi) or nom==inf for _,_,_,nom,hi in self.pieces)


def interval_cost(base,pieces,l,r):
    if r<=l:return 0.
    cursor=l;total=0.
    for x,y,rate in pieces:
        x=max(l,x);y=min(r,y)
        if y<=x:continue
        if x>cursor:total+=(x-cursor)*base
        total+=(y-x)*rate;cursor=y
    if cursor<r:total+=(r-cursor)*base
    return total


class TrafficCostView:
    """One interval model over either the full graph or a witness's arcs."""
    def __init__(self,car,observations=None,kind='nominal',*,enabled=True,arcs=None):
        if kind not in ('lower','nominal','upper','checked','optimistic'):raise ValueError('invalid traffic view')
        self.kind=kind;self.enabled=enabled;self.pieces={};self.states={};self.known=set();self.has_closures=False
        restricted=kind in ('upper','checked')
        self.covered=getattr(observations,'covered',b'')
        if arcs is None:
            self.costs=array('d',[inf])*len(car.arc_base_time) if enabled and restricted else array('d',car.arc_base_time)
            if enabled and restricted:
                for a,covered in enumerate(self.covered):
                    if covered:self.costs[a]=car.arc_base_time[a]
            rows=(observations or {}).items()
        else:
            self.costs={a:car.arc_base_time[a] if not enabled or not restricted or a<len(self.covered) and self.covered[a] else inf for a in arcs}
            evidence={} if observations is None else observations
            rows=((a,o) for a in arcs if (o:=evidence.get(a)) is not None)
        if not enabled:return
        default_pos={'lower':0,'nominal':1,'upper':2,'checked':1,'optimistic':1}[kind]
        for a,o in rows:
            pos=0 if kind=='optimistic' and (not o.examined or o.ambiguous_closure) else default_pos
            base=car.arc_base_time[a];rate=(o.lo,o.nominal,o.hi)[pos]
            self.states[a]=o.state
            if kind=='checked':
                if not o.examined or o.ambiguous_closure:
                    self.costs[a]=inf;continue
                self.known.add(a)
            elif o.known and (isfinite(o.hi) or o.state=='closed'):self.known.add(a)
            if o.state=='closed':rate=inf
            self.costs[a]=base*rate
            if len(o.pieces)==1 and o.pieces[0][:2]==(0.,1.):
                self.costs[a]=base*o.pieces[0][pos+2]
            elif o.pieces:self.pieces[a]=tuple((l,r,base*(lo,nom,hi)[pos]) for l,r,lo,nom,hi in o.pieces)
            if not self.has_closures and not isfinite(self.cost(a)):self.has_closures=True
    def cost(self,a,l=0.,r=1.):
        if r<=l:return 0.
        pieces=self.pieces.get(a)
        return interval_cost(self.costs[a],pieces,l,r) if pieces else (r-l)*self.costs[a]
    def complete(self,arcs):
        return all(a in self.known or a<len(self.covered) and self.covered[a] and a not in self.states for a in arcs) if self.enabled else True


def segment_tiles(a,b,halo=20.,zoom=13):
    """Conservative tile set, including possible seam observations."""
    N=1<<zoom
    count=max(1,ceil(distance(a,b)/1000));out=set()
    for i in range(count):
        p,q=interpolate(a,b,i/count),interpolate(a,b,(i+1)/count);m=interpolate(p,q,.5)
        lat=degrees((distance(p,q)/2+halo)/R);lon=lat/max(.001,cos(radians(min(89.999,abs(m[0])+lat))))
        y0,x0=point_tile((m[0]+lat,m[1]-lon),zoom);y1,x1=point_tile((m[0]-lat,m[1]+lon),zoom)
        width=(x1-x0)%N+1
        for y in range(y0,y1+1):
            for k in range(width):out.add((zoom,(x0+k)%N,y))
    return frozenset(out)


def compatible(feature,road):
    category=feature.category
    return category==road or category=='street' and road in ('residential','unclassified','living_street','road') or not feature.closed and ({category,road}<={'residential','unclassified','street'} or {category,road}<={'primary','trunk'})


def _overlap(a,b,c,d,limit=12.,*,length=None,with_span=False):
    """Directed overlap in a local tangent chart, with a conservative angle gate.

    This is evidence matching, not a proof of legal connectivity. Long
    curved or polar segments remain ambiguous instead of invented matches.
    """
    if length is None:length=distance(a,b)
    if length>10000 or abs(a[0])>80:return None
    scale=R*cos(radians(a[0]));y=R
    def xy(p):return radians((p[1]-a[1]+180)%360-180)*scale,radians(p[0]-a[0])*y
    bx,by=xy(b);den=hypot(bx,by)
    if den<=1e-8:return None
    ux,uy=bx/den,by/den
    p,q=xy(c),xy(d);dx,dy=q[0]-p[0],q[1]-p[1];l=hypot(dx,dy)
    if l<=1e-8 or (dx*ux+dy*uy)/l<.94:return None
    # Identical input endpoints have exactly known fractions. The
    # normalized dot product can round 1 to 1-ulp, creating fictitious
    # split nodes (or even overlaps on an adjacent edge).
    s=0. if c==a else 1. if c==b else (p[0]*ux+p[1]*uy)/den
    t=0. if d==a else 1. if d==b else (q[0]*ux+q[1]*uy)/den
    if t<=0 or s>=1:return None
    low,high=max(0.,s),min(1.,t)
    if high<=low:return None
    ec,ed=abs(p[0]*uy-p[1]*ux),abs(q[0]*uy-q[1]*ux)
    if max(ec,ed)>limit:return None
    if with_span:
        origin=p[0]*dx+p[1]*dy;along=bx*dx+by*dy;den=l*l
        fa,fb=(low*along-origin)/den,(high*along-origin)/den
        return low,high,max(0.,fa),min(1.,fb)
    return low,high


@lru_cache(maxsize=7)
def _latitude_edges(zoom):
    return tuple(-tile_bbox((y,0),zoom)[2] for y in range(1<<zoom))


class _SegmentIndex:
    """Invert one vector payload against the current directed graph."""
    def __init__(self,features,matcher,cancel=None):
        n=matcher.network;c=n.car;self.rows=defaultdict(list)
        for feature in features:
            for p,q in zip(feature.points,feature.points[1:]):
                if cancel:cancel()
                length=distance(p,q)
                # The spherical BVH contains complete edges, not just vertices.
                # Subdivide long features to keep each candidate query local.
                parts=max(1,ceil(length/250.));edges=set()
                for i in range(parts):
                    f=(i+.5)/parts
                    # A metre of extra BVH radius covers local linearization error.
                    local=length<=1000. and max(abs(p[0]),abs(q[0]))<=80. and abs(p[1]-q[1])<90.
                    center=(p[0]+f*(q[0]-p[0]),p[1]+f*(q[1]-p[1])) if local else interpolate(p,q,f)
                    edges.update(n.car_index.candidates(center,length/(2*parts)+30.+local,cancel))
                hits=[]
                for e in edges:
                    for a in c.arcs(e):
                        if not compatible(feature,ROADS[c.arc_road[a]]):continue
                        u,v=c.point(c.arc_u[a]),c.point(c.arc_v[a]);overlap=_overlap(u,v,p,q,length=c.arc_len[a],with_span=True)
                        if overlap is not None:hits.append((a,u,v,*overlap))
                for a,u,v,l,r,fa,fb in hits:
                    spill=feature.closed and (l<=1e-8 or r>=1-1e-8) and (r-l)*c.arc_len[a]<3. and length>10.
                    if spill and matcher._adjacent_closure(a,feature,l,r):continue
                    ambiguous=spill
                    if not ambiguous and len(hits)>1:
                        middle=interpolate(u,v,(l+r)/2)
                        ambiguous=any(c.arc_edge[b]!=c.arc_edge[a] and not {c.arc_u[a],c.arc_v[a]}&{c.arc_u[b],c.arc_v[b]}
                                      and min(fb,gb)>max(fa,ga)+1e-6 and project(middle,x,y,length=c.arc_len[b])[2]<=12. for b,x,y,_,_,ga,gb in hits)
                    base=c.arc_len[a]/c.arc_base_time[a]*3.6
                    if feature.closed:rate=inf
                    elif feature.absolute is not None and isfinite(feature.absolute) and feature.absolute>=0:rate=max(1.,base/max(1.,feature.absolute))
                    elif feature.relative is not None and isfinite(feature.relative) and feature.relative>=0:rate=max(1.,1/max(.02,feature.relative))
                    else:rate=None
                    self.rows[a].append((l,r,rate,ambiguous,feature.closed))


_FREE=Observation('unmonitored',1.,1.,1.)


class Evidence(dict):
    """Sparse feature intervals and a compact immutable free-flow coverage mask."""
    def __init__(self,rows=(),covered=b''):
        super().__init__(rows);self.covered=covered
    def get(self,a,default=None):
        return super().get(a,_FREE if a<len(self.covered) and self.covered[a] else default)
    def copy(self):return Evidence(self,self.covered)
    def __eq__(self,other):return self.covered==getattr(other,'covered',b'') and super().__eq__(other)


class Matcher:
    """Tile-local vector evidence; raster remains lazy on witnesses."""
    def __init__(self,network,zoom=13,strategy='vector',cache_mib=16):
        self.network=network;self.required=OrderedDict();self.zoom=zoom;self.indices=OrderedDict();self.strategy=strategy
        self.limit=max(0,int(cache_mib*1024*1024));self.size=0
    @classmethod
    def shared(cls,network,client):
        key=(getattr(client,'zoom',13),getattr(client,'strategy','vector'),getattr(client,'geometry_cache_mib',16))
        cached=getattr(network,'_traffic_matcher',None)
        if cached is None or cached[0]!=key:
            cached=(key,cls(network,*key));network._traffic_matcher=cached
        return cached[1]
    def for_append(self,network):
        """Only called by the conflict-checked append compiler; old arc IDs survive."""
        other=Matcher(network,self.zoom,self.strategy,self.limit/(1024*1024))
        other.required=self.required.copy()
        # A new parallel arc (or an adjacent closure) may change old matches.
        # Test the entire buffered feature domain, not merely the tile bbox:
        # MVT features can legally extend beyond their nominal tile.
        c=network.car;new_edges={c.arc_edge[a] for a in range(len(self.network.car.arc_edge),len(c.arc_edge))}
        for key,entry in self.indices.items():
            features,index,size=entry
            if new_edges and features:
                if not hasattr(index,'domain'):
                    z,x,y=key;s,w,n,e=tile_bbox((y,x),z);center=((s+n)/2,(w+e)/2)
                    radius=max((max(distance(center,p),distance(center,q))+distance(p,q)/2+30.
                                for feature in features for p,q in zip(feature.points,feature.points[1:])),default=0.)
                    index.domain=center,radius
                if any(e in new_edges for e in network.car_index.candidates(*index.domain)):continue
            other.indices[key]=entry;other.size+=size
        return other
    def _index(self,key,features,run,cancel=None):
        # The pinned run owns temporary indices, even if the persistent
        # geometry cache is disabled or cannot fit this payload.
        owner=getattr(run,'_meetup_index_owner',None)
        if owner is not self.network:
            run._meetup_index_owner=self.network;run._meetup_indices={}
        local=run._meetup_indices;cached=local.get(key)
        if cached is not None and cached[0] is features:return cached
        cached=self.indices.pop(key,None)
        if cached is not None:
            if cached[0] is features:self.indices[key]=cached;local[key]=cached;return cached
            self.size-=cached[2]
        index=_SegmentIndex(features,self,cancel)
        size=1024+64*len(index.rows)+48*sum(map(len,index.rows.values()))
        cached=(features,index,size);local[key]=cached
        budget=3*self.limit//4
        if size<=budget:
            self.indices[key]=cached;self.size+=size
            while self.size>budget:
                _,entry=self.indices.popitem(last=False);self.size-=entry[2]
        return cached
    def tiles(self,arc):
        cached=self.required.pop(arc,None)
        if cached is None:
            c=self.network.car;cached=segment_tiles(c.point(c.arc_u[arc]),c.point(c.arc_v[arc]),zoom=self.zoom)
        capacity=self.limit//512
        if capacity and len(cached)<=16:
            self.required[arc]=cached
            while len(self.required)>capacity:self.required.popitem(last=False)
        return cached
    def _adjacent_closure(self,arc,feature,l,r):
        """Suppress only proven junction spill from the same feature."""
        c=self.network.car
        nodes=[]
        if l<=1e-8:nodes.append(c.arc_u[arc])
        if r>=1-1e-8:nodes.append(c.arc_v[arc])
        for n in nodes:
            for other in (*c.outgoing(n),*row(c.node_in_offsets,c.node_in_arcs,n)):
                if c.arc_edge[other]==c.arc_edge[arc] or not compatible(feature,ROADS[c.arc_road[other]]):continue
                a,b=c.point(c.arc_u[other]),c.point(c.arc_v[other])
                for p,q in zip(feature.points,feature.points[1:]):
                    hit=_overlap(a,b,p,q,length=c.arc_len[other])
                    if hit and (hit[1]-hit[0])*c.arc_len[other]>=3. and (c.arc_u[other]==n and hit[0]<=1e-8 or c.arc_v[other]==n and hit[1]>=1-1e-8):
                        return True
        return False

    def road_key(self,a):
        c=self.network.car
        # A rate is relative to the model's base time, so don't share it
        # across incompatible speed models even for identical geometry.
        return c.edge_way[c.arc_edge[a]],c.point(c.arc_u[a]),c.point(c.arc_v[a]),c.arc_base_time[a]

    def bulk(self,run,cancel=None):
        """All vector features plus fully covered free-flow arcs before solving."""
        loaded={k for kind,k in run.snapshot if kind=='vector'}
        history=getattr(run,'history',{}) if self.strategy!='raster' else {}
        # Hybrid observations can fall back to raster when vectors are missing.
        key=({k:v for k,v in run.snapshot.items() if k[0]=='vector' or self.strategy!='vector'},dict(history))
        cached=getattr(self,'_bulk',None)
        if cached is not None and cached[0]==key:return cached[1].copy()
        if not loaded and not history:return Evidence()
        c=self.network.car;hits=set()
        for k in sorted(loaded):hits.update(self._index(k,run.get('vector',k),run,cancel)[1].rows)
        if history:
            ways={k[0] for k in history}
            for a,e in enumerate(c.arc_edge):
                if cancel and a%4096==0:cancel()
                if c.edge_way[e] in ways and self.road_key(a) in history:hits.add(a)
        # Strict interior arcs need no spherical halo enumeration. The
        # same conservative clearance test also supplies free-flow coverage.
        nodes=[None]*len(c.lat);covered=bytearray(len(c.arc_u)) if loaded else b''
        if loaded:
            edges=_latitude_edges(self.zoom);N=1<<self.zoom
            boxes={k:tile_bbox((k[2],k[1]),self.zoom) for k in loaded}
            south=-90. if any(k[2]==N-1 for k in loaded) else min(b[0] for b in boxes.values())
            north=90. if any(k[2]==0 for k in loaded) else max(b[2] for b in boxes.values())
            west=min(b[1] for b in boxes.values());east=max(b[3] for b in boxes.values())
            scales={k:360/N*cos(radians(max(abs(b[0]),abs(b[2])))) for k,b in boxes.items()}
            for i,(lat,lon) in enumerate(zip(c.lat,c.lon)):
                if cancel and i%4096==0:cancel()
                if not south<=lat<=north:continue
                if lon==180.:lon=-180.
                if not west<=lon<=east:continue
                y=max(0,min(N-1,bisect_right(edges,-lat)-1));xx=((lon+180)%360)/360*N;x=min(N-1,floor(xx))
                k=(self.zoom,x,y)
                if k not in boxes:continue
                s,w,n,e=boxes[k]
                scale=scales[k];clearance=R*radians(min(n-lat,lat-s,(xx-x)*scale,(1-xx+x)*scale))
                nodes[i]=(k,clearance)
        result={}
        for a in hits:
            if cancel:cancel()
            entry=nodes[c.arc_u[a]]
            result[a]=self.observe(a,run,(entry[0],)) if entry and entry[1]>2*(c.arc_len[a]+20.) else self.observe(a,run)
        if loaded:
            for a,u in enumerate(c.arc_u):
                if cancel and a%4096==0:cancel()
                entry=nodes[u]
                if a in result or entry is None:continue
                if entry[1]>2*(c.arc_len[a]+20.) or self.tiles(a)<=loaded:covered[a]=1
        self._bulk=key,Evidence(result,bytes(covered));return self._bulk[1].copy()

    def observe(self,arc,run,required=None):
        required=sorted(self.tiles(arc)) if required is None else required;payload=[run.get('vector',k) for k in required];full=all(p is not None for p in payload)
        if self.strategy=='raster' and not any(p is not None for p in payload):
            o=raster_estimate(self.network,arc,run,self.zoom)
            return replace(o,coverage_checked=all(run.get('raster',k) is not None for k in required))
        hits={hit for k,f in zip(required,payload) if f is not None for hit in self._index(k,f,run)[1].rows.get(arc,())}
        if not hits:
            history=getattr(run,'history',{}) if self.strategy!='raster' else {}
            carried=history.get(self.road_key(arc)) if history else None
            if carried:
                return Observation('vector_carried' if full else 'unknown',1.,1.,1. if full else inf,
                                   tuple((l,r,rate if full else 1.,rate,rate if full else inf) for l,r,rate in carried))
            if full:return _FREE
            if not any(p is not None for p in payload):return green_observation(self.network,arc,run,self.zoom) or Observation('unknown')
            return Observation('unknown')
        cuts=sorted({0.,1.}|{x for l,r,*_ in hits for x in (l,r)});pieces=[];has_gap=False;uncertain=False;exact=False
        ambiguous_closure=any(closed and amb for _,_,_,amb,closed in hits)
        for l,r in zip(cuts,cuts[1:]):
            rows=[(rate,amb) for a,b,rate,amb,_ in hits if a<=l and b>=r]
            definite=[rate for rate,amb in rows if not amb and rate is not None]
            possible=[rate for rate,amb in rows if amb or rate is None]
            exact|=bool(definite);uncertain|=bool(possible);has_gap|=not rows
            nom=max(definite,default=1.)
            hi=max([nom]+[inf if rate is None else rate for rate in possible]) if full else inf
            if (nom,hi)!=(1.,1. if full else inf):pieces.append((l,r,nom,nom,hi))
        state='partial_vector' if not full or uncertain and exact else 'ambiguous' if uncertain else 'vector_fallback' if has_gap else 'vector'
        return Observation(state,1.,1.,1. if full else inf,tuple(pieces),ambiguous_closure,coverage_checked=full and state not in KNOWN)

    def record_history(self,arcs,observations,run):
        remember=getattr(run,'remember_road',None)
        if remember is None or self.strategy=='raster':return
        for a in arcs:
            o=observations.get(a)
            if o is None:continue
            if o.state=='closed' or o.nominal==inf or any(n==inf for _,_,_,n,_ in o.pieces):pieces=()
            elif o.state in ('vector','vector_fallback'):
                pieces=tuple((l,r,n) for l,r,_,n,_ in o.pieces if 1.<n<inf)
            else:continue
            remember(self.road_key(a),pieces,self.tiles(a))


def _pixel(point,tile,size):
    z,x,y=tile;n=1<<z
    return ((point[1]+180)/360*n-x)*size,((1-asinh(tan(radians(point[0])))/pi)/2*n-y)*size


def _green(r,g,b,a):
    if a<8:return 0
    t=max(0.,min(1.,(g-165)/64));tol=min(32.,2.+255./a)
    if g-r<35 or g-b<20 or b-r<15 or abs(r-(39+3*t))>tol or abs(g-(165+64*t))>tol or abs(b-(94+29*t))>tol:return -1
    return 2 if a==255 and g>=180 else 1


def raster_candidate(network,arc):
    # Raster cannot distinguish two directions on the same road. Keep
    # that case in the vector queue rather than certify both from a pixel.
    c=network.car;e=c.arc_edge[arc]
    return c.edge_arc_offsets[e+1]-c.edge_arc_offsets[e]==1


def _competing_road(network,arc,p,radius):
    c=network.car;ends={c.arc_u[arc],c.arc_v[arc]}
    return any(e!=c.arc_edge[arc] and not ends.intersection(c.endpoints(e)) for e,_,_,_ in network.car_index.radius(p,radius))


def green_observation(network,arc,run,zoom=13):
    N=1<<zoom
    if not raster_candidate(network,arc):return None
    c=network.car;a,b=c.point(c.arc_u[arc]),c.point(c.arc_v[arc]);length=c.arc_len[arc]
    if abs(a[0])>80 or abs(b[0])>80:return None
    # Require positive green core and no foreign color across the full
    # sampled pixel corridor, including tile seams. Dense samples overlap.
    pixel_m=40075016.686*min(cos(radians(a[0])),cos(radians(b[0])))/(N*512)
    count=max(1,ceil(length/(pixel_m*.4)))
    if count>4096:return None
    for i in range(count+1):
        p=interpolate(a,b,i/count);y,x=point_tile(p,zoom);tile=(zoom,x,y);entry=run.get('raster',tile)
        if entry is None:return None
        size,data=entry;u,v=map(floor,_pixel(p,tile,size));core=False
        # Any nearby competing physical road makes raster attribution unsafe.
        if _competing_road(network,arc,p,max(5.,pixel_m*3)):return None
        for du in (-1,0,1):
            for dv in (-1,0,1):
                tx,ty=u+du,v+dv;key=(zoom,(x+tx//size)%N,y+ty//size);other=run.get('raster',key)
                if other is None or other[0]!=size:return None
                k=((ty%size)*size+tx%size)*4;cls=_green(*other[1][k:k+4])
                if cls<0:return None
                core|=cls==2
        if not core:return None
    return Observation('raster_green',1.,1/0.875,1/.75)


# Pure raster supplies a nominal estimate only, never a closure authority.
_PALETTE={(42,229,123):.875,(255,193,5):.55,(251,45,9):.25,(173,0,0):.075}
def raster_estimate(network,arc,run,zoom=13):
    c=network.car
    if not raster_candidate(network,arc):return Observation('raster_unknown')
    a,b=c.point(c.arc_u[arc]),c.point(c.arc_v[arc]);count=min(128,max(3,ceil(c.arc_len[arc]/8)))
    rates=[]
    for i in range(count):
        p=interpolate(a,b,(i+.5)/count);y,x=point_tile(p,zoom);key=(zoom,x,y)
        tile=run.get('raster',key)
        if tile is None:return Observation('raster_unknown')
        # A nearby independent road makes this color assignment unreliable.
        if _competing_road(network,arc,p,12.):return Observation('raster_unknown')
        size,data=tile;u,v=map(floor,_pixel(p,key,size));colors=set()
        for tx in range(max(0,u-1),min(size,u+2)):
            for ty in range(max(0,v-1),min(size,v+2)):
                k=(ty*size+tx)*4;rgba=data[k:k+4]
                if rgba[3]==255 and tuple(rgba[:3]) in _PALETTE:colors.add(_PALETTE[tuple(rgba[:3])])
        if len(colors)!=1:return Observation('raster_unknown')
        rates.append(1/next(iter(colors)))
    return Observation('raster_estimate',1.,sum(rates)/count,inf)
