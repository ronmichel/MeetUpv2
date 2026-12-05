"""Evidence and interval cost vectors. Unknown is never a verified upper."""
from array import array
from collections import OrderedDict
from dataclasses import dataclass
from math import inf,isfinite

KNOWN={'vector','vector_fallback','unmonitored','raster_green'}

@dataclass(frozen=True,slots=True)
class Observation:
    state:str
    lo:float=1.
    nominal:float=1.
    hi:float=inf
    # Fractions along the directed arc; each piece has dimensionless rates.
    pieces:tuple=()

    def __post_init__(self):
        if self.state not in KNOWN|{'unknown','partial_vector','raster_unknown','raster_estimate','raster_needs_vector','ambiguous','closed'}:raise ValueError('unknown observation state')
        if not .75<=self.lo<=self.nominal<=self.hi:raise ValueError('invalid traffic interval')
        last=0.
        for a,b,lo,nom,hi in self.pieces:
            if not last<=a<b<=1 or not .75<=lo<=nom<=hi:raise ValueError('invalid traffic pieces')
            last=b

    @property
    def known(self):return self.state in KNOWN or self.state=='closed' or self.state=='ambiguous' and isfinite(self.hi)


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
    """Dense full-arc costs plus sparse exact interval overrides."""
    def __init__(self,car,observations=None,kind='nominal',*,enabled=True):
        if kind not in ('lower','nominal','upper'):raise ValueError('invalid traffic view')
        self.kind=kind;self.enabled=enabled;self.pieces={};self.states={};self.known=set()
        self.costs=array('d',[inf])*len(car.arc_base_time) if enabled and kind=='upper' else array('d',car.arc_base_time)
        self.faster=False
        if not enabled:return
        from ..csr_graph import UNRESTRICTED
        faster=set()
        if kind=='lower':
            for a in getattr(car,'unrestricted',()):self.costs[a]=car.arc_base_time[a]*.75;faster.add(a)
        pos={'lower':0,'nominal':1,'upper':2}[kind]
        for a,o in (observations or {}).items():
            base=car.arc_base_time[a];rate=(o.lo,o.nominal,o.hi)[pos]
            if kind=='lower' and car.arc_flags[a]&UNRESTRICTED and (not o.known or o.state=='raster_green'):rate=min(rate,.75)
            if kind=='upper' and not o.known or o.state=='closed':rate=inf
            faster.discard(a)
            if rate<1 or any((lo,nom,hi)[pos]<1 for _,_,lo,nom,hi in o.pieces):faster.add(a)
            self.costs[a]=base*rate
            self.states[a]=o.state
            if o.known and (isfinite(o.hi) or o.state=='closed'):self.known.add(a)
            if o.pieces:
                self.pieces[a]=tuple((l,r,base*(lo,nom,hi)[pos]) for l,r,lo,nom,hi in o.pieces)
        self.faster=bool(faster)
    def cost(self,a,l=0.,r=1.):
        if r<=l:return 0.
        pieces=self.pieces.get(a)
        return interval_cost(self.costs[a],pieces,l,r) if pieces else (r-l)*self.costs[a]
    def complete(self,arcs):
        return all(a in self.known for a in arcs) if self.enabled else True


def segment_tiles(a,b,halo=20.,zoom=13):
    """Conservative tile set, including possible seam observations."""
    from math import ceil,cos,radians,degrees
    from ..tile_grid import R,point_tile,interpolate,distance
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


def _overlap(a,b,c,d,limit=12.):
    """Directed overlap in a local tangent chart, with a conservative angle gate.

    This is evidence matching, not a proof of legal connectivity. Long
    curved or polar segments remain ambiguous instead of invented matches.
    """
    from math import cos,radians,hypot
    from ..tile_grid import R,distance
    length=distance(a,b)
    if length>10000 or abs(a[0])>80:return None
    scale=R*cos(radians(a[0]));y=R
    def xy(p):return radians((p[1]-a[1]+180)%360-180)*scale,radians(p[0]-a[0])*y
    bx,by=xy(b);den=hypot(bx,by)
    if den<=1e-8:return None
    ux,uy=bx/den,by/den
    p,q=xy(c),xy(d);dx,dy=q[0]-p[0],q[1]-p[1];l=hypot(dx,dy)
    if l<=1e-8 or (dx*ux+dy*uy)/l<.94:return None
    s,t=(p[0]*ux+p[1]*uy)/den,(q[0]*ux+q[1]*uy)/den
    if t<=0 or s>=1:return None
    low,high=max(0.,s),min(1.,t)
    if high<=low:return None
    ec,ed=abs(p[0]*uy-p[1]*ux),abs(q[0]*uy-q[1]*ux)
    if max(ec,ed)>limit:return None
    return low,high


def _cells(a,b,halo=0.,limit=4096):
    """Conservative ~110 m angular grid for the local tangent matcher."""
    from math import floor,cos,radians,degrees
    from ..tile_grid import R
    d=degrees(halo/R)
    lon_pad=d/max(.001,cos(radians(min(89.999,max(abs(a[0]),abs(b[0]))+d))))
    lon=a[1]+(b[1]-a[1]+180)%360-180
    x0,x1=floor((min(a[1],lon)-lon_pad)*1000),floor((max(a[1],lon)+lon_pad)*1000)
    y0,y1=floor((min(a[0],b[0])-d)*1000),floor((max(a[0],b[0])+d)*1000)
    if (x1-x0+1)*(y1-y0+1)>limit:return None
    return ((x%360000,y) for x in range(x0,x1+1) for y in range(y0,y1+1))


class _SegmentIndex:
    def __init__(self,features):
        from collections import defaultdict
        self.rows=[];self.cells=defaultdict(list);self.large=[]
        for f in features:
            for p,q in zip(f.points,f.points[1:]):
                i=len(self.rows);self.rows.append((f,p,q));keys=_cells(p,q,limit=256)
                if keys is None:self.large.append(i)
                else:
                    for key in keys:self.cells[key].append(i)
    def candidates(self,a,b):
        keys=_cells(a,b,halo=13.)
        if keys is None:return iter(self.rows)
        ids=set(self.large)
        for key in keys:ids.update(self.cells.get(key,()))
        return (self.rows[i] for i in sorted(ids))


class Matcher:
    """Match only arcs on a requested witness; reject parallel ambiguity."""
    def __init__(self,network,zoom=13,strategy='vector',cache_mib=16):
        self.network=network;self.required=OrderedDict();self.zoom=zoom;self.indices=OrderedDict();self.strategy=strategy
        self.limit=max(0,int(cache_mib*1024*1024));self.size=0;self.observations=OrderedDict()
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
        other.required=self.required.copy();other.indices=self.indices.copy();other.size=self.size
        other.observations=self.observations.copy()
        return other
    def _index(self,key,features,run):
        # The pinned run owns temporary indices, even if the persistent
        # geometry cache is disabled or cannot fit this payload.
        local=getattr(run,'_meetup_indices',None)
        if local is None:local={};run._meetup_indices=local
        cached=local.get(key)
        if cached is not None and cached[0] is features:return cached
        cached=self.indices.pop(key,None)
        if cached is not None:
            if cached[0] is features:self.indices[key]=cached;local[key]=cached;return cached
            self.size-=cached[3]
        index=_SegmentIndex(features)
        # Conservative accounting for rows, coordinates and cell references.
        size=1024+256*len(index.rows)+256*len(index.cells)+40*sum(map(len,index.cells.values()))
        cached=(features,index,object(),size);local[key]=cached
        if size<=self.limit//2:
            self.indices[key]=cached;self.size+=size
            while self.size>self.limit//2:
                _,entry=self.indices.popitem(last=False);self.size-=entry[3]
        return cached
    def tiles(self,arc):
        cached=self.required.pop(arc,None)
        if cached is None:
            c=self.network.car;cached=segment_tiles(c.point(c.arc_u[arc]),c.point(c.arc_v[arc]),zoom=self.zoom)
        capacity=self.limit//(4*2048)
        if capacity and len(cached)<=16:
            self.required[arc]=cached
            while len(self.required)>capacity:self.required.popitem(last=False)
        return cached
    def _adjacent_closure(self,arc,feature,l,r):
        """Suppress only proven junction spill from the same feature."""
        from ..csr_graph import ROADS,row
        c=self.network.car
        nodes=[]
        if l<=1e-8:nodes.append(c.arc_u[arc])
        if r>=1-1e-8:nodes.append(c.arc_v[arc])
        for n in nodes:
            for other in (*c.outgoing(n),*row(c.node_in_offsets,c.node_in_arcs,n)):
                if c.arc_edge[other]==c.arc_edge[arc] or not compatible(feature,ROADS[c.arc_road[other]]):continue
                a,b=c.point(c.arc_u[other]),c.point(c.arc_v[other])
                for p,q in zip(feature.points,feature.points[1:]):
                    hit=_overlap(a,b,p,q)
                    if hit and (hit[1]-hit[0])*c.arc_len[other]>=3. and (c.arc_u[other]==n and hit[0]<=1e-8 or c.arc_v[other]==n and hit[1]>=1-1e-8):
                        return True
        return False

    def observe(self,arc,run):
        from ..csr_graph import ROADS,UNRESTRICTED
        from ..tile_grid import interpolate
        c=self.network.car;a,b=c.point(c.arc_u[arc]),c.point(c.arc_v[arc]);road=ROADS[c.arc_road[arc]]
        required=sorted(self.tiles(arc));payload=[run.get('vector',k) for k in required];full=all(p is not None for p in payload)
        if not any(p is not None for p in payload):
            if self.strategy=='raster':return raster_estimate(self.network,arc,run,self.zoom)
            return green_observation(self.network,arc,run,self.zoom) or Observation('unknown')
        entries=[self._index(k,f,run) if f is not None else None for k,f in zip(required,payload)]
        signature=(arc,tuple(e[2] if e else 0 for e in entries))
        cached=self.observations.pop(signature,None)
        generation=len(c.edge_len)
        if cached is not None:
            value,old_generation,probes=cached
            if generation==old_generation or probes is not None and all(
                tuple(sorted(e for e,_,_,_ in self.network.car_index.radius(p,12.)))==edges for p,edges in probes
            ):
                self.observations[signature]=(value,generation,probes)
                return value
        probes=[];spill=False
        hits=[];uncertain=False;base=c.arc_len[arc]/c.arc_base_time[arc]*3.6
        from ..tile_grid import distance
        for entry in entries:
            if entry is None:continue
            for f,p,q in entry[1].candidates(a,b):
                if not compatible(f,road):continue
                overlap=_overlap(a,b,p,q)
                if overlap is None:continue
                l,r=overlap;middle=interpolate(a,b,(l+r)/2)
                # A tiny endpoint overlap of a much longer closure may be
                # junction spill. Do not invent a closure or certify it open.
                if f.closed and (l<=1e-8 or r>=1-1e-8) and (r-l)*c.arc_len[arc]<3. and distance(p,q)>10.:
                    spill=True
                    if not self._adjacent_closure(arc,f,l,r):uncertain=True
                    continue
                # Reject this feature's ambiguous assignment, not a
                # different, independently matched closure on the arc.
                conflict=False
                nearby=tuple(self.network.car_index.radius(middle,12.))
                if len(probes)<9:probes.append((middle,tuple(sorted(e for e,_,_,_ in nearby))))
                for e,_,_,_ in nearby:
                    if e==c.arc_edge[arc]:continue
                    if set(c.endpoints(e))&{c.arc_u[arc],c.arc_v[arc]}:continue
                    for other in c.arcs(e):
                        if compatible(f,ROADS[c.arc_road[other]]) and _overlap(c.point(c.arc_u[other]),c.point(c.arc_v[other]),p,q):conflict=True;break
                    if conflict:break
                if conflict:uncertain=True;continue
                if f.closed:rate=inf
                elif f.absolute is not None:rate=max(.75 if c.arc_flags[arc]&UNRESTRICTED else 1.,base/max(1.,f.absolute))
                elif f.relative is not None:rate=max(1.,1/max(.02,f.relative))
                else:uncertain=True;continue
                hits.append((l,r,rate))
        # A new junction neighbour may change spill attribution. Do not
        # carry those observations across an append with new car edges.
        dependencies=tuple(probes) if not spill and len(probes)<=8 and all(len(es)<=16 for _,es in probes) else None
        if not hits:return self._remember(signature,Observation('ambiguous') if uncertain else Observation('unmonitored',1,1,1) if full else Observation('unknown'),generation,dependencies)
        cuts=sorted({0.,1.}|{x for l,r,_ in hits for x in (l,r)});pieces=[];has_gap=False
        for l,r in zip(cuts,cuts[1:]):
            rates={v for a,b,v in hits if a<=l and b>=r}
            if not rates:has_gap=True;continue
            rate=max(rates);pieces.append((l,r,rate,rate,rate))
        full=full and not uncertain
        return self._remember(signature,Observation('vector_fallback' if full and has_gap else 'vector' if full else 'partial_vector',1,1,1 if full else inf,tuple(pieces)),generation,dependencies)
    def _remember(self,key,value,generation,dependencies):
        # Bounded by entry count and interval complexity; never reuse an
        # observation after any required payload generation changes.
        capacity=self.limit//(4*1024)
        if capacity and len(value.pieces)<=8 and len(key[1])<=16:
            self.observations[key]=(value,generation,dependencies)
            while len(self.observations)>capacity:self.observations.popitem(last=False)
        return value


def _pixel(point,tile,size):
    from math import asinh,tan,radians,pi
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
    from math import ceil,cos,radians,floor
    from ..tile_grid import point_tile,interpolate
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
    from math import ceil,floor
    from ..tile_grid import point_tile,interpolate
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
