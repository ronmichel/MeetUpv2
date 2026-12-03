"""Evidence and interval cost vectors. Unknown is never a verified upper."""
from array import array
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
        if self.state not in KNOWN|{'unknown','partial_vector','raster_unknown','raster_needs_vector','ambiguous','closed'}:raise ValueError('unknown observation state')
        if not 1<=self.lo<=self.nominal<=self.hi:raise ValueError('invalid traffic interval')
        last=0.
        for a,b,lo,nom,hi in self.pieces:
            if not last<=a<b<=1 or not 1<=lo<=nom<=hi:raise ValueError('invalid traffic pieces')
            last=b

    @property
    def known(self):return self.state in KNOWN or self.state=='closed' or self.state=='ambiguous' and isfinite(self.hi)


class TrafficCostView:
    """Dense full-arc costs plus sparse exact interval overrides."""
    def __init__(self,car,observations=None,kind='nominal',*,enabled=True):
        if kind not in ('lower','nominal','upper'):raise ValueError('invalid traffic view')
        self.kind=kind;self.enabled=enabled;self.costs=array('d');self.pieces={};self.states={};self.known=set()
        pos={'lower':0,'nominal':1,'upper':2}[kind]
        for a,base in enumerate(car.arc_base_time):
            o=(observations or {}).get(a) if enabled else Observation('unmonitored',1,1,1)
            if o is None:o=Observation('unknown')
            rate=(o.lo,o.nominal,o.hi)[pos]
            if kind=='upper' and not o.known:rate=inf
            if o.state=='closed':rate=inf
            self.costs.append(base*rate)
            if enabled:
                self.states[a]=o.state
                if o.known and (isfinite(o.hi) or o.state=='closed'):self.known.add(a)
            if o.pieces:
                self.pieces[a]=tuple((l,r,base*(lo,nom,hi)[pos]) for l,r,lo,nom,hi in o.pieces)
    def cost(self,a,l=0.,r=1.):
        if r<=l:return 0.
        cursor=l;total=0.
        for x,y,rate in self.pieces.get(a,()):
            x=max(l,x);y=min(r,y)
            if y<=x:continue
            if x>cursor:total+=(x-cursor)*self.costs[a]
            total+=(y-x)*rate;cursor=y
        if cursor<r:total+=(r-cursor)*self.costs[a]
        return total
    def complete(self,arcs):
        return all(a in self.known for a in arcs) if self.enabled else True


def segment_tiles(a,b,halo=20.):
    """Conservative z13 tile set, including possible seam observations."""
    from math import ceil,cos,radians,degrees
    from ..tile_grid import R,N,point_tile,interpolate,distance
    count=max(1,ceil(distance(a,b)/1000));out=set()
    for i in range(count):
        p,q=interpolate(a,b,i/count),interpolate(a,b,(i+1)/count);m=interpolate(p,q,.5)
        lat=degrees((distance(p,q)/2+halo)/R);lon=lat/max(.001,cos(radians(min(89.999,abs(m[0])+lat))))
        y0,x0=point_tile((m[0]+lat,m[1]-lon));y1,x1=point_tile((m[0]-lat,m[1]+lon))
        width=(x1-x0)%N+1
        for y in range(y0,y1+1):
            for k in range(width):out.add((13,(x0+k)%N,y))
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
    return low,high,max(ec,ed)


class Matcher:
    """Match only arcs on a requested witness; reject parallel ambiguity."""
    def __init__(self,network):self.network=network;self.required={}
    def tiles(self,arc):
        if arc not in self.required:
            c=self.network.car;self.required[arc]=segment_tiles(c.point(c.arc_u[arc]),c.point(c.arc_v[arc]))
        return self.required[arc]
    def observe(self,arc,run):
        from ..csr_graph import ROADS
        from ..tile_grid import interpolate
        c=self.network.car;a,b=c.point(c.arc_u[arc]),c.point(c.arc_v[arc]);road=ROADS[c.arc_road[arc]]
        required=self.tiles(arc);payload=[run.get('vector',k) for k in required];full=all(p is not None for p in payload)
        if not any(p is not None for p in payload):return green_observation(self.network,arc,run) or Observation('unknown')
        hits=[];ambiguous=False;base=c.arc_len[arc]/c.arc_base_time[arc]*3.6
        for features in payload:
            for f in features or ():
                if not compatible(f,road):continue
                for p,q in zip(f.points,f.points[1:]):
                    overlap=_overlap(a,b,p,q)
                    if overlap is None:continue
                    l,r,error=overlap;middle=interpolate(a,b,(l+r)/2)
                    # Reject geometrically indistinguishable parallel ways.
                    for e,_,_,d in self.network.car_index.radius(middle,12.):
                        if e==c.arc_edge[arc]:continue
                        if set(c.endpoints(e))&{c.arc_u[arc],c.arc_v[arc]}:continue
                        for other in c.arcs(e):
                            if compatible(f,ROADS[c.arc_road[other]]) and _overlap(c.point(c.arc_u[other]),c.point(c.arc_v[other]),p,q):ambiguous=True
                    if f.closed:rate=inf
                    elif f.absolute is not None:rate=max(1.,base/max(1.,f.absolute))
                    elif f.relative is not None:rate=1/max(.02,f.relative)
                    else:ambiguous=True;continue
                    hits.append((l,r,rate))
        if ambiguous:return Observation('ambiguous')
        if not hits:return Observation('unmonitored',1,1,1) if full else Observation('unknown')
        cuts=sorted({0.,1.}|{x for l,r,_ in hits for x in (l,r)});pieces=[];has_gap=False
        for l,r in zip(cuts,cuts[1:]):
            rates={v for a,b,v in hits if a<=l and b>=r}
            if not rates:has_gap=True;continue
            if len(rates)>1:return Observation('ambiguous')
            rate=rates.pop();pieces.append((l,r,rate,rate,rate))
        return Observation('vector_fallback' if full and has_gap else 'vector' if full else 'partial_vector',1,1,1 if full else inf,tuple(pieces))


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
    return len(tuple(network.car.arcs(network.car.arc_edge[arc])))==1


def green_observation(network,arc,run):
    from math import ceil,cos,radians,floor
    from ..tile_grid import point_tile,interpolate,N,distance
    if not raster_candidate(network,arc):return None
    c=network.car;a,b=c.point(c.arc_u[arc]),c.point(c.arc_v[arc]);length=c.arc_len[arc]
    if abs(a[0])>80 or abs(b[0])>80:return None
    # Require positive green core and no foreign color across the full
    # sampled pixel corridor, including tile seams. Dense samples overlap.
    pixel_m=40075016.686*min(cos(radians(a[0])),cos(radians(b[0])))/(N*512)
    count=max(1,ceil(length/(pixel_m*.4)))
    if count>4096:return None
    for i in range(count+1):
        p=interpolate(a,b,i/count);y,x=point_tile(p);tile=(13,x,y);entry=run.get('raster',tile)
        if entry is None:return None
        size,data=entry;u,v=map(floor,_pixel(p,tile,size));core=False
        # Any nearby competing physical road makes raster attribution unsafe.
        for e,_,_,d in network.car_index.radius(p,max(5.,pixel_m*3)):
            if e!=c.arc_edge[arc] and not set(c.endpoints(e))&{c.arc_u[arc],c.arc_v[arc]}:return None
        for du in (-1,0,1):
            for dv in (-1,0,1):
                tx,ty=u+du,v+dv;key=(13,(x+tx//size)%N,y+ty//size);other=run.get('raster',key)
                if other is None or other[0]!=size:return None
                k=((ty%size)*size+tx%size)*4;cls=_green(*other[1][k:k+4])
                if cls<0:return None
                core|=cls==2
        if not core:return None
    return Observation('raster_green',1.,1/0.875,1/.75)
