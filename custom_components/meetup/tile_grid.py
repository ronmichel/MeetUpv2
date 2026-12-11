"""Spherical geometry and z13 tiles, independent of the map provider."""
from dataclasses import dataclass
from functools import cached_property,lru_cache
from math import asin, atan, atan2, cos, degrees, floor, hypot, pi, radians, sin, sinh, sqrt, tan, log, ceil, inf

R=6371008.8
N=8192
SAFETY=2.0
CACHE_SCHEMA='xyz13-v4'
CAR_CAP=160/3.6

def vector(p):
    a,b=map(radians,p)
    c=cos(a)
    return c*cos(b),c*sin(b),sin(a)

def dot(a,b):return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]
def cross(a,b):return a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]
def unit(a):
    n=sqrt(dot(a,a))
    return (a[0]/n,a[1]/n,a[2]/n) if n else a

def coord(v):return degrees(atan2(v[2],hypot(v[0],v[1]))),degrees(atan2(v[1],v[0]))

def distance(p,q):
    a,b=radians(p[0]),radians(q[0]);dl=radians(q[1]-p[1])
    h=sin((b-a)/2)**2+cos(a)*cos(b)*sin(dl/2)**2
    return 2*R*asin(sqrt(min(1.,max(0.,h))))

def interpolate(p,q,f):
    if f<=0:return p
    if f>=1:return q
    a,b=vector(p),vector(q);angle=distance(p,q)/R
    if angle<1e-14:return p
    den=sin(angle)
    if abs(den)<1e-14:raise ValueError('Antipodal road segment')
    l,r=sin((1-f)*angle),sin(f*angle)
    return coord(tuple((l*x+r*y)/den for x,y in zip(a,b)))

def project(p,a,b,*,length=None,pv=None):
    # Identical coordinates are endpoints, not infinitesimal interior
    # positions: a one-way edge must not strand a node-exact GPS root.
    if p==a:return 0.,a,0.
    if p==b:return 1.,b,0.
    if length is None:length=distance(a,b)
    if length<=1e-8:return 0.,a,distance(p,a)
    av=vector(a);pv=vector(p) if pv is None else pv
    # Stable great-circle normal from local tangent components: subtracting
    # products of nearly identical unit vectors loses precision on short roads.
    phi,lon=map(radians,a);dl=radians(b[1]-a[1]);cb=cos(radians(b[0]))
    sp,cp=sin(phi),cos(phi);sl,cl=sin(lon),cos(lon)
    east=cb*sin(dl);north=sin(radians(b[0]-a[0]))+2*sp*cb*sin(dl/2)**2
    n=unit((-east*sp*cl+north*sl,-east*sp*sl-north*cl,east*cp));k=dot(pv,n)
    v=unit((pv[0]-k*n[0],pv[1]-k*n[1],pv[2]-k*n[2]))
    da,db=distance(p,a),distance(p,b)
    best=(0.,a,da) if da<=db else (1.,b,db)
    for w in (v,(-v[0],-v[1],-v[2])):
        t=atan2(dot(cross(av,w),n),dot(av,w))
        if 0<t<length/R:
            q=coord(w);d=distance(p,q)
            if d<best[2] or d==best[2] and t*R/length<best[0]:best=(t*R/length,q,d)
    return best

def destination(p,bearing,meters):
    a,b=map(radians,p);t=radians(bearing);d=meters/R
    z=asin(max(-1.,min(1.,sin(a)*cos(d)+cos(a)*sin(d)*cos(t))))
    lon=b+atan2(sin(t)*sin(d)*cos(a),cos(d)-sin(a)*sin(z))
    return degrees(z),(degrees(lon)+180)%360-180

def point_tile(p,zoom=13):
    n=1<<zoom
    a=max(-85.05112878,min(85.05112878,p[0]));b=(p[1]+180)%360
    y=floor((1-log(tan(radians(a))+1/cos(radians(a)))/pi)*n/2)
    return max(0,min(n-1,y)),min(n-1,floor(b/360*n))

def tile_bbox(key,zoom=13):
    y,x=key;n=1<<zoom
    def lat(v):return degrees(atan(sinh(pi*(1-2*v/n))))
    return lat(y+1),x*360/n-180,lat(y),(x+1)*360/n-180

@lru_cache(maxsize=7)
def latitude_edges(zoom=13):return tuple(-tile_bbox((y,0),zoom)[2] for y in range(1<<zoom))

def neighbors(key):
    y,x=key
    return tuple((y+a,(x+b)%N) for a in (-1,0,1) for b in (-1,0,1) if (a or b) and 0<=y+a<N)

@lru_cache(maxsize=4096)
def tile_area(key):
    s,w,n,e=tile_bbox(key)
    return R**2*radians(e-w)*(sin(radians(n))-sin(radians(s)))/1e6

@dataclass(frozen=True)
class Coverage:
    keys:frozenset
    def contains(self,p):return point_tile(p) in self.keys
    @cached_property
    def area(self):return sum(map(tile_area,self.keys))
    @cached_property
    def _frontier(self):return frozenset(j for k in self.keys for j in neighbors(k))-self.keys
    def frontier(self):return self._frontier
    @cached_property
    def _edges(self):
        sides=[]
        for y,x in sorted(self.keys):
            s,w,n,e=tile_bbox((y,x))
            sides.extend((k,a,b) for k,a,b in (((y-1,x),(n,w),(n,e)),((y+1,x),(s,w),(s,e)),((y,(x-1)%N),(s,w),(n,w)),((y,(x+1)%N),(s,e),(n,e))) if k not in self.keys)
        return tuple(sides)
    def sides(self):
        yield from ((k,a,b) for k,a,b in self._edges if 0<=k[0]<N)
        for y,x in sorted(self.keys):
            s,w,n,e=tile_bbox((y,x))
            for dy,lat in ((-1,n),(1,s)):
                for dx,lon in ((-1,w),(1,e)):
                    k=y+dy,(x+dx)%N
                    if 0<=k[0]<N and k not in self.keys:yield k,(lat,lon),(lat,lon)
    @lru_cache(maxsize=128)
    def clearance(self,p):
        if not self.contains(p):return 0.
        # Tile sides are parallels or meridians, so their spherical
        # nearest point has a closed form. No sampled boundary approximation.
        best=inf;phi=radians(p[0]);sp,cp=sin(phi),cos(phi)
        for _,a,b in self._edges:
            if a[0]==b[0]:
                mid=(a[1]+b[1])/2
                lon=mid+(p[1]-mid+180)%360-180
                if a[1]<=lon<=b[1]:
                    best=min(best,R*abs(phi-radians(a[0])));continue
            else:
                lat=degrees(atan2(sp,cp*cos(radians(p[1]-a[1]))))
                if min(a[0],b[0])<=lat<=max(a[0],b[0]):
                    best=min(best,distance(p,(lat,a[1])));continue
            best=min(best,distance(p,a),distance(p,b))
        return max(0.,best-1e-5)


def strictly_covered(p,keys,margin=2e-6):
    """All cells touching a coordinate's small angular neighborhood."""
    return all(point_tile((p[0]+a,p[1]+b)) in keys for a in (-margin,margin) for b in (-margin,margin))


def segment_hits(a,b,bbox):
    s,w,n,e=bbox
    # Liang-Barsky rectangle clipping, including tangencies.
    t0,t1=0.,1.;dx=b[0]-a[0];dy=b[1]-a[1]
    for p,q in ((-dx,a[0]-w),(dx,e-a[0]),(-dy,a[1]-s),(dy,n-a[1])):
        if p==0:
            if q<0:return False
        else:
            t=q/p
            if p<0:t0=max(t0,t)
            else:t1=min(t1,t)
            if t0>t1:return False
    return True



def segment_hits_tile(a,b,bbox):
    if abs(a[0]-b[0])<=180:return segment_hits(a,b,bbox)
    if a[0]>b[0]:a,b=b,a
    return segment_hits((a[0]+360,a[1]),b,bbox) or segment_hits(a,(b[0]-360,b[1]),bbox)


def rectangle(keys):
    ys,xs=zip(*keys)
    return tuple((y,x) for y in range(min(ys),max(ys)+1) for x in range(min(xs),max(xs)+1))


def cluster_bbox(keys):
    ys,xs=zip(*keys);s,w,_,_=tile_bbox((max(ys),min(xs)));_,_,n,e=tile_bbox((min(ys),max(xs)))
    return s,w,n,e


def tile_clusters(keys,max_tiles=4):
    """Ranked non-overlapping rectangles, at least half requested cells."""
    pending=dict.fromkeys(keys);used=set()
    while pending:
        y,x=next(iter(pending));best={(y,x)};best_count=1
        for h in range(1,max_tiles+1):
            for w in range(1,max_tiles//h+1):
                for a in range(y-h+1,y+1):
                    for b in range(x-w+1,x+1):
                        if a<0 or b<0 or a+h>N or b+w>N:continue
                        cells={(i,j) for i in range(a,a+h) for j in range(b,b+w)}
                        count=len(cells.intersection(pending))
                        if not cells&used and len(cells)<=2*count and (count,-len(cells))>(best_count,-len(best)):
                            best,best_count=cells,count
        group=tuple(k for k in pending if k in best)
        yield group
        used.update(best)
        for k in group:pending.pop(k)


def corridor(points,limit=24):
    """Bounded corridor hint; distant sources may remain disconnected at the cap."""
    if not points:return ()
    tree=[points[0]];pending=list(points[1:]);keys=dict.fromkeys(map(point_tile,points))
    while pending and len(keys)<limit:
        a,b=min(((a,b) for a in tree for b in pending),key=lambda ab:distance(*ab))
        pending.remove(b);tree.append(b)
        prev=point_tile(a);length=distance(a,b)
        # Bound sampling by the smaller local tile width, including high latitudes.
        step=max(1.,min(sqrt(tile_area(point_tile(p)))*1000 for p in (a,b))/2)
        count=max(1,ceil(length/step))
        for i in range(1,count+1):
            y,x=point_tile(interpolate(a,b,i/count));py,px=prev
            # Near a pole or a seam a sample can cross more than one cell.
            # Fill the grid path explicitly instead of assuming adjacent samples.
            while (py,px)!=(y,x):
                if py!=y:py+=1 if y>py else -1
                else:px=(px+(1 if (x-px)%N<=N//2 else -1))%N
                keys.setdefault((py,px),None)
                if len(keys)>=limit:return tuple(keys)[:limit]
            prev=y,x
    return tuple(keys)
