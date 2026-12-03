"""One directed reverse walking field for an exact stationary target."""
from dataclasses import dataclass
from array import array
from heapq import heappop,heappush
from math import inf
from .tile_grid import distance,interpolate,SAFETY
from .snapping import Attachment,safe_walk,safe_stops,SnapError
from .csr_graph import STOP


def radius_intervals(p,a,b,radius):
    from .tile_grid import project
    f,q,d=project(p,a,b)
    if d>radius:return ()
    def boundary(outside,inside):
        for _ in range(54):
            mid=(outside+inside)/2
            if mid in (outside,inside):break
            if distance(p,interpolate(a,b,mid))<=radius:inside=mid
            else:outside=mid
        return inside
    lo=0. if distance(p,a)<=radius else boundary(0.,f)
    hi=1. if distance(p,b)<=radius else boundary(1.,f)
    return ((lo,hi),)


@dataclass(frozen=True)
class Target:
    point:tuple
    radius:float
    walk:tuple
    exact_car:tuple
    parking_cuts:tuple
    recovered:bool=False
    meeting_only:bool=False
    @property
    def attachments(self):return self.walk+self.exact_car+self.parking_cuts


def prepare_target(network,guard,p,radius,*,zone=False,recovery=500.):
    for r in (radius,max(radius,recovery)) if zone and recovery>radius else (radius,):
        foot=safe_walk(network,guard,p,r)
        exact=tuple(a for a in safe_stops(network,guard,p,min(r,1e-6)) if a.meters<=1e-6)
        cuts=[];c=network.car
        for e,f,q,d in network.car_index.radius(p,r):
            if not any(c.arc_flags[a]&STOP for a in c.arcs(e)):continue
            u,v=c.endpoints(e);a,b=c.point(u),c.point(v)
            for lo,hi in radius_intervals(p,a,b,r):
                for z in {lo,hi,f}:
                    point=interpolate(a,b,z);cuts.append(Attachment('car',e,z,point,distance(p,point),0.))
        if foot or exact:return Target(p,r,tuple(foot[:1]),exact,tuple(cuts),r>radius)
    raise SnapError('no_safe_target_snap')


def approach_nodes(overlay,target,sources):
    """Only final walking nodes actually queryable by strict car/walk."""
    if any(s.mode=='taxi' for s in sources):return None
    required={overlay.node(a) for s in sources if s.mode=='walking' for a in s.roots}
    if not target.meeting_only and any(s.mode=='car' for s in sources):
        for a in target.parking_cuts:
            for _,n in overlay.splits['car'].get(a.edge,()):
                if distance(overlay.point('car',n),target.point)>target.radius+1e-6:continue
                w=overlay.other('car',n)
                if w>=0:required.add(w)
    return required


class ZoneApproach:
    def __init__(self,overlay,target,cancel=None,required=None):
        self.overlay=overlay;self.target=target
        self.meters=array('d',[inf])*overlay.node_count('walk');self.next={};heap=[];self.goal={};settled=0
        required=None if required is None else set(required)
        for a in target.walk:
            n=overlay.node(a)
            if a.meters<self.meters[n]:self.meters[n]=a.meters;self.goal[n]=a;heappush(heap,(a.meters,n))
        while heap and (required is None or required):
            d,n=heappop(heap)
            if d!=self.meters[n]:continue
            settled+=1
            if required is not None:
                required.discard(n)
                if not required:break
            if cancel and settled%128==0:cancel()
            for v,e,l,f,g in overlay.walk_edges(n,reverse=True):
                nd=d+l
                if nd<self.meters[v]:self.meters[v]=nd;self.next[v]=(n,e,f,g,l);heappush(heap,(nd,v))
        self.settled=settled
        self.exact={overlay.node(a) for a in target.exact_car}

    def walk_time(self,node,speed):return self.meters[node]/speed
    def car_time(self,node,speed,strict=True):
        if node in self.exact:return 0.
        if strict and self.target.meeting_only:return inf
        if strict and distance(self.overlay.point('car',node),self.target.point)>self.target.radius+1e-6:return inf
        w=self.overlay.other('car',node)
        return self.walk_time(w,speed) if w>=0 else inf

    def walk_path(self,node):
        # Return directed network legs, then the actual guarded connector.
        while node in self.next:
            n,e,f,g,l=self.next[node];yield ('walk',self.overlay.point('walk',node),self.overlay.point('walk',n),l,None);node=n
        if node in self.goal:
            a=self.goal[node];yield ('walk',a.point,self.target.point,a.meters,None)

    def complete(self,coverage,horizon):
        clearance=coverage.clearance(self.target.point)
        return clearance>self.target.radius+SAFETY and horizon<max(0.,2*clearance-self.target.radius-2*SAFETY)
