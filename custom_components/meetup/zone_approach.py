"""Fixed-target snap and a shared, resumable directed reverse walking field."""
from dataclasses import dataclass
from array import array
from heapq import heappop,heappush
from math import inf,isfinite,pi
from .tile_grid import R,SAFETY,strictly_covered
from .snapping import Attachment,safe_walk,safe_stops,SnapError
from .csr_graph import STOP

TIE_METERS=.5


@dataclass(frozen=True)
class Target:
    point:tuple
    radius:float
    walk:tuple
    exact_car:tuple
    parking_cuts:tuple
    recovered:bool=False
    meeting_only:bool=False
    air_fallback:bool=False
    taxi_walk:tuple=()
    @property
    def attachments(self):return self.walk+self.exact_car+self.parking_cuts+self.taxi_walk


def prepare_target(network,guard,p,radius,*,zone=False,recovery=500.,cancel=None,taxi=False):
    """One anchor; an unbounded loaded-map connector is an estimate."""
    foot=safe_walk(network,guard,p,radius,cancel,nearest_only=not taxi)
    used=radius
    if not foot and zone and recovery>radius:
        used=recovery;foot=safe_walk(network,guard,p,used,cancel,nearest_only=not taxi)
    fallback=False
    if not foot and len(network.walk.edge_len):
        # The rare last resort scans the loaded graph, never the PBF extent.
        r=min(pi*R,max(1.,2*used))
        while not foot:
            if cancel:cancel()
            foot=safe_walk(network,guard,p,r,cancel,nearest_only=not taxi)
            if r>=pi*R:break
            r=min(pi*R,2*r)
        if not foot:
            foot=sorted((Attachment('walk',e,f,q,d,0.) for e,f,q,d in network.walk_index.radius(p,pi*R,cancel)),key=lambda a:(a.meters,a.edge,a.fraction))
        fallback=bool(foot)
    direct_radius=max(min(radius,25.),foot[0].meters) if foot else radius
    direct=tuple(a for a in safe_stops(network,guard,p,direct_radius,cancel)
                 if a.meters<=1e-6 or network.car_to_walk_edge[a.edge]<0)
    if not foot and not direct:
        direct=tuple(safe_stops(network,guard,p,pi*R,cancel)[:1])
        if not direct:
            c=network.car
            candidates=(Attachment('car',e,f,q,d,0.) for e,f,q,d in network.car_index.radius(p,pi*R,cancel) if any(c.arc_flags[a]&STOP for a in c.arcs(e)))
            nearest=min(candidates,key=lambda a:(a.meters,a.edge,a.fraction),default=None)
            direct=(nearest,) if nearest else ()
        fallback=bool(direct)
    if not foot and not direct:raise SnapError('no_target_snap')
    # A car-only map has no walking anchor; use its nearest stop as the
    # last-resort anchor, with the same charged connector.
    if not foot:
        direct=direct[:1];fallback=True
    return Target(p,max(used,direct_radius),tuple(foot[:1]),tuple(a for a in direct if a.meters<=1e-6),direct,used>radius or fallback,False,fallback,tuple(foot[1:]) if taxi else ())


@dataclass(frozen=True)
class Parking:
    nodes:tuple
    checked_walk:tuple
    frontier:tuple=()
    walk_meters:float=inf


class TargetSnap:
    """Lazy reverse Dijkstra plus bounded directed-car reachability checks.

    The heap is shared by all sources on the same overlay. A source may
    resume it after an unreachable candidate without rebuilding the field.
    """
    def __init__(self,overlay,target,cancel=None):
        self.overlay=overlay;self.target=target;self.cancel=cancel
        self.meters=array('d',[inf])*overlay.node_count('walk')
        self.next={};self.heap=[];self.goal={};self.done=set();self.order=[]
        self.direct={};self.taxi_goal={}
        for a in target.walk+target.taxi_walk:
            n=overlay.node(a)
            if n not in self.taxi_goal or a.meters<self.taxi_goal[n].meters:self.taxi_goal[n]=a
        for a in target.walk:
            n=overlay.node(a)
            if a.meters<self.meters[n]:
                self.meters[n]=a.meters;self.goal[n]=a;heappush(self.heap,(a.meters,n))
        for a in target.exact_car+target.parking_cuts:
            n=overlay.node(a)
            if a.meters<self.direct.get(n,inf):self.direct[n]=a.meters
        self.exact={n for n,d in self.direct.items() if d<=1e-6}

    @property
    def settled(self):return len(self.done)

    def advance(self):
        while self.heap:
            if self.cancel and len(self.done)%128==0:self.cancel()
            d,n=heappop(self.heap)
            if n in self.done or d!=self.meters[n]:continue
            self.done.add(n);self.order.append((d,n))
            for v,_,length,_,_ in self.overlay.walk_edges(n,reverse=True):
                nd=d+length
                if nd<self.meters[v]:
                    self.meters[v]=nd;self.next[v]=(n,length);heappush(self.heap,(nd,v))
            return d,n
        return None

    def ensure(self,node):
        while node not in self.done:
            if self.advance() is None:break
        return self.meters[node] if node in self.done else inf

    def walk_time(self,node,speed):return self.ensure(node)/speed

    def walk_attachment(self,a,speed):
        """Exact access to a target-only field from any directed edge fraction."""
        o=self.overlay;g=o.network.walk;e=a.edge
        cuts=o.splits['walk'].get(e,((0.,g.edge_u[e]),(1.,g.edge_v[e])))
        f=a.fraction
        for j,(r,n) in enumerate(cuts):
            if r==f:return a.seconds+self.walk_time(n,speed),n,0.
            if r>f:
                l,u=cuts[j-1];d=g.edge_len[e]
                candidates=[]
                from .csr_graph import FWD,BWD
                if g.edge_flags[e]&FWD:candidates.append((n,(r-f)*d))
                if g.edge_flags[e]&BWD:candidates.append((u,(f-l)*d))
                return min(((a.seconds+length/speed+self.walk_time(v,speed),v,length) for v,length in candidates),default=(inf,-1,0.))
        return inf,-1,0.

    def car_meters(self,node):
        d=self.direct.get(node,inf)
        w=self.overlay.other('car',node)
        if w>=0:
            if isfinite(d):
                while w not in self.done and self.heap and self.heap[0][0]<d:self.advance()
                if w in self.done:d=min(d,self.meters[w])
            else:d=self.ensure(w)
        return d

    def car_time(self,node,speed):
        if self.target.meeting_only:return self.direct.get(node,inf)/speed
        return self.car_meters(node)/speed

    def walk_path(self,node):
        while node in self.next:
            n,length=self.next[node]
            yield ('walk',self.overlay.point('walk',node),self.overlay.point('walk',n),length,None);node=n
        if node in self.goal:
            a=self.goal[node]
            if a.meters>0:yield ('walk',a.point,self.target.point,a.meters,None)

    def car_path(self,node):
        w=self.overlay.other('car',node);direct=self.direct.get(node,inf)
        if w>=0 and self.car_meters(node)==self.meters[w] and w in self.done:
            yield from self.walk_path(w)
        elif isfinite(direct) and direct>0:
            yield ('walk',self.overlay.point('car',node),self.target.point,direct,None)

    def _reachable(self,arrivals,departures,view,coverage,trapped,limit=500):
        """True / False / unknown; exhaustion is a proof only in a sealed pocket."""
        o=self.overlay;seen=set();queued=set(trapped);heap=[];frontier=set()
        if not departures:return False,()
        roots=tuple({o.point('car',o.arc(a)[1]) for a in departures})
        ranks={}
        def push(a):
            if a in queued:return
            queued.add(a);n=o.arc(a)[1]
            if n not in ranks:
                y,x=o.point('car',n)
                ranks[n]=min((y-p[0])**2+(x-p[1])**2 for p in roots)
            heappush(heap,(ranks[n],a))
        for a in arrivals:push(a)
        while heap:
            _,a=heappop(heap)
            if a in departures:return True,()
            if len(seen)>=limit:return None,()
            seen.add(a)
            if self.cancel and len(seen)%128==0:self.cancel()
            for b in o.reverse_turns(a):
                if b not in queued and (view is None or isfinite(o.arc_cost(b,view))):push(b)
        # A successful reachability check needs no boundary diagnostics.
        for a in seen:
            for n in o.arc(a)[1:3]:
                p=o.point('car',n)
                if coverage is None or not strictly_covered(p,coverage.keys):frontier.add(p)
        trapped.update(seen)
        return False,tuple(sorted(frontier))

    def select(self,source,view=None,coverage=None,*,reachable=None):
        """Nearest legal reachable stop, lexicographic in remaining walk.

        With no reachability result, an inconclusive 500-arc probe permits
        the main forward router to try that point. On failure it supplies
        its already-reached ride states and this same heap resumes.
        """
        o=self.overlay;c=o.network.car
        roots={o.node(a) for a in source.roots if a.graph=='car'}
        departures={a for n in roots for a in o.car_out(n) if isfinite(o.arc_cost(a,view))}
        main=any(c.gps_components[c.edge_u[a.edge]]==c.main_component_id for a in source.roots if a.graph=='car')
        direct=sorted((d,n) for n,d in self.direct.items())
        if self.target.meeting_only:
            return Parking(tuple(sorted(self.exact)),())
        if not departures:
            # Zero-drive egress: a blocked vehicle can leave on foot from
            # its actual snapped position, even on a non-stoppable arc.
            choices=[(self.car_meters(n),n) for n in roots]
            d=min((x[0] for x in choices),default=inf)
            return Parking(tuple(n for cost,n in choices if isfinite(cost) and cost<=d+TIE_METERS),
                           tuple(o.point('walk',n) for cost,n in self.order if cost<=d+TIE_METERS),walk_meters=d)
        best=inf;nodes=set();checked=[];frontier=set();visited=set();trapped=set();j=k=0
        def consider(d,n):
            nonlocal best
            if n in visited or d>best+TIE_METERS:return
            visited.add(n)
            arrivals=tuple(a for a in o.car_in(n) if o.stop(a) and isfinite(o.arc_cost(a,view))
                           and (not main or c.gps_components[c.arc_u[o.arc(a)[0]]] in (-1,c.main_component_id)))
            root_stop=n in roots and any(o.stop(a) for a in (*o.car_in(n),*o.car_out(n)))
            if root_stop:ok=True;outside=()
            elif reachable is not None:ok=any(a in reachable for a in arrivals);outside=()
            elif arrivals:ok,outside=self._reachable(arrivals,departures,view,coverage,trapped)
            else:ok=False;outside=()
            frontier.update(outside)
            if ok is False:return
            if d<best:
                if d+TIE_METERS<best:nodes.clear()
                best=d
            nodes.add(n)
        # Merge direct-air and reverse-walk candidate streams by distance.
        while True:
            if self.cancel:self.cancel()
            while j>=len(self.order) and self.heap:
                if min((self.heap[0][0],direct[k][0] if k<len(direct) else inf))>best+TIE_METERS:break
                if k<len(direct) and direct[k][0]<self.heap[0][0]:break
                if self.advance() is None:break
            witem=self.order[j] if j<len(self.order) else (inf,-1)
            ditem=direct[k] if k<len(direct) else (inf,-1)
            d=min(witem[0],ditem[0])
            if not isfinite(d) or d>best+TIE_METERS:break
            if ditem[0]<witem[0]:
                k+=1;consider(*ditem)
            else:
                j+=1;w=witem[1];checked.append(o.point('walk',w))
                n=o.other('walk',w)
                if n>=0:consider(d,n)
        if reachable is not None:
            for a in reachable:
                for n in o.arc(a)[1:3]:
                    q=o.point('car',n)
                    if coverage is None or not strictly_covered(q,coverage.keys):frontier.add(q)
        return Parking(tuple(sorted(nodes)),tuple(checked),tuple(sorted(frontier)),best)

    @staticmethod
    def sealed(target,parking,coverage):
        if target.air_fallback:return False
        d=max((a.meters for a in target.walk+target.parking_cuts+target.taxi_walk),default=0.)
        # Only the selected anchor radius and actual checked reverse prefix
        # matter, not the total driving time or the entire walking graph.
        clearance=coverage.clearance(target.point)
        return (clearance>max(target.radius,d)+SAFETY
                and (parking.walk_meters+TIE_METERS+SAFETY<clearance or all(strictly_covered(p,coverage.keys) for p in parking.checked_walk))
                and all(strictly_covered(p,coverage.keys) for p in parking.frontier))




def walking_field(network,target,cancel=None,*,cache=True):
    """Reuse the directed target field independently of moving start cuts."""
    field=getattr(network,'_walking_target_field',None)
    if field is None or field.target!=target:
        from .csr_overlay import TransferOverlay
        field=TargetSnap(TransferOverlay(network,target.attachments),target,cancel)
        if cache:network._walking_target_field=field
    field.cancel=cancel
    return field
