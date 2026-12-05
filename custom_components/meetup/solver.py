"""Two-phase minimax on dense CSR states, with continuous edge terminals.

Phase 1 never expands a walking-egress state. Phase 2 starts only from
recorded legal stops. The optional projected 2D grid is a conservative superset;
if it is expensive to construct, the exact finite-model search continues
without it. No arbitrary pruning of short traffic intervals.
"""
from array import array
from collections import defaultdict
from dataclasses import dataclass,replace,field
from weakref import ref as weakref
from heapq import heappop,heappush,heapify
from itertools import combinations,chain
from math import floor,inf,isfinite,sqrt
from .tile_grid import CAR_CAP,R,distance,interpolate,vector,cross,dot,unit,point_tile
from .csr_overlay import TransferOverlay
from .csr_graph import FWD,BWD,STOP,UNRESTRICTED,row
from .traffic.matching import interval_cost
from .ride_adapter import CarTaxiAdapter
from .zone_approach import TargetSnap,walking_field,EXACT_METERS
from .bounds import speed_caps,attachment_pair_lower,domain_distance

EPS=1e-8
ACCESS,RIDE,EGRESS=0,1,2


@dataclass(frozen=True,slots=True)
class Route:
    seconds:float
    steps:tuple
    @property
    def meters(self):return sum(s[3] for s in self.steps if s[0]!='gps')
    @property
    def arcs(self):return tuple(s[4] for s in self.steps if s[4] is not None)
    @property
    def geojson(self):
        features=[]
        for mode,a,b,_,_ in self.steps:
            if a==b:continue
            start,end=[a[1],a[0]],[b[1],b[0]]
            if features and features[-1]['properties']['mode']==mode and features[-1]['geometry']['coordinates'][-1]==start:
                features[-1]['geometry']['coordinates'].append(end)
            else:features.append({'type':'Feature','properties':{'mode':mode},'geometry':{'type':'LineString','coordinates':[start,end]}})
        return {'type':'FeatureCollection','features':features}


@dataclass(frozen=True,slots=True)
class Result:
    point:tuple
    routes:tuple
    settled_phase1:int
    settled_phase2:int
    grid_cells:int|None
    parkings:tuple=()
    parked_nodes:tuple=()
    group_lower:float|None=None
    forward:tuple=field(default=(),repr=False,compare=False)
    @property
    def seconds(self):return max(r.seconds for r in self.routes)
    @property
    def individual_seconds(self):return tuple(r.seconds for r in self.routes)


@dataclass(frozen=True,slots=True)
class Ref:
    state:int
    tail:tuple=()


@dataclass(frozen=True,slots=True)
class Line:
    intercept:float
    slope:float
    ref:Ref
    start:tuple
    end:tuple
    meters:float
    forward:bool
    mode:str
    arc:int|None
    def at(self,f):return self.intercept+self.slope*f
    def witness(self,f):
        k=f if self.forward else 1-f
        if k<=0:return self.ref
        step=(self.mode,self.start,interpolate(self.start,self.end,k),self.meters*k,self.arc)
        return Ref(self.ref.state,self.ref.tail+(step,))


def crossing_fractions(lines,l=0.,r=1.):
    for (a,b),(c,d) in combinations(lines,2):
        if b!=d:
            f=(c-a)/(b-d)
            if l<f<r:yield f


def minimax_fractions(lines):
    """All lower-envelope changes and cross-source minimax breakpoints."""
    return sorted({0.,1.,*crossing_fractions((x.intercept,x.slope) for group in lines for x in group)})


class Labels:
    def __init__(self,w,a,mode):
        self.w=0 if mode=='car' else w;self.a=0 if mode=='walking' else a
        self.times=array('d',[inf])*(a if mode=='car' else w if mode=='walking' else 2*w+a)
        self.prev={};self.terminal={};self.pieces=defaultdict(list);self.alight={};self.access_settled=set()
    def state(self,layer,n):return n if layer==ACCESS else self.w+n if layer==RIDE else self.w+self.a+n
    def decode(self,s):return (ACCESS,s) if s<self.w else (RIDE,s-self.w) if s<self.w+self.a else (EGRESS,s-self.w-self.a)
    def trace(self,ref):
        parts=[ref.tail];s=ref.state
        while s>=0:
            p=self.prev[s];parts.append(p.tail);s=p.state
        return tuple(step for part in reversed(parts) for step in part)
    def record(self,key,t,ref):
        old=self.terminal.get(key)
        if old is not None and old[0]<=t:return False
        self.terminal[key]=(t,ref);return True
    def add_line(self,key,line):
        lines=self.pieces[key]
        # Same slope means globally dominated; retain the cheaper real path.
        for i,old in enumerate(lines):
            if old.slope==line.slope:
                if line.intercept<old.intercept:lines[i]=line
                return
        lines.append(line)


def _grid(overlay,labels,sources,U,*,cell=250.,budget=60000,cancel=None):
    """Conservative 2D orthogonal projection, aggregated before dilation."""
    if not isfinite(U):return None,None
    radial=vector(sources[0].point);east=unit(cross((0.,0.,1.),radial))
    if not any(east):east=(1.,0.,0.)
    north=unit(cross(radial,east))
    def xy(p):
        v=vector(p);return R*dot(v,east),R*dot(v,north)
    domains=[]
    for lab,src in zip(labels,sources):
        support={};work=0
        def add(p,r,reach=0.):
            x,y=xy(p);r+=1e-3
            a,b=floor((x-r)/cell),floor((x+r)/cell)
            c,d=floor((y-r)/cell),floor((y+r)/cell)
            if (b-a+1)*(d-c+1)>budget:return False
            for i in range(a,b+1):
                for j in range(c,d+1):support[i,j]=max(reach,support.get((i,j),0.))
            return len(support)<=budget
        for count,((kind,n),(t,_)) in enumerate(lab.terminal.items()):
            if cancel and count%128==0:cancel()
            if t<=U+EPS and not add(overlay.point(kind,n),0.):return None,None
        for count,(key,lines) in enumerate(lab.pieces.items()):
            if cancel and count%128==0:cancel()
            a,b=overlay.point_on(key,0.),overlay.point_on(key,1.)
            t=min(min(l.at(0),l.at(1)) for l in lines)
            if t>U+EPS:continue
            reach=src.walking_mps*max(0.,U-t+EPS) if src.mode=='taxi' and any(l.mode=='car' for l in lines) else 0.
            if not add(interpolate(a,b,.5),distance(a,b)/2,reach):return None,None
        for n,(t,_) in lab.alight.items():
            if t<=U+EPS and not add(overlay.point('walk',n),0.,src.walking_mps*max(0.,U-t+EPS)):return None,None
        # The earliest arrival in each support cell gives its maximum
        # remaining walking reach. Merge row intervals before materializing.
        rows=defaultdict(list)
        for count,((i,j),reach) in enumerate(support.items()):
            if cancel and count%128==0:cancel()
            k=0 if reach==0. else floor((reach+1e-3)/cell)+1
            if (2*k+1)**2>budget:return None,None
            work+=2*k+1
            if work>4*budget:return None,None
            for y in range(j-k,j+k+1):rows[y].append((i-k,i+k))
        out=set()
        for y,intervals in rows.items():
            end=-inf
            for l,r in sorted(intervals):
                l=max(l,end+1)
                if l<=r:
                    if len(out)+r-l+1>budget:return None,None
                    out.update((x,y) for x in range(l,r+1));end=r
        domains.append(out)
    cells=set.intersection(*domains)
    if not cells:return None,None
    lo=tuple(min(c[i] for c in cells)*cell for i in range(2));hi=tuple((max(c[i] for c in cells)+1)*cell for i in range(2))
    def meters(p):
        return max(0.,sqrt(sum(max(0.,l-v,v-r)**2 for v,l,r in zip(xy(p),lo,hi)))-1e-3)
    return meters,len(cells)


def _meeting_exit(sources,caps,i,t,p):
    v=caps[i]
    return max(t,max(((v*t+max(0.,distance(p,s.point)-s.free_radius)*(1-1e-9))/(v+caps[j])
                      for j,s in enumerate(sources) if i!=j),default=0.))


def _forward_exits(network,overlay,labels,sources,views,index,U,cancel,*,target=None,routes=(),potential=False):
    """Reuse prefixes explored under a physical (not loaded-only) horizon."""
    caps=speed_caps(sources);opened=set(index.car);out=[];prefixes=[]
    for i,(src,lab,view) in enumerate(zip(sources,labels,views)):
        first={};seeds={};prefixes.append((first,seeds))
        H=routes[i].seconds if target is not None else U
        if target is not None and (src.mode!='car' or potential):
            out.append(None);continue
        if src.mode=='walking':
            arrivals=((network.walk.point(n),lab.times[lab.state(ACCESS,n)]) for n in index.walk)
        elif src.mode=='car' and view is None and not network.car.unrestricted and not network.issues:
            def car_arrivals():
                rows=chain(((overlay.arc(state)[2],lab.times[state]) for state in lab.prev),
                           ((overlay.node(a),a.seconds) for a in src.roots))
                for j,(n,t) in enumerate(rows):
                    if cancel and j%256==0:cancel()
                    if t>=H:continue
                    if target is not None and index.walk:
                        w=overlay.other('car',n)
                        if w>=0:seeds[w]=min(seeds.get(w,inf),t)
                    if n in opened:yield network.car.point(n),t
            arrivals=car_arrivals()
        else:out.append(None);continue
        if not (index.walk if src.mode=='walking' else index.car or target is not None and index.walk):
            out.append(inf);continue
        best=H
        for j,(p,t) in enumerate(arrivals):
            if cancel and j%256==0:cancel()
            if t>=H:continue
            f=_meeting_exit(sources,caps,i,t,p) if target is None else t+distance(p,target.point)*(1-1e-9)/caps[i]
            if f<H:first[p]=min(first.get(p,inf),t)
            best=min(best,f)
        out.append(best)
    return weakref(network),tuple(sources),index,target,U,tuple((r.seconds,tuple(p.items()),tuple(w.items())) for r,(p,w) in zip(routes,prefixes)),tuple(out)


def first_exit_lower(network,index,sources,target,U,*,max_visits=None,cancel=None,per_source=False,exit_scores=None,two_sided=False,forward=(),domains=()):
    """Conditional first-incidence bound; optional cell scores are ranking only."""
    if not index.walk and not index.car:return (inf,)*len(sources) if per_source else inf
    reused=();prefixes=()
    if forward and (target is not None or not two_sided and exit_scores is None):
        owner,old_sources,old_index,old_target,horizon,firsts,values=forward
        if owner() is network and old_sources==tuple(sources) and old_index==index and target==old_target and U<=horizon+EPS:
            reused=tuple(None if t is None else min(t,U) if isfinite(t) else inf for t in values);prefixes=firsts
            if target is None and not domains and all(t is not None for t in reused):return reused if per_source else min(reused,default=inf)
    overlay=TransferOverlay(network,tuple(a for s in sources for a in s.roots)+(target.attachments if target else ()))
    w,c=network.walk,network.car;nw=overlay.node_count('walk');size=nw+overlay.node_count('car')
    if max_visits is None:max_visits=max(400000,size)
    opened=bytearray(size)
    for n in index.walk:opened[n]=1
    for n in index.car:opened[nw+n]=1
    split_walk={n for e,fs in overlay.splits['walk'].items() if len(fs)>2 for n in w.endpoints(e)}
    air=array('d',[-1.])*size if target is not None else None
    caps=speed_caps(sources);results=[];reverse={}
    def pair_bound(src,first,best,H,allow_car):
        key=src.walking_mps,allow_car
        if key not in reverse:
            reverse[key]=fixed_potential(overlay,target,src.walking_mps,limit=size,cancel=cancel,allow_car=allow_car,horizon=U)
        field=reverse[key]
        last=((overlay.point(kind,n),field(kind,n)) for kind,ns in (('walk',index.walk),('car',index.car)) if kind=='walk' or allow_car for n in ns)
        return max(best,attachment_pair_lower(first,last,CAR_CAP if allow_car else src.walking_mps,H,cancel))
    def rank(i,p,f):
        if exit_scores is not None:
            for cell in {point_tile((p[0]+a,p[1]+b)) for a in (-2e-6,2e-6) for b in (-2e-6,2e-6)}:
                if cell in exit_scores:exit_scores[cell][i]=min(exit_scores[cell][i],f)
    for i,src in enumerate(sources):
        use_prefix=bool(reused and reused[i] is not None)
        H=U;best=U;first=[];seeds=()
        if use_prefix:
            best=reused[i];old_H,first,seeds=prefixes[i]
            if target is None:
                if domains and best<U:
                    domain_bound=min((max(_meeting_exit(sources,caps,i,t,p),t+domain_distance(p,domains)/caps[i]) for p,t in first),default=U)
                    best=max(best,min(U,domain_bound))
                results.append(best);continue
            H=min(old_H,U);first=list(first)
            for p,t in first:rank(i,p,t+distance(p,target.point)*(1-1e-9)/caps[i])
            if not seeds:
                if two_sided and best<H:best=pair_bound(src,first,best,H,True)
                results.append(best);continue
        allow_walk=src.mode!='car' or target is not None
        allow_car=src.mode!='walking'
        if not (allow_walk and index.walk or allow_car and index.car):
            results.append(inf);continue
        labels=array('d',[inf])*(size if allow_car and not use_prefix else nw);heap=[];visits=0;complete=True
        walk_cap=caps[i] if src.mode=='taxi' else src.walking_mps;collect=exit_scores is not None or two_sided
        def offer(kind,n,t):
            k=n if kind=='walk' else nw+n
            if t>=labels[k] or t>=H+EPS:return
            f=t
            if air is not None:
                if air[k]<0:air[k]=distance(overlay.point(kind,n),target.point)*(1-1e-9)
                f+=air[k]/(walk_cap if kind=='walk' else caps[i])
            if f<(H if collect else best)+EPS:labels[k]=t;heappush(heap,(f,t,k))
        if use_prefix:
            for n,t in seeds:offer('walk',n,t)
        else:
            for a in src.roots:offer(a.graph,overlay.node(a),a.seconds)
        while heap:
            f,t,k=heappop(heap)
            if t!=labels[k]:continue
            if f>=(H if collect else best):break
            if visits>=max_visits:best=min(best,f);complete=False;break
            visits+=1
            if cancel and visits%128==0:cancel()
            kind,n=('walk',k) if k<nw else ('car',k-nw)
            if opened[k]:
                p=overlay.point(kind,n)
                if target is None:f=max(_meeting_exit(sources,caps,i,t,p),t+domain_distance(p,domains)/caps[i])
                best=min(best,f)
                if two_sided and target is not None:first.append((p,t))
                rank(i,p,f)
                continue
            if kind=='walk':
                if n<len(w.osm_id) and n not in split_walk:
                    for e in row(w.adj_offsets,w.adj_edges,n):
                        offer('walk',w.edge_v[e] if w.edge_u[e]==n else w.edge_u[e],t+w.edge_len[e]/src.walking_mps)
                else:
                    for j,_,d,_,_ in overlay.walk_edges(n):offer('walk',j,t+d/src.walking_mps)
                if src.mode=='taxi':
                    j=overlay.other(kind,n)
                    if j>=0:offer('car',j,t)
            else:
                arcs=row(c.node_out_offsets,c.node_out_arcs,n) if n<len(c.osm_id) else overlay.c_virtual_out.get(n,())
                for a in arcs:
                    if a in overlay.arc_pieces:a=overlay.arc_pieces[a][0]
                    if a<len(c.arc_edge):offer('car',c.arc_v[a],t+c.arc_base_time[a]*(.75 if c.arc_flags[a]&UNRESTRICTED else 1.))
                    else:offer('car',overlay.arc(a)[2],t+overlay.optimistic_arc_cost(a))
                if allow_walk:
                    j=overlay.other(kind,n)
                    if j>=0:offer('walk',j,t)
        if two_sided and target is not None and complete and best<H:
            # Reverse relaxation includes every legal suffix, even if its
            # transfer/turn state differs from the forward prefix.
            best=pair_bound(src,first,best,H,allow_car)
        results.append(best)
    return tuple(results) if per_source else min(results,default=inf)


def fixed_potential(overlay,target,speed,*,limit=250000,cancel=None,allow_car=True,horizon=inf):
    """Relaxed directed union of both profiles; permits unlimited switches.

    All real routes are included, turn and stop constraints are relaxed,
    traffic uses optimistic unrestricted-motorway costs. The unsettled frontier is a valid
    constant potential beyond the truncated reverse search.
    """
    w=overlay.node_count('walk');n=w+overlay.node_count('car')
    values=array('d',[inf])*n;done=bytearray(n);heap=[];settled=0
    def offer(s,t):
        if t<values[s] and t<horizon:values[s]=t;heappush(heap,(t,s))
    for a in target.walk+target.taxi_walk:offer(overlay.node(a),a.meters/speed*(1-1e-9))
    if allow_car:
        for a in target.parking_cuts:offer(w+overlay.node(a),a.meters/speed*(1-1e-9))
    while heap and settled<limit:
        t,s=heappop(heap)
        if t!=values[s]:continue
        done[s]=1;settled+=1
        if cancel and settled%128==0:cancel()
        if s<w:
            other=overlay.other('walk',s)
            if allow_car and other>=0:offer(w+other,t)
            for v,_,length,_,_ in overlay.walk_edges(s,reverse=True):offer(v,t+length/speed*(1-1e-9))
        else:
            u=s-w;other=overlay.other('car',u)
            if other>=0:offer(other,t)
            for a in overlay.car_in(u):offer(w+overlay.arc(a)[1],t+overlay.optimistic_arc_cost(a)*(1-1e-9))
    cutoff=min(horizon,heap[0][0]) if heap else horizon
    def get(kind,node):
        s=node if kind=='walk' else w+node
        return values[s] if done[s] else cutoff
    return get


def make_overlay(network,sources,target,views):
    # Split once at the union of traffic interval boundaries for all sources.
    boundaries=defaultdict(list)
    for view in {id(v):v for v in views if v is not None}.values():
        for a,pieces in view.pieces.items():boundaries[a].extend(pieces)
    attachments=tuple(a for s in sources for a in s.roots)+(target.attachments if target else ())
    if target is not None:
        key=(tuple(sorted({(a.graph,a.edge,a.fraction) for a in attachments})),tuple(sorted((a,tuple(sorted({f for l,r,_ in pieces for f in (l,r)}))) for a,pieces in boundaries.items())))
        cached=getattr(network,'_fixed_overlay',None)
        if cached is not None and cached[0]==key:return cached[1]
    overlay=TransferOverlay(network,attachments,boundaries)
    if target is not None:network._fixed_overlay=(key,overlay)
    return overlay


def _group_route(network,leader,member,route,view):
    """Reuse a real route only via the member's legal, paid initial root."""
    if leader==member:return route
    if not route.steps and len(leader.roots)!=1:return None
    for root in leader.roots:
        steps=route.steps
        mode='gps' if leader.mode=='car' else 'walk'
        if root.meters>0:
            if not steps or steps[0]!=(mode,leader.point,root.point,root.meters,None):continue
            steps=steps[1:]
        elif steps and steps[0][1]!=root.point:continue
        for own in member.roots:
            if (own.graph,own.edge)!=(root.graph,root.edge):continue
            prefix=((mode,member.point,own.point,own.meters,None),) if own.meters>0 else ()
            extra=own.seconds-root.seconds;tail=steps
            if own.fraction!=root.fraction:
                g=network.walk if root.graph=='walk' else network.car
                length=g.edge_len[root.edge]*abs(own.fraction-root.fraction)
                if root.graph=='walk':
                    direction=FWD if own.fraction<root.fraction else BWD
                    if not g.edge_flags[root.edge]&direction:continue
                    extra+=length/member.walking_mps;prefix+=(('walk',own.point,root.point,length,None),)
                else:
                    # Same incoming directed arc only: no illegal turn or
                    # free relocation between different roads/closures.
                    if not steps or steps[0][0]!='car':continue
                    first=steps[0];arc=first[4]
                    if arc is None or g.arc_edge[arc]!=root.edge:continue
                    f,h=(own.fraction,root.fraction) if g.arc_flags[arc]&FWD else (1-own.fraction,1-root.fraction)
                    cost=lambda l,r:view.cost(arc,l,r) if view else g.arc_base_time[arc]*(r-l)
                    if f<h:
                        t=cost(f,h)
                        if not isfinite(t):continue
                        extra+=t;prefix+=(('car',own.point,root.point,length,arc),)
                    elif distance(root.point,own.point)+distance(own.point,first[2])<=first[3]+1e-5:
                        t=cost(h,f)
                        if not isfinite(t):continue
                        extra-=t;tail=((('car',own.point,first[2],first[3]-length,arc),) if first[3]-length>1e-8 else ())+steps[1:]
                    else:continue
            return Route(max(0.,route.seconds+extra),prefix+tail)
    return None


def _boarding_exceptions(network):
    """Limit of boarding just before a vertex on a shared stoppable arc."""
    cached=getattr(network,'_boarding_exceptions',None)
    if cached is not None:return cached
    c=network.car;out=defaultdict(list)
    for b,f in enumerate(c.arc_flags):
        if f&STOP:continue
        if any(c.arc_flags[a]&STOP and network.car_to_walk_edge[c.arc_edge[a]]>=0 for a in c.reverse_turns(b)):
            out[c.arc_u[b]].append(b)
    network._boarding_exceptions=dict(out)
    return network._boarding_exceptions



def _simple_free(network,sources,views,proof_index,cancel,reuse,*,preferred=None,field_cache=None,values_only=False,upper=inf):
    """Exact independent node fields on unrestricted, stoppable road graphs.

    Source cuts remain continuous edge functions. Reuse an unchanged source's
    complete distances after another GPS position moves, without retaining
    virtual split states or repeating the minimax search for that person.
    """
    car=network.car;walk=network.walk;g=walk if any(s.mode=='walking' for s in sources) else car
    directions=getattr(car,'_free_directions',None)
    if directions is None and any(s.mode=='car' for s in sources):
        fwd=array('i',[-1])*len(car.edge_len);bwd=array('i',[-1])*len(car.edge_len)
        for a,e in enumerate(car.arc_edge):(fwd if car.arc_flags[a]&FWD else bwd)[e]=a
        directions=car._free_directions=(fwd,bwd)
    fwd,bwd=directions if directions is not None else ((),())
    # Distances and predecessors are dense: cap by retained node count,
    # not just the number of sources on a regional graph.
    capacity=min(36 if field_cache is not None else 8,(1000000 if field_cache is not None else 400000)//max(1,len(g.osm_id)))
    reuse=reuse and capacity>0
    cache=(field_cache if field_cache is not None else getattr(network,'_free_fields',[])) if reuse else []
    fields=[];settled=0
    def partial(pieces,arc,l,r,total):
        if r<=l:return 0.
        entry=pieces.get(arc)
        return interval_cost(*entry,l,r) if entry is not None else (r-l)*total
    def rates(src,costs,e):
        if src.mode=='walking':
            d=walk.edge_len[e]/src.walking_mps;flags=walk.edge_flags[e]
            return ((d if flags&FWD else inf,None),(d if flags&BWD else inf,None))
        return ((costs[fwd[e]],fwd[e]) if fwd[e]>=0 else (inf,None),
                (costs[bwd[e]],bwd[e]) if bwd[e]>=0 else (inf,None))
    # Full arc distances are integrated once. Only genuinely nonuniform
    # finite intervals require extra breakpoints for continuous meetings.
    cost_vectors={};changes={}
    for src,view in zip(sources,views):
        if cancel:cancel()
        costs=None;pieces={}
        if src.mode=='car':
            if id(view) not in cost_vectors:
                costs=car.arc_base_time if view is None else array('d',view.costs)
                if view is not None:
                    for a,rows in view.pieces.items():
                        base=view.costs[a]
                        costs[a]=view.cost(a)
                        if all(rate==base for _,_,rate in rows):continue
                        if len(rows)==1 and rows[0][:2]==(0.,1.):continue
                        pieces[a]=(base,rows)
                cost_vectors[id(view)]=costs,pieces
            costs,pieces=cost_vectors[id(view)]
        key=(src.mode,src.point,src.walking_mps,src.roots)
        hit=next((x for x in cache if x[0]==key and (x[1] is costs or x[1]==costs) and x[6]==pieces),None)
        if hit is not None:
            cache.remove(hit);cache.append(hit);fields.append(hit);continue
        seeds={};roots=defaultdict(list);heap=[];initial={}
        def seed(n,t,k,arc,f):
            if t<initial.get(n,(inf,))[0]:initial[n]=(t,k,arc,f)
        pessimistic=src.mode=='car' and view is not None and view.enabled and view.kind=='upper'
        def verified_node(n):
            return not pessimistic or any(isfinite(costs[a]) for a in car.outgoing(n)) or any(isfinite(costs[a]) for a in row(car.node_in_offsets,car.node_in_arcs,n))
        for k,root in enumerate(src.roots):
            e=root.edge;f=root.fraction;u,v=g.endpoints(e);roots[e].append((k,root))
            if f==0:
                if verified_node(u):seed(u,root.seconds,k,None,0.)
            elif f==1:
                if verified_node(v):seed(v,root.seconds,k,None,1.)
            else:
                (a,af),(b,ab)=rates(src,costs,e)
                if isfinite(a):seed(v,root.seconds+partial(pieces,af,f,1.,a),k,af,1.)
                if isfinite(b):seed(u,root.seconds+partial(pieces,ab,1-f,1.,b),k,ab,0.)
        # A previous shortest-path tree remains a collection of real
        # paths. Repair increased tree arcs and changed root seeds; then
        # propagate decreases, including exact changes to GPS root seeds.
        prior=next((x for x in reversed(cache) if x[0]==key),None) if not pessimistic else None
        if prior is None and not pessimistic:
            prior=next((x for x in reversed(cache) if x[0][0]==src.mode and x[0][2]==src.walking_mps and distance(x[0][1],src.point)<=100.),None)
        changed=()
        if prior is not None and costs is not None and prior[1] is not costs:
            pair=(id(prior[1]),id(costs))
            if pair not in changes:
                changes[pair]=(prior[1],costs,tuple(a for a,(old,new) in enumerate(zip(prior[1],costs)) if old!=new))
            changed=changes[pair][2]
            if len(changed)>len(costs)//10:prior=None
        if prior is None:
            d=array('d',[inf])*len(g.osm_id);pred=array('i',[-1])*len(d)
        else:
            d=array('d',prior[2]);pred=array('i',prior[3]);seeds=dict(prior[4])
            invalid={car.arc_v[a] for a in changed if costs[a]>prior[1][a] and pred[car.arc_v[a]]==a}
            invalid.update(n for n in seeds if pred[n]<0 and d[n]<initial.get(n,(inf,))[0])
            stack=list(invalid);work=0
            while stack:
                n=stack.pop();work+=1
                if cancel and work%256==0:cancel()
                children=((v,e) for v,e,_ in walk.outgoing(n)) if costs is None else ((car.arc_v[a],a) for a in car.outgoing(n))
                for v,a in children:
                    if pred[v]==a and v not in invalid:invalid.add(v);stack.append(v)
            for n in invalid:d[n]=inf;pred[n]=-1;seeds.pop(n,None)
            for n in invalid:
                incoming=((u,e,length/src.walking_mps) for u,e,length in walk.outgoing(n,True)) if costs is None else ((car.arc_u[a],a,costs[a]) for a in row(car.node_in_offsets,car.node_in_arcs,n))
                for u,a,cost in incoming:
                    if u in invalid:continue
                    nd=d[u]+cost
                    if nd<d[n]:d[n]=nd;pred[n]=a
                if isfinite(d[n]):heappush(heap,(d[n],n))
            for a in changed:
                if costs[a]>=prior[1][a]:continue
                v=car.arc_v[a];nd=d[car.arc_u[a]]+costs[a]
                if nd<d[v]:d[v]=nd;pred[v]=a;heappush(heap,(nd,v))
        for n,(t,k,arc,f) in initial.items():
            if t<d[n]:
                d[n]=t;pred[n]=-1;seeds[n]=(k,arc,f);heappush(heap,(t,n))
            elif t==d[n] and pred[n]<0:seeds[n]=(k,arc,f)
        while heap:
            t,n=heappop(heap)
            if t!=d[n]:continue
            settled+=1
            if cancel and settled%256==0:cancel()
            if src.mode=='walking':
                for v,e,length in walk.outgoing(n):
                    nd=t+length/src.walking_mps
                    if nd<d[v]:d[v]=nd;pred[v]=e;heappush(heap,(nd,v))
            else:
                for a in car.outgoing(n):
                    v=car.arc_v[a];nd=t+costs[a]
                    if nd<d[v]:d[v]=nd;pred[v]=a;heappush(heap,(nd,v))
        hit=(key,costs,d,pred,seeds,roots,pieces);fields.append(hit)
        if reuse:cache.append(hit);del cache[:-capacity]
    if reuse and field_cache is None:network._free_fields=cache
    best=None;U=upper;where=None
    def accept(times,location):
        nonlocal best,U,where
        t=max(times);total=sum(times)
        if t>U+EPS or best is not None and abs(t-U)<=EPS and total>best[1]:return
        if isinstance(location,int):p=g.point(location)
        else:
            e,f,_=location;u,v=g.endpoints(e);p=interpolate(g.point(u),g.point(v),f)
        score=(t,total,p)
        if best is None or t<U-EPS or abs(t-U)<=EPS and score[1:]<best[1:]:
            best=score;U=t;where=(tuple(times),location)
    preferred_edges=None
    if preferred is not None:
        preferred_edges=defaultdict(set)
        for a in preferred.attachments:preferred_edges[a.edge].add(a.fraction)
    for n,times in (() if preferred_edges is not None else enumerate(zip(*(x[2] for x in fields)))):
        if cancel and n%512==0:cancel()
        if max(times)<=U+EPS and all(isfinite(t) for t in times):accept(times,n)
    edges=range(len(g.edge_len)) if preferred_edges is None else sorted(preferred_edges)
    root_edges={e for field in fields for e in field[5]}
    values=[field[2] for field in fields]
    for e in edges:
        u,v=g.endpoints(e)
        if cancel and e%256==0:cancel()
        # Almost all regional edges have no source cut. Reject using just
        # two array reads per person before allocating continuous lines.
        horizon=U+EPS
        if e not in root_edges:
            if any(d[u]>horizon and d[v]>horizon for d in values):continue
        elif any(min(field[2][u],field[2][v],min((a.seconds for _,a in field[5].get(e,())),default=inf))>horizon
                 for field in fields):continue
        cuts={0.,1.}|{a.fraction for field in fields for _,a in field[5].get(e,())}
        edge_rates=[rates(src,field[1],e) for src,field in zip(sources,fields)]
        if preferred_edges is not None:cuts.update(preferred_edges[e])
        for field,((_,af),(_,ab)) in zip(fields,edge_rates):
            pieces=field[6]
            cuts.update(f for l,r,_ in pieces.get(af,(0.,()))[1] for f in (l,r))
            cuts.update(1-f for l,r,_ in pieces.get(ab,(0.,()))[1] for f in (l,r))
        cuts=sorted(cuts)
        for l,r in zip(cuts,cuts[1:]):
            groups=[]
            for field,((a,af),(b,ab)) in zip(fields,edge_rates):
                d=field[2];rows=[];pieces=field[6]
                if isfinite(a):
                    start=partial(pieces,af,0.,l,a)
                    slope=partial(pieces,af,l,r,a)/(r-l) if af in pieces else a
                    rows.append(min([(d[u]+start-slope*l,slope,u,0.,af)]+[(root.seconds+partial(pieces,af,root.fraction,l,a)-slope*l,slope,-k-1,root.fraction,af) for k,root in field[5].get(e,()) if root.fraction<=l],key=lambda x:x[0]))
                if isfinite(b):
                    start=partial(pieces,ab,0.,1-l,b)
                    slope=partial(pieces,ab,1-r,1-l,b)/(r-l) if ab in pieces else b
                    rows.append(min([(d[v]+start+slope*l,-slope,v,1.,ab)]+[(root.seconds+partial(pieces,ab,1-root.fraction,1-l,b)+slope*l,-slope,-k-1,root.fraction,ab) for k,root in field[5].get(e,()) if root.fraction>=r],key=lambda x:x[0]))
                rows=[x for x in rows if isfinite(x[0])]
                if not rows or min(min(x[0]+x[1]*l,x[0]+x[1]*r) for x in rows)>U+EPS:break
                groups.append(rows)
            if len(groups)!=len(sources):continue
            fractions={l,r} if preferred_edges is None else preferred_edges[e]&{l,r}
            if preferred_edges is None:fractions.update(crossing_fractions((x[:2] for rows in groups for x in rows),l,r))
            for f in fractions:
                chosen=tuple(min(rows,key=lambda x:x[0]+x[1]*f) for rows in groups)
                times=tuple(x[0]+x[1]*f for x in chosen)
                if max(times)<=U+EPS:
                    accept(times,(e,f,chosen))
    if best is None:return None
    times,location=where;point=best[2];routes=[]
    if values_only:return Result(point,tuple(Route(t,()) for t in times),settled,0,None)
    for i,(src,field) in enumerate(zip(sources,fields)):
        _,_,d,pred,seeds,_,_=field;mode='walk' if src.mode=='walking' else 'car'
        def prefix(k):
            root=src.roots[k]
            return [('gps' if mode=='car' else 'walk',src.point,root.point,root.meters,None)] if root.meters>0 else []
        def trace(n):
            steps=[]
            while pred[n]>=0:
                a=pred[n]
                if mode=='car':u=car.arc_u[a];length=car.arc_len[a];arc=a
                else:
                    u=walk.edge_v[a] if walk.edge_u[a]==n else walk.edge_u[a];length=walk.edge_len[a];arc=None
                steps.append((mode,g.point(u),g.point(n),length,arc));n=u
            k,arc,f=seeds[n];root=src.roots[k];out=prefix(k)
            if f!=root.fraction:out.append((mode,root.point,g.point(n),g.edge_len[root.edge]*abs(f-root.fraction),arc))
            out.extend(reversed(steps));return out
        if isinstance(location,int):steps=trace(location)
        else:
            e,f,chosen=location;_,_,ref,start,arc=chosen[i]
            steps=trace(ref) if ref>=0 else prefix(-ref-1)
            if f!=start:
                a=interpolate(g.point(g.edge_u[e]),g.point(g.edge_v[e]),start) if ref>=0 else src.roots[-ref-1].point
                steps.append((mode,a,point,g.edge_len[e]*abs(f-start),arc))
        routes.append(Route(times[i],tuple(steps)))
    empty=(None,)*len(sources);forward=()
    if preferred is None and proof_index is not None and (proof_index.walk or proof_index.car):
        caps=speed_caps(sources);values=[];prefixes=[]
        for i,(src,field) in enumerate(zip(sources,fields)):
            first={};opened=proof_index.walk if src.mode=='walking' else proof_index.car
            if src.mode=='car' and (views[i] is not None or car.unrestricted or network.issues):
                values.append(None)
            else:
                lower=U if opened else inf
                for n in opened:
                    t=field[2][n]
                    if t>=U:continue
                    p=g.point(n);f=_meeting_exit(sources,caps,i,t,p);lower=min(lower,f)
                    if f<U:first[p]=min(first.get(p,inf),t)
                values.append(lower)
            prefixes.append((routes[i].seconds,tuple(first.items()),()))
        forward=(weakref(network),tuple(sources),proof_index,None,U,tuple(prefixes),tuple(values))
    return Result(point,tuple(routes),settled,0,None,empty,empty,forward=forward)


def preferred_free(network,sources,target,views,cancel=None):
    """Reuse complete free fields for a real previous-meeting witness."""
    if not getattr(network,'_free_fields',None) or not _simple_free_eligible(network,sources,views):return None
    modes={s.mode for s in sources}
    if 'car' in modes and 'walking' in modes:
        shared={(a.edge,a.fraction) for a in target.walk}&{(a.edge,a.fraction) for a in target.parking_cuts}
        if not shared:return None
        target=replace(target,walk=tuple(a for a in target.walk if (a.edge,a.fraction) in shared),parking_cuts=())
    elif 'car' in modes:target=replace(target,walk=())
    else:target=replace(target,parking_cuts=())
    if not target.attachments:return None
    result=_simple_free(network,sources,views,None,cancel,True,preferred=target)
    if result is None:return None
    # Keep the published point exactly, and charge the tiny projection
    # discrepancy as a connector (never an unaccounted change of target).
    d=distance(result.point,target.point)
    if d>EXACT_METERS:return None
    if d==0:return result
    routes=tuple(Route(r.seconds+d/src.walking_mps,r.steps+(('walk',result.point,target.point,d,None),)) for src,r in zip(sources,result.routes))
    return replace(result,point=target.point,routes=routes)


def _simple_free_eligible(network,sources,views):
    # The dense fast path is worthwhile only on regional, not local queries.
    # No restriction, non-stoppable arrival, Taxi transfer or interval split
    # is approximated: these remain with the existing arc-state solver.
    modes={s.mode for s in sources}
    if 'taxi' in modes:return False
    w,c=network.walk,network.car;g=w if 'walking' in modes else c
    if len(g.edge_len)<300:return False
    span=max((distance(a.point,b.point) for a,b in combinations(sources,2)),default=0.)
    extent=getattr(g,'_extent',None)
    if extent is None:
        extent=g._extent=distance((min(g.lat),min(g.lon)),(max(g.lat),max(g.lon)))
    if span<extent*.25:return False
    if 'car' not in modes:return True
    for v in {id(v):v for v in views}.values():
        if v is None or not v.enabled:continue
        # The verified graph may have wholly absent arcs. Any partially
        # closed/unknown arc is still handled by the general split solver.
        if v.kind!='upper' and any(not isfinite(t) for t in v.costs):return False
        if any(not isfinite(v.costs[a]) or any(not isfinite(rate) for _,_,rate in rows) for a,rows in v.pieces.items()):return False
    allowed=getattr(c,'_simple_free',None)
    if allowed is None:
        allowed=c._simple_free=all(f&STOP and c.turn_offsets[a+1]-c.turn_offsets[a]==c.node_out_offsets[n+1]-c.node_out_offsets[n]
                                  for a,(f,n) in enumerate(zip(c.arc_flags,c.arc_v)))
    return allowed and (len(modes)==1 or w.osm_id==c.osm_id and w.edge_u==c.edge_u and w.edge_v==c.edge_v)


def solve(network,sources,target=None,*,cost_views=None,cancel=None,use_grid=True,geometric=True,use_potential=None,_prepared=None,coverage=None,parking_reference=None,_weights=None,group_tolerance=0.,_overlay=None,proof_index=None,_proof_boarding=False,max_seconds=inf,reuse=True):
    """Exact on the compiled finite transfer topology; no geographic claim."""
    if not sources:raise ValueError('no mobile sources')
    if max_seconds<0 or max_seconds!=max_seconds:raise ValueError('invalid route horizon')
    if cancel:cancel()
    sources=tuple(sources);fixed=target is not None
    limit=max_seconds
    # A truncated reachability search must not change strict parking choice.
    if fixed and not target.meeting_only and any(src.mode=='car' for src in sources):max_seconds=inf
    if not 1<=len(sources)<=4:raise ValueError('one to four mobile sources required')
    if any(s.mode=='taxi' and (s.free_radius or any(a.seconds+EPS<a.meters/s.walking_mps for a in s.roots)) for s in sources):raise ValueError('Taxi requires paid access')
    views=tuple(cost_views or (None,)*len(sources))
    if len(views)!=len(sources):raise ValueError('traffic/source dimension')
    # Exact collapse remains available for all solves. Approximate grouping
    # is opt-in and returns a real upper witness plus the representative lower.
    if _weights is None and any(s.group is not None for s in sources):
        keys={};unique=[];mapping=[]
        for i,s in enumerate(sources):
            root=s.roots[0]
            state=(s.mode,s.walking_mps,root.edge,root.fraction,root.point,root.seconds) if s.mode=='car' and len(s.roots)==1 else s
            approximate=group_tolerance>0 and _prepared is None and parking_reference is None
            key=(s.group if s.group is not None else ('individual',i),(s.mode,s.walking_mps) if approximate else state,id(views[i]),parking_reference[i] if parking_reference is not None else None)
            if approximate and key in keys:
                leader=sources[unique[keys[key]]]
                if not any((a.graph,a.edge)==(b.graph,b.edge) for a in s.roots for b in leader.roots):key=('individual',i)
            if key not in keys:keys[key]=len(unique);unique.append(i)
            mapping.append(keys[key])
        if len(unique)<len(sources) and (fixed or len(unique)>1):
            full_overlay=_prepared[0] if _prepared is not None else make_overlay(network,sources,target,views)
            r=solve(network,[sources[i] for i in unique],target,cost_views=[views[i] for i in unique],cancel=cancel,use_grid=use_grid,geometric=geometric,use_potential=use_potential,_prepared=_prepared,coverage=coverage,parking_reference=tuple(parking_reference[i] for i in unique) if parking_reference is not None else None,_weights=tuple(mapping.count(i) for i in range(len(unique))),_overlay=full_overlay,_proof_boarding=_proof_boarding,max_seconds=max_seconds,reuse=reuse)
            if r is not None:
                routes=tuple(_group_route(network,sources[unique[j]],s,r.routes[j],views[i]) for i,(s,j) in enumerate(zip(sources,mapping)))
                if all(x is not None for x in routes):
                    # Only bit-equivalent roots and costs are exact. Distinct
                    # starts use a bounded upper witness, never a fake lower.
                    exact=all(s.roots==sources[unique[j]].roots and s.point==sources[unique[j]].point or s.mode=='car' and len(s.roots)==1 and (s.roots[0].edge,s.roots[0].fraction,s.roots[0].seconds)==(sources[unique[j]].roots[0].edge,sources[unique[j]].roots[0].fraction,sources[unique[j]].roots[0].seconds) for s,j in zip(sources,mapping))
                    parkings=[r.parkings[j] for j in mapping];valid=True
                    if fixed and not target.meeting_only and not exact:
                        # Strict Car must still use its own closest reachable
                        # parking domain, not the representative's by fiat.
                        field=full_overlay._target_snap
                        for i,(src,j) in enumerate(zip(sources,mapping)):
                            if src.mode=='car' and i!=unique[j]:
                                own=field.select(src,views[i],coverage)
                                if own.nodes!=parkings[i].nodes or r.parked_nodes[j] not in own.nodes:valid=False;break
                                parkings[i]=own
                    if valid and max(x.seconds for x in routes)<=limit+EPS and (exact or max(x.seconds for x in routes)-r.seconds<=group_tolerance+EPS):
                        return replace(r,routes=routes,parkings=tuple(parkings),parked_nodes=tuple(r.parked_nodes[j] for j in mapping),group_lower=None if exact else r.seconds)
            # Distinct components, blocked prefixes, excessive detours, or
            # no representative solution: use the original independent states.
    if fixed and all(s.mode=='walking' for s in sources) and _prepared is None and _overlay is None:
        field=walking_field(network,target,cancel);routes=[]
        for src in sources:
            t,n,d,a=min(((*field.walk_attachment(a,src.walking_mps),a) for a in src.roots),key=lambda row:row[0])
            if not isfinite(t) or t>max_seconds+EPS:return None
            steps=[]
            if a.meters>0:steps.append(('walk',src.point,a.point,a.meters,None))
            if d>0:steps.append(('walk',a.point,field.overlay.point('walk',n),d,None))
            steps.extend(field.walk_path(n));routes.append(Route(t,tuple(steps)))
        empty=(None,)*len(sources)
        return Result(target.point,tuple(routes),0,0,None,empty,empty)
    if not fixed and not _proof_boarding and _weights is None and _overlay is None and geometric and use_grid and _simple_free_eligible(network,sources,views):
        upper=any(v is not None and v.enabled and v.kind=='upper' for v in views)
        result=_simple_free(network,sources,views,proof_index,cancel,reuse and not upper,upper=limit)
        return result if result is not None and result.seconds<=limit+EPS else None
    weights=_weights or (1,)*len(sources)
    if _prepared is not None:
        if not fixed:raise ValueError('prepared approach requires fixed target')
        overlay,approach=_prepared
    else:
        overlay=_overlay if _overlay is not None else make_overlay(network,sources,target,views)
        approach=None
        if fixed:
            cached=getattr(overlay,'_target_snap',None)
            if cached is None or cached.target!=target:
                cached=TargetSnap(overlay,target,cancel);overlay._target_snap=cached
            approach=cached;approach.cancel=cancel
    parkings=[(parking_reference[i] if parking_reference is not None else approach.select(src,views[i],coverage)) if fixed and src.mode=='car' else None for i,src in enumerate(sources)]
    parked_nodes=[None]*len(sources)
    adapters=[CarTaxiAdapter(overlay,v) for v in views]
    extra_board=_boarding_exceptions(network) if _proof_boarding else {}
    def depart(i,n,strict=False):
        yield from adapters[i].depart(n,strict)
        if sources[i].mode=='taxi' and n<len(network.car.osm_id):
            for a in extra_board.get(n,()):
                yield overlay.arc_pieces[a][0] if a in overlay.arc_pieces else a
    labels=[Labels(overlay.node_count('walk'),overlay.arc_count,s.mode) for s in sources]
    caps=speed_caps(sources)
    # A tighter loaded-network speed is safe for exact local routing.
    # Keep physical-cap priorities whenever a boundary prefix is needed.
    if any(src.mode!='walking' for src in sources) and (proof_index is None or not (proof_index.car or proof_index.walk)):
        vmax=getattr(network.car,'_loaded_speed',None)
        if vmax is None:
            vmax=max((d/t for d,t in zip(network.car.arc_len,network.car.arc_base_time)),default=0.)
            network.car._loaded_speed=vmax
        def local_cap(src,view,cap):
            if src.mode=='walking':return cap
            if view is not None and view.kind=='upper' and view.enabled:
                # The pessimistic graph has only observed finite driving
                # intervals. Unknown arcs cannot carry an upper witness.
                speeds=(network.car.arc_len[a]/rate for a in view.states
                        for rate in (view.costs[a],*(x[2] for x in view.pieces.get(a,())))
                        if 0<rate<inf)
                return min(cap,max(src.walking_mps,max(speeds,default=0.))*(1+1e-9))
            if view is None or not view.faster:return min(cap,max(src.walking_mps,vmax)*(1+1e-9))
            return cap
        caps=tuple(local_cap(src,v,cap) for src,v,cap in zip(sources,views,caps))
    potentials={}
    span=max(distance(s.point,target.point) for s in sources) if fixed else 0.
    if fixed and geometric and len(network.car.arc_edge)>=1000 and (use_potential is True or use_potential is None and span>=1500.):
        # A truncated reverse Dijkstra remains admissible; avoid settling
        # an entire regional graph for a short journey.
        potential_budget=min(250000,max(2048,int(span*8)))
        for src,view in zip(sources,views):
            if src.mode in ('car','taxi') and (view is None or not view.faster) and src.walking_mps not in potentials:
                key=(target,src.walking_mps)
                cache=getattr(network,'_potentials',None)
                if cache is None:cache={};network._potentials=cache
                if key not in cache:
                    if len(cache)>=4:cache.pop(next(iter(cache)))
                    cache[key]=fixed_potential(TransferOverlay(network,target.attachments),target,src.walking_mps,limit=potential_budget,cancel=cancel)
                potentials[src.walking_mps]=cache[key]
    air={kind:array('d',[-1.])*overlay.node_count(kind) for kind in ('walk','car')} if fixed and geometric and any(s.mode!='walking' for s in sources) else {}
    balls=[]
    for src in sources if not fixed else ():
        center=src.roots[0].point
        balls.append((center,max(distance(center,a.point) for a in src.roots),min(a.seconds for a in src.roots)))
    # Each physical node is reached by several arrival arcs and often by
    # multiple people. Compute the distance to each source once per solve.
    free_air={kind:tuple(array('d',[-1.])*overlay.node_count(kind) for _ in sources)
              for kind in ('walk','car')} if not fixed and geometric else {}
    best=None;U=max_seconds;fixed_best=[None]*len(sources);heap=[];settled=[0,0];box_distance=None
    coarse=[{} for _ in sources];probed=set();probes=0;allow_probe=not fixed and any(s.mode=='taxi' for s in sources)

    def priority(i,layer,n,t):
        if not geometric:return t
        v=sources[i].walking_mps if layer==EGRESS else caps[i]
        if fixed:
            kind,node=('car',overlay.arc_end(n)) if layer==RIDE else ('walk',n)
            values=air[kind]
            if values[node]<0:values[node]=distance(overlay.point(kind,node),target.point)*(1-1e-9)
            h=values[node]/v;potential=potentials.get(sources[i].walking_mps)
            if potential is not None and (views[i] is None or not views[i].faster) and node<len(overlay.graph(kind).osm_id):h=max(h,potential(kind,node))
            return t+h
        kind,node=('car',overlay.arc_end(n)) if layer==RIDE else ('walk',n)
        p=None;f=t;values=free_air[kind]
        for j,(center,r,start) in enumerate(balls):
            if j==i:continue
            ds=values[j];d=ds[node]
            if d<0:
                if p is None:p=overlay.point(kind,node)
                d=max(0.,distance(p,center)-r)*(1-1e-9);ds[node]=d
            f=max(f,(v*t+caps[j]*start+d)/(v+caps[j]))
        if layer==EGRESS and box_distance:f=max(f,t+box_distance(p if p is not None else overlay.point(kind,node))/v)
        return f

    def horizon(i):return min(max_seconds,fixed_best[i][0]) if fixed and fixed_best[i] is not None else U

    def better(t,rows,p):
        nonlocal best,U
        score=(t,sum(x[0]*w for x,w in zip(rows,weights)),p)
        if t<=U+EPS and (best is None or t<U-EPS or abs(t-U)<=EPS and score[1:]<best[0][1:]):
            best=(score,tuple(rows));U=t

    def bridge(key,limit):
        """A bounded real reverse foot witness, never a pruning proof."""
        if key[0]!='walk':return
        for i,src in enumerate(sources):
            if src.mode=='car' and key not in labels[i].terminal:return
        goal=key[1];dist={goal:0.};next_step={};queue=[(0.,goal)];rows=[None]*len(sources);visited=0
        for i,src in enumerate(sources):
            if src.mode=='car':rows[i]=labels[i].terminal[key]
        while queue and visited<limit:
            d,n=heappop(queue)
            if d!=dist[n]:continue
            visited+=1
            if cancel and visited%64==0:cancel()
            for i,(src,lab) in enumerate(zip(sources,labels)):
                if src.mode=='car':continue
                options=[]
                if n in lab.access_settled:options.append((lab.times[lab.state(ACCESS,n)],Ref(lab.state(ACCESS,n))))
                if n in lab.alight:options.append(lab.alight[n])
                if not options:continue
                t,ref=min(options,key=lambda x:x[0]);total=t+d/src.walking_mps
                if rows[i] is not None and total>=rows[i][0]:continue
                tail=[];u=n
                while u!=goal:
                    v,length=next_step[u];tail.append(('walk',overlay.point('walk',u),overlay.point('walk',v),length,None));u=v
                rows[i]=(total,Ref(ref.state,ref.tail+tuple(tail)))
            if all(x is not None for x in rows):
                better(max(x[0] for x in rows),rows,overlay.point('walk',goal));return
            for v,_,length,_,_ in overlay.walk_edges(n,reverse=True):
                nd=d+length
                if nd<dist.get(v,inf):dist[v]=nd;next_step[v]=(n,length);heappush(queue,(nd,v))

    def coarse_probe(i,key,t):
        nonlocal probes
        if not allow_probe or isfinite(U) or probes>=8:return
        p=overlay.point(*key);cell=tuple(floor(v*R/500.) for v in vector(p))
        old=coarse[i].get(cell)
        if old is None or t<old[0]:coarse[i][cell]=(t,key)
        if cell in probed or not all(cell in x for x in coarse):return
        candidates=sorted((x[cell] for x in coarse),reverse=True)
        # Car must meet at a common legal stop; otherwise choose a real
        # reached walking support of the slowest coarse participant.
        for _,k in candidates:
            if k[0]=='walk' and all(s.mode!='car' or k in labels[j].terminal for j,s in enumerate(sources)):
                probes+=1;probed.add(cell);bridge(k,600);break

    def terminal(i,kind,n,t,ref):
        lab=labels[i]
        if fixed:
            s=sources[i]
            if s.mode=='car' and (kind!='car' or n not in parkings[i].nodes):return
            if s.mode=='taxi':
                # Fixed Taxi uses forward ACCESS/RIDE/EGRESS, never a
                # reverse walk to an arbitrary remote alighting point.
                a=approach.taxi_goal.get(n) if kind=='walk' else None
                meters=(a.meters if a else inf) if kind=='walk' else approach.direct.get(n,inf)
                extra=meters/s.walking_mps
                tail=(('walk',overlay.point(kind,n),target.point,meters,None),) if 0<meters<inf else ()
            else:
                extra=approach.walk_time(n,s.walking_mps) if kind=='walk' else approach.car_time(n,s.walking_mps)
                tail=None
            if not isfinite(extra):return
            total=t+extra
            if total>max_seconds+EPS:return
            if fixed_best[i] is None or total<fixed_best[i][0]-EPS:
                if tail is None:tail=tuple(approach.walk_path(n) if kind=='walk' else approach.car_path(n)) if extra>0 else ()
                fixed_best[i]=(total,Ref(ref.state,ref.tail+tail))
                if s.mode=='car':parked_nodes[i]=n
            return
        key=overlay.terminal(kind,n)
        if not lab.record(key,t,ref):return
        if all(key in x.terminal for x in labels):
            rows=tuple(x.terminal[key] for x in labels);better(max(x[0] for x in rows),rows,overlay.point(*key))
        coarse_probe(i,key,t)

    # On a real junction with a complete turn row, the incoming arc is
    # irrelevant to future driving. Keep separate stopping capability;
    # restricted turns and virtual traffic/snap cuts retain arc identity.
    car=network.car;base_arcs=len(car.arc_edge);base_nodes=len(car.osm_id)
    node_best=[(array('d',[inf])*base_nodes,array('d',[inf])*base_nodes)
               if not fixed and src.mode!='walking' else None for src in sources]
    expanded=[array('d',[inf])*base_nodes if not fixed and src.mode!='walking' else None for src in sources]
    def unrestricted_end(a):
        n=overlay.arc_end(a)
        if n>=base_nodes:return -1
        orig=a if a<base_arcs else overlay.c_pieces[a-base_arcs][0]
        return n if car.turn_offsets[orig+1]-car.turn_offsets[orig]==car.node_out_offsets[n+1]-car.node_out_offsets[n] else -1

    def offer(i,layer,n,t,ref,f=None):
        lab=labels[i];state=lab.state(layer,n)
        if not isfinite(t) or t>horizon(i)+EPS or t>=lab.times[state]:return
        end=unrestricted_end(n) if layer==RIDE and node_best[i] is not None else -1
        if end>=0:
            general,stoppable=node_best[i];can_stop=overlay.stop(n)
            if t>=(stoppable[end] if can_stop else general[end]):return
        if f is None:f=priority(i,layer,n,t)
        if not isfinite(f) or f>horizon(i)+EPS:return
        if end>=0:
            general[end]=min(general[end],t)
            if can_stop:stoppable[end]=t
        lab.times[state]=t;lab.prev[state]=ref;heappush(heap,(f,i,state,t))

    def piece(i,kind,e,l,r,t,cost,ref,p,q,length,arc=None):
        if fixed or not isfinite(cost) or t>U+EPS:return
        key,forward=overlay.piece_key(kind,e,l,r)
        labels[i].add_line(key,Line(t if forward else t+cost,cost if forward else -cost,ref,p,q,length,forward,kind,arc))

    def stop(i,n,t,ref):
        if not fixed and views[i] is not None and views[i].kind=='upper' and not any(overlay.stop(a) and isfinite(adapters[i].cost(a)) for a in (*overlay.car_in(n),*overlay.car_out(n))):return
        if sources[i].mode=='taxi':
            w=overlay.other('car',n)
            if w>=0:
                if fixed:offer(i,EGRESS,w,t,ref)
                else:
                    old=labels[i].alight.get(w)
                    if old is None or t<old[0]:labels[i].alight[w]=(t,ref)
        terminal(i,'car',n,t,ref)

    ride_entry=[array('d',[inf])*overlay.arc_count if not fixed and s.mode!='walking' else None for s in sources]
    def drive(i,a,t,ref,has_driven=False):
        adapter=adapters[i];cost=adapter.cost(a)
        if not isfinite(cost):return
        strict_fixed=fixed and sources[i].mode=='car'
        if not strict_fixed and overlay.stop(a) and has_driven:stop(i,overlay.arc(a)[1],t,ref)
        if not fixed:
            entries=ride_entry[i]
            if t>=entries[a]:return
            entries[a]=t
        f=None
        if fixed:
            if t+cost>=labels[i].times[labels[i].state(RIDE,a)] or t+cost>horizon(i)+EPS:return
            f=priority(i,RIDE,a,t+cost)
            if f>horizon(i)+EPS:return
        step=adapter.leg(a)
        if not fixed and overlay.stop(a):
            orig,_,_,l,r,_,_=overlay.arc(a);piece(i,'car',network.car.arc_edge[orig],l,r,t,cost,ref,step[1],step[2],step[3],orig)
        offer(i,RIDE,a,t+cost,Ref(ref.state,ref.tail+(step,)),f)

    # One bounded cache: static labels and at most three traffic roles.
    has_ride=any(s.mode!='walking' for s in sources)
    dynamic=any(v is not None for v in views)
    cacheable=reuse and not isfinite(max_seconds) and (not fixed or has_ride) and not _proof_boarding and _weights is None and _prepared is None and _overlay is None and (has_ride if dynamic else parking_reference is None)
    resume_key=(tuple((s.mode,s.point,s.walking_mps,s.roots,s.group,s.free_radius) for s in sources),target,geometric)
    role=tuple((v.kind,v.enabled) if v is not None else None for v in views) if dynamic else None
    cache=getattr(network,'_routing_cache',{})
    memo=cache.get(role) if cacheable else None
    prior_result=None;resume_egress=[]
    warm_static=not fixed and not dynamic and cacheable and geometric and use_grid
    previous=getattr(network,'_free_witness',None) if warm_static else None
    if previous is not None:
        old_sources,old_result=previous
        if len(old_sources)==len(sources) and all((a.mode,a.walking_mps)==(b.mode,b.walking_mps) for a,b in zip(old_sources,sources)):
            # Use only legal real route extensions on the same initial
            # road, never carry a proof or a guessed time across GPS moves.
            rows=[]
            for a,b,route in zip(old_sources,sources,old_result.routes):
                if a.mode=='taxi' and a.roots!=b.roots and any(root.graph=='car' for root in a.roots):
                    rows.append(None)
                else:rows.append(_group_route(network,a,b,route,None))
            if all(row is not None for row in rows):
                prior_result=replace(old_result,routes=tuple(rows),forward=(),group_lower=None)
                U=prior_result.seconds
    if memo is not None and memo[0][1:]==resume_key[1:] and len(memo[0][0])==len(sources):
        _,counts,old_splits,old_labels,incumbent,piece_count,old_views=memo
        same=tuple(a==b for a,b in zip(memo[0][0],resume_key[0]));unchanged=all(same)
        ow,oc,oe,oa=counts;w,c=network.walk,network.car
        dw,dc,da=len(w.osm_id)-ow,len(c.osm_id)-oc,len(c.arc_edge)-oa
        def map_node(kind,n):
            base,delta=(ow,dw) if kind=='walk' else (oc,dc)
            return n+delta if n>=base else n
        if any(same) and min(dw,dc,da)>=0 and all(
            len(overlay.splits[kind])==len(old_splits[kind]) and all(
                overlay.splits[kind].get(e)==tuple((f,map_node(kind,n)) for f,n in cuts)
                for e,cuts in old_splits[kind].items())
            for kind in ('walk','car')
        ) and overlay.arc_count-len(c.arc_edge)==piece_count:
            if unchanged and incumbent is not None and (prior_result is None or incumbent.seconds<=U):prior_result=incumbent;U=prior_result.seconds
            changed_walk={n for e in range(oe,len(w.edge_len)) for n in w.endpoints(e)}
            changed_car=set()
            if has_ride:
                changed_car.update(c.arc_u[oa:])
                # New shared OSM nodes are new transfer/terminal possibilities.
                changed_car.update(n for n in range(oc) if network.car_to_walk_node[n]>=ow)
                changed_walk.update(n for n in range(ow) if network.walk_to_car_node[n]>=oc or network.walk_to_car_node[n] in changed_car)
            for i,(lab,prior) in enumerate(zip(labels,old_labels)):
                if not same[i]:continue
                def map_state(state):
                    layer,n=prior.decode(state)
                    n=n+da if layer==RIDE and n>=oa else n if layer==RIDE else map_node('walk',n)
                    return lab.state(layer,n)
                def map_ref(r):return Ref(map_state(r.state),r.tail) if r.state>=0 else r
                invalid=set()
                if views[i] is not None:
                    old,new=old_views[i],views[i]
                    # Unknown defaults are unchanged within a cost role.
                    # Invalidate every dependency of an affected ride arc,
                    # including closures, speedups and partial intervals.
                    changed={a for a in old.states.keys()|new.states.keys()
                             if a<len(old.costs) and (old.costs[a]!=new.costs[a] or old.pieces.get(a)!=new.pieces.get(a))}
                    if changed:
                        # A legal exit can depend on an unused outgoing stop arc.
                        exit_changed=sources[i].mode=='taxi' and any(isfinite(old.costs[a])!=isfinite(new.costs[a]) or old.pieces.get(a)!=new.pieces.get(a) for a in changed)
                        children=defaultdict(list)
                        for state,r in prior.prev.items():
                            if r.state>=0:children[r.state].append(state)
                            if exit_changed and prior.decode(state)[0]==EGRESS or any(step[4] in changed for step in r.tail):invalid.add(state)
                        stack=list(invalid)
                        while stack:
                            for child in children.get(stack.pop(),()):
                                if child not in invalid:invalid.add(child);stack.append(child)
                for state,r in prior.prev.items():
                    if state in invalid:continue
                    new=map_state(state);lab.times[new]=prior.times[state];lab.prev[new]=map_ref(r)
                if not fixed and not dynamic and unchanged:
                    for (kind,n),(t,r) in prior.terminal.items():
                        key=overlay.terminal(kind,map_node(kind,n))
                        lab.record(key,t,map_ref(r))
                    lab.pieces.update((k,[replace(l,ref=map_ref(l.ref)) for l in ls]) for k,ls in prior.pieces.items())
                    lab.alight={map_node('walk',n):(t,map_ref(r)) for n,(t,r) in prior.alight.items()}
                    lab.access_settled={map_node('walk',n) for n in prior.access_settled}
                for count,(state,r) in enumerate(lab.prev.items()):
                    if cancel and count%256==0:cancel()
                    layer,n=lab.decode(state);t=lab.times[state]
                    if not fixed and layer==EGRESS:
                        # The new grid can make previously pruned egress
                        # useful. Re-open all real egress seeds in phase 2.
                        resume_egress.append((i,state));continue
                    changed=overlay.arc(n)[2] in changed_car if layer==RIDE else n in changed_walk
                    if fixed or dynamic or changed or not unchanged:
                        f=priority(i,layer,n,t)
                        if f<=horizon(i)+EPS and isfinite(f):heappush(heap,(f,i,state,t))

    for i,src in enumerate(sources):
        for a in src.roots:
            n=overlay.node(a);connector=('gps' if src.mode=='car' else 'walk',src.point,a.point,a.meters,None)
            ref=Ref(-1,(connector,) if a.meters>0 else ())
            if a.graph=='walk':
                if fixed:terminal(i,'walk',n,a.seconds,ref)
                if not fixed or src.mode!='walking':offer(i,ACCESS,n,a.seconds,ref)
            else:
                strict=src.mode=='car'
                # A physically reached stoppable position is a real
                # terminal. It is not a zero-distance ride state.
                if any(network.car.arc_flags[x]&STOP for x in network.car.arcs(a.edge)) or fixed and strict and n in parkings[i].nodes:
                    stop(i,n,a.seconds,ref)
                for arc in depart(i,n,strict):drive(i,arc,a.seconds,ref)

    def search(phase):
        while heap:
            f,i,state,t=heappop(heap);lab=labels[i]
            if t!=lab.times[state]:continue
            if f>horizon(i)+EPS:
                if not fixed:break
                continue
            layer,n=lab.decode(state);src=sources[i];ref=Ref(state)
            if layer==EGRESS and t>=lab.times[lab.state(ACCESS,n)]:continue
            settled[phase]+=1
            if cancel and settled[phase]%128==0:cancel()
            if layer==RIDE:
                end=overlay.arc_end(n)
                if (not fixed or src.mode!='car' or end in parkings[i].nodes) and overlay.stop(n):stop(i,end,t,ref)
                if expanded[i] is not None and unrestricted_end(n)>=0:
                    if t>=expanded[i][end]:continue
                    expanded[i][end]=t
                for a in overlay.turns(n):drive(i,a,t,ref,True)
            else:
                if layer==ACCESS:lab.access_settled.add(n)
                terminal(i,'walk',n,t,ref)
                for v,e,d,l,r in overlay.walk_edges(n):
                    cost=d/src.walking_mps;p,q=overlay.point('walk',n),overlay.point('walk',v)
                    if not fixed:piece(i,'walk',e,l,r,t,cost,ref,p,q,d)
                    offer(i,layer,v,t+cost,Ref(state,(('walk',p,q,d,None),)))
                if layer==ACCESS and src.mode=='taxi':
                    c=overlay.other('walk',n)
                    if c>=0:
                        for a in depart(i,c):drive(i,a,t,ref)

    def continuous():
        if fixed:return
        common=set.intersection(*(set(l.pieces) for l in labels))
        for count,key in enumerate(sorted(common)):
            if cancel and count%128==0:cancel()
            lines=[l.pieces[key] for l in labels]
            if max(min(min(x.at(0),x.at(1)) for x in group) for group in lines)>U+EPS:continue
            for f in minimax_fractions(lines):
                chosen=[min(group,key=lambda l:l.at(f)) for group in lines]
                times=[l.at(f) for l in chosen];t=max(times)
                if t>U+EPS:continue
                if best is not None and abs(t-U)<=EPS and sum(x*w for x,w in zip(times,weights))>best[0][1]:continue
                better(t,tuple((x,l.witness(f)) for x,l in zip(times,chosen)),overlay.point_on(key,f))

    search(0);continuous();cells=None
    if allow_probe and not isfinite(U):
        common=set.intersection(*(set(c) for c in coarse))
        if common:
            cell=min(common,key=lambda c:(max(x[c][0] for x in coarse),c))
            for _,key in sorted((x[cell] for x in coarse),reverse=True):
                if key[0]=='walk':bridge(key,2000)
                if isfinite(U):break
    if allow_probe:
        if use_grid:box_distance,cells=_grid(overlay,labels,sources,U,cancel=cancel)
        heap.clear()
        for i,state in resume_egress:
            lab=labels[i];layer,n=lab.decode(state);t=lab.times[state]
            f=priority(i,layer,n,t)
            if isfinite(f) and f<=U+EPS and t<lab.times[lab.state(ACCESS,n)]:heappush(heap,(f,i,state,t))
        for i,lab in enumerate(labels):
            if sources[i].mode!='taxi':continue
            for n,(t,ref) in lab.alight.items():
                if t<lab.times[lab.state(ACCESS,n)]:offer(i,EGRESS,n,t,ref)
        search(1);continuous()
    if cancel:cancel()
    if fixed:
        # An inconclusive bounded reverse probe may have selected an
        # unreachable pocket. The failed forward search already contains
        # all reachable ride labels; resume the same target heap, no reroute.
        for i,src in enumerate(sources):
            if src.mode!='car' or fixed_best[i] is not None or parking_reference is not None or target.meeting_only:continue
            lab=labels[i];reachable={a for a in range(overlay.arc_count) if isfinite(lab.times[lab.state(RIDE,a)])}
            parkings[i]=approach.select(src,views[i],coverage,reachable=reachable)
            for root in src.roots:
                n=overlay.node(root);connector=('gps',src.point,root.point,root.meters,None)
                terminal(i,'car',n,root.seconds,Ref(-1,(connector,) if root.meters>0 else ()))
            for n in parkings[i].nodes:
                for a in overlay.car_in(n):
                    if a in reachable and overlay.stop(a):
                        state=lab.state(RIDE,a);terminal(i,'car',n,lab.times[state],Ref(state))
        if any(x is None for x in fixed_best):return None
        point=target.point;rows=tuple(fixed_best)
    else:
        if prior_result is not None and (best is None or abs(prior_result.seconds-U)<=EPS and (sum(prior_result.individual_seconds),prior_result.point)<best[0][1:]):
            point=prior_result.point;rows=None;U=prior_result.seconds
        elif best is not None:point=best[0][2];rows=best[1]
        else:return None
    routes=prior_result.routes if rows is None else tuple(Route(t,lab.trace(ref)) for lab,(t,ref) in zip(labels,rows))
    forward=_forward_exits(network,overlay,labels,sources,views,proof_index,max(r.seconds for r in routes),cancel,target=target,routes=routes,potential=bool(potentials)) if proof_index is not None and (proof_index.walk or proof_index.car) else ()
    result=Result(point,routes,settled[0],settled[1],cells,tuple(parkings),tuple(parked_nodes),forward=forward)
    if warm_static:network._free_witness=(sources,replace(result,forward=()))
    if cacheable:
        cap=400000 if dynamic else 2000000
        if sum(len(l.prev) for l in labels)<=cap//8 and sum(len(l.times) for l in labels)<=cap:
            counts=(len(network.walk.osm_id),len(network.car.osm_id),len(network.walk.edge_len),len(network.car.arc_edge))
            incumbent=replace(result,forward=()) if not fixed and not dynamic else None
            if dynamic:
                # Traffic snapshots regenerate terminals from surviving labels.
                for lab in labels:
                    lab.terminal.clear();lab.pieces.clear();lab.alight.clear();lab.access_settled.clear()
                roles=[k for k in cache if k is not None]
                if len(roles)>=3 and role not in cache:cache.pop(roles[0])
            cache[role]=(resume_key,counts,overlay.splits,labels,incumbent,len(overlay.c_pieces),views)
            network._routing_cache=cache
        else:cache.pop(role,None)
    return result if result.seconds<=limit+EPS else None


def continuous_relaxation(network,sources,target,result,*,cost_views=None,cancel=None,coverage=None):
    """Lower witness for arbitrary on-edge Taxi transfers, never a nominal route.

    On each split segment walking and directed ride cost are affine. For
    a fixed meeting position, the feasible ordered transfer fractions form
    a polytope whose vertices use segment endpoints, the meeting position
    or coincident transfers (delete a zero/loop ride). At a collapsed
    first ride piece a non-stoppable successor may retain the incoming
    arc's legal turn; the proof-only boarding exceptions include that
    limit. Alighting at a collapsed last piece is already represented by
    stop-at-start of a legal outgoing stoppable piece. Thus the relaxed
    finite solve is no greater than any continuous on-topology solution.
    """
    if result is None or not any(s.mode=='taxi' for s in sources):return result
    exceptions=_boarding_exceptions(network)
    if not exceptions:return result
    caps=speed_caps(sources);possible=False
    for i,src in enumerate(sources):
        if src.mode!='taxi':continue
        horizon=result.individual_seconds[i] if target is not None else result.seconds
        for j,n in enumerate(exceptions):
            if cancel and j%128==0:cancel()
            p=network.car.point(n);t=distance(src.point,p)*(1-1e-9)/src.walking_mps
            bound=t+distance(p,target.point)*(1-1e-9)/caps[i] if target is not None else _meeting_exit(sources,caps,i,t,p)
            if bound<=horizon+EPS:possible=True;break
        if possible:break
    if not possible:return result
    independent=tuple(replace(s,group=None) for s in sources)
    return solve(network,independent,target,cost_views=cost_views,cancel=cancel,coverage=coverage,_proof_boarding=True)


class _CarReverse:
    """Resumable exact arrival-arc suffix costs for one parking domain."""
    def __init__(self,overlay,target,speed,view,nodes,cancel):
        self.overlay=overlay;self.view=view;self.nodes=nodes;self.speed=speed
        self.approach=TargetSnap(overlay,target,cancel)
        self.values=array('d',[inf])*overlay.arc_count;self.done=bytearray(overlay.arc_count);self.heap=[];self.rank=None
        for n in nodes:
            t=self.approach.car_time(n,speed)
            for a in overlay.car_in(n):
                if overlay.stop(a) and isfinite(overlay.arc_cost(a,view)):self.offer(a,t)

    def offer(self,a,t):
        if t<self.values[a]:self.values[a]=t;heappush(self.heap,(t+(self.rank(a) if self.rank else 0.),t,a))

    def root(self,root):
        o=self.overlay;c=o.network.car;f=root.fraction
        n=o.locations.get(('car',root.edge,f))
        if f<=0:n=c.edge_u[root.edge]
        elif f>=1:n=c.edge_v[root.edge]
        if n is not None:
            direct=self.approach.car_time(n,self.speed) if n in self.nodes else inf
            return direct,tuple((a,o.arc_cost(a,self.view)) for a in o.car_out(n))
        # Interior starts do not change legal turns or the fixed parking
        # domain. Evaluate their exact directed partial first arc.
        choices=[]
        for orig in c.arcs(root.edge):
            k=f if c.arc_flags[orig]&FWD else 1-f
            for a in o.arc_pieces.get(orig,(orig,)):
                _,_,_,_,_,l,r=o.arc(a)
                if l<=k<r:
                    t=self.view.cost(orig,k,r) if self.view is not None else (r-k)*c.arc_base_time[orig]
                    choices.append((a,t));break
        return inf,tuple(choices)

    def query(self,sources,cancel):
        roots=[[(root,*self.root(root)) for root in s.roots] for s in sources]
        required={a for group in roots for _,_,choices in group for a,cost in choices if isfinite(cost) and not self.done[a]}
        if required and self.rank is None and len(self.overlay.network.car.arc_edge)>=1000:
            # Keep one consistent potential for the lifetime of this resumable field.
            o=self.overlay;c=o.network.car;points=[a.point for s in sources for a in s.roots];center=points[0]
            radius=max(distance(center,p) for p in points);cap=getattr(c,'_loaded_speed',None)
            if cap is None:cap=c._loaded_speed=max((d/t for d,t in zip(c.arc_len,c.arc_base_time)),default=CAR_CAP)
            if self.view is not None and self.view.faster:cap/=.75
            h={}
            def rank(a):
                n=o.arc_end(a)
                if n not in h:h[n]=max(0.,distance(center,o.point('car',n))-radius)*(1-1e-9)/cap
                return h[n]
            self.rank=rank;self.heap=[(t+rank(a),t,a) for _,t,a in self.heap];heapify(self.heap)
        settled=0
        while self.heap and required:
            if cancel and settled%128==0:cancel()
            _,t,a=heappop(self.heap)
            if t!=self.values[a]:continue
            self.done[a]=1;required.discard(a);settled+=1
            cost=self.overlay.arc_cost(a,self.view)
            nd=t+cost
            for b in self.overlay.reverse_turns(a):
                if nd<self.values[b] and (self.view is None or isfinite(self.overlay.arc_cost(b,self.view))):self.offer(b,nd)
        return tuple(min((root.seconds+min(direct,min((cost+self.values[a] for a,cost in choices),default=inf))
                          for root,direct,choices in group),default=inf) for group in roots)


def fixed_car_batch(network,sources,target,view=None,cancel=None):
    """Reuse exact target-only Car suffixes when the selected stops agree."""
    if not sources:return ()
    speed=sources[0].walking_mps
    if any(s.mode!='car' or s.walking_mps!=speed for s in sources):raise ValueError('incompatible Car batch')
    overlay=make_overlay(network,sources,target,(view,)*len(sources))
    approach=TargetSnap(overlay,target,cancel)
    groups={}
    for i,src in enumerate(sources):
        parking=approach.select(src,view)
        groups.setdefault(parking.nodes,[]).append((i,src))
    cache=getattr(network,'_car_reverse_fields',[])
    network._car_reverse_fields=cache
    out=[inf]*len(sources)
    base=len(network.car.osm_id)
    stable=TransferOverlay(network,target.attachments,view.pieces if view else None)
    mapped={n:stable.locations[k] for k,n in overlay.locations.items() if k[0]=='car' and n>=base and k in stable.locations}
    for nodes,group in groups.items():
        # Target and traffic cuts have stable physical identities even if
        # unrelated GPS cuts renumber their virtual nodes in this batch.
        stable_nodes=tuple(sorted(n if n<base else mapped.get(n,-1) for n in nodes))
        reusable=-1 not in stable_nodes
        field=None
        if reusable:
            for goal,v,spd,stops,entry in cache:
                if goal==target and spd==speed and stops==stable_nodes and (v is view or v is not None and view is not None and v.costs==view.costs and v.pieces==view.pieces):
                    field=entry;break
        if field is None:
            field=_CarReverse(stable if reusable else overlay,target,speed,view,stable_nodes if reusable else nodes,cancel)
            if reusable:
                cache.append((target,view,speed,stable_nodes,field))
                if len(cache)>3:cache.pop(0)
        field.approach.cancel=cancel
        times=field.query(tuple(src for _,src in group),cancel)
        for (i,src),best in zip(group,times):
            if not isfinite(best):
                result=solve(network,[src],target,cost_views=[view],cancel=cancel,use_potential=False,_prepared=(overlay,approach))
                best=result.seconds if result else inf
            out[i]=best
    return tuple(out)


def fixed_taxi_batch(network,sources,target,view=None,cancel=None):
    """One exact reverse traversal of ACCESS/RIDE/EGRESS for all GPS roots.

    Stop is a separate reverse state: an arrival may stop on its own
    stoppable arc or before a legal, finite outgoing stoppable arc.
    """
    if not sources:return ()
    speed=sources[0].walking_mps
    if any(s.mode!='taxi' or s.walking_mps!=speed for s in sources):raise ValueError('incompatible Taxi batch')
    o=make_overlay(network,sources,target,(view,)*len(sources))
    field=TargetSnap(o,target,cancel)
    # A regional reverse sweep may visit far more states than a few exact
    # guided queries. Reuse the already computed reverse lower field in
    # that case; all queries still share the same finite transfer overlay.
    if len(network.car.arc_edge)>=20000 and (target,speed) in getattr(network,'_potentials',{}) and (view is None or not view.faster):
        return tuple(result.seconds if result else inf for src in sources
                     for result in (solve(network,(src,),target,cost_views=(view,),cancel=cancel,use_potential=True,_prepared=(o,field)),))
    w=o.node_count('walk');c=o.node_count('car');a=o.arc_count
    # ACCESS, EGRESS, arrival arc, legal stopped car position.
    E=w;RIDE0=2*w;STOP0=RIDE0+a
    values=array('d',[inf])*(STOP0+c);heap=[];visits=0
    def offer(n,t):
        if t<values[n]:values[n]=t;heappush(heap,(t,n))
    for n,goal in field.taxi_goal.items():
        t=goal.meters/speed;offer(n,t);offer(E+n,t)
    for n,d in field.direct.items():offer(STOP0+n,d/speed)
    roots=[]
    for src in sources:
        choices=[]
        for root in src.roots:
            n=o.node(root)
            if root.graph=='walk':choices.append((n,root.seconds))
            else:
                if any(network.car.arc_flags[x]&STOP for x in network.car.arcs(root.edge)):choices.append((STOP0+n,root.seconds))
                for x in o.car_out(n):
                    if o.stop(x):choices.append((RIDE0+x,root.seconds+o.arc_cost(x,view)))
        roots.append(tuple((n,t) for n,t in choices if isfinite(t)))
    best=[inf]*len(roots);bound=inf;queries=defaultdict(list)
    for i,choices in enumerate(roots):
        for n,t in choices:queries[n].append((i,t))
    while heap:
        t,n=heappop(heap)
        if t!=values[n]:continue
        if t>=bound:break
        visits+=1
        if cancel and visits%128==0:cancel()
        if n in queries:
            for i,extra in queries[n]:best[i]=min(best[i],t+extra)
            bound=max(best)
        if n<2*w:
            layer=0 if n<w else E;node=n-layer
            for v,_,d,_,_ in o.walk_edges(node,reverse=True):offer(layer+v,t+d/speed)
            if layer==E:
                other=o.other('walk',node)
                if other>=0:offer(STOP0+other,t)
        elif n<STOP0:
            arc=n-RIDE0;cost=o.arc_cost(arc,view)
            if not isfinite(cost):continue
            if o.stop(arc):
                other=o.other('car',o.arc(arc)[1])
                if other>=0:offer(other,t+cost)
            for prev in o.reverse_turns(arc):
                if isfinite(o.arc_cost(prev,view)):offer(RIDE0+prev,t+cost)
        else:
            node=n-STOP0
            outgoing={x for x in o.car_out(node) if o.stop(x) and isfinite(o.arc_cost(x,view))}
            for prev in o.car_in(node):
                if isfinite(o.arc_cost(prev,view)) and (o.stop(prev) or any(x in outgoing for x in o.turns(prev))):offer(RIDE0+prev,t)
    return tuple(best)
