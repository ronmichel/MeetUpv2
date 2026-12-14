"""Sparse split overrides. Original CSR arrays and legal turns stay untouched."""
from collections import defaultdict
from math import isfinite,inf
from .csr_graph import FWD,BWD,STOP,row
from .tile_grid import interpolate


class TransferOverlay:
    def __init__(self,network,attachments=(),pieces=None,*,cancel=None):
        if cancel:cancel()
        self.network=network
        w,c=network.walk,network.car
        cuts={'walk':defaultdict(set),'car':defaultdict(set)}
        for i,a in enumerate(attachments):
            if cancel and i and i%128==0:cancel()
            cuts[a.graph][a.edge].add(a.fraction)
        for i,(a,intervals) in enumerate((pieces or {}).items()):
            if cancel and i and i%128==0:cancel()
            e=c.arc_edge[a]
            for l,r,_ in intervals:
                cuts['car'][e].update((l,r) if c.arc_flags[a]&FWD else (1-r,1-l))
        # Cross-map only affected edges, no whole-graph copies.
        for i,(e,fs) in enumerate(tuple(cuts['walk'].items())):
            if cancel and i and i%128==0:cancel()
            for j in network.walk_to_car_edges.get(e,()):cuts['car'][j].update(fs if network.car_to_walk_same_dir[j] else (1-f for f in fs))
        for i,(e,fs) in enumerate(tuple(cuts['car'].items())):
            if cancel and i and i%128==0:cancel()
            j=network.car_to_walk_edge[e]
            if j>=0:cuts['walk'][j].update(fs if network.car_to_walk_same_dir[e] else (1-f for f in fs))
        self.virtual={'walk':[],'car':[]};self.splits={'walk':{},'car':{}};self.locations={};self.cross={};self.w_out=defaultdict(list);self.w_rev=defaultdict(list)
        self.c_virtual_out=defaultdict(list);self.c_virtual_in=defaultdict(list);self.c_pieces=[];self.arc_pieces={};self.piece_next={};self.piece_prev={}
        for kind,g in (('walk',w),('car',c)):
            for i,(e,fs) in enumerate(sorted(cuts[kind].items())):
                if cancel and i and i%128==0:cancel()
                # Preserve every representable distinct fraction, including
                # tiny closures. Epsilon merging could reopen a blocked arc.
                fs=sorted({0.,1.}|{f for f in fs if 0<f<1});u,v=g.endpoints(e);ns=[u]
                for f in fs[1:-1]:
                    n=len(g.osm_id)+len(self.virtual[kind]);self.virtual[kind].append(interpolate(g.point(u),g.point(v),f));ns.append(n)
                ns.append(v);self.splits[kind][e]=tuple(zip(fs,ns))
                for f,n in zip(fs,ns):self.locations[kind,e,f]=n
                if kind=='walk' and len(fs)>2:
                    for (l,a),(r,b) in zip(zip(fs,ns),zip(fs[1:],ns[1:])):
                        d=g.edge_len[e]*(r-l)
                        if g.edge_flags[e]&FWD:self.w_out[a].append((b,e,d,l,r));self.w_rev[b].append((a,e,d,l,r))
                        if g.edge_flags[e]&BWD:self.w_out[b].append((a,e,d,r,l));self.w_rev[a].append((b,e,d,r,l))
                elif kind=='car' and len(fs)>2:
                    for a in c.arcs(e):
                        forward=bool(c.arc_flags[a]&FWD);ordered=list(zip(fs,ns));ordered=ordered if forward else ordered[::-1]
                        ids=[]
                        for (l,u),(r,v) in zip(ordered,ordered[1:]):
                            # Directed rate fractions and original physical fractions
                            dl,dr=(l,r) if forward else (1-l,1-r)
                            j=len(c.arc_edge)+len(self.c_pieces);ids.append(j)
                            self.c_pieces.append((a,u,v,l,r,dl,dr));self.c_virtual_out[u].append(j);self.c_virtual_in[v].append(j)
                        self.arc_pieces[a]=tuple(ids)
                        self.piece_next.update(zip(ids,ids[1:]));self.piece_prev.update(zip(ids[1:],ids))
        for i,(e,fs) in enumerate(self.splits['car'].items()):
            if cancel and i and i%128==0:cancel()
            j=network.car_to_walk_edge[e]
            if j<0:continue
            for f,n in fs:
                wf=f if network.car_to_walk_same_dir[e] else 1-f
                v=self.locations.get(('walk',j,wf))
                if v is not None:self.cross['car',n]=v;self.cross['walk',v]=n

    def graph(self,kind):return self.network.walk if kind=='walk' else self.network.car
    def node_count(self,kind):return len(self.graph(kind).osm_id)+len(self.virtual[kind])
    @property
    def arc_count(self):return len(self.network.car.arc_edge)+len(self.c_pieces)
    def point(self,kind,n):
        g=self.graph(kind);return g.point(n) if n<len(g.osm_id) else self.virtual[kind][n-len(g.osm_id)]
    def node(self,a):
        g=self.graph(a.graph)
        if a.fraction<=0:return g.edge_u[a.edge]
        if a.fraction>=1:return g.edge_v[a.edge]
        return self.locations[a.graph,a.edge,a.fraction]
    def other(self,kind,n):
        if (kind,n) in self.cross:return self.cross[kind,n]
        mapping=self.network.walk_to_car_node if kind=='walk' else self.network.car_to_walk_node
        return mapping[n] if n<len(mapping) else -1
    def terminal(self,kind,n):
        w=self.other('car',n) if kind=='car' else n
        return ('walk',w) if w>=0 else ('car',n)
    def walk_edges(self,n,reverse=False):
        w=self.network.walk
        if n<len(w.osm_id):
            for v,e,d in w.outgoing(n,reverse):
                if len(self.splits['walk'].get(e,()))>2:continue
                # In reverse iteration, report original traversal orientation.
                start=v if reverse else n
                l=0. if w.edge_u[e]==start else 1.
                yield v,e,d,l,1-l
        yield from (self.w_rev if reverse else self.w_out).get(n,())
    def arc(self,a):
        c=self.network.car
        if a<len(c.arc_edge):
            f=bool(c.arc_flags[a]&FWD);return a,c.arc_u[a],c.arc_v[a],0. if f else 1.,1. if f else 0.,0.,1.
        return self.c_pieces[a-len(c.arc_edge)]
    def arc_end(self,a):
        c=self.network.car
        return c.arc_v[a] if a<len(c.arc_edge) else self.c_pieces[a-len(c.arc_edge)][2]
    def arc_cost(self,a,view=None):
        c=self.network.car
        if a<len(c.arc_edge):return c.arc_base_time[a] if view is None else view.cost(a)
        orig,_,_,_,_,l,r=self.c_pieces[a-len(c.arc_edge)]
        return (r-l)*c.arc_base_time[orig] if view is None else view.cost(orig,l,r)
    def stop(self,a):
        c=self.network.car
        return bool(c.arc_flags[a if a<len(c.arc_edge) else self.c_pieces[a-len(c.arc_edge)][0]]&STOP)
    def car_out(self,n):
        c=self.network.car
        if n<len(c.osm_id):
            for a in c.outgoing(n):yield self.arc_pieces[a][0] if a in self.arc_pieces else a
        else:yield from self.c_virtual_out.get(n,())
    def car_in(self,n):
        c=self.network.car
        if n<len(c.osm_id):
            for a in row(c.node_in_offsets,c.node_in_arcs,n):yield self.arc_pieces[a][-1] if a in self.arc_pieces else a
        else:yield from self.c_virtual_in.get(n,())
    def reverse_turns(self,a):
        if a in self.piece_prev:yield self.piece_prev[a];return
        orig=a if a<len(self.network.car.arc_edge) else self.c_pieces[a-len(self.network.car.arc_edge)][0]
        for b in self.network.car.reverse_turns(orig):yield self.arc_pieces[b][-1] if b in self.arc_pieces else b
    def turns(self,a):
        if a in self.piece_next:yield self.piece_next[a];return
        orig=a if a<len(self.network.car.arc_edge) else self.c_pieces[a-len(self.network.car.arc_edge)][0]
        for b in self.network.car.turns(orig):yield self.arc_pieces[b][0] if b in self.arc_pieces else b
    def directed_reach(self,seeds,mode,view=None,*,reverse=False,egress=False,open_index=None,limit=inf,cancel=None,until=()):
        """Unweighted reach on the split solver graph; None means inconclusive."""
        seen=set(seeds);stack=list(seen)
        opened={k:set(getattr(open_index,k)) for k in ('walk','car')} if open_index is not None else {'walk':set(),'car':set()}
        def add(kind,v):
            state=(kind,v)
            if state not in seen:seen.add(state);stack.append(state)
        def drive(a):
            if isfinite(self.arc_cost(a,view)):add('ride',a)
        def board(v):
            for a in self.car_out(v):
                if mode=='car' or self.stop(a):drive(a)
        while stack:
            if len(seen)>limit:return None
            if cancel:cancel()
            kind,v=stack.pop()
            if (kind,v) in until:return seen
            if kind=='ride':
                _,u,n,*_=self.arc(v)
                if u in opened['car'] or n in opened['car']:return None
                if reverse:
                    for a in self.reverse_turns(v):drive(a)
                    if ('root',u) in until and (mode=='car' or self.stop(v)):add('root',u)
                    if mode=='taxi' and self.stop(v):
                        w=self.other('car',u)
                        if w>=0:add('access',w)
                else:
                    if self.stop(v):add('stop',n)
                    for a in self.turns(v):
                        if self.stop(a) and isfinite(self.arc_cost(a,view)):add('stop',n)
                        drive(a)
            elif kind in ('root','stop'):
                if v in opened['car']:return None
                if reverse:
                    if ('root',v) in until:add('root',v)
                    outgoing={a for a in self.car_out(v) if self.stop(a) and isfinite(self.arc_cost(a,view))}
                    for a in self.car_in(v):
                        if self.stop(a) or outgoing.intersection(self.turns(a)):drive(a)
                elif kind=='root':board(v)
                elif mode=='taxi' or egress:
                    w=self.other('car',v)
                    if w>=0:add('egress',w)
            else:
                if v in opened['walk']:return None
                for z,*_ in self.walk_edges(v,reverse=reverse):add(kind,z)
                c=self.other('walk',v)
                if c>=0:
                    if reverse and kind=='egress':add('stop',c)
                    elif not reverse and kind=='access' and mode=='taxi':board(c)
        return seen

    def isolated(self,sources,views,open_index,*,limit=2048,cancel=None,after_failure=False):
        """Exclude only a disjoint superset of legal free-meeting positions."""
        # A reverse transfer must not lose any shared virtual endpoint.
        if any(k=='car' and self.other('walk',w)!=v for (k,v),w in self.cross.items()):return None
        roots=[{(kind,self.node(a)) for a in src.roots
                for kind in (('access',) if a.graph=='walk' else ('root','stop'))} for src in sources]
        domains=[]
        for i,(src,view) in enumerate(zip(sources,views)):
            seen=self.directed_reach(roots[i],src.mode,view,open_index=open_index,limit=limit,cancel=cancel)
            if seen is None:continue
            nodes=set();support=set()
            for k,v in seen:
                if k=='ride':
                    _,u,n,*_=self.arc(v);nodes.update((('car',u),('car',n)))
                    if self.stop(v):support.update(self.terminal('car',z) for z in (u,n))
                else:
                    kind='car' if k in ('root','stop') else 'walk'
                    nodes.add((kind,v));support.add(self.terminal(kind,v))
            domains.append((i,nodes,support))
        if not domains:return None
        i,nodes,_=min(domains,key=lambda d:(len(d[1]),d[0]))
        if not after_failure:
            # Even an interior meeting shares endpoint support. Only complete
            # domains constrain it; a reverse search can exclude a large domain.
            common=set.intersection(*(d[2] for d in domains))
            if common:
                known={d[0] for d in domains}
                for j,(src,view) in enumerate(zip(sources,views)):
                    if j in known:continue
                    goals=set()
                    for kind,v in common:
                        if kind=='walk' and src.mode!='car':
                            goals.add(('access',v))
                            if src.mode=='taxi':goals.add(('egress',v))
                        if src.mode=='walking':continue
                        c=self.other('walk',v) if kind=='walk' else v
                        if c<0:continue
                        goals.add(('stop',c))
                        # The start of a stoppable piece is support even when
                        # reaching it would not itself permit a legal stop.
                        goals.update(('ride',a) for a in self.car_out(c) if self.stop(a) and isfinite(self.arc_cost(a,view)))
                    # Only a completed forward domain can justify a reverse
                    # exclusion. On the loaded graph this is an exact test;
                    # a frontier-aware probe may remain inconclusive.
                    back=self.directed_reach(goals,src.mode,view,reverse=True,open_index=open_index,
                                             limit=inf if open_index is None else limit,cancel=cancel,until=roots[j])
                    if back is not None and roots[j].isdisjoint(back):break
                else:return None
        return i,{(k,v) for k,v in nodes if v<len(self.graph(k).osm_id)},True

    def piece_key(self,kind,e,l,r):
        if kind=='car':
            j=self.network.car_to_walk_edge[e]
            if j>=0:
                if not self.network.car_to_walk_same_dir[e]:l,r=1-l,1-r
                kind,e='walk',j
        return (kind,e,min(l,r),max(l,r)),l<r
    def point_on(self,key,f):
        kind,e,l,r=key;g=self.graph(kind);a,b=g.endpoints(e)
        return interpolate(g.point(a),g.point(b),l+(r-l)*f)
