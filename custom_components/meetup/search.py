"""One map search, deterministic recovery and optional expansion scheduling."""
from dataclasses import replace
from collections import namedtuple
from array import array
from math import inf,radians,pi,isfinite
from types import SimpleNamespace
from time import monotonic
from functools import lru_cache
from itertools import combinations,chain
from .tile_grid import Coverage,SAFETY,R,CAR_CAP,point_tile,tile_bbox,tile_area,distance,corridor,strictly_covered
from .tiles import records_key
from .csr_graph import compile_network,routing_element,FWD,GPS,STOP,row
from .connector import ConnectorGuard
from .snapping import Attachment,make_source,strict_car,relax_source,last_walk,safe_walk,safe_stops,walking_component,recovery_walk_roots,extend_roots,SnapError
from .zone_approach import prepare_target
from .solver import solve,make_overlay
from .bounds import OpenIndex,proof,outside_for_result,sealed_unreachable,snap_metadata
from .traffic.scheduler import evaluate,TrafficSession,recover_blocked,verified_route,revalidate_witness
from .uncertainty import estimate,unavailable,exact_target
from .traffic.matching import TrafficCostView,Matcher,Observation
from .proximity import classify,nearby_groups
from .presentation import publish,TRAFFIC_ERRORS
from .flightlog import active,record as event,traced,mark_route,route_summary,snap_summary,error_code


@lru_cache(maxsize=4096)
def _tile_ball(key):
    s,w,n,e=tile_bbox(key);center=((s+n)/2,(w+e)/2)
    # Radius >= path via a meridian and parallel to every tile point.
    radius=R*radians((n-s+e-w)/2)
    return center,radius

def tile_distance(p,key):
    center,radius=_tile_ball(key)
    return max(0.,distance(p,center)-radius)


_BUDGET_ERRORS=('request_budget','download_budget','budget_ledger_error','overpass_query_error')
_HARD_ERRORS=_BUDGET_ERRORS+('overpass_unavailable','overpass_cooldown','map_time_limit')
_MAP_ERRORS=_HARD_ERRORS+('osm_unavailable','overpass_busy','response_limit','incomplete_overpass_response','conflicting_batch_element')


def _prefer(old,new):
    def rank(reason):return 4 if reason in _BUDGET_ERRORS else 3 if reason in _HARD_ERRORS else 2 if reason in _MAP_ERRORS else 1 if reason else 0
    return new if rank(new)>rank(old) else old


def _witness_current(old,network,result,records,compiled):
    """Full-way append: no old tile changed and no used turn was invalidated."""
    if old is network:return True
    if not old.clean or not network.clean or not records.items()<=compiled.items():return False
    a,b=old.car,network.car
    def identity(c,x):
        return (c.edge_way[c.arc_edge[x]],c.point(c.arc_u[x]),c.point(c.arc_v[x]),c.arc_flags[x],c.arc_base_time[x])
    for route in result.routes:
        previous=None
        for mode,_,_,_,arc in chain(route.steps,((None,None,None,None,None),)):
            if mode!='car':
                if previous is not None and not b.arc_flags[previous]&STOP and not any(b.arc_flags[x]&STOP for x in b.turns(previous)):return False
                previous=None;continue
            if arc is None or arc>=len(b.arc_edge):return False
            if identity(a,arc)!=identity(b,arc):return False
            if previous is not None and arc!=previous and arc not in b.turns(previous):return False
            previous=arc
    return True


def _retry_car(network,src,radius,wide,seen,cancel,*,previous=None,last=False,components=None,batch=False):
    if wide is None or wide<=0:return src
    try:alt=strict_car(network,src.point,radius,wide,cancel=cancel,previous=previous,
                       excluded=seen,tried={a.edge for a in src.roots},last=last,components=components,batch=batch)
    except SnapError:return src
    return replace(extend_roots(src,alt.roots),free_radius=max(src.free_radius,alt.free_radius))


def _distant_car_walk(result,sources,enabled,radius):
    return result is not None and any(f and s.mode=='car' and not r.arcs and
        sum(d for m,_,_,d,_ in r.steps if m=='walk')>radius for f,s,r in zip(enabled,sources,result.routes))


def _witness_rank(result,traffic,sources=(),target=None):
    uncertain=bool(target and target.air_fallback or any(s.position_assumption_uncertain for s in sources))
    return (bool(traffic and traffic.incomplete),uncertain,result.seconds) if result is not None else (True,True,inf)


def _incomplete_proof(meta):
    return dict(meta,within_tolerance=False,conditional_map_within_tolerance=False,global_certified=False,
                conditional_gap_seconds=None,optimality_gap_seconds=None,proof_scope='physical_lower_only')


_Witness=namedtuple('_Witness','result sources target meta traffic views recovered network records snapshot')
_FALLBACK_META=dict(within_tolerance=False,conditional_map_within_tolerance=False,proof_scope='physical_lower_only',conditional_lower_seconds=0.)


class _SearchTimeout(Exception):
    pass


class SearchEngine:
    def __init__(self,provider,prepared,traffic_client=None):
        self.provider=provider;self.prepared=prepared;self.client=traffic_client
        self.records={};self._invalidate_graph_memos();self.last_together=False;self.previous_point=None;self.previous_modes=None;self.previous_snaps={};self.map_span=None;self.near_groups=();self.group_sources=();self.witness_tiles=set()
    def _invalidate_graph_memos(self):
        self.key=None;self.network=None;self.guard=None;self.open_index=None;self.static_memo=None;self.target_memo=None;self.source_memo={};self.proof_memo=None;self.resort_memo=None;self.traffic_resort_memo=None;self._prepared_dirty=False;self._compiled_records={};self._append_parent=None
    def clear(self):
        self.records.clear();self.provider.disk.protect(());self._invalidate_graph_memos();self.previous_point=None;self.previous_modes=None;self.previous_snaps.clear();self.map_span=None;self.near_groups=();self.witness_tiles.clear();self.provider.disk.clear();self.provider.repair_after.clear();self.prepared.clear()
    @traced('graph_activation')
    def activate(self,cancel=None,*,profile='both',max_speed_mps=CAR_CAP):
        self.provider.disk.protect(self.records)
        if self.network is not None and self.network.max_speed_mps!=max_speed_mps:self._invalidate_graph_memos()
        key=records_key(self.records)
        if self.key==key and self.network.profile in ('both',profile):
            event('graph_cache_hit',profile=profile,tiles=len(self.records));return
        if cancel:cancel()
        network=self.prepared.load(self.records,max_speed_mps=max_speed_mps) if self.network is None else None
        if network is not None and network.profile not in ('both',profile):network=None
        # Retain a full graph; promote a partial graph once when modes change.
        if self.network is not None and self.network.profile!=profile:profile='both'
        dirty=network is None;previous=None
        if dirty:
            old=self._compiled_records
            if self.network is not None and self.network.profile==profile and self.network.clean and old.keys()<=self.records.keys() and all(self.records[k].fingerprint==v for k,v in old.items()):
                if not hasattr(self.network,'_raw_tables'):
                    tables={k:{} for k in ('node','way','relation')}
                    for k in sorted(old):
                        for x in self.records[k].elements:tables[x['type']].setdefault(x['id'],x)
                    self.network._raw_tables=tables
                try:
                    network=compile_network((x for k in sorted(self.records.keys()-old.keys()) for x in self.records[k].elements),self.network,profile=profile,max_speed_mps=max_speed_mps)
                    previous=(self.network,self.open_index)
                except ValueError as exc:
                    if str(exc)!='graph_delta_conflict':raise
            if network is None:network=compile_network((x for _,r in sorted(self.records.items()) for x in r.elements),profile=profile,max_speed_mps=max_speed_mps)
            if cancel:cancel()
        guard=ConnectorGuard(network,self.guard if previous is not None else None)
        # A new graph owns a new fingerprint map; saved witnesses retain the old map.
        self._invalidate_graph_memos();self.key=key;self.network=network;self.guard=guard;self.open_index=OpenIndex.build(network,Coverage(frozenset(self.records)),previous);self._prepared_dirty=dirty;self._compiled_records={k:r.fingerprint for k,r in self.records.items()}
        self._append_parent=id(previous[0]) if previous is not None else None
        if active():event('graph_activate',method='incremental' if previous is not None else 'full_compile' if dirty else 'prepared_hit',profile=network.profile,
                           tiles=len(self.records),walk_nodes=len(network.walk.osm_id),walk_edges=len(network.walk.edge_len),car_nodes=len(network.car.osm_id),
                           car_arcs=len(network.car.arc_edge),obstacles=len(network.obstacles),open_walk=len(self.open_index.walk),open_car=len(self.open_index.car),clean=network.clean,issues=network.issues)
    def _directed_reach(self,o,src,coverage,radius,*,view=None,target=None,limit=2048,cancel=None,reverse=None):
        """Bounded phase-aware reachability on the solver overlay."""
        n=self.network;c=n.car;opened={'walk':set(self.open_index.walk),'car':set(self.open_index.car)}
        if reverse is None and coverage.clearance(src.point)<=max(radius,src.free_radius,max(a.meters for a in src.roots))+SAFETY:return None
        seen=set();stack=[];nodes=set();terminals=set()
        def offer(kind,v):
            if (kind,v) not in seen:seen.add((kind,v));stack.append((kind,v))
        def visit(kind,v):
            if v<len(o.graph(kind).osm_id):
                nodes.add((kind,v));return v not in opened[kind]
            return strictly_covered(o.point(kind,v),coverage.keys)
        def terminal(kind,v):terminals.add(o.terminal(kind,v))
        def drive(a,arrived=False):
            if isfinite(o.arc_cost(a,view)):
                if arrived and o.stop(a):offer('stop',o.arc(a)[1])
                offer('ride',a)
        def board(v):
            for a in o.car_out(v):
                if src.mode=='car' or o.stop(a):drive(a)
        if reverse is not None:
            for kind,v in reverse:
                if kind=='walk' and src.mode!='car':
                    offer('access',v)
                    if src.mode=='taxi':offer('egress',v)
                cn=o.other('walk',v) if kind=='walk' else v
                if cn>=0 and src.mode!='walking':offer('stop',cn)
        else:
            for a in src.roots:
                v=o.node(a)
                if a.graph=='walk':offer('access',v)
                else:
                    offer('root',v);board(v)
                    if src.mode=='car' and target is not None or any(c.arc_flags[x]&STOP for x in c.arcs(a.edge)):offer('stop',v)
        while stack and len(seen)<=limit:
            if cancel:cancel()
            kind,v=stack.pop()
            if reverse is not None:
                if kind=='ride':
                    _,u,end,*_=o.arc(v)
                    if not visit('car',u) or not visit('car',end):break
                    for a in o.reverse_turns(v):
                        if isfinite(o.arc_cost(a,view)):offer('ride',a)
                    if src.mode=='taxi' and o.stop(v):
                        w=o.other('car',u)
                        if w>=0:offer('access',w)
                elif kind=='stop':
                    if not visit('car',v):break
                    outgoing={a for a in o.car_out(v) if o.stop(a) and isfinite(o.arc_cost(a,view))}
                    for a in o.car_in(v):
                        if isfinite(o.arc_cost(a,view)) and (o.stop(a) or outgoing.intersection(o.turns(a))):offer('ride',a)
                else:
                    if not visit('walk',v):break
                    for z,*_ in o.walk_edges(v,reverse=True):offer(kind,z)
                    if kind=='egress':
                        cn=o.other('walk',v)
                        if cn>=0:offer('stop',cn)
            elif kind=='ride':
                _,u,end,*_=o.arc(v)
                if not visit('car',u) or not visit('car',end):break
                if o.stop(v):
                    terminal('car',u);offer('stop',end)
                for a in o.turns(v):drive(a,True)
            elif kind in ('root','stop'):
                if not visit('car',v):break
                if kind=='stop':
                    terminal('car',v)
                    if src.mode=='taxi' or target is not None:
                        wn=o.other('car',v)
                        if wn>=0:offer('egress',wn)
            else:
                if not visit('walk',v):break
                terminal('walk',v)
                for z,*_ in o.walk_edges(v):offer(kind,z)
                if kind=='access' and src.mode=='taxi':
                    cn=o.other('walk',v)
                    if cn>=0:board(cn)
        else:
            if not stack and len(seen)<=limit:
                if reverse is not None:return seen
                return nodes,terminals
        return None

    def _isolated_walk(self,sources,target,coverage,cancel,radius,blocked=(),blocked_slots=None,*,cost_views=None,overlay=None,after_failure=False):
        if not self.network.clean:return None
        # Keep positional blocked arguments compatible with existing callers.
        if cost_views is None and blocked:
            v=TrafficCostView(self.network.car,{a:Observation('closed') for a in blocked})
            cost_views=tuple(v if blocked_slots is None or blocked_slots[i] else None for i in range(len(sources)))
        if cost_views is None:
            physical=self._physical_island(sources,target,coverage,cancel,radius)
            if physical is not None:return physical
        views=cost_views or (None,)*len(sources)
        o=overlay if overlay is not None else make_overlay(self.network,sources,target,views)
        c=self.network.car
        def root_states(src):
            states=set()
            for a in src.roots:
                v=o.node(a)
                if a.graph=='walk':states.add(('access',v))
                else:
                    if any(c.arc_flags[x]&STOP for x in c.arcs(a.edge)):states.add(('stop',v))
                    states.update(('ride',x) for x in o.car_out(v) if src.mode=='car' or o.stop(x))
            return states
        roots=[root_states(s) for s in sources];hypothesis=None
        goals={o.terminal(a.graph,o.node(a)) for a in target.attachments} if target else set()
        # Fixed parking uses a conservative superset of legal approach
        # nodes (including zero-drive egress); TargetSnap decides feasibility.
        for i,src in enumerate(sources):
            if blocked_slots is not None and not blocked_slots[i]:continue
            reached=self._directed_reach(o,src,coverage,radius,view=views[i],target=target,cancel=cancel)
            if reached is None:continue
            nodes,terminals=reached
            if target:
                if terminals & goals:continue
                separated=True
            else:
                separated=False;groups={}
                for j,other in enumerate(sources):
                    if i!=j:groups.setdefault((other.mode,id(views[j])),[]).append(j)
                for group in groups.values():
                    j=group[0];back=self._directed_reach(o,sources[j],coverage,radius,view=views[j],cancel=cancel,reverse=terminals)
                    if back is not None and any(not back & roots[k] for k in group):
                        separated=True;break
                if after_failure and not separated and (hypothesis is None or len(nodes)<len(hypothesis[1])):
                    hypothesis=(i,nodes,True)
            if separated:
                event('isolated_component',slot=i,size=len(nodes),sealed=True,traffic=cost_views is not None)
                return i,nodes,True
        if hypothesis is not None:event('isolated_component',slot=hypothesis[0],size=len(hypothesis[1]),sealed=True,traffic=cost_views is not None,hypothesis=True)
        return hypothesis

    def _physical_island(self,sources,target,coverage,cancel,radius):
        # Disjoint physical components skip expensive weighted routing.
        n=self.network
        if not n.clean:return None
        graphs={'walk':n.walk,'car':n.car}
        groups=[s.roots for s in sources]+([target.walk if all(s.mode=='walking' for s in sources) else target.attachments] if target else [])
        entries=[{(a.graph,v) for a in roots for v in graphs[a.graph].endpoints(a.edge)} for roots in groups]
        if len(entries)<2 or not all(entries):return None
        mixed=any(s.mode!='walking' for s in sources) and (target is not None or any(s.mode!='car' for s in sources))
        kinds=('walk','car') if mixed else ('car',) if all(s.mode=='car' for s in sources) else ('walk',)
        if any(k not in kinds for group in entries for k,_ in group):return None
        if mixed and target is None:
            cars=[i for i,s in enumerate(sources) if s.mode=='car']
            if len(cars)>1:
                island=self._physical_island(tuple(sources[i] for i in cars),None,coverage,cancel,radius)
                if island is not None:return cars[island[0]],island[1],island[2]
        def neighbors(k,u):
            g=graphs[k]
            if k=='car':
                yield from ((k,g.arc_v[a]) for a in g.outgoing(u))
                yield from ((k,g.arc_u[a]) for a in row(g.node_in_offsets,g.node_in_arcs,u))
            else:yield from ((k,v) for rev in (False,True) for v,_,_ in g.outgoing(u,rev))
            if mixed:
                other,z=('car',n.walk_to_car_node[u]) if k=='walk' else ('walk',n.car_to_walk_node[u])
                if z>=0:yield other,z
        def sealed(i):
            src=sources[i] if i<len(sources) else target
            domain=max(radius,max(a.meters for a in groups[i]),src.free_radius if i<len(sources) else target.radius)
            return coverage.clearance(src.point)>domain+SAFETY
        # Undirected physical superset: traffic is not a physical edge deletion.
        cache=getattr(n,'_meetup_components',None)
        if cache is None:cache=n._meetup_components={}
        if kinds not in cache:
            labels={k:array('i',[-1])*len(graphs[k].lat) for k in kinds};counts=[]
            for kind in kinds:
                for v in range(len(labels[kind])):
                    if labels[kind][v]>=0:continue
                    component=len(counts);count=0;stack=[(kind,v)];labels[kind][v]=component
                    while stack:
                        if cancel:cancel()
                        k,u=stack.pop();count+=1
                        for kind2,z in neighbors(k,u):
                            if labels[kind2][z]<0:labels[kind2][z]=component;stack.append((kind2,z))
                    counts.append(count)
            cache[kinds]=labels,counts
        labels,counts=cache[kinds]
        components=[{labels[k][v] for k,v in group} for group in entries]
        if target is not None:
            # Independent arrivals may legitimately use different target cuts.
            separated=[i for i,ids in enumerate(components[:-1]) if not ids & components[-1]]
            if len(separated)==len(sources):separated.append(len(sources))
        else:
            separated=[] if set.intersection(*components) else list(range(len(components)))
        if not separated:return None
        opened={labels[k][v] for k in kinds for v in getattr(self.open_index,k)}
        def rank(i):
            ids=components[i];return bool(ids & opened) or not sealed(i),sum(counts[c] for c in ids),i
        open_,size,i=min(map(rank,separated))
        seen=set()
        if not open_:
            seen.update(entries[i]);stack=list(seen)
            while stack:
                if cancel:cancel()
                for z in neighbors(*stack.pop()):
                    if z not in seen:seen.add(z);stack.append(z)
        event('isolated_component',slot=i,size=size,sealed=not open_);return i,seen,not open_

    @traced('static_routing',lambda row:route_summary(row[2]))
    def _static(self,positions,mobile,anchor,radius,recovery,target_recovery,coverage,cancel,previous=(),tolerance=0.,*,last_loaded=False,can_expand=False,allow_recovery=True,carried=()):
        key=(tuple(positions),mobile,anchor,radius,recovery,target_recovery,previous,self.near_groups,tolerance,last_loaded,can_expand,allow_recovery,self.network.max_speed_mps,carried)
        if self.static_memo and self.static_memo[0]==key:
            event('static_cache_hit');return self.static_memo[1]
        sources=[]
        for j,i in enumerate(mobile):
            p=positions[i];prev=previous[j] if previous else None
            source_key=(p.point,p.mode,p.walking_mps,radius,recovery,p.accuracy if p.mode!='car' else None,last_loaded,prev)
            memo=self.source_memo.get(i)
            if memo and memo[0][:-1]==source_key[:-1] and (prev==memo[0][-1] or prev==memo[1].roots[0].point):
                source=memo[1]
            else:
                normal=radius+recovery if p.mode=='car' else max(radius,recovery)
                clearance=coverage.clearance(p.point)
                try:source=make_source(self.network,self.guard,p.point,p.mode,p.walking_mps,radius,recovery,cancel=cancel,previous=prev,accuracy=p.accuracy,walk_recovery=recovery,
                                       last_resort=allow_recovery and (last_loaded or clearance>normal+SAFETY))
                except SnapError as exc:
                    event('snap_error',slot=i,mode=p.mode,reason=error_code(exc))
                    exc.slot=i
                    # No local entry even after the bounded stages: keep
                    # looking outward at this source, not at unrelated slots.
                    exc.radius=max(normal,clearance+2*SAFETY)
                    raise
                nearest=min(a.meters for a in source.roots)
                if not last_loaded and nearest>max(normal,clearance+SAFETY):
                    exc=SnapError('no_public_vehicle_snap' if p.mode=='car' else 'no_safe_walk_snap')
                    exc.slot=i;exc.radius=nearest;raise exc
            if active():event('snap_source',slot=i,**snap_summary(source))
            self.source_memo[i]=(source_key,source);source=replace(source,group=self.near_groups[i])
            if carried and carried[j]:
                source=extend_roots(source,carried[j])
                if source.mode=='car':source=replace(source,free_radius=max(source.free_radius,max(a.meters for a in source.roots)))
            sources.append(source)
        sources=tuple(sources)
        target=None
        if anchor is not None:
            p=positions[anchor];taxi=any(s.mode=='taxi' for s in sources)
            target_key=(p.point,p.zone,radius,target_recovery,taxi)
            if self.target_memo is None or self.target_memo[0]!=target_key:
                try:self.target_memo=(target_key,prepare_target(self.network,self.guard,p.point,radius,zone=p.zone,recovery=target_recovery,cancel=cancel,taxi=taxi))
                except SnapError as exc:exc.slot=anchor;raise
            target=self.target_memo[1]
            if active():event('snap_target',slot=anchor,**snap_summary(target))
        solve_key=(sources,target,tolerance,self.network.max_speed_mps)
        if self.static_memo and self.static_memo[3]==solve_key:
            self.static_memo=(key,self.static_memo[1],None,solve_key)
            event('static_cache_hit');return self.static_memo[1]
        failed={};isolated=None
        def route():
            nonlocal isolated
            failed.clear()
            isolated=self._isolated_walk(sources,target,coverage,cancel,radius)
            if isolated is not None:
                i,nodes,sealed=isolated
                if i<len(sources) and (target or sources[i].mode=='car'):
                    failed[i]={a for k,v in nodes if k=='car' for a in self.network.car.outgoing(v)} if sealed else set()
                return None
            return solve(self.network,sources,target,cancel=cancel,coverage=coverage,group_tolerance=tolerance,proof_index=self.open_index,
                         _failed_car=failed if target or any(s.mode=='car' for s in sources) else None)
        result=route()
        normal=result is not None
        if not normal and (not allow_recovery or can_expand and isolated is not None and not isolated[2]):
            row=(sources,target,None);self.static_memo=(key,row,isolated,None);return row
        if result is None:
            # Add independent roots rather than replace them in a joint
            # branch ledger. A sealed normal component remains admissible.
            changed=list(sources)
            for i,src in enumerate(sources):
                if src.mode!='walking' or target and failed and i not in failed or coverage.clearance(src.point)<=radius+SAFETY:continue
                changed[i]=extend_roots(src,recovery_walk_roots(self.network,self.guard,src.roots[0],src.point,radius,coverage,cancel),uncertain=False)
            if tuple(changed)!=sources:
                sources=tuple(changed)
                result=route()
            if result is None and target and target.walk and any(s.mode!='taxi' for s in sources) and coverage.clearance(target.point)>target.radius+SAFETY:
                alternatives=recovery_walk_roots(self.network,self.guard,target.walk[0],target.point,min(target.radius,max(radius,target_recovery)),coverage,cancel,reverse=True,max_roots=8 if target.air_fallback else None)
                if alternatives:
                    target=replace(target,walk=target.walk+alternatives,recovered=True)
                    result=route()
        # A failed directed solve reaching a loaded boundary is not a
        # reason to repeatedly relax its start on an incomplete map.
        if result is None and can_expand and isolated is None and failed:
            c=self.network.car;opened=set(self.open_index.car)
            if all(sources[i].mode=='car' and any(c.arc_v[a] in opened for a in arcs) for i,arcs in failed.items()):
                row=(sources,target,None);self.static_memo=(key,row,(min(failed),set(),False),None);return row
        # GPS, nearest Car retry, remaining bounded entries, then paid access.
        for stage in ('gps','car_nearest','car_batch','guarded','unguarded'):
            if result is not None:break
            changed=list(sources)
            for i,src in enumerate(sources):
                if isolated is not None and isolated[2] and i!=isolated[0] or target and failed and i not in failed:continue
                p=positions[mobile[i]]
                if src.mode!='car':
                    if stage in ('gps','guarded') or stage=='unguarded' and coverage.clearance(src.point)>max(radius,recovery)+SAFETY:
                        changed[i]=relax_source(self.network,self.guard,src,radius,recovery,p.accuracy,stage,cancel,
                                                wide=coverage.clearance(src.point)-SAFETY if stage=='guarded' else 0.)
                elif stage in ('gps','car_nearest','car_batch') and i in failed:
                    wide=p.accuracy if stage=='gps' else max(radius+recovery,coverage.clearance(src.point)-SAFETY) if src.roots[0].meters>radius else radius+recovery
                    changed[i]=_retry_car(self.network,src,radius,wide,failed[i],cancel,previous=previous[i] if previous else None,batch=stage=='car_batch')
            new_target=target
            if target and (stage=='guarded' or stage=='unguarded' and coverage.clearance(target.point)>max(radius,target_recovery)+SAFETY):
                extra=tuple(a for a in safe_walk(self.network,self.guard if stage=='guarded' else None,target.point,max(radius,target_recovery),cancel) if a not in target.walk)
                if extra:new_target=replace(target,walk=target.walk+extra,recovered=True,air_fallback=True)
            if tuple(changed)!=sources or new_target!=target:
                sources=tuple(changed);target=new_target
                if active():event('recovery_stage',stage=stage,sources=[snap_summary(x) for x in sources],target=snap_summary(target) if target else None)
                result=route()
        row=(sources,target,result);self.static_memo=(key,row,isolated,solve_key if normal else None);return row
    def _reverse_traffic_recovery(self,sources,target,views,blocked,failed,seed_point,cancel):
        """One directed reachability pass per cost domain; solve validates any added roots."""
        n=self.network;c=n.car;changed=list(sources)
        if target is not None:
            # Include direct park cuts and legal stops with a directed walk egress.
            walk=set()
            for root in target.walk:
                walking_component(n,root,None,directed=True,reverse=True,seen=walk,cancel=cancel)
            seeds={a for root in target.parking_cuts for a in c.arcs(root.edge) if c.arc_flags[a]&STOP}
            for a in range(len(c.arc_edge)):
                if cancel and a%256==0:cancel()
                if c.arc_flags[a]&STOP and n.car_to_walk_node[c.arc_v[a]] in walk:seeds.add(a)
        else:
            walking_sets=[]
            for src in sources:
                if src.mode!='walking':continue
                seen=set()
                for root in src.roots:
                    walking_component(n,root,None,directed=True,seen=seen,cancel=cancel)
                walking_sets.append(seen)
            shared=set.intersection(*walking_sets) if walking_sets else None
            mixed=any(s.mode!='car' for s in sources)
            preferred=max(failed.values(),key=len,default=set())
            def stoppable(a):return a not in blocked and c.arc_flags[a]&STOP and (a in preferred if preferred else c.gps_components[c.arc_u[a]]==c.main_component_id)
            def anchor(e,q):
                w=n.car_to_walk_edge[e]
                if mixed and (w<0 or shared is not None and not shared.intersection(n.walk.endpoints(w))):return False
                return any(stoppable(a) for a in c.arcs(e))
            p=seed_point or sources[0].point
            hit=n.car_index.nearest(p,pi*R,anchor,cancel)
            if hit is None and preferred:
                preferred=set();hit=n.car_index.nearest(p,pi*R,anchor,cancel)
            seeds={a for a in c.arcs(hit[0]) if stoppable(a)} if hit else set()
        if not seeds:return sources
        reachable_by_flag={}
        def entries(e,f):
            u,v=c.endpoints(e)
            if f<=0. or f>=1.:return ((a,0.) for a in c.outgoing(u if f<=0. else v))
            return ((a,f if c.arc_flags[a]&FWD else 1.-f) for a in c.arcs(e))
        for i,src in enumerate(sources):
            if src.mode!='car' or target is not None and failed and i not in failed:continue
            view=views[i];active_traffic=view is not None
            if active_traffic not in reachable_by_flag:
                closed=blocked if active_traffic else frozenset()
                reachable=set(seeds)-closed;stack=list(reachable)
                while stack:
                    if cancel:cancel()
                    for a in c.reverse_turns(stack.pop()):
                        if a not in reachable and a not in closed:reachable.add(a);stack.append(a)
                reachable_by_flag[active_traffic]=reachable
            reachable=reachable_by_flag[active_traffic]
            if not reachable:continue
            def reaches(e,f):
                # A partially closed arc can still be left from beyond its closure.
                return any((a in reachable or view is not None and view.cost(a,start,1.)<inf and any(b in reachable for b in c.turns(a))) for a,start in entries(e,f))
            if any(root.graph=='car' and reaches(root.edge,root.fraction) for root in src.roots):continue
            tried={root.edge for root in src.roots if root.graph=='car'}
            def accept(e,q):
                if e in tried or not any(c.arc_flags[a]&GPS for a in c.arcs(e)):return False
                u,v=c.endpoints(e)
                if q==c.point(u):return reaches(e,0.)
                if q==c.point(v):return reaches(e,1.)
                return any(a in reachable for a in c.arcs(e))
            hit=n.car_index.nearest(src.point,pi*R,accept,cancel)
            if hit:changed[i]=replace(extend_roots(src,(Attachment('car',*hit,0.),)),free_radius=max(src.free_radius,hit[3]))
        if tuple(changed)!=sources:event('recovery_stage',stage='reverse_traffic')
        return tuple(changed)

    @traced('last_resort',lambda row:route_summary(row[2]))
    def _last_resort(self,sources,target,coverage,cancel,radius,*,deadline=inf,cost_views=None,blocked=frozenset(),seed_point=None,after_failure=False,island=None):
        """Exhaust alternate directed entries on the loaded physical graph."""
        blocked=blocked or frozenset(a for v in cost_views or () if v is not None for a in v.states if not isfinite(v.cost(a)))
        key=(sources,target,coverage.keys,radius,blocked,seed_point,tuple(None if v is None else (v.costs,v.pieces) for v in cost_views or ()))
        memo=self.traffic_resort_memo if cost_views is not None else self.resort_memo
        if memo and memo[0]==key:return memo[1]
        failed={};initial_sources=sources
        if island is None and cost_views is not None and (target is not None or seed_point is not None) and any(s.mode=='car' for s in sources) and monotonic()<deadline:
            sources=self._reverse_traffic_recovery(sources,target,cost_views,blocked,failed,seed_point,cancel)
        for attempt in range(8):
            if monotonic()>=deadline:return sources,target,None
            island=island if not attempt and sources==initial_sources and island is not None else self._isolated_walk(sources,target,coverage,cancel,radius,cost_views=cost_views,after_failure=not attempt and after_failure)
            isolated=island[0] if island is not None else None
            skip=island is not None or not attempt and after_failure and sources==initial_sources and not any(s.mode=='car' for s in sources)
            result=None if skip else solve(self.network,sources,target,cancel=cancel,coverage=coverage,cost_views=cost_views,_failed_car=failed)
            if result is not None:break
            if monotonic()>=deadline:return sources,target,None
            changed=list(sources)
            if not attempt and island is None and cost_views is not None and target is None and any(s.mode=='car' for s in sources):
                changed=list(self._reverse_traffic_recovery(sources,target,cost_views,blocked,failed,seed_point,cancel))
                if tuple(changed)!=sources:
                    sources=tuple(changed);failed.clear();continue
            for i,src in enumerate(sources):
                if isolated is not None and i!=isolated or target and failed and i not in failed:continue
                if src.mode=='car':
                    c=self.network.car
                    components={c.gps_components[c.edge_u[a.edge]] for a in src.roots}
                    # A far, already uncertain vehicle hypothesis may lie on
                    # a tiny pocket. Prefer the next larger public component.
                    if cost_views is not None:
                        components=None
                    elif island is not None and island[2]:
                        components=None
                    elif src.roots[0].meters>radius:
                        components=set(range(min(components))) if min(components)>0 else None
                    exhausted=set(failed.get(i,()))
                    if cost_views is not None and cost_views[i] is not None:exhausted.update(a for a in blocked if not isfinite(cost_views[i].cost(a)))
                    if island is not None and island[2]:exhausted.update(a for kind,v in island[1] if kind=='car' for a in c.outgoing(v))
                    if exhausted and cost_views is None:
                        available={c.gps_components[c.arc_u[a]] for a in range(len(c.arc_edge)) if a not in exhausted}
                        available.update(c.gps_components[v] for v in self.open_index.car)
                        components=(components & available) if components is not None else available
                    changed[i]=_retry_car(self.network,src,src.free_radius,pi*R,exhausted,cancel,
                                          last=True,components=components)
                else:
                    roots=()
                    if src.mode=='taxi':
                        c=self.network.car;tried={a.edge for a in src.roots if a.graph=='car'}
                        def allowed(e):return e not in tried and (not cost_views or cost_views[i] is None or any(c.arc_flags[a]&STOP and isfinite(cost_views[i].cost(a)) for a in c.arcs(e))) and (island is None or all(('car',v) not in island[1] for v in c.endpoints(e)))
                        if island is not None or not tried:
                            roots=safe_stops(self.network,None,src.point,pi*R,cancel,nearest_only=True,allowed=allowed)
                    excluded={v for kind,v in island[1] if kind=='walk'} if island is not None and island[2] else None
                    a=last_walk(self.network,src.point,src.roots,cancel,coverage=coverage,excluded=excluded)
                    changed[i]=extend_roots(src,tuple(roots)+((a,) if a is not None else ()))
            new_target=target
            if target and (isolated is None or isolated==len(sources)):
                a=last_walk(self.network,target.point,target.walk,cancel,reverse=True,coverage=coverage)
                if a is not None:new_target=replace(target,walk=target.walk+(a,),radius=max(target.radius,a.meters),recovered=True,air_fallback=True)
            if tuple(changed)==sources and new_target==target:break
            sources=tuple(changed);target=new_target;failed.clear()
            if active():event('recovery_stage',stage='last_resort',sources=[snap_summary(x) for x in sources],target=snap_summary(target) if target else None)
        else:result=None;attempt=8  # bounded recovery is not an impossibility proof
        row=(sources,target,result);memo=(key,row,attempt==8)
        if cost_views is not None:self.traffic_resort_memo=memo
        else:self.resort_memo=memo
        return row

    def map_current(self):
        return all(self.provider.current(r) for r in self.records.values())
    @traced('map_acquisition',lambda row:dict(loaded=row[0],reason=error_code(row[1]) if row[1] else None))
    def _acquire(self,keys,*,cache_only,cancel,deadline):
        if active():event('tile_batch',keys=tuple(keys),cache_only=cache_only,deadline_remaining_seconds=deadline-monotonic())
        self.provider.disk.protect(set(self.records)|set(keys))
        loaded=0;reason=None
        for key,record,error in self.provider.get_many(keys,cache_only=cache_only,cancel=cancel,deadline=deadline):
            reason=_prefer(reason,error)
            if record is not None:self.records[key]=record;loaded+=1
        self.provider.disk.protect(self.records)
        return loaded,reason

    @staticmethod
    def _frontier_order(row,meta,result):
        priority,rank,k=row;hint=meta.get('frontier_hints',{}).get(k,inf)
        plausible=priority>=2 and result and hint<result.seconds
        return priority,not plausible,hint if plausible else rank,k

    def _rank_frontier(self,positions,sources,target,coverage,domains,snap_failed,failed_slot,result,traffic_missing,pairs,meta,unavailable_tiles,connection_area,cancel):
        car=self.network.car
        island=self.static_memo[2] if result is None and sources and self.static_memo else None
        frontier_sources,frontier_target=sources,target
        focused=island is not None and not island[2]
        if focused:
            i=island[0];frontier_sources,frontier_target=(sources[i:i+1],None) if i<len(sources) else ((),target)
        components=set() if focused else {c for s in frontier_sources for c in s.competitor_components}
        component_tiles={point_tile(p) for p in meta.get('target_frontier',())}
        def add_points(points):
            if focused:
                # Match OpenIndex's seam margin; include only genuinely missing cells.
                component_tiles.update(point_tile((lat+dy,lon+dx)) for lat,lon in points for dy in (-2e-6,2e-6) for dx in (-2e-6,2e-6))
                component_tiles.difference_update(coverage.keys)
            else:component_tiles.update(map(point_tile,points))
        if result is None:
            components.update(car.gps_components[car.edge_u[a.edge]] for s in frontier_sources for a in s.roots if a.graph=='car')
            labels=getattr(self.network,'_meetup_components',{})
            mixed=labels.get(('walk','car'),(None,None))[0]
            if mixed and island is not None and not (target is None and ('car',) in labels and frontier_sources and all(s.mode=='car' for s in frontier_sources)):
                roots=[a for src in frontier_sources for a in src.roots]+list(frontier_target.attachments if frontier_target else ())
                ids={mixed[a.graph][v] for a in roots for v in getattr(self.network,a.graph).endpoints(a.edge)}
                add_points(getattr(self.network,k).point(v) for k in mixed for v in getattr(self.open_index,k) if mixed[k][v] in ids)
            elif self.open_index.walk:
                roots=[a for src in frontier_sources for a in src.roots if a.graph=='walk']+list(frontier_target.walk+frontier_target.taxi_walk if frontier_target else ())
                walk=labels.get(('walk',),(None,None))[0]
                if walk:
                    ids={walk['walk'][v] for a in roots for v in self.network.walk.endpoints(a.edge)}
                    nodes=(v for v in self.open_index.walk if walk['walk'][v] in ids)
                else:
                    nodes=set()
                    for a in roots:walking_component(self.network,a,None,cancel=cancel,seen=nodes)
                    nodes=nodes.intersection(self.open_index.walk)
                add_points(self.network.walk.point(n) for n in nodes)
        add_points(car.point(n) for n in self.open_index.car if car.gps_components[n] in components)
        candidates=[]
        snap_needed=[(not snap_failed or failed_slot is None or i==failed_slot) and coverage.clearance(p.point)<=r+SAFETY
                     for i,(p,r) in enumerate(zip(positions,domains))]
        repair_distances={};snap_blocked=False
        area=coverage.area;scores=meta.get('frontier_scores',{});target_tiles=set(meta.get('target_frontier_tiles',()))
        for k in coverage.frontier():
            if area+tile_area(k)>connection_area+1e-8:continue
            # For an isolated component, an overhanging open node identifies its
            # missing tile exactly. Overlapping enclosing balls are too loose.
            repair_distance=min((distance(_tile_ball(t)[0],_tile_ball(k)[0]) if focused else max(0.,tile_distance(_tile_ball(t)[0],k)-_tile_ball(t)[1]) for t in component_tiles),default=inf)
            repair_distances[k]=repair_distance
            snap=any(need and tile_distance(p.point,k)<=r+SAFETY for p,r,need in zip(positions,domains,snap_needed))
            if k in unavailable_tiles:
                snap_blocked|=snap or k in target_tiles
                continue
            if snap_failed and not snap:continue
            repair=repair_distance<=SAFETY
            if snap_failed and failed_slot is not None:rank=distance(positions[failed_slot].point,_tile_ball(k)[0])
            elif (result is None or traffic_missing) and pairs:
                center=_tile_ball(k)[0];d=tuple(distance(p.point,center) for p in positions)
                rank=min(d[a]+d[b]-span for a,b,span in pairs)+.1*max(d)
            else:
                rank=scores[k] if k in scores else min(tile_distance(p.point,k) for p in positions)
                if result is None or traffic_missing:rank+=.1*max(distance(p.point,_tile_ball(k)[0]) for p in positions)
            candidates.append((0 if snap or k in target_tiles else 1 if repair else 2 if result is None or traffic_missing else 3,rank,k))
        repair_blocked=False
        if component_tiles and repair_distances:
            nearest=min(repair_distances.values())
            repair_blocked=any(k in unavailable_tiles and d<=nearest+SAFETY for k,d in repair_distances.items())
            candidates=[(min(priority,1) if repair_distances[k]<=nearest+SAFETY else priority,rank,k) for priority,rank,k in candidates]
        candidates.sort(key=lambda row:self._frontier_order(row,meta,result))
        return candidates,repair_blocked,snap_blocked

    def _hold_previous_point(self,result,sources,target,views,traffic,meta,enabled,recovered_traffic,retained,tolerance,modes,cancel):
        held=False
        if not retained and not any(s.position_assumption_uncertain for s in sources) and target is None and (not any(enabled) or traffic and meta.get('within_tolerance') and not traffic.incomplete and not recovered_traffic) and tolerance>0 and self.previous_point is not None and self.previous_modes==modes and distance(self.previous_point,result.point)>1e-5:
            try:
                goal=exact_target(self.network,self.guard,self.previous_point,cancel)
                hold_limit=min(result.seconds,meta['conditional_lower_seconds'] if meta['conditional_map_within_tolerance'] else result.seconds)+tolerance
                candidate=solve(self.network,sources,goal,cost_views=views,cancel=cancel,max_seconds=hold_limit,use_potential=False)
                upper_candidate=None
                if traffic and candidate and all(not f or v.complete(r.arcs) for f,v,r in zip(enabled,views,candidate.routes)):
                    upper=TrafficCostView(self.network.car,traffic.observations,'upper')
                    # Same finite traversals and a legal final stop are a
                    # real pessimistic witness; do not route them twice.
                    upper_views=tuple(upper if f else None for f in enabled)
                    if all(not f or r.arcs for f,r in zip(enabled,candidate.routes)) and verified_route(self.network,candidate,views,upper_views):
                        upper_candidate=candidate
                    else:
                        upper_candidate=solve(self.network,sources,goal,cost_views=upper_views,cancel=cancel,max_seconds=hold_limit,use_potential=False)
                witness=upper_candidate if traffic else candidate
                if candidate is not None and witness is not None and candidate.seconds<=result.seconds+tolerance+1e-8 and (not meta['conditional_map_within_tolerance'] or witness.seconds<=meta['conditional_lower_seconds']+tolerance+1e-8):
                    result=candidate;held=True
                    meta['conditional_gap_seconds']=max(0.,witness.seconds-meta['conditional_lower_seconds'])
                    if traffic:traffic=replace(traffic,nominal=candidate,upper=witness)
                    if not traffic:meta['optimality_gap_seconds']=max(0.,candidate.seconds-meta['lower_bound_seconds'])
            except SnapError:pass
        return result,traffic,held

    def _evaluate_and_recover_traffic(self,sources,target,result,enabled,accuracy,mobile,car_recovery,radius,previous,tolerance,coverage,session,cache_only,cancel,expansion_deadline,failed_traffic,on_validated,*,allow_recovery=True):
        baseline=result;recovered_traffic=()
        failure_key=(self.key,sources,target,frozenset(session.run.snapshot))
        reuse_failure=failed_traffic is not None and failed_traffic[0]==failure_key
        def checkpoint(tr,ss,rr):
            if not _distant_car_walk(tr.nominal,ss,enabled,radius):on_validated(tr,ss,target,rr)
        def run(ss,base,validated):
            return evaluate(self.network,ss,target,enabled,self.client,static=base,tolerance=tolerance,session=session,cache_only=cache_only,cancel=cancel,coverage=coverage,on_validated=validated,optimization_remaining=lambda:expansion_deadline-monotonic(),precheck=lambda nv,o:self._isolated_walk(ss,target,coverage,cancel,radius,cost_views=nv,overlay=o))
        traffic=failed_traffic[1] if reuse_failure else run(sources,result,lambda tr:checkpoint(tr,sources,()))
        if allow_recovery and not reuse_failure and (traffic.nominal is None or _distant_car_walk(traffic.nominal,sources,enabled,radius) or monotonic()<expansion_deadline and traffic.reason!='time_limit' and any(f and s.mode=='car' and not r.arcs for f,s,r in zip(enabled,sources,traffic.nominal.routes))):
            pinned=frozenset(session.run.snapshot);evidence_count=len(pinned)
            recovered,changed=recover_blocked(self.network,sources,target,enabled,accuracy,car_recovery,traffic,session,self.client,previous,cancel,cache_only=cache_only,near_radius=radius)
            # No Cartesian recovery search. Compare the single
            # candidate against the actual fixed or flexible objective.
            accepted=[];prior=traffic;prior_count=evidence_count
            def improves(tr,trial):
                nonlocal prior,prior_count
                if tr.nominal is None:return False
                if prior_count!=len(session.run.snapshot):
                    prior=revalidate_witness(self.network,sources,target,enabled,traffic,session,self.client,pinned,cancel);prior_count=len(session.run.snapshot)
                return prior is None or prior.nominal is None or (tr.nominal.seconds<prior.nominal.seconds-1e-8 if target is None else all(tr.nominal.individual_seconds[i]<prior.nominal.individual_seconds[i]-1e-8 for i in trial))
            # If the joint result is absent, apply all independently
            # confirmed corrections once. Otherwise try each alone.
            trials=(changed,) if changed and traffic.nominal is None else tuple((i,) for i in changed)
            for trial in trials:
                candidate=tuple(recovered[i] if i in trial else src for i,src in enumerate(sources))
                alternative=solve(self.network,candidate,target,cancel=cancel,coverage=coverage)
                if alternative:
                    def trial_checkpoint(tr):
                        if improves(tr,trial):checkpoint(tr,candidate,tuple(accepted+[mobile[i] for i in trial]))
                    retry=run(candidate,alternative,trial_checkpoint)
                    if improves(retry,trial):
                        sources,traffic,baseline=candidate,retry,alternative;accepted.extend(mobile[i] for i in trial)
                        pinned=frozenset(session.run.snapshot);prior_count=evidence_count=len(pinned);prior=traffic
                        continue
                c=self.network.car
                session.tried_starts.update((i,c.edge_way[e],c.point(c.edge_u[e]),c.point(c.edge_v[e])) for i in trial for a in candidate[i].roots if a.graph=='car' for e in (a.edge,))
            if len(session.run.snapshot)!=evidence_count:
                traffic=run(sources,baseline,lambda tr:checkpoint(tr,sources,tuple(accepted)))
            recovered_traffic=tuple(accepted)
        return sources,traffic,baseline,recovered_traffic

    def calculate(self,positions,flags,*,radius=100.,car_recovery=500.,target_recovery=500.,max_area=600.,tolerance=10.,cache_only=False,cancel=None,max_extensions=36,source_ids=(),traffic_cache_only=None,max_driving_speed=160.,on_progress=None):
        traffic_only=cache_only if traffic_cache_only is None else traffic_cache_only
        if cancel:cancel()
        if not 50<=max_driving_speed<=250:raise ValueError('invalid driving speed')
        car_cap=max_driving_speed/3.6
        self.near_groups=nearby_groups(positions,flags,self.near_groups if self.group_sources==tuple(source_ids) else ())
        self.group_sources=tuple(source_ids)
        state,mobile,anchor=classify(positions,self.last_together);self.last_together=state=='co_located'
        if state=='stationary_conflict':return dict(status=state,route_available=False)
        if state=='co_located':
            p=positions[anchor].point if anchor is not None else min(x.point for x in positions)
            return dict(status=state,route_available=True,estimate=False,travel_seconds=0.,individual_seconds=[0.]*len(positions),latitude=p[0],longitude=p[1],path_km=[0.]*len(positions),paths=[None]*len(positions),within_tolerance=True)
        if any(abs(p.point[0])>85.05112878 for p in positions):return dict(status='unsupported_geography',route_available=False)
        return _SearchRun(self,positions,flags,mobile,anchor,source_ids,radius,car_recovery,target_recovery,
                          max_area,tolerance,cache_only,cancel,max_extensions,car_cap,traffic_only,on_progress).run()


class _SearchRun:
    """One calculation's configuration, evidence and search state."""
    connection_tiles=128
    connection_elements=1_500_000

    def __init__(self,engine,positions,flags,mobile,anchor,source_ids,radius,car_recovery,target_recovery,
                 max_area,tolerance,cache_only,cancel,max_extensions,car_cap,traffic_only,on_progress):
        self.engine=engine;self.positions=positions;self.flags=flags;self.mobile=mobile;self.anchor=anchor
        self.source_ids=source_ids;self.radius=radius;self.car_recovery=car_recovery;self.target_recovery=target_recovery
        self.tolerance=tolerance;self.cache_only=cache_only;self.external_cancel=cancel;self.max_extensions=max_extensions
        self.car_cap=car_cap;self.traffic_only=traffic_only;self.on_progress=on_progress
        started=monotonic()
        self.expansion_deadline=inf if cache_only else started+45
        self.connection_deadline=started+180
        self.seeds={point_tile(p.point) for p in positions}
        self.max_area=max(max_area,sum(map(tile_area,self.seeds)));self.connection_area=max(4096.,self.max_area)
        self.span=max(distance(a.point,b.point) for a in positions for b in positions)
        self.unavailable_tiles=set();self.reason=None;self.blocked=False
        self.routes={};self.progress=None;self.connected=False;self.carried_recovery=None

    def hard_deadline(self):
        return self.expansion_deadline if self.connected and not self.cache_only else self.connection_deadline

    def timed_cancel(self):
        if self.external_cancel:self.external_cancel()
        if monotonic()>=self.hard_deadline():raise _SearchTimeout()

    def acquire(self,keys,deadline=None):
        loaded,error=self.engine._acquire(keys,cache_only=self.cache_only,cancel=self.timed_cancel,deadline=self.connection_deadline if deadline is None else deadline)
        self.unavailable_tiles.update(k for k in keys if k not in self.engine.records)
        self.reason=_prefer(self.reason,error);self.blocked=self.blocked or error in _HARD_ERRORS
        return loaded,error

    def _traffic_pending(self,tr):
        return tr and tr.incomplete and self.session and not self.traffic_only and not self.session.failure

    def rank_result(self,r,tr,ss,tt,rr):
        # A confirmed-closure correction may beat the fallback despite uncertain GPS.
        return (_distant_car_walk(r,ss,self.enabled,self.radius) if r is not None else True,
                *_witness_rank(r,tr,tuple(s for i,s in zip(self.mobile,ss) if i not in rr),tt))

    def rank(self,w):return self.rank_result(w.result,w.traffic,w.sources,w.target,w.recovered)

    def current(self,w,snapshot):
        e=self.engine
        if w.network is e.network and w.snapshot==snapshot:return w
        if not _witness_current(w.network,e.network,w.result,w.records,e._compiled_records):return None
        if self.session:
            tr=revalidate_witness(e.network,w.sources,w.target,self.enabled,w.traffic,self.session,e.client,w.snapshot,self.external_cancel)
            if tr is None:return None
            w=w._replace(result=tr.nominal,traffic=tr,views=tr.nominal_views)
        return w._replace(meta=_incomplete_proof(w.meta),network=e.network,records=e._compiled_records,snapshot=snapshot)

    def refresh(self):
        snapshot=frozenset(self.session.run.snapshot) if self.session else None
        entries=tuple(self.routes.values());published=self.progress[3] if self.progress else None
        if not all(w.network is self.engine.network and w.snapshot==snapshot for w in entries):
            self.routes.clear()
            for w in entries:
                updated=self.current(w,snapshot)
                if published is not None and w.result is published.result and w.sources==published.sources and w.target==published.target and w.network is published.network and w.snapshot==published.snapshot:published=updated
                if updated is None:continue
                key=self.rank(updated)[:2];other=self.routes.get(key)
                if other is None or self.rank(updated)<self.rank(other):self.routes[key]=updated
        if self.progress is not None:
            if published is not None:published=self.current(published,snapshot)
            if published is None:
                self.progress=None
                if self.routes:self.publish_preview(snapshot)
            else:self.progress=(*self.progress[:3],published)
        return snapshot

    def remember(self,result,sources,target,meta,traffic,views,recovered):
        snapshot=self.refresh();e=self.engine
        w=_Witness(result,sources,target,dict(meta),traffic,views,recovered,e.network,e._compiled_records,snapshot)
        quality=self.rank(w)[:2];best=self.routes.get(quality)
        if not self.connected:mark_route(result,tiles=len(e.records))
        if recovered or not self._traffic_pending(traffic):self.connected=True
        if best is None or self.rank(w)<=self.rank(best):self.routes[quality]=w
        self.publish_preview(snapshot)

    def checkpoint(self,tr,sources,target,recovered):
        self.remember(tr.nominal,sources,target,_FALLBACK_META,tr,tr.nominal_views,recovered)

    def remember_current(self):
        self.remember(self.result,self.sources,self.target,self.meta,self.traffic,self.views,self.recovered_traffic)

    def publish_preview(self,snapshot):
        if self.on_progress is None:return
        w=min(self.routes.values(),key=self.rank);tr=w.traffic;e=self.engine
        if self._traffic_pending(tr) and not w.recovered:return
        now=monotonic();quality=self.rank(w)
        # New evidence can reprice/invalidate a preview. Never advertise an unfinished proof.
        if self.progress is None or now-self.progress[0]>=1. and (quality<self.progress[1] or snapshot!=self.progress[2]):
            preview_traffic=replace(tr,lower=None,upper=None) if tr else None
            if preview_traffic is None and any(self.enabled):
                preview_traffic=SimpleNamespace(nominal=w.result,lower=None,upper=None,incomplete=True,reason='no_api_key',requests=0)
            preview=publish(w.result,self.positions,self.mobile,_incomplete_proof(_FALLBACK_META),preview_traffic)
            uncertain=bool(w.recovered) or quality[2]
            preview.update(unavailable('position_assumption_uncertain' if uncertain else 'map_incomplete'))
            preview.update(status='estimate',estimate=True,search_pending=True,position_assumption_uncertain=uncertain,
                           near_groups=list(e.near_groups),loaded_tiles=len(e.records),target_air_fallback=bool(w.target and w.target.air_fallback),
                           snap_recovered=[i for i,x in zip(self.mobile,w.sources) if x.recovered],traffic_gps_recovery_sources=list(w.recovered),
                           traffic_gps_recovery_assumed=bool(w.recovered),traffic_model_within_tolerance=False)
            self.progress=now,quality,snapshot,w
            self.on_progress(preview)

    def _corridor_batch(self,area,limit,area_limit,pbf_only=False):
        e=self.engine
        try:hint=corridor(tuple(p.point for p in self.positions),limit=limit)
        except ValueError:return []
        capacity=self.connection_tiles-len(e.records);batch=[]
        for k in hint:
            if len(batch)>=capacity:break
            if k in e.records:continue
            if pbf_only:
                if not e.provider.pbf_serves(k):continue
            elif k in self.unavailable_tiles or area+tile_area(k)>area_limit:continue
            batch.append(k)
            if not pbf_only:area+=tile_area(k)
        return [] if pbf_only and area+sum(map(tile_area,batch))>area_limit else batch

    def _initial_map(self):
        e=self.engine
        if e.map_span and self.span<e.map_span/3 and len(e.records)>8:
            # Keep source tiles and their immediate neighborhood; the normal
            # frontier proof still decides which more distant tiles are needed.
            keep=self.seeds|Coverage(frozenset(self.seeds)).frontier()
            e.records={k:r for k,r in e.records.items() if k in keep};e._invalidate_graph_memos();e.map_span=self.span
        if e.records and self.seeds.isdisjoint(e.records.keys()|Coverage(frozenset(e.records)).frontier()):
            e.records={};e._invalidate_graph_memos();e.map_span=None;e.witness_tiles.clear()
        # A previous connection may legitimately exceed the optimization area.
        if e.map_span is None or not e.records:e.map_span=self.span
        initial_keys=set(e.records)
        # Acquire source tiles first; defer speculative corridor until no route exists.
        self.warm=not self.cache_only
        refresh=[]
        for k in sorted(self.seeds|set(e.records)):
            if self.external_cancel:self.external_cancel()
            old=e.records.get(k)
            if old and e.provider.current(old):continue
            refresh.append(k)
            if old and (old.source=='pbf' or e.provider.pbf_serves(k)):e.records.pop(k,None)
        refresh.sort(key=lambda k:(k not in self.seeds,k))
        try:
            _,error=self.acquire(refresh)
            if error not in _HARD_ERRORS and self.warm and self.max_extensions>0 and self.seeds<=e.records.keys() and len(self.seeds)>1 and len(e.records)<self.connection_tiles and e.provider.pbf_ready() and all(e.provider.pbf_serves(k) for k in self.seeds):
                # Only a genuinely disconnected loaded tile domain needs an early corridor.
                reached={next(iter(self.seeds))};todo=list(reached)
                for y,x in todo:
                    for k in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)):
                        if k in e.records and k not in reached:reached.add(k);todo.append(k)
                if not self.seeds<=reached:
                    batch=self._corridor_batch(sum(map(tile_area,e.records)),64,self.connection_area,pbf_only=True)
                    if batch:
                        self.warm=False;self.acquire(batch)
        except _SearchTimeout:self.reason='map_time_limit';self.blocked=True
        if set(e.records)-initial_keys:e.map_span=max(e.map_span,self.span)

    def _repair_conflicts(self):
        e=self.engine
        seen={};conflicts=set()
        for k,record in e.records.items():
            for x in record.elements:
                x=routing_element(x);identity=(x['type'],x['id']);prior=seen.setdefault(identity,(k,x))
                if prior[1]!=x:conflicts.update((prior[0],k))
        for k in sorted(conflicts)[:self.repair_budget]:
            if monotonic()>=self.expansion_deadline:break
            self.repair_budget-=1;r=e.provider.repair(k,cache_only=self.cache_only,cancel=self.timed_cancel,deadline=self.expansion_deadline)
            if r is not None:e.records[k]=r
        e.activate(self.timed_cancel,profile=self.profile,max_speed_mps=self.car_cap)

    def _carried_roots(self):
        if self.carried_recovery is None:return (),()
        e=self.engine;old,records,roots,slots=self.carried_recovery
        if old is not e.network:
            if not (e._append_parent==id(old) and old.clean and e.network.clean and records.items()<=e._compiled_records.items()):
                self.carried_recovery=None;return (),()
            self.carried_recovery=(e.network,e._compiled_records,roots,slots)
        return roots,slots

    def _carry_recovery(self):
        e=self.engine
        roots=tuple(tuple(a for a in s.roots if a not in e.source_memo[i][1].roots)
                    if s.position_assumption_uncertain and i in e.source_memo else () for i,s in zip(self.mobile,self.sources))
        if any(roots):self.carried_recovery=(e.network,e._compiled_records,roots,self.recovered_traffic)

    def _recover_closed_traffic(self,baseline,terminal,candidates):
        e=self.engine;cancel=self.timed_cancel
        closed=frozenset(a for v in self.views if v is not None for a in v.states if not isfinite(v.cost(a)))
        island=e._isolated_walk(self.sources,self.target,self.coverage,cancel,self.radius,cost_views=self.views,after_failure=True) if closed else None
        if not (closed and (terminal or island and island[2] or self.traffic_missing and not (candidates and candidates[0][0]==0) and self.traffic_expansions>=1)):return
        ss,tt,alternative=e._last_resort(self.sources,self.target,self.coverage,cancel,self.radius,deadline=self.connection_deadline,cost_views=self.views,seed_point=baseline.point,after_failure=True,island=island)
        if not alternative:return
        # The recovery solve already used the nominal traffic view.
        # Revalidate new arcs on pinned evidence; never use traffic as the static optimistic bound.
        retry=revalidate_witness(e.network,ss,tt,self.enabled,replace(self.traffic,nominal=alternative,reason='optimality_unproven'),self.session,e.client,frozenset(self.session.run.snapshot),cancel)
        if retry is None:
            # Newly observed closure: the prior nominal view was insufficient.
            baseline=solve(e.network,ss,tt,cancel=cancel,coverage=self.coverage)
            if not baseline:return
        rr=tuple(self.mobile[i] for i,src in enumerate(ss) if self.enabled[i] and src.position_assumption_uncertain)
        if retry is None:retry=evaluate(e.network,ss,tt,self.enabled,e.client,static=baseline,tolerance=self.tolerance,session=self.session,cache_only=self.traffic_only,cancel=cancel,coverage=self.coverage,on_validated=lambda tr:self.checkpoint(tr,ss,tt,rr),optimization_remaining=lambda:self.expansion_deadline-monotonic())
        self.sources,self.target,self.traffic,self.result,self.views,self.recovered_traffic=ss,tt,retry,retry.nominal,retry.nominal_views,rr
        if self.result is not None:
            self._carry_recovery();return True

    def _certify_traffic(self,candidates,mandatory):
        e=self.engine;cancel=self.timed_cancel
        witness=self.traffic.upper or self.traffic.nominal
        # Re-evaluate the optimistic outside horizon against the
        # actual traffic witness.
        if witness and (self.traffic.reason!='time_limit' or self.traffic.lower is not None):
            dynamic=proof(e.network,e.open_index,self.sources,self.target,witness,self.coverage,tuple(self.domains[i] for i in self.mobile),self.tolerance,cancel,continuous=self.traffic.lower or False)
            self.meta.update(dynamic)
            mandatory=bool(candidates and candidates[0][0]<2) or not self.meta.get('snap_covered',False)
            outside=outside_for_result(self.meta,witness)
            outside_ok=self.meta.get('snap_covered') and self.meta.get('graph_outside_complete') and outside>=witness.seconds-self.tolerance-1e-8
        else:outside_ok=False
        certified=False
        lo=self.meta.get('lower_bound_seconds',0.)
        if self.traffic.lower and self.meta.get('snap_covered') and self.meta.get('graph_outside_complete'):
            lo=min(self.traffic.lower.seconds,outside_for_result(self.meta,self.traffic.lower))
        self.meta['conditional_lower_seconds']=lo
        if self.traffic.lower and self.traffic.upper and outside_ok:
            self.meta['conditional_gap_seconds']=max(0.,self.traffic.upper.seconds-lo)
            certified=lo<=self.traffic.upper.seconds+1e-7 and self.meta['conditional_gap_seconds']<=self.tolerance+1e-8 and not self.traffic.incomplete and not self.recovered_traffic
        else:self.meta['conditional_gap_seconds']=None
        self.meta.update(conditional_map_within_tolerance=certified,within_tolerance=certified,optimality_gap_seconds=None,
            proof_scope=('conditional_stable_snap_traffic_restriction_model' if e.network.issues else 'conditional_stable_snap_traffic') if certified else 'physical_lower_only')
        if self.recovered_traffic:self.meta['proof_scope']='traffic_gps_recovery_assumed'
        return certified,outside_ok,mandatory

    def _position_uncertain(self):
        return bool(self.target and self.target.air_fallback) or any(s.position_assumption_uncertain for s in self.sources)

    def _proof_usable(self):
        return not (self.retained or self.blocked or self.recovered_traffic or self._position_uncertain())

    def _finalize(self):
        e=self.engine;cancel=self.external_cancel
        if e.network is None:
            return dict(status='waiting_for_osm_tiles',route_available=False,search_pending=True,map_reason=self.reason,loaded_tiles=len(e.records))
        # Never publish a stale or invalidated traffic witness.
        if self.session and (self.traffic is None or self.result is not self.traffic.nominal):self.result=None
        if self.routes:self.restore_saved()
        if e._prepared_dirty:
            if cancel:cancel()
            e.prepared.save(e.records,e.network);e._prepared_dirty=False
        self.coverage=Coverage(frozenset(e.records))
        if self.result is None and self.reason=='retained_route':self.reason=None
        common=dict(map_cache_expired=any(r.source!='pbf' and not e.provider.current(r) for r in e.records.values()),search_pending=self.pending,search_area_km2=self.coverage.area,loaded_tiles=len(e.records),clean=e.network.clean,map_issues=e.network.issues,map_deferred=self.optional_stop,map_reason=self.reason,traffic_map_deferred=False)
        if self.result is None:
            if self.reason in ('request_budget','download_budget'):return dict(status='waiting_for_osm_budget',route_available=False,**common)
            if self.traffic is not None and not self.blocked:return dict(status='waiting_for_traffic_limit' if self.traffic.reason=='refresh_limit' else 'traffic_route_unavailable',traffic_reason=self.traffic.reason,route_available=False,**common)
            return dict(status='search_area_exhausted' if self.optional_stop else 'no_common_path' if not self.pending else 'waiting_for_osm_tiles',route_available=False,**common)
        optimum=self.result;modes=tuple(p.mode for p in self.positions)
        held=False
        if not self.blocked and monotonic()<self.expansion_deadline:
            try:self.result,self.traffic,held=e._hold_previous_point(self.result,self.sources,self.target,self.views,self.traffic,self.meta,self.enabled,self.recovered_traffic,self.retained,self.tolerance,modes,self.timed_cancel)
            except _SearchTimeout:pass
        if self.session is None and any(self.enabled) and any(f and r.arcs for f,r in zip(self.enabled,self.result.routes)):
            self.meta['within_tolerance']=False;self.meta['conditional_map_within_tolerance']=False;self.meta['proof_scope']='physical_lower_only'
            self.traffic=SimpleNamespace(nominal=self.result,lower=self.result,upper=None,incomplete=True,reason='no_api_key',requests=0)
        e.previous_point=self.result.point;e.previous_modes=modes
        if len(self.source_ids)==len(self.positions):
            e.previous_snaps={(self.source_ids[i],s.mode):(r.steps[0][2] if r.steps[0][0]=='gps' else r.steps[0][1])
                                 if s.mode=='car' and len(s.roots)>1 and r.steps else s.roots[0].point
                                 for i,s,r in zip(self.mobile,self.sources,self.result.routes)}
        e.witness_tiles=set()
        if self.session:
            matcher=Matcher.shared(e.network,e.client)
            e.witness_tiles={k for f,r in zip(self.enabled,self.result.routes) if f for a in r.arcs for k in matcher.tiles(a)}
        uncertain=bool(self.recovered_traffic) or self._position_uncertain()
        if not self._proof_usable():self.meta=_incomplete_proof(self.meta)
        data=publish(self.result,self.positions,self.mobile,self.meta,self.traffic)
        if self.session:data.update(traffic_evidence_tiles=len(self.session.run.snapshot),traffic_evidence=hash(tuple((k,self.session.run.get(*k)) for k in sorted(self.session.run.snapshot))))
        distances=[None]*len(self.positions)
        for i,parking,route in zip(self.mobile,self.result.parkings,self.result.routes):
            if parking is not None:distances[i]=sum(step[3] for step in route.steps if step[0]=='walk')
        data.update(common,near_groups=list(e.near_groups),graph_evidence=e.key.hex(),
                    grouped_route_approximation=self.result.group_lower is not None,grouped_route_gap_seconds=max(0.,self.result.seconds-self.result.group_lower) if self.result.group_lower is not None else 0.,
                    held_previous_point=held,traffic_verified_alternative_gap_seconds=getattr(self.traffic,'alternative_gap',0.),
                    traffic_gps_recovery_assumed=bool(self.recovered_traffic),position_assumption_uncertain=uncertain,target_air_fallback=bool(self.target and self.target.air_fallback),
                    target_parking_walk_meters=distances,traffic_gps_recovery_sources=list(self.recovered_traffic),
                    snap_recovered=[i for i,s in zip(self.mobile,self.sources) if s.recovered],target_recovered=bool(self.target and self.target.recovered))
        if uncertain or self.retained:data['traffic_model_within_tolerance']=False
        mark_route(self.result,optimal=bool(data.get('within_tolerance')),tiles=len(e.records))
        if uncertain:data.update(unavailable('position_assumption_uncertain'))
        elif self.retained or self.pending or not self.meta.get('snap_covered') or not e.network.clean:data.update(unavailable('map_incomplete'))
        else:data.update(estimate(e.network,e.guard,self.coverage,self.sources,tuple(self.positions[i].accuracy for i in self.mobile),self.target,self.result,radius=self.radius,car_recovery=self.car_recovery,cost_views=self.views,cancel=cancel,target_accuracy=self.positions[self.anchor].accuracy if self.anchor is not None else 0.,center_slack=getattr(self.traffic,'alternative_gap',0.),optimum=optimum))
        return data

    def update_domains(self):
        for i,src in zip(self.mobile,self.sources):
            self.domains[i]=max(self.domains[i],src.free_radius,max(a.meters for a in src.roots))
        if self.anchor is not None and self.target is not None:self.domains[self.anchor]=self.target.radius
    def recover_last(self):
        self.sources,self.target,self.result=self.engine._last_resort(self.sources,self.target,self.coverage,self.timed_cancel,self.radius,deadline=self.connection_deadline,after_failure=True)
        return self.accept_fallback()

    def accept_fallback(self):
        e=self.engine
        if self.result is None:return False
        mark_route(self.result,static=True,tiles=len(e.records))
        self.update_domains();self.retained=True;self.reason='retained_route';self.meta=_FALLBACK_META.copy()
        if self.session is None:self._carry_recovery();self.remember_current()
        return True
    def restore_saved(self):
        self.refresh()
        best=min(self.routes.values(),key=self.rank,default=None)
        if best is None:return self.result is not None
        candidate=self.rank(best)
        current=self.rank_result(self.result,self.traffic,self.sources,self.target,self.recovered_traffic)
        # Restoring a saved witness invalidates its proof. Keep the current
        # certificate for numerically equivalent witnesses of equal quality.
        if candidate[:-1]<current[:-1] or candidate[:-1]==current[:-1] and candidate[-1]<current[-1]-1e-8:
            self.result,self.sources,self.target=best.result,best.sources,best.target
            self.traffic,self.views,self.recovered_traffic=best.traffic,best.views,best.recovered
            self.meta=_incomplete_proof(best.meta);self.retained=True;self.pending=self.pending and not self.optional_stop;self.reason=self.reason or 'retained_route'
            self.routes.clear()
            event('best_route_retained',seconds=self.result.seconds,reason=self.reason)
        return self.result is not None

    def run(self):
        e=self.engine;cancel=self.timed_cancel
        self._initial_map()
        missing=self.seeds-e.records.keys()
        if missing:return dict(status='waiting_for_osm_budget' if self.reason in ('request_budget','download_budget') else 'waiting_for_osm_tiles',route_available=False,search_pending=True,missing_tiles=len(missing),loaded_tiles=len(e.records),map_reason=self.reason)
        self.remaining=max(0,self.max_extensions);self.repair_budget=2
        self.pairs=tuple((a,b,distance(self.positions[a].point,self.positions[b].point))
                    for a,b in (combinations(range(len(self.positions)),2) if self.anchor is None else ((i,self.anchor) for i in self.mobile)))
        self.previous=tuple(e.previous_snaps.get((self.source_ids[i],self.positions[i].mode)) for i in self.mobile) if len(self.source_ids)==len(self.positions) else ()
        self.enabled=tuple(self.flags[i] and self.positions[i].mode in ('car','taxi') for i in self.mobile)
        self.session=TrafficSession(e.client.begin(),remaining=lambda:self.hard_deadline()-monotonic()) if any(self.enabled) and e.client is not None else None
        if self.session:self.session.preferred.update(e.witness_tiles)
        modes={self.positions[i].mode for i in self.mobile}
        self.profile='walk' if modes=={'walking'} else 'car' if self.anchor is None and modes=={'car'} else 'both'
        self.optional_stop=False;self.pending=True;self.result=None;self.meta={};self.sources=();self.target=None;self.traffic=None;self.views=None;self.recovered_traffic=()
        self.retained=False;self.traffic_missing=False;self.fallback_snap=False
        self.failed_traffic=None;self.traffic_expansions=0;self.force_recovery=False
        if self.session and self.on_progress is not None:self.session.on_evidence=self.refresh
        while True:
            try:
                cancel()
                self.coverage=Coverage(frozenset(e.records));e.activate(cancel,profile=self.profile,max_speed_mps=self.car_cap)
                if self.repair_budget and not e.network.clean and any(x.startswith('conflicting_') for x in e.network.issues):
                    self._repair_conflicts()
                if self.progress is not None:self.refresh()
                carried,carried_slots=self._carried_roots()
                self.sources=();self.target=None;self.meta={};snap_failed=False;failed_slot=None;failed_radius=None
                memory_ok=len(e.records)<self.connection_tiles and sum(len(r.elements) for r in e.records.values())<self.connection_elements
                can_expand=not self.force_recovery and not self.blocked and self.max_extensions>0 and memory_ok and any(self.coverage.area+tile_area(k)<=self.connection_area+1e-8 for k in self.coverage.frontier())
                try:self.sources,self.target,self.result=e._static(self.positions,self.mobile,self.anchor,self.radius,self.car_recovery,self.target_recovery,self.coverage,cancel,self.previous,self.tolerance,last_loaded=self.fallback_snap,can_expand=can_expand,allow_recovery=not self.blocked,**({'carried':carried} if carried else {}))
                except SnapError as exc:self.result=None;snap_failed=True;failed_slot=getattr(exc,'slot',None);failed_radius=getattr(exc,'radius',None);snap_reason=str(exc);self.reason=_prefer(self.reason,snap_reason)
                if self.blocked and self.result is None:break
                if self.result is not None:self.retained=False
                self.domains=[self.radius+self.car_recovery if p.mode=='car' and not p.stationary else max(self.radius,self.car_recovery) if snap_failed and not p.stationary else self.radius for p in self.positions]
                if self.anchor is not None:self.domains[self.anchor]=max(self.radius,self.target_recovery if self.positions[self.anchor].zone else self.radius)
                self.update_domains()
                if failed_slot is not None and failed_radius is not None:self.domains[failed_slot]=max(self.domains[failed_slot],failed_radius)
                if snap_failed and failed_slot is not None and self.coverage.clearance(self.positions[failed_slot].point)>self.domains[failed_slot]+SAFETY:
                    self.reason=snap_reason;self.pending=False;break
                connecting=not self.connected and (self.result is None or self.traffic_missing) and self.max_extensions>0
                deadline=self.connection_deadline if connecting else self.expansion_deadline
                budget=connecting or self.remaining>0
                island=e.static_memo[2] if self.result is None and self.sources else None
                deferred=can_expand and island is not None and not island[2]
                if island is not None and island[2]:
                    if not self.recover_last():self.update_domains()
                if self.result is None and not snap_failed and not deferred and self.warm and budget and memory_ok and monotonic()<deadline:
                    self.warm=False;area=self.coverage.area
                    batch=self._corridor_batch(area,64 if connecting and e.provider.pbf_ready() else 24,self.connection_area if connecting else self.max_area)
                    if batch:
                        if not connecting:self.remaining-=1
                        loaded,_=self.acquire(batch,deadline=deadline)
                        if loaded:
                            self.traffic_expansions+=int(self.traffic_missing);continue
                        if self.blocked:break
                if self.result:
                    mark_route(self.result,static=True,tiles=len(e.records))
                    if self.session is not None:self.meta=dict(_FALLBACK_META,**snap_metadata(e.network,e.open_index,self.sources,self.target,self.result,self.coverage,tuple(self.domains[i] for i in self.mobile)))
                    else:
                        self.meta=_FALLBACK_META.copy();self._carry_recovery();self.remember_current()
                        if self.blocked:break
                        proof_key=(self.tolerance,tuple(self.domains[i] for i in self.mobile),self.sources,self.target,self.result)
                        if e.proof_memo is None or e.proof_memo[0]!=proof_key:
                            e.proof_memo=(proof_key,proof(e.network,e.open_index,self.sources,self.target,self.result,self.coverage,proof_key[1],self.tolerance,cancel))
                        self.meta=dict(e.proof_memo[1]);self.remember_current()
                elif self.sources and not deferred and sealed_unreachable(e.network,e.open_index,self.sources,self.target,self.coverage,tuple(self.domains[i] for i in self.mobile),cancel):
                    if not self.recover_last():
                        self.pending=e.resort_memo is None or e.resort_memo[2];self.reason=('map_time_limit' if monotonic()>=self.connection_deadline else 'map_step_limit') if self.pending else 'sealed_unreachable_conditional';break
                    connecting=False;deadline=self.expansion_deadline;budget=self.remaining>0
                # A sealed certificate already excludes mandatory snap/target repairs.
                if self.session is None and self.result and self.meta.get('conditional_map_within_tolerance') and self._proof_usable():
                    if not any(self.enabled):mark_route(self.result,optimal=True,tiles=len(e.records))
                    self.pending=False;self.reason='conditional_map_bound';break
                candidates,repair_blocked,snap_blocked=e._rank_frontier(self.positions,self.sources,self.target,self.coverage,self.domains,snap_failed,failed_slot,self.result,self.traffic_missing,self.pairs,self.meta,self.unavailable_tiles,self.connection_area,cancel)
                if (deferred and repair_blocked and not any(p<=1 for p,_,_ in candidates)) or (snap_failed and snap_blocked and not candidates):
                    self.blocked=True;self.reason=_prefer(self.reason,'osm_unavailable');break
                mandatory=bool(candidates and candidates[0][0]<2) or not self.meta.get('snap_covered',False)
                area=self.coverage.area
                budget=budget or bool(self.max_extensions>0 and candidates and candidates[0][0]<2)
                eligible=any(connecting or p<2 or area+tile_area(k)<=self.max_area+1e-8 for p,_,k in candidates)
                terminal=not eligible or not budget or self.blocked or not memory_ok or monotonic()>=deadline
                self.traffic=None;self.views=None;self.recovered_traffic=()
                if terminal and deferred:
                    self.force_recovery=True;continue
                if terminal and snap_failed and not self.connected:
                    try:self.sources,self.target,self.result=e._static(self.positions,self.mobile,self.anchor,self.radius,self.car_recovery,self.target_recovery,self.coverage,cancel,self.previous,self.tolerance,last_loaded=True)
                    except SnapError:pass
                    if not self.accept_fallback() and self.sources and not self.fallback_snap and budget and memory_ok and monotonic()<deadline:
                        # A distant loaded snap can require a corridor beyond the exhausted local snap frontier.
                        self.fallback_snap=True;self.reason=None;continue
                if terminal and self.result is None and self.sources and not self.connected:
                    self.recover_last()
                if self.session is not None and self.result and (not mandatory or terminal or not self.routes or self.traffic_missing):
                    self.sources,self.traffic,baseline,self.recovered_traffic=e._evaluate_and_recover_traffic(self.sources,self.target,self.result,self.enabled,tuple(self.positions[i].accuracy for i in self.mobile),self.mobile,self.car_recovery,self.radius,self.previous,self.tolerance,self.coverage,self.session,self.traffic_only,cancel,self.expansion_deadline,self.failed_traffic,lambda tr,ss,tt,rr:self.checkpoint(tr,ss,tt,tuple(sorted(set(rr)|set(carried_slots)))),allow_recovery=not self.blocked)
                    self.result=self.traffic.nominal;self.views=self.traffic.nominal_views
                    self.recovered_traffic=tuple(sorted(set(self.recovered_traffic)|set(carried_slots)));recovered_now=False
                    if self.result is None:
                        if self.restore_saved() or self.blocked:break
                        self.routes.clear();self.connected=False
                        self.failed_traffic=((e.key,self.sources,self.target,frozenset(self.session.run.snapshot)),self.traffic)
                        recovered_now=self._recover_closed_traffic(baseline,terminal,candidates)
                    if self.result:self.checkpoint(self.traffic,self.sources,self.target,self.recovered_traffic)
                    if self.blocked:break
                    self.update_domains()
                    if recovered_now:
                        self.meta=dict(_FALLBACK_META,**snap_metadata(e.network,e.open_index,self.sources,self.target,self.result,self.coverage,tuple(self.domains[i] for i in self.mobile)))
                        candidates,repair_blocked,snap_blocked=e._rank_frontier(self.positions,self.sources,self.target,self.coverage,self.domains,False,None,self.result,False,self.pairs,self.meta,self.unavailable_tiles,self.connection_area,cancel)
                    certified,outside_ok,mandatory=self._certify_traffic(candidates,mandatory)
                    if self.result:
                        if certified and self.traffic.reason not in TRAFFIC_ERRORS and self.traffic.reason!='time_limit' and self._proof_usable():mark_route(self.result,optimal=True,tiles=len(e.records))
                        self.traffic_missing=False;self.traffic_expansions=0;self.failed_traffic=None;self.remember_current()
                        connecting=False;deadline=self.hard_deadline();budget=self.remaining>0 or bool(self.max_extensions>0 and candidates and candidates[0][0]<2)
                    elif not self.traffic_missing:
                        # A confirmed traffic blockage is a new connectivity
                        # problem, not an optional optimization failure.
                        self.traffic_missing=True;self.connected=False;continue
                    if self.result and self.traffic.reason=='time_limit':break
                    if self.result and not mandatory and outside_ok:
                        self.pending=self.traffic.reason=='refresh_limit';self.reason='traffic_map_bound';break
                elif active() and self.session is not None:
                    event('traffic_evaluate_skipped',reason='mandatory_map_repair' if self.result else 'no_static_route',snap_covered=self.meta.get('snap_covered'),tiles=len(e.records))
                if self.traffic is not None:
                    frontier=self.meta.get('target_frontier',())
                    if frontier:
                        candidates=[(0 if k in self.meta.get('target_frontier_tiles',()) or any(tile_distance(p,k)<=SAFETY for p in frontier) else priority,rank,k) for priority,rank,k in candidates]
                    candidates=[(p,self.meta.get('frontier_scores',{}).get(k,r),k) for p,r,k in candidates];candidates.sort(key=lambda row:e._frontier_order(row,self.meta,self.result))
                    budget=budget or bool(self.max_extensions>0 and candidates and candidates[0][0]<2)
                if self.session is None and self.result and not mandatory and self.target is None and self.meta.get('snap_covered') and self.meta.get('graph_outside_complete') and outside_for_result(self.meta,self.result)>=self.result.seconds-self.tolerance-1e-8:
                    self.pending=False;self.optional_stop=True;self.reason='loaded_model_gap';break
                if not candidates or not budget or self.blocked or not memory_ok or monotonic()>=deadline:
                    if not candidates:
                        if self.result is None and (snap_blocked or repair_blocked or any(k in self.unavailable_tiles and area+tile_area(k)<=self.connection_area+1e-8 for k in self.coverage.frontier())):
                            self.pending=True;self.optional_stop=False;self.reason=_prefer(self.reason,'osm_unavailable')
                        else:self.pending=False;self.optional_stop=not (self.meta.get('conditional_map_within_tolerance') and self._proof_usable());self.reason=self.reason or 'area_limit_or_no_frontier'
                    else:self.reason=self.reason or ('osm_unavailable' if self.blocked else 'connection_memory_limit' if not memory_ok else 'map_time_limit' if monotonic()>=deadline else 'map_step_limit')
                    break
                # Load a ranked frontier batch before rebuilding the CSR once.
                area=self.coverage.area;batch=[];limit=min(self.connection_tiles-len(e.records),24 if e.provider.pbf_ready() else 8)
                horizon=self.traffic.upper if self.traffic is not None else self.result if self.session is None else None
                exclude=horizon is not None and self.meta.get('snap_covered') and all(s.mode!='taxi' for s in self.sources)
                batch_priority=None
                for priority,_,k in candidates:
                    if len(batch)>=limit or batch and priority!=batch_priority:break
                    if priority>=2 and not connecting and self.remaining<=0:continue
                    if priority>=2 and exclude and self.meta.get('frontier_scores',{}).get(k,-inf)>=horizon.seconds-self.tolerance-1e-8:continue
                    size=tile_area(k)
                    if area+size>(self.connection_area if connecting or priority<2 else self.max_area)+1e-8:continue
                    batch_priority=priority;batch.append(k);area+=size
                if not batch:
                    if deferred:self.force_recovery=True;continue
                    self.pending=False;self.optional_stop=True;self.reason=self.reason or 'area_limit_or_no_frontier';break
                if not connecting and batch_priority>=2:self.remaining-=1
                if active():event('expansion',connecting=connecting,mandatory=mandatory,selected=[(p,score,k) for p,score,k in candidates if k in batch],deadline_remaining_seconds=deadline-monotonic())
                loaded,error=self.acquire(batch,deadline=deadline)
                if not loaded:
                    self.reason=self.reason or 'osm_unavailable'
                    if self.blocked:break
                    continue
                self.traffic_expansions+=int(self.traffic_missing)
                e.map_span=max(e.map_span,self.span);self.force_recovery=False
                if not error:self.reason=None
            except _SearchTimeout:
                event('deadline',reason='map_time_limit');self.result=None;self.reason='map_time_limit';self.pending=True
                if self.connected and monotonic()<self.connection_deadline and not self.restore_saved():
                    self.connected=False;self.traffic_missing=bool(self.session);self.routes.clear();continue
                break
        return self._finalize()
