"""One map search, deterministic recovery and optional expansion scheduling."""
from dataclasses import dataclass,replace
from array import array
from math import inf,radians,pi
from types import SimpleNamespace
from time import monotonic
from functools import lru_cache
from itertools import combinations,chain
from .tile_grid import Coverage,SAFETY,R,CAR_CAP,point_tile,tile_bbox,tile_area,distance,corridor
from .tiles import records_key
from .csr_graph import compile_network,routing_element,FWD,GPS,STOP,row
from .connector import ConnectorGuard
from .snapping import Attachment,make_source,strict_car,relax_source,last_walk,safe_walk,safe_stops,walking_component,recovery_walk_roots,extend_roots,SnapError
from .zone_approach import prepare_target
from .solver import solve
from .bounds import OpenIndex,proof,outside_for_result,sealed_unreachable,snap_metadata
from .traffic.scheduler import evaluate,TrafficSession,recover_blocked,verified_route,revalidate_witness
from .uncertainty import estimate,unavailable,exact_target
from .traffic.matching import TrafficCostView,Matcher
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


@dataclass(frozen=True,slots=True)
class _Witness:
    result:object
    sources:tuple
    target:object
    meta:dict
    traffic:object
    views:object
    recovered:tuple
    network:object
    records:dict
    snapshot:object


class _WitnessStore:
    """The witnesses and published preview for one calculation, never shared across refreshes."""
    def __init__(self,engine,positions,mobile,enabled,radius,session,traffic_only,cancel,on_progress):
        self.engine=engine;self.positions=positions;self.mobile=mobile;self.enabled=enabled;self.radius=radius
        self.session=session;self.traffic_only=traffic_only;self.cancel=cancel;self.on_progress=on_progress
        self.routes={};self.progress=None;self.connected=False
        self.fallback_meta=dict(within_tolerance=False,conditional_map_within_tolerance=False,proof_scope='physical_lower_only',conditional_lower_seconds=0.)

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
            tr=revalidate_witness(e.network,w.sources,w.target,self.enabled,w.traffic,self.session,e.client,w.snapshot,self.cancel)
            if tr is None:return None
            w=replace(w,result=tr.nominal,traffic=tr,views=tr.nominal_views)
        return replace(w,meta=_incomplete_proof(w.meta),network=e.network,records=e._compiled_records,snapshot=snapshot)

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
        if not (traffic and traffic.incomplete and self.session and not self.traffic_only and not self.session.failure):self.connected=True
        if best is None or self.rank(w)<=self.rank(best):self.routes[quality]=w
        self.publish_preview(snapshot)

    def checkpoint(self,tr,sources,target,recovered):
        self.remember(tr.nominal,sources,target,self.fallback_meta,tr,tr.nominal_views,recovered)

    def publish_preview(self,snapshot):
        if self.on_progress is None:return
        w=min(self.routes.values(),key=self.rank);tr=w.traffic;e=self.engine
        if tr is not None and tr.incomplete and self.session and not self.traffic_only and not self.session.failure:return
        now=monotonic();quality=self.rank(w)
        # New evidence can reprice/invalidate a preview. Never advertise an unfinished proof.
        if self.progress is None or now-self.progress[0]>=1. and (quality<self.progress[1] or snapshot!=self.progress[2]):
            preview_traffic=replace(tr,lower=None,upper=None) if tr else None
            if preview_traffic is None and any(self.enabled):
                preview_traffic=SimpleNamespace(nominal=w.result,lower=None,upper=None,incomplete=True,reason='no_api_key',requests=0)
            preview=publish(w.result,self.positions,self.mobile,_incomplete_proof(self.fallback_meta),preview_traffic)
            uncertain=bool(w.recovered) or quality[2]
            preview.update(unavailable('position_assumption_uncertain' if uncertain else 'map_incomplete'))
            preview.update(status='estimate',estimate=True,search_pending=True,position_assumption_uncertain=uncertain,
                           near_groups=list(e.near_groups),loaded_tiles=len(e.records),target_air_fallback=bool(w.target and w.target.air_fallback),
                           snap_recovered=[i for i,x in zip(self.mobile,w.sources) if x.recovered],traffic_gps_recovery_sources=list(w.recovered),
                           traffic_gps_recovery_assumed=bool(w.recovered),traffic_model_within_tolerance=False)
            self.progress=now,quality,snapshot,w
            self.on_progress(preview)


class _SearchTimeout(Exception):
    pass


class SearchEngine:
    def __init__(self,provider,prepared,traffic_client=None):
        self.provider=provider;self.prepared=prepared;self.client=traffic_client
        self.records={};self._invalidate_graph_memos();self.last_together=False;self.previous_point=None;self.previous_modes=None;self.previous_snaps={};self.map_span=None;self.near_groups=();self.group_sources=();self.witness_tiles=set()
    def _invalidate_graph_memos(self):
        self.key=None;self.network=None;self.guard=None;self.open_index=None;self.static_memo=None;self.target_memo=None;self.source_memo={};self.proof_memo=None;self.resort_memo=None;self.traffic_resort_memo=None;self._prepared_dirty=False;self._compiled_records={}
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
        if active():event('graph_activate',method='incremental' if previous is not None else 'full_compile' if dirty else 'prepared_hit',profile=network.profile,
                           tiles=len(self.records),walk_nodes=len(network.walk.osm_id),walk_edges=len(network.walk.edge_len),car_nodes=len(network.car.osm_id),
                           car_arcs=len(network.car.arc_edge),obstacles=len(network.obstacles),open_walk=len(self.open_index.walk),open_car=len(self.open_index.car),clean=network.clean,issues=network.issues)
    def _isolated_walk(self,sources,target,coverage,cancel,radius,blocked=(),blocked_slots=None):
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
        if mixed and target is None and not blocked:
            cars=[i for i,s in enumerate(sources) if s.mode=='car']
            if len(cars)>1:
                island=self._isolated_walk(tuple(sources[i] for i in cars),None,coverage,cancel,radius)
                if island is not None:return cars[island[0]],island[1],island[2]
        def neighbors(k,u):
            g=graphs[k]
            if k=='car':
                yield from ((k,g.arc_v[a]) for a in g.outgoing(u) if a not in blocked)
                yield from ((k,g.arc_u[a]) for a in row(g.node_in_offsets,g.node_in_arcs,u) if a not in blocked)
            else:yield from ((k,v) for rev in (False,True) for v,_,_ in g.outgoing(u,rev))
            if mixed:
                other,z=('car',n.walk_to_car_node[u]) if k=='walk' else ('walk',n.car_to_walk_node[u])
                if z>=0:yield other,z
        def sealed(i):
            src=sources[i] if i<len(sources) else target
            domain=max(radius,max(a.meters for a in groups[i]),src.free_radius if i<len(sources) else target.radius)
            return coverage.clearance(src.point)>domain+SAFETY
        # Traffic isolation is only a local recovery hint, not a proof of
        # infeasibility: endpoints, partial arcs and transfer states differ.
        if blocked:
            opened={k:set(getattr(self.open_index,k)) for k in kinds}
            for i,roots in enumerate(entries):
                if blocked_slots is not None and (not blocked_slots[i] if i<len(sources) else any(not f and s.mode!='walking' for f,s in zip(blocked_slots,sources))):continue
                if not sealed(i):continue
                strict=i<len(sources) and sources[i].mode=='car'
                seen=set(roots);stack=list(roots)
                while stack and len(seen)<=2048:
                    if cancel:cancel()
                    k,u=stack.pop()
                    if u in opened[k]:break
                    for z in neighbors(k,u):
                        if strict and z[0]!='car':continue
                        if z not in seen:seen.add(z);stack.append(z)
                        if len(seen)>2048:break
                else:
                    if not stack and len(seen)<=2048 and any(not seen & group for j,group in enumerate(entries) if i!=j and (target is None or i==len(sources) or j==len(sources))):return i,seen,True
            return None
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
    def _static(self,positions,mobile,anchor,radius,recovery,target_recovery,coverage,cancel,previous=(),tolerance=0.,*,last_loaded=False,can_expand=False,allow_recovery=True):
        key=(tuple(positions),mobile,anchor,radius,recovery,target_recovery,previous,self.near_groups,tolerance,last_loaded,can_expand,allow_recovery,self.network.max_speed_mps)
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
            self.source_memo[i]=(source_key,source);sources.append(replace(source,group=self.near_groups[i]))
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
                if target and isolated[0]<len(sources):failed[isolated[0]]=set()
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
                if target and failed and i not in failed:continue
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
            def anchor(e,q):
                w=n.car_to_walk_edge[e]
                if mixed and (w<0 or shared is not None and not shared.intersection(n.walk.endpoints(w))):return False
                return any(a not in blocked and c.arc_flags[a]&STOP and (a in preferred if preferred else c.gps_components[c.arc_u[a]]==c.main_component_id) for a in c.arcs(e))
            p=seed_point or sources[0].point
            hit=n.car_index.nearest(p,pi*R,anchor,cancel)
            if hit is None and preferred:
                preferred=set();hit=n.car_index.nearest(p,pi*R,anchor,cancel)
            seeds={a for a in c.arcs(hit[0]) if a not in blocked and c.arc_flags[a]&STOP and (a in preferred if preferred else c.gps_components[c.arc_u[a]]==c.main_component_id)} if hit else set()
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
    def _last_resort(self,sources,target,coverage,cancel,radius,*,deadline=inf,cost_views=None,blocked=frozenset(),seed_point=None):
        """Exhaust alternate directed entries on the loaded physical graph."""
        key=(sources,target,coverage.keys,radius,blocked,seed_point,tuple(None if v is None else (v.costs,v.pieces) for v in cost_views or ()))
        memo=self.traffic_resort_memo if cost_views is not None else self.resort_memo
        if memo and memo[0]==key:return memo[1]
        failed={}
        if cost_views is not None and (target is not None or seed_point is not None) and any(s.mode=='car' for s in sources) and monotonic()<deadline:
            sources=self._reverse_traffic_recovery(sources,target,cost_views,blocked,failed,seed_point,cancel)
        for attempt in range(8):
            if monotonic()>=deadline:return sources,target,None
            island=self._isolated_walk(sources,target,coverage,cancel,radius)
            isolated=island[0] if island is not None else None
            result=None if island is not None else solve(self.network,sources,target,cancel=cancel,coverage=coverage,cost_views=cost_views,_failed_car=failed)
            if result is not None:break
            if monotonic()>=deadline:return sources,target,None
            changed=list(sources)
            if not attempt and cost_views is not None and target is None and any(s.mode=='car' for s in sources):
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
                        components=set(range(len(c.component_lengths)))-components
                    elif src.roots[0].meters>radius:
                        components=set(range(min(components))) if min(components)>0 else None
                    exhausted=set(failed.get(i,()))
                    if cost_views is not None and cost_views[i] is not None:
                        exhausted.update(blocked)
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
                        def allowed(e):return e not in tried and (not cost_views or cost_views[i] is None or any(a not in blocked for a in c.arcs(e))) and (island is None or all(('car',v) not in island[1] for v in c.endpoints(e)))
                        if island is not None or not tried:
                            roots=safe_stops(self.network,None,src.point,pi*R,cancel,nearest_only=True,allowed=allowed)
                    a=last_walk(self.network,src.point,src.roots,cancel,coverage=coverage)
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

    def _evaluate_traffic(self,sources,target,baseline,enabled,tolerance,coverage,session,cache_only,cancel,expansion_deadline,on_validated):
        return evaluate(self.network,sources,target,enabled,self.client,static=baseline,tolerance=tolerance,
            session=session,cache_only=cache_only,cancel=cancel,coverage=coverage,on_validated=on_validated,optimization_remaining=lambda:expansion_deadline-monotonic())

    def _evaluate_and_recover_traffic(self,sources,target,result,enabled,accuracy,mobile,car_recovery,radius,previous,tolerance,coverage,session,cache_only,cancel,expansion_deadline,failed_traffic,on_validated,*,allow_recovery=True):
        baseline=result;recovered_traffic=()
        failure_key=(self.key,sources,target,frozenset(session.run.snapshot))
        reuse_failure=failed_traffic is not None and failed_traffic[0]==failure_key
        def checkpoint(tr,ss,rr):
            if not _distant_car_walk(tr.nominal,ss,enabled,radius):on_validated(tr,ss,target,rr)
        def run(ss,base,validated):
            return self._evaluate_traffic(ss,target,base,enabled,tolerance,coverage,session,cache_only,cancel,expansion_deadline,validated)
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

    def _corridor_batch(self,positions,area,unavailable_tiles,*,limit,area_limit,connection_tiles,pbf_only=False):
        try:hint=corridor(tuple(p.point for p in positions),limit=limit)
        except ValueError:return []
        capacity=connection_tiles-len(self.records)
        if pbf_only:
            batch=[k for k in hint if k not in self.records and self.provider.pbf_serves(k)][:capacity]
            return batch if area+sum(map(tile_area,batch))<=area_limit else []
        batch=[]
        for k in hint:
            if len(batch)>=capacity:break
            size=tile_area(k)
            if k in self.records or k in unavailable_tiles or area+size>area_limit:continue
            batch.append(k);area+=size
        return batch

    def _initial_map(self,positions,seeds,span,cache_only,cancel,max_extensions,connection_tiles,connection_area,unavailable_tiles,acquire):
        if self.map_span and span<self.map_span/3 and len(self.records)>8:
            # Keep source tiles and their immediate neighborhood; the normal
            # frontier proof still decides which more distant tiles are needed.
            keep=seeds|Coverage(frozenset(seeds)).frontier()
            self.records={k:r for k,r in self.records.items() if k in keep};self._invalidate_graph_memos();self.map_span=span
        if self.records and seeds.isdisjoint(self.records.keys()|Coverage(frozenset(self.records)).frontier()):
            self.records={};self._invalidate_graph_memos();self.map_span=None;self.witness_tiles.clear()
        # A previous connection may legitimately exceed the optimization area.
        if self.map_span is None or not self.records:self.map_span=span
        initial_keys=set(self.records)
        # Acquire source tiles first; defer speculative corridor until no route exists.
        warm=not cache_only
        refresh=[];timed_out=False
        for k in sorted(seeds|set(self.records)):
            if cancel:cancel()
            old=self.records.get(k)
            if old and self.provider.current(old):continue
            refresh.append(k)
            if old and (old.source=='pbf' or self.provider.pbf_serves(k)):self.records.pop(k,None)
        refresh.sort(key=lambda k:(k not in seeds,k))
        try:
            _,error=acquire(refresh)
            if error not in _HARD_ERRORS and warm and max_extensions>0 and seeds<=self.records.keys() and len(seeds)>1 and len(self.records)<connection_tiles and self.provider.pbf_ready() and all(self.provider.pbf_serves(k) for k in seeds):
                # Only a genuinely disconnected loaded tile domain needs an early corridor.
                reached={next(iter(seeds))};todo=list(reached)
                for y,x in todo:
                    for k in ((y-1,x),(y+1,x),(y,x-1),(y,x+1)):
                        if k in self.records and k not in reached:reached.add(k);todo.append(k)
                if not seeds<=reached:
                    batch=self._corridor_batch(positions,sum(map(tile_area,self.records)),unavailable_tiles,limit=64,area_limit=connection_area,connection_tiles=connection_tiles,pbf_only=True)
                    if batch:
                        warm=False;acquire(batch,cache_only=False)
        except _SearchTimeout:timed_out=True
        if set(self.records)-initial_keys:self.map_span=max(self.map_span,span)
        return warm,timed_out

    def _repair_conflicts(self,repair_budget,cache_only,cancel,expansion_deadline,profile,car_cap):
        seen={};conflicts=set()
        for k,record in self.records.items():
            for x in record.elements:
                x=routing_element(x);identity=(x['type'],x['id']);prior=seen.setdefault(identity,(k,x))
                if prior[1]!=x:conflicts.update((prior[0],k))
        for k in sorted(conflicts)[:repair_budget]:
            if monotonic()>=expansion_deadline:break
            repair_budget-=1;r=self.provider.repair(k,cache_only=cache_only,cancel=cancel,deadline=expansion_deadline)
            if r is not None:self.records[k]=r
        self.activate(cancel,profile=profile,max_speed_mps=car_cap)
        return repair_budget

    def _recover_closed_traffic(self,sources,target,traffic,baseline,views,recovered,enabled,mobile,coverage,cancel,radius,connection_deadline,terminal,traffic_missing,candidates,traffic_expansions,session,tolerance,traffic_only,expansion_deadline,on_validated):
        unchanged=sources,target,traffic,None,views,recovered
        closed=frozenset(a for a,o in traffic.observations.items() if o.state=='closed' or any(n==inf for _,_,_,n,_ in o.pieces))
        # Only entirely closed arcs may be deleted in this local reachability hint.
        fully_closed={a for a in closed if (o:=traffic.observations[a]).state=='closed' or o.nominal==inf or sum(r-l for l,r,_,nom,_ in o.pieces if nom==inf)>=1.}
        island=self._isolated_walk(sources,target,coverage,cancel,radius,fully_closed,blocked_slots=enabled) if fully_closed else None
        if not (closed and (terminal or island and island[2] or traffic_missing and not (candidates and candidates[0][0]==0) and traffic_expansions>=1)):return unchanged
        ss,tt,alternative=self._last_resort(sources,target,coverage,cancel,radius,deadline=connection_deadline,cost_views=views,blocked=closed,seed_point=baseline.point)
        if not alternative:return unchanged
        # The recovery solve already used the nominal traffic view.
        # Revalidate new arcs on pinned evidence; never use traffic as the static optimistic bound.
        retry=revalidate_witness(self.network,ss,tt,enabled,replace(traffic,nominal=alternative,reason='optimality_unproven'),session,self.client,frozenset(session.run.snapshot),cancel)
        if retry is None:
            # Newly observed closure: the prior nominal view was insufficient.
            baseline=solve(self.network,ss,tt,cancel=cancel,coverage=coverage)
            if not baseline:return unchanged
        rr=tuple(mobile[i] for i,src in enumerate(ss) if enabled[i] and src.position_assumption_uncertain)
        if retry is None:retry=self._evaluate_traffic(ss,tt,baseline,enabled,tolerance,coverage,session,traffic_only,cancel,expansion_deadline,lambda tr:on_validated(tr,ss,tt,rr))
        return ss,tt,retry,retry.nominal,retry.nominal_views,rr

    def _certify_traffic(self,sources,target,traffic,coverage,domains,mobile,tolerance,cancel,candidates,meta,recovered_traffic,mandatory):
        witness=traffic.upper or traffic.nominal
        # Re-evaluate the optimistic outside horizon against the
        # actual traffic witness.
        if witness and (traffic.reason!='time_limit' or traffic.lower is not None):
            dynamic=proof(self.network,self.open_index,sources,target,witness,coverage,tuple(domains[i] for i in mobile),tolerance,cancel,continuous=traffic.lower or False)
            meta.update(dynamic)
            mandatory=bool(candidates and candidates[0][0]<2) or not meta.get('snap_covered',False)
            outside=outside_for_result(meta,witness)
            outside_ok=meta.get('snap_covered') and meta.get('graph_outside_complete') and outside>=witness.seconds-tolerance-1e-8
        else:outside_ok=False
        certified=False
        lo=meta.get('lower_bound_seconds',0.)
        if traffic.lower and meta.get('snap_covered') and meta.get('graph_outside_complete'):
            lo=min(traffic.lower.seconds,outside_for_result(meta,traffic.lower))
        meta['conditional_lower_seconds']=lo
        if traffic.lower and traffic.upper and outside_ok:
            meta['conditional_gap_seconds']=max(0.,traffic.upper.seconds-lo)
            certified=lo<=traffic.upper.seconds+1e-7 and meta['conditional_gap_seconds']<=tolerance+1e-8 and not traffic.incomplete and not recovered_traffic
        else:meta['conditional_gap_seconds']=None
        meta.update(conditional_map_within_tolerance=certified,within_tolerance=certified,optimality_gap_seconds=None,
            proof_scope=('conditional_stable_snap_traffic_restriction_model' if self.network.issues else 'conditional_stable_snap_traffic') if certified else 'physical_lower_only')
        if recovered_traffic:meta['proof_scope']='traffic_gps_recovery_assumed'
        return certified,outside_ok,mandatory

    def _finalize(self,positions,mobile,anchor,source_ids,radius,car_recovery,tolerance,session,enabled,
                  result,sources,target,traffic,views,recovered_traffic,meta,retained,blocked,pending,optional_stop,reason,
                  expansion_deadline,cancel,timed_cancel):
        if self._prepared_dirty:
            if cancel:cancel()
            self.prepared.save(self.records,self.network);self._prepared_dirty=False
        coverage=Coverage(frozenset(self.records))
        if result is None and reason=='retained_route':reason=None
        common=dict(map_cache_expired=any(r.source!='pbf' and not self.provider.current(r) for r in self.records.values()),search_pending=pending,search_area_km2=coverage.area,loaded_tiles=len(self.records),clean=self.network.clean,map_issues=self.network.issues,map_deferred=optional_stop,map_reason=reason,traffic_map_deferred=False)
        if result is None:
            if reason in ('request_budget','download_budget'):return dict(status='waiting_for_osm_budget',route_available=False,**common)
            if traffic is not None and not blocked:return dict(status='waiting_for_traffic_limit' if traffic.reason=='refresh_limit' else 'traffic_route_unavailable',traffic_reason=traffic.reason,route_available=False,**common)
            return dict(status='search_area_exhausted' if optional_stop else 'no_common_path' if not pending else 'waiting_for_osm_tiles',route_available=False,**common)
        optimum=result;modes=tuple(p.mode for p in positions)
        held=False
        if not blocked and monotonic()<expansion_deadline:
            try:result,traffic,held=self._hold_previous_point(result,sources,target,views,traffic,meta,enabled,recovered_traffic,retained,tolerance,modes,timed_cancel)
            except _SearchTimeout:pass
        if session is None and any(enabled) and any(f and r.arcs for f,r in zip(enabled,result.routes)):
            meta['within_tolerance']=False;meta['conditional_map_within_tolerance']=False;meta['proof_scope']='physical_lower_only'
            traffic=SimpleNamespace(nominal=result,lower=result,upper=None,incomplete=True,reason='no_api_key',requests=0)
        self.previous_point=result.point;self.previous_modes=modes
        if len(source_ids)==len(positions):
            self.previous_snaps={(source_ids[i],s.mode):(r.steps[0][2] if r.steps[0][0]=='gps' else r.steps[0][1])
                                 if s.mode=='car' and len(s.roots)>1 and r.steps else s.roots[0].point
                                 for i,s,r in zip(mobile,sources,result.routes)}
        self.witness_tiles=set()
        if session:
            matcher=Matcher.shared(self.network,self.client)
            self.witness_tiles={k for f,r in zip(enabled,result.routes) if f for a in r.arcs for k in matcher.tiles(a)}
        uncertain=bool(recovered_traffic) or bool(target and target.air_fallback) or any(s.position_assumption_uncertain for s in sources)
        if uncertain or retained or blocked:meta=_incomplete_proof(meta)
        data=publish(result,positions,mobile,meta,traffic)
        data['near_groups']=list(self.near_groups)
        data['graph_evidence']=self.key.hex()
        if session:
            data['traffic_evidence_tiles']=len(session.run.snapshot)
            data['traffic_evidence']=hash(tuple((k,session.run.get(*k)) for k in sorted(session.run.snapshot)))
        data['grouped_route_approximation']=result.group_lower is not None
        data['grouped_route_gap_seconds']=max(0.,result.seconds-result.group_lower) if result.group_lower is not None else 0.
        data['held_previous_point']=held
        data['traffic_verified_alternative_gap_seconds']=getattr(traffic,'alternative_gap',0.)
        data['traffic_gps_recovery_assumed']=bool(recovered_traffic)
        data['position_assumption_uncertain']=uncertain
        data['target_air_fallback']=bool(target and target.air_fallback)
        distances=[None]*len(positions)
        for i,parking,route in zip(mobile,result.parkings,result.routes):
            if parking is not None:distances[i]=sum(step[3] for step in route.steps if step[0]=='walk')
        data['target_parking_walk_meters']=distances
        if uncertain or retained:data['traffic_model_within_tolerance']=False
        data['traffic_gps_recovery_sources']=list(recovered_traffic)
        data.update(common,snap_recovered=[i for i,s in zip(mobile,sources) if s.recovered],target_recovered=bool(target and target.recovered))
        mark_route(result,optimal=bool(data.get('within_tolerance')),tiles=len(self.records))
        if uncertain:data.update(unavailable('position_assumption_uncertain'))
        elif retained or pending or not meta.get('snap_covered') or not self.network.clean:data.update(unavailable('map_incomplete'))
        else:data.update(estimate(self.network,self.guard,coverage,sources,tuple(positions[i].accuracy for i in mobile),target,result,radius=radius,car_recovery=car_recovery,cost_views=views,cancel=cancel,target_accuracy=positions[anchor].accuracy if anchor is not None else 0.,center_slack=getattr(traffic,'alternative_gap',0.),optimum=optimum))
        return data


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
        started=monotonic()
        expansion_deadline=inf if cache_only else started+45
        connection_deadline=started+180
        witnesses=None
        def hard_deadline():return expansion_deadline if witnesses is not None and witnesses.connected and not cache_only else connection_deadline
        external_cancel=cancel
        def timed_cancel():
            if external_cancel:external_cancel()
            if monotonic()>=hard_deadline():raise _SearchTimeout()
        seeds={point_tile(p.point) for p in positions};max_area=max(max_area,sum(map(tile_area,seeds)))
        # The configured area and 45 s deadline bound optimization, not
        # connectivity. Bound connection acquisition separately by time and memory.
        connection_area=max(4096.,max_area);connection_tiles=128;connection_elements=1_500_000
        span=max(distance(a.point,b.point) for a in positions for b in positions)
        unavailable_tiles=set();reason=None;blocked=False
        def acquire(keys,*,cache_only=cache_only,deadline=connection_deadline):
            nonlocal reason,blocked
            loaded,error=self._acquire(keys,cache_only=cache_only,cancel=timed_cancel,deadline=deadline)
            unavailable_tiles.update(k for k in keys if k not in self.records)
            reason=_prefer(reason,error);blocked=blocked or error in _HARD_ERRORS
            return loaded,error
        warm,timed_out=self._initial_map(positions,seeds,span,cache_only,cancel,max_extensions,connection_tiles,connection_area,unavailable_tiles,acquire)
        if timed_out:reason='map_time_limit'
        missing=seeds-self.records.keys()
        if missing:return dict(status='waiting_for_osm_budget' if reason in ('request_budget','download_budget') else 'waiting_for_osm_tiles',route_available=False,search_pending=True,missing_tiles=len(missing),loaded_tiles=len(self.records),map_reason=reason)
        remaining=max(0,max_extensions);repair_budget=2
        pairs=tuple((a,b,distance(positions[a].point,positions[b].point))
                    for a,b in (combinations(range(len(positions)),2) if anchor is None else ((i,anchor) for i in mobile)))
        previous=tuple(self.previous_snaps.get((source_ids[i],positions[i].mode)) for i in mobile) if len(source_ids)==len(positions) else ()
        enabled=tuple(flags[i] and positions[i].mode in ('car','taxi') for i in mobile)
        session=TrafficSession(self.client.begin(),remaining=lambda:hard_deadline()-monotonic()) if any(enabled) and self.client is not None else None
        if session:session.preferred.update(self.witness_tiles)
        modes={positions[i].mode for i in mobile}
        profile='walk' if modes=={'walking'} else 'car' if anchor is None and modes=={'car'} else 'both'
        optional_stop=False;pending=True;result=None;meta={};sources=();target=None;traffic=None;views=None;blocked=reason in _HARD_ERRORS;recovered_traffic=()
        retained=False;traffic_missing=False;fallback_snap=False
        failed_traffic=None;traffic_expansions=0;force_recovery=False
        witnesses=_WitnessStore(self,positions,mobile,enabled,radius,session,traffic_only,external_cancel,on_progress)
        fallback_meta=witnesses.fallback_meta
        def update_domains():
            for i,src in zip(mobile,sources):
                domains[i]=max(domains[i],src.free_radius,max(a.meters for a in src.roots))
            if anchor is not None and target is not None:domains[anchor]=target.radius
        def accept_fallback():
            nonlocal retained,reason,meta
            if result is None:return False
            mark_route(result,static=True,tiles=len(self.records))
            update_domains();retained=True;reason='retained_route';meta=fallback_meta.copy()
            if session is None:witnesses.remember(result,sources,target,meta,traffic,views,recovered_traffic)
            return True
        def restore_saved():
            nonlocal result,sources,target,traffic,views,recovered_traffic,meta,retained,pending,reason
            witnesses.refresh()
            best=min(witnesses.routes.values(),key=witnesses.rank,default=None)
            if best is not None and witnesses.rank(best)<witnesses.rank_result(result,traffic,sources,target,recovered_traffic):
                result,sources,target=best.result,best.sources,best.target
                traffic,views,recovered_traffic=best.traffic,best.views,best.recovered
                meta=_incomplete_proof(best.meta);retained=True;pending=pending and not optional_stop;reason=reason or 'retained_route'
                witnesses.routes.clear()
                event('best_route_retained',seconds=result.seconds,reason=reason)
            return result is not None
        if session and on_progress is not None:session.on_evidence=witnesses.refresh
        cancel=timed_cancel
        while True:
            try:
                cancel()
                coverage=Coverage(frozenset(self.records));self.activate(cancel,profile=profile,max_speed_mps=car_cap)
                if repair_budget and not self.network.clean and any(x.startswith('conflicting_') for x in self.network.issues):
                    repair_budget=self._repair_conflicts(repair_budget,cache_only,cancel,expansion_deadline,profile,car_cap)
                if witnesses.progress is not None:witnesses.refresh()
                sources=();target=None;meta={};snap_failed=False;failed_slot=None;failed_radius=None
                memory_ok=len(self.records)<connection_tiles and sum(len(r.elements) for r in self.records.values())<connection_elements
                can_expand=not force_recovery and not blocked and max_extensions>0 and memory_ok and any(coverage.area+tile_area(k)<=connection_area+1e-8 for k in coverage.frontier())
                try:sources,target,result=self._static(positions,mobile,anchor,radius,car_recovery,target_recovery,coverage,cancel,previous,tolerance,last_loaded=fallback_snap,can_expand=can_expand,allow_recovery=not blocked)
                except SnapError as e:result=None;snap_failed=True;failed_slot=getattr(e,'slot',None);failed_radius=getattr(e,'radius',None);snap_reason=str(e);reason=_prefer(reason,snap_reason)
                if blocked and result is None:break
                if result is not None:retained=False
                domains=[radius+car_recovery if p.mode=='car' and not p.stationary else max(radius,car_recovery) if snap_failed and not p.stationary else radius for p in positions]
                if anchor is not None:domains[anchor]=max(radius,target_recovery if positions[anchor].zone else radius)
                update_domains()
                if failed_slot is not None and failed_radius is not None:domains[failed_slot]=max(domains[failed_slot],failed_radius)
                if snap_failed and (coverage.clearance(positions[failed_slot].point)>domains[failed_slot]+SAFETY if failed_slot is not None
                                    else all(coverage.clearance(p.point)>r+SAFETY for p,r in zip(positions,domains))):
                    reason=snap_reason;pending=False;break
                connecting=not witnesses.connected and (result is None or traffic_missing) and max_extensions>0
                deadline=connection_deadline if connecting else expansion_deadline
                budget=connecting or remaining>0
                island=self.static_memo[2] if result is None and sources else None
                deferred=can_expand and island is not None and not island[2]
                if island is not None and island[2]:
                    sources,target,result=self._last_resort(sources,target,coverage,cancel,radius,deadline=connection_deadline)
                    if result is None:update_domains()
                    accept_fallback()
                if result is None and not snap_failed and not deferred and warm and budget and memory_ok and monotonic()<deadline:
                    warm=False;area=coverage.area
                    batch=self._corridor_batch(positions,area,unavailable_tiles,limit=64 if connecting and self.provider.pbf_ready() else 24,area_limit=connection_area if connecting else max_area,connection_tiles=connection_tiles)
                    if batch:
                        if not connecting:remaining-=1
                        loaded,_=acquire(batch,deadline=deadline)
                        if loaded:
                            traffic_expansions+=int(traffic_missing);continue
                        if blocked:break
                if result:
                    mark_route(result,static=True,tiles=len(self.records))
                    if session is not None:meta=dict(fallback_meta,**snap_metadata(self.network,self.open_index,sources,target,result,coverage,tuple(domains[i] for i in mobile)))
                    else:
                        meta=fallback_meta.copy();witnesses.remember(result,sources,target,meta,traffic,views,recovered_traffic)
                        if blocked:break
                        proof_key=(tolerance,tuple(domains[i] for i in mobile),sources,target,result)
                        if self.proof_memo is None or self.proof_memo[0]!=proof_key:
                            self.proof_memo=(proof_key,proof(self.network,self.open_index,sources,target,result,coverage,proof_key[1],tolerance,cancel))
                        meta=dict(self.proof_memo[1]);witnesses.remember(result,sources,target,meta,traffic,views,recovered_traffic)
                elif sources and not deferred and sealed_unreachable(self.network,self.open_index,sources,target,coverage,tuple(domains[i] for i in mobile),cancel):
                    sources,target,result=self._last_resort(sources,target,coverage,cancel,radius,deadline=connection_deadline)
                    if result is None:
                        pending=self.resort_memo is None or self.resort_memo[2];reason=('map_time_limit' if monotonic()>=connection_deadline else 'map_step_limit') if pending else 'sealed_unreachable_conditional';break
                    accept_fallback()
                    connecting=False;deadline=expansion_deadline;budget=remaining>0
                # A sealed certificate already excludes mandatory snap/target repairs.
                if session is None and result and meta.get('conditional_map_within_tolerance'):
                    if not retained and not any(enabled) and not any(x.position_assumption_uncertain for x in sources) and not (target and target.air_fallback):mark_route(result,optimal=True,tiles=len(self.records))
                    pending=False;reason='conditional_map_bound';break
                candidates,repair_blocked,snap_blocked=self._rank_frontier(positions,sources,target,coverage,domains,snap_failed,failed_slot,result,traffic_missing,pairs,meta,unavailable_tiles,connection_area,cancel)
                if (deferred and repair_blocked and not any(p<=1 for p,_,_ in candidates)) or (snap_failed and snap_blocked and not candidates):
                    blocked=True;reason=_prefer(reason,'osm_unavailable');break
                mandatory=bool(candidates and candidates[0][0]<2) or not meta.get('snap_covered',False)
                area=coverage.area
                budget=budget or bool(max_extensions>0 and candidates and candidates[0][0]<2)
                eligible=any(connecting or p<2 or area+tile_area(k)<=max_area+1e-8 for p,_,k in candidates)
                terminal=not eligible or not budget or blocked or not memory_ok or monotonic()>=deadline
                traffic=None;views=None;recovered_traffic=()
                if terminal and deferred:
                    force_recovery=True;continue
                if terminal and snap_failed and not witnesses.connected:
                    try:sources,target,result=self._static(positions,mobile,anchor,radius,car_recovery,target_recovery,coverage,cancel,previous,tolerance,last_loaded=True)
                    except SnapError:pass
                    if not accept_fallback() and sources and not fallback_snap and budget and memory_ok and monotonic()<deadline:
                        # A distant loaded snap can require a corridor beyond the exhausted local snap frontier.
                        fallback_snap=True;reason=None;continue
                if terminal and result is None and sources and not witnesses.connected:
                    sources,target,result=self._last_resort(sources,target,coverage,cancel,radius,deadline=connection_deadline)
                    accept_fallback()
                if session is not None and result and (not mandatory or terminal or not witnesses.routes or traffic_missing):
                    sources,traffic,baseline,recovered_traffic=self._evaluate_and_recover_traffic(sources,target,result,enabled,tuple(positions[i].accuracy for i in mobile),mobile,car_recovery,radius,previous,tolerance,coverage,session,traffic_only,cancel,expansion_deadline,failed_traffic,witnesses.checkpoint,allow_recovery=not blocked)
                    result=traffic.nominal;views=traffic.nominal_views
                    if result is None:
                        if restore_saved() or blocked:break
                        witnesses.routes.clear();witnesses.connected=False
                        failed_traffic=((self.key,sources,target,frozenset(session.run.snapshot)),traffic)
                        sources,target,traffic,result,views,recovered_traffic=self._recover_closed_traffic(sources,target,traffic,baseline,views,recovered_traffic,enabled,mobile,coverage,cancel,radius,connection_deadline,terminal,traffic_missing,candidates,traffic_expansions,session,tolerance,traffic_only,expansion_deadline,witnesses.checkpoint)
                    if result:witnesses.checkpoint(traffic,sources,target,recovered_traffic)
                    if blocked:break
                    update_domains()
                    certified,outside_ok,mandatory=self._certify_traffic(sources,target,traffic,coverage,domains,mobile,tolerance,cancel,candidates,meta,recovered_traffic,mandatory)
                    if result:
                        if certified and traffic.reason not in TRAFFIC_ERRORS and traffic.reason!='time_limit' and not retained and not any(x.position_assumption_uncertain for x in sources) and not (target and target.air_fallback):mark_route(result,optimal=True,tiles=len(self.records))
                        traffic_missing=False;traffic_expansions=0;failed_traffic=None;witnesses.remember(result,sources,target,meta,traffic,views,recovered_traffic)
                        connecting=False;deadline=hard_deadline();budget=remaining>0 or bool(max_extensions>0 and candidates and candidates[0][0]<2)
                    elif not traffic_missing:
                        # A confirmed traffic blockage is a new connectivity
                        # problem, not an optional optimization failure.
                        traffic_missing=True;witnesses.connected=False;continue
                    if result and traffic.reason=='time_limit':break
                    if result and not mandatory and outside_ok:
                        pending=traffic.reason=='refresh_limit';reason='traffic_map_bound';break
                elif active() and session is not None:
                    event('traffic_evaluate_skipped',reason='mandatory_map_repair' if result else 'no_static_route',snap_covered=meta.get('snap_covered'),tiles=len(self.records))
                if traffic is not None:
                    frontier=meta.get('target_frontier',())
                    if frontier:
                        candidates=[(0 if k in meta.get('target_frontier_tiles',()) or any(tile_distance(p,k)<=SAFETY for p in frontier) else priority,rank,k) for priority,rank,k in candidates]
                    candidates=[(p,meta.get('frontier_scores',{}).get(k,r),k) for p,r,k in candidates];candidates.sort(key=lambda row:self._frontier_order(row,meta,result))
                    budget=budget or bool(max_extensions>0 and candidates and candidates[0][0]<2)
                if session is None and result and not mandatory and target is None and meta.get('snap_covered') and meta.get('graph_outside_complete') and outside_for_result(meta,result)>=result.seconds-tolerance-1e-8:
                    pending=False;optional_stop=True;reason='loaded_model_gap';break
                if not candidates or not budget or blocked or not memory_ok or monotonic()>=deadline:
                    if not candidates:
                        if result is None and (snap_blocked or repair_blocked or any(k in unavailable_tiles and area+tile_area(k)<=connection_area+1e-8 for k in coverage.frontier())):
                            pending=True;optional_stop=False;reason=_prefer(reason,'osm_unavailable')
                        else:pending=False;optional_stop=not bool(meta.get('conditional_map_within_tolerance'));reason=reason or 'area_limit_or_no_frontier'
                    else:reason=reason or ('osm_unavailable' if blocked else 'connection_memory_limit' if not memory_ok else 'map_time_limit' if monotonic()>=deadline else 'map_step_limit')
                    break
                # Load a ranked frontier batch before rebuilding the CSR once.
                area=coverage.area;batch=[];limit=min(connection_tiles-len(self.records),24 if self.provider.pbf_ready() else 8)
                horizon=traffic.upper if traffic is not None else result if session is None else None
                exclude=horizon is not None and meta.get('snap_covered') and all(s.mode!='taxi' for s in sources)
                batch_priority=None
                for priority,_,k in candidates:
                    if len(batch)>=limit or batch and priority!=batch_priority:break
                    if priority>=2 and not connecting and remaining<=0:continue
                    if priority>=2 and exclude and meta.get('frontier_scores',{}).get(k,-inf)>=horizon.seconds-tolerance-1e-8:continue
                    size=tile_area(k)
                    if area+size>(connection_area if connecting or priority<2 else max_area)+1e-8:continue
                    batch_priority=priority;batch.append(k);area+=size
                if not batch:
                    if deferred:force_recovery=True;continue
                    pending=False;optional_stop=True;reason=reason or 'area_limit_or_no_frontier';break
                if not connecting and batch_priority>=2:remaining-=1
                if active():event('expansion',connecting=connecting,mandatory=mandatory,selected=[(p,score,k) for p,score,k in candidates if k in batch],deadline_remaining_seconds=deadline-monotonic())
                loaded,error=acquire(batch,deadline=deadline)
                if not loaded:
                    reason=reason or 'osm_unavailable'
                    if blocked:break
                    continue
                traffic_expansions+=int(traffic_missing)
                self.map_span=max(self.map_span,span);force_recovery=False
                if not blocked and not error:reason=None
            except _SearchTimeout:
                event('deadline',reason='map_time_limit');result=None;reason='map_time_limit';pending=True
                if witnesses.connected and monotonic()<connection_deadline and not restore_saved():
                    witnesses.connected=False;traffic_missing=bool(session);witnesses.routes.clear();continue
                break
        cancel=external_cancel
        if self.network is None:
            return dict(status='waiting_for_osm_tiles',route_available=False,search_pending=True,map_reason=reason,loaded_tiles=len(self.records))
        # A later optional solve can have a different snap domain or fail.
        # Keep the best still-valid witness for these exact inputs, never a
        # route from a previous GPS snapshot or invalidated traffic evidence.
        if session and (traffic is None or result is not traffic.nominal):result=None
        if witnesses.routes:restore_saved()
        return self._finalize(positions,mobile,anchor,source_ids,radius,car_recovery,tolerance,session,enabled,
            result,sources,target,traffic,views,recovered_traffic,meta,retained,blocked,pending,optional_stop,reason,
            expansion_deadline,cancel,timed_cancel)
