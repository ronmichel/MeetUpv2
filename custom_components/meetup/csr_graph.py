"""Dense integer topology, OSM compilation and spatial index."""
from array import array
from dataclasses import dataclass
from math import isfinite
from itertools import chain
from functools import cached_property,lru_cache
from .tile_grid import CAR_CAP,R,distance,project,vector

FWD,BWD,STOP,GPS,UNRESTRICTED=1,2,4,8,16
ROADS=('motorway','motorway_link','trunk','trunk_link','primary','primary_link','secondary','secondary_link','tertiary','tertiary_link','unclassified','residential','living_street','service','track','road')
SPEEDS=(120,60,100,60,80,50,70,50,60,40,50,30,7,20,15,30)
FOOT=set(ROADS)-{'motorway','motorway_link'}|{'footway','path','pedestrian','steps','cycleway','bridleway','corridor','crossing'}
HIGHWAYS=frozenset(ROADS)|FOOT
ALLOW={'yes','designated','permissive','official','destination'}
BARRIERS={'wall','fence','hedge','guard_rail','retaining_wall','jersey_barrier','city_wall','ditch','chain','block'}
ACCESS_KEYS={'walk':('foot','access'),'car':('motorcar','motor_vehicle','vehicle','access')}
PASSABLE={'car':{'entrance','cattle_grid','kerb','toll_booth','border_control'}}
PASSABLE['walk']=PASSABLE['car']|{'bollard','cycle_barrier','stile','kissing_gate'}

def selected_way(tags):
    return (tags.get('highway') in HIGHWAYS or tags.get('barrier') in BARRIERS
            or tags.get('motorroad')=='yes' and ('highway' in tags or 'barrier' in tags))


def csr(n,rows,reverse=False,base=None):
    """Counting-sort adjacency, appending only new entries on a clean delta."""
    if base is not None:
        old,values=base;added={};offsets=array('I',[0]);out=array('I');start=0;m=len(old)-1
        for u,v in rows:
            if reverse:u,v=v,u
            added.setdefault(u,[]).append(v)
        for u in sorted(added)+[n]:
            end=min(u,m)
            if start<end:
                delta=len(out)-old[start];out.extend(values[old[start]:old[end]])
                offsets.extend(x+delta for x in old[start+1:end+1])
            offsets.extend([len(out)]*max(0,u-max(start,m)))
            if u==n:break
            if u<m:out.extend(values[old[u]:old[u+1]])
            out.extend(added[u]);offsets.append(len(out));start=u+1
        return offsets,out
    counts=array('I',[0])*(n+1)
    for u,v in rows:counts[(v if reverse else u)+1]+=1
    for i in range(n):counts[i+1]+=counts[i]
    pos=array('I',counts[:-1]);values=array('I',[0])*len(rows)
    for u,v in rows:
        if reverse:u,v=v,u
        values[pos[u]]=v;pos[u]+=1
    return counts,values

def row(offsets,values,n):
    for i in range(offsets[n],offsets[n+1]):yield values[i]

def accessible(tags,mode,side=None):
    keys=ACCESS_KEYS[mode];restricted=mode=='walk' and tags.get('highway') in ('trunk','trunk_link','cycleway','bridleway')
    for key in keys:
        for k in (key+':'+side,key) if side else (key,):
            if k in tags:return tags[k] in ALLOW and (not restricted or key=='foot')
    return not restricted

def has_conditional(tags,keys):return any(k.endswith(':conditional') and k.split(':')[0] in keys for k in tags)

def blocked_node(tags,mode):
    barrier=tags.get('barrier');keys=ACCESS_KEYS[mode]
    if not tags:return False
    if barrier in BARRIERS or tags.get('locked')=='yes' and barrier or has_conditional(tags,keys) or not accessible(tags,mode):return True
    explicit=next((tags[k] for k in keys if k in tags),None) in ALLOW
    return bool(barrier and barrier not in PASSABLE[mode] and not explicit or mode=='car' and barrier=='kerb' and tags.get('kerb')=='raised' and not explicit)

def speed(tags,forward):
    base=SPEEDS[ROADS.index(tags['highway'])]
    s=tags.get('maxspeed:'+('forward' if forward else 'backward'),tags.get('maxspeed','')).lower().strip()
    if s=='none' and tags['highway']=='motorway':return min(CAR_CAP,120/3.6)
    try:
        v={'de:urban':50.,'de:rural':100.,'walk':7.}.get(s)
        if v is None:v=float(s.removesuffix(' mph').removesuffix(' km/h').removesuffix(' kmh').strip())*(1.609344 if s.endswith(' mph') else 1.)
        if isfinite(v) and v>0:base=min(160.,v)
    except ValueError:pass
    return min(CAR_CAP,base/3.6)

def directions(t,walking=False):
    mode='walk' if walking else 'car';keys=ACCESS_KEYS[mode]
    if has_conditional(t,keys) or any(k.endswith(':conditional') and (k=='oneway:conditional' and not walking or k.startswith('oneway:foot:') and walking or not walking and k.startswith(('oneway:vehicle:','oneway:motorcar:','oneway:motor_vehicle:'))) for k in t):return 0
    v=t.get('oneway:foot','no') if walking else next((t[k] for k in ('oneway:motorcar','oneway:motor_vehicle','oneway:vehicle','oneway') if k in t),'yes' if t.get('junction') in ('roundabout','circular') or t.get('highway') in ('motorway','motorway_link') else 'no')
    if v not in ('yes','1','true','no','0','false','-1'):return 0
    return (FWD if v!='-1' and accessible(t,mode,'forward') else 0)|(BWD if v not in ('yes','1','true') and accessible(t,mode,'backward') else 0)

@dataclass
class WalkCSR:
    osm_id:array
    lat:array
    lon:array
    edge_u:array
    edge_v:array
    edge_len:array
    edge_flags:array
    edge_way:array
    adj_offsets:array
    adj_edges:array
    rev_offsets:array
    rev_edges:array
    incidence_offsets:array
    incidence_edges:array
    def point(self,n):return self.lat[n],self.lon[n]
    def endpoints(self,e):return self.edge_u[e],self.edge_v[e]
    def outgoing(self,n,reverse=False):
        for e in row(self.rev_offsets if reverse else self.adj_offsets,self.rev_edges if reverse else self.adj_edges,n):
            u,v=self.endpoints(e);yield v if u==n else u,e,self.edge_len[e]

@dataclass
class CarCSR:
    osm_id:array
    lat:array
    lon:array
    edge_u:array
    edge_v:array
    edge_len:array
    edge_way:array
    arc_edge:array
    arc_u:array
    arc_v:array
    arc_len:array
    arc_base_time:array
    arc_road:array
    arc_flags:array
    turn_offsets:array
    turn_targets:array
    turn_rev_offsets:array
    turn_rev_targets:array
    node_out_offsets:array
    node_out_arcs:array
    node_in_offsets:array
    node_in_arcs:array
    edge_arc_offsets:array
    edge_arcs:array
    gps_components:array
    component_lengths:array
    main_component_id:int
    def point(self,n):return self.lat[n],self.lon[n]
    def endpoints(self,e):return self.edge_u[e],self.edge_v[e]
    def outgoing(self,n):return row(self.node_out_offsets,self.node_out_arcs,n)
    def turns(self,a):return row(self.turn_offsets,self.turn_targets,a)
    def reverse_turns(self,a):return row(self.turn_rev_offsets,self.turn_rev_targets,a)
    def arcs(self,e):return row(self.edge_arc_offsets,self.edge_arcs,e)
    @cached_property
    def max_speed(self):return max((d/t for d,t in zip(self.arc_len,self.arc_base_time)),default=0.)

class SpatialIndex:
    """Flat BVH arrays; the complete index is included in binary snapshots."""
    ARRAY_NAMES=('lo','hi','left','right','offset','count','edges')
    def __init__(self,graph,previous=None):
        self.graph=graph
        if previous is not None and len(graph.edge_len)==len(previous.graph.edge_len):
            self._share(previous);return
        self.lo=array('d');self.hi=array('d');self.left=array('i');self.right=array('i')
        self.offset=array('I');self.count=array('I');self.edges=array('I');boxes=[]
        # Bound the depth of append-only BVH joins; periodically compact.
        if previous is not None and getattr(previous,'_joins',0)>=8:previous=None
        start=len(previous.graph.edge_len) if previous is not None else 0
        vertices={} if start else [vector(graph.point(n)) for n in range(len(graph.osm_id))] if hasattr(graph,'osm_id') else None
        def at(n):
            if isinstance(vertices,dict):
                if n not in vertices:vertices[n]=vector(graph.point(n))
                return vertices[n]
            return vertices[n] if vertices is not None else vector(graph.point(n))
        for e in range(start,len(graph.edge_len)):
            length=graph.edge_len[e]
            u,v=graph.endpoints(e);a,b=at(u),at(v)
            # A minor spherical arc stays within its chord's sagitta.
            # The quadratic upper bound avoids normalizing a midpoint and
            # yields much tighter boxes than a half-edge-radius sphere.
            r=(length/R)**2/8+1e-12
            boxes.append((tuple(min(x,y)-r for x,y in zip(a,b)),
                          tuple(max(x,y)+r for x,y in zip(a,b)),e))
        # Sort once in a spatially local Morton order instead of recursively
        # resorting every level. The boxes still enclose full spherical arcs.
        if boxes:
            low=tuple(min(x[0][i] for x in boxes) for i in range(3));high=tuple(max(x[1][i] for x in boxes) for i in range(3))
            scale=tuple(1023/max(1e-15,b-a) for a,b in zip(low,high))
            def spread(n):
                n=(n|(n<<16))&0x030000ff;n=(n|(n<<8))&0x0300f00f;n=(n|(n<<4))&0x030c30c3;return (n|(n<<2))&0x09249249
            def morton(x):
                a,b,c=(spread(max(0,min(1023,int(((l+h)/2-z)*f)))) for l,h,z,f in zip(x[0],x[1],low,scale))
                return a|(b<<1)|(c<<2)
            boxes.sort(key=morton)
        def build(l,r):
            if l==r:return -1
            node=len(self.left);self.left.append(-1);self.right.append(-1);self.offset.append(0);self.count.append(0);self.lo.extend((0.,0.,0.));self.hi.extend((0.,0.,0.))
            if r-l<=12:
                self.offset[node]=len(self.edges);self.count[node]=r-l
                self.edges.extend(boxes[i][2] for i in range(l,r))
                lo=tuple(min(boxes[j][0][i] for j in range(l,r)) for i in range(3));hi=tuple(max(boxes[j][1][i] for j in range(l,r)) for i in range(3))
            else:
                mid=(l+r)//2;a=build(l,mid);b=build(mid,r);self.left[node]=a;self.right[node]=b
                lo=tuple(min(self.lo[a*3+i],self.lo[b*3+i]) for i in range(3));hi=tuple(max(self.hi[a*3+i],self.hi[b*3+i]) for i in range(3))
            self.lo[node*3:node*3+3]=array('d',lo);self.hi[node*3:node*3+3]=array('d',hi)
            return node
        self.root=build(0,len(boxes));self._joins=0
        if previous is not None and previous.root>=0:
            a,b=previous,self;shift=1+len(a.left);offset=len(a.edges)
            lo=[min(x,y) for x,y in zip(a.lo[:3],b.lo[:3])];hi=[max(x,y) for x,y in zip(a.hi[:3],b.hi[:3])]
            for name in ('left','right'):
                root=1 if name=='left' else shift
                setattr(self,name,array('i',[root])+array('i',(x+1 if x>=0 else -1 for x in getattr(a,name)))+array('i',(x+shift if x>=0 else -1 for x in getattr(b,name))))
            self.lo=array('d',lo)+a.lo+b.lo;self.hi=array('d',hi)+a.hi+b.hi
            self.offset=array('I',[0])+a.offset+array('I',(x+offset for x in b.offset));self.count=array('I',[0])+a.count+b.count;self.edges=a.edges+b.edges
            self.root=0;self._joins=getattr(previous,'_joins',0)+1
    def _share(self,previous):
        for name in self.ARRAY_NAMES:setattr(self,name,getattr(previous,name))
        self.root=previous.root;self._joins=getattr(previous,'_joins',0)
    @classmethod
    def shared(cls,graph,previous):
        obj=cls.__new__(cls);obj.graph=graph;obj._share(previous);return obj
    @classmethod
    def restore(cls,graph,values):
        obj=cls.__new__(cls);obj.graph=graph
        for k in cls.ARRAY_NAMES:setattr(obj,k,values[k])
        obj.root=values['root'];n=len(obj.left)
        if len(obj.lo)!=3*n or len(obj.hi)!=3*n or any(len(a)!=n for a in (obj.right,obj.offset,obj.count)) or obj.root!=(0 if n else -1) or len(obj.edges)!=len(graph.edge_len):raise ValueError('bad spatial index')
        if max(obj.edges,default=-1)>=len(graph.edge_len):raise ValueError('bad spatial edge')
        for i in range(n):
            a,b=obj.left[i],obj.right[i]
            if a<0:
                if b!=-1 or obj.offset[i]+obj.count[i]>len(obj.edges):raise ValueError('bad spatial leaf')
            elif not i<a<n or not i<b<n:raise ValueError('bad spatial child')
        return obj
    def candidates(self,p,r,cancel=None):
        v=vector(p);r2=(r/R+1e-12)**2;stack=[self.root];visits=0
        while stack:
            node=stack.pop();visits+=1
            if cancel and visits%64==0:cancel()
            if node<0:continue
            j=node*3
            if sum(max(0.,self.lo[j+i]-x,x-self.hi[j+i])**2 for i,x in enumerate(v))>r2:continue
            if self.left[node]>=0:stack.extend((self.left[node],self.right[node]));continue
            yield from self.edges[self.offset[node]:self.offset[node]+self.count[node]]
    def nearest(self,p,r,accept,cancel=None,*,rank=None,tie=0.,fallback=None):
        """Best exact projection, pruning only by conservative chord bounds."""
        from heapq import heappop,heappush
        if self.root<0:return None
        v=vector(p);best=None;key=None;limit=r;heap=[];visits=0
        def push(n):
            j=3*n;bound=sum(max(0.,self.lo[j+i]-x,x-self.hi[j+i])**2 for i,x in enumerate(v))
            if bound<=(limit/R+1e-12)**2:heappush(heap,(bound,n))
        push(self.root)
        while heap:
            bound,n=heappop(heap)
            if bound>(limit/R+1e-12)**2:break
            visits+=1
            if cancel and visits%64==0:cancel()
            if self.left[n]>=0:push(self.left[n]);push(self.right[n]);continue
            for e in self.edges[self.offset[n]:self.offset[n]+self.count[n]]:
                u,w=self.graph.endpoints(e);f,q,d=project(p,self.graph.point(u),self.graph.point(w),length=self.graph.edge_len[e],pv=v)
                if d>min(r,limit)+1e-7:continue
                hits=((e,f,q,d),) if accept(e,q) else fallback(e) if fallback is not None else ()
                for e,f,q,d in hits:
                    if d>min(r,limit)+1e-7:continue
                    k=rank(e,f,q,d) if rank else (d,e,f)
                    if key is None or k<key:
                        best=(e,f,q,d);key=k;limit=min(r,d+tie)
        return best
    def radius(self,p,r,cancel=None):
        pv=vector(p)
        for e in self.candidates(p,r,cancel):
            u,w=self.graph.endpoints(e);f,q,d=project(p,self.graph.point(u),self.graph.point(w),length=self.graph.edge_len[e],pv=pv)
            if d<=r+1e-7:yield e,f,q,d


@dataclass
class CSRNetwork:
    walk:WalkCSR
    car:CarCSR
    walk_to_car_node:array
    car_to_walk_node:array
    car_to_walk_edge:array
    car_to_walk_same_dir:array
    clean:bool
    issues:tuple
    obstacles:tuple
    walk_index:SpatialIndex|None=None
    car_index:SpatialIndex|None=None
    profile:str='both'
    def __post_init__(self):
        self.car.unrestricted=tuple(i for i,f in enumerate(self.car.arc_flags) if f&UNRESTRICTED)
        if self.walk_index is None:self.walk_index=SpatialIndex(self.walk)
        if self.car_index is None:
            if len(self.car.edge_len)==len(self.walk.edge_len) and all(e==w for e,w in enumerate(self.car_to_walk_edge)):
                # Identical physical edge order: share immutable box arrays.
                self.car_index=SpatialIndex.shared(self.car,self.walk_index)
            else:self.car_index=SpatialIndex(self.car)
        from collections import defaultdict
        self.walk_to_car_edges=defaultdict(list)
        for e,w in enumerate(self.car_to_walk_edge):
            if w>=0:self.walk_to_car_edges[w].append(e)

def car_restriction(tags):
    return (tags.get('type') in ('restriction','restriction:motorcar','restriction:motor_vehicle','restriction:vehicle')
            and not {'motorcar','motor_vehicle','vehicle'}&{x.strip() for x in tags.get('except','').split(';')}
            and any(tags.get(k) for k in ('restriction','restriction:motorcar','restriction:motor_vehicle','restriction:conditional','restriction:motorcar:conditional','restriction:motor_vehicle:conditional','restriction:vehicle','restriction:vehicle:conditional')))


_ACCESS_TAGS=frozenset(k+s for k in ('access','foot','motorcar','motor_vehicle','vehicle') for s in ('',':forward',':backward',':conditional',':forward:conditional',':backward:conditional'))
_NODE_TAGS=frozenset(('barrier','kerb','locked'))|_ACCESS_TAGS
_WAY_TAGS=frozenset(('highway','barrier','motorroad','area',
                     'maxspeed','maxspeed:forward','maxspeed:backward','junction','stopping',
                     'parking:both','parking:left','parking:right','parking:condition:both','service','indoor','parking:condition:left','parking:condition:right','parking','stopping:conditional','parking:both:conditional','parking:left:conditional','parking:right:conditional','maxspeed:conditional','maxspeed:forward:conditional','maxspeed:backward:conditional'))|_ACCESS_TAGS|frozenset(k+s for k in ('oneway','oneway:foot','oneway:motorcar','oneway:motor_vehicle','oneway:vehicle') for s in ('',':conditional'))


def routing_element(x):
    kind=x.get('type')
    x={k:x[k] for k in ('type','id','lat','lon','nodes','members') if k in x}|{'tags':x.get('tags',{})}
    if kind=='node':x['tags']={k:v for k,v in x['tags'].items() if k in _NODE_TAGS}
    elif kind=='way':x['tags']={k:v for k,v in x['tags'].items() if k in _WAY_TAGS}
    return x


def compile_network(elements,previous=None,*,profile='both'):
    """Compile complete OSM ways; unsupported restrictions fail closed locally."""
    if profile not in ('both','car','walk'):raise ValueError('invalid graph profile')
    if previous is not None and previous.profile!=profile:raise ValueError('graph_mode_changed')
    tables={k:dict(v) for k,v in previous._raw_tables.items()} if previous is not None else {k:{} for k in ('node','way','relation')}
    nodes,ways,relations=(tables[k] for k in ('node','way','relation'));issues=set(previous.issues) if previous is not None else set();new_ways=set();obstacles=list(previous.obstacles) if previous is not None else []
    for x in elements:
        kind=x.get('type');table=tables.get(kind)
        if table is None:continue
        k=x['id']
        if k not in table:
            if kind=='way':new_ways.add(k)
            elif kind=='node' and blocked_node(x.get('tags',{}),'walk'):
                p=x['lat'],x['lon'];obstacles.append((p,p))
        old=table.setdefault(k,x)
        if old is not x and old!=x and routing_element(old)!=routing_element(x):
            if previous is not None:raise ValueError('graph_delta_conflict')
            issues.add('conflicting_'+kind)
    new_ways=sorted(new_ways);lengths={}
    @lru_cache(maxsize=512)
    def way_direction(tags,walking):return directions(dict(tags),walking)
    def graph_data(mode):
        ids=array('q');lat=array('d');lon=array('d');u=array('I');v=array('I');length=array('d');flags=array('B');way=array('q');lookup={};synthetic=-1
        old=getattr(previous,mode) if previous is not None else None
        if old is not None:
            ids,lat,lon,u,v,length,way=(array(getattr(old,k).typecode,getattr(old,k)) for k in ('osm_id','lat','lon','edge_u','edge_v','edge_len','edge_way'))
            if mode=='walk':flags=array('B',old.edge_flags)
            lookup={n:i for i,n in enumerate(ids) if n>=0};synthetic=min(0,min(ids,default=0))-1
        def add(n):
            nonlocal synthetic
            if n in lookup:return lookup[n]
            closed=blocked_node(nodes[n].get('tags',{}),mode)
            j=len(ids);ids.append(synthetic if closed else n);lat.append(nodes[n]['lat']);lon.append(nodes[n]['lon'])
            if closed:synthetic-=1
            else:lookup[n]=j
            return j
        for wid in (new_ways if profile in ('both',mode) else ()):
            w=ways[wid]
            t=w.get('tags',{});road=t.get('highway');ns=w.get('nodes',[])
            if road not in (FOOT if mode=='walk' else ROADS) or t.get('indoor')=='yes' or t.get('barrier') in BARRIERS:continue
            if mode=='car' and (road=='track' or t.get('service') in ('driveway','emergency_access')) and not any(t.get(k) in ALLOW for k in ACCESS_KEYS['car'] if road!='track' or k!='access'):continue
            if mode=='walk' and (t.get('motorroad')=='yes' or road in ('motorway','motorway_link')):continue
            if t.get('area')=='yes' and not (mode=='walk' and road in ('pedestrian','footway') and len(ns)>=4 and ns[0]==ns[-1]):continue
            if mode=='car' and next((t[k] for k in ('motorcar','motor_vehicle','vehicle','access') if k in t),'yes')=='destination':issues.add('destination_access_approximated')
            if any(n not in nodes for n in ns):issues.add('missing_node');continue
            f=way_direction(tuple(t.items()),mode=='walk')
            if not f:continue
            ds=lengths.pop(wid,None)
            if ds is None:
                ds=[distance((nodes[a]['lat'],nodes[a]['lon']),(nodes[b]['lat'],nodes[b]['lon'])) if a!=b else 0. for a,b in zip(ns,ns[1:])]
                if mode=='walk' and profile=='both' and road in ROADS:lengths[wid]=ds
            for a,b,l in zip(ns,ns[1:],ds):
                if l<=1e-8:continue
                u.append(add(a));v.append(add(b));length.append(l);flags.append(f);way.append(wid)
        return ids,lat,lon,u,v,length,flags,way
    wi,wl,wo,wu,wv,wd,wf,ww=graph_data('walk')
    old_walk=previous.walk if previous is not None else None;start=len(old_walk.edge_len) if old_walk is not None else 0
    def extend(n,rows,g,prefix,reverse=False):
        base=(getattr(g,prefix[0]),getattr(g,prefix[1])) if g is not None else None
        return csr(n,rows,reverse,base)
    walk=WalkCSR(wi,wl,wo,wu,wv,wd,wf,ww,
        *extend(len(wi),[(n,e) for e in range(start,len(wu)) for n,bit in ((wu[e],FWD),(wv[e],BWD)) if wf[e]&bit],old_walk,('adj_offsets','adj_edges')),
        *extend(len(wi),[(n,e) for e in range(start,len(wu)) for n,bit in ((wv[e],FWD),(wu[e],BWD)) if wf[e]&bit],old_walk,('rev_offsets','rev_edges')),
        *extend(len(wi),[(n,e) for e in range(start,len(wu)) for n in (wu[e],wv[e])],old_walk,('incidence_offsets','incidence_edges')))
    ci,cl,co,cu,cv,cd,cf,cw=graph_data('car');lengths.clear()
    ae=array('I');au=array('I');av=array('I');al=array('d');at=array('d');ar=array('B');af=array('B')
    start=0
    if previous is not None:
        start=len(previous.car.edge_len)
        ae,au,av,al,at,ar,af=(array(getattr(previous.car,k).typecode,getattr(previous.car,k)) for k in ('arc_edge','arc_u','arc_v','arc_len','arc_base_time','arc_road','arc_flags'))
    @lru_cache(maxsize=512)
    def car_profiles(tags,f):
        t=dict(tags);road=t['highway']
        stop=road not in ('motorway','motorway_link','trunk','trunk_link') and t.get('motorroad')!='yes' and t.get('junction') not in ('roundabout','circular') and t.get('service') not in ('driveway','emergency_access') and not any((k.startswith(('parking','stopping')) and (v in ('no','none','no_stopping','no_stopping_zone') or k.endswith(':conditional'))) for k,v in t.items())
        gps=t.get('service') not in ('driveway','parking_aisle','drive-through','emergency_access') and not any(t.get(k+s)=='private' for k in ACCESS_KEYS['car'] for s in ('',':forward',':backward'))
        return ROADS.index(road),tuple((forward,speed(t,forward),(FWD if forward else 0)|(STOP if stop else 0)|(GPS if gps else 0)|(UNRESTRICTED if road=='motorway' and not has_conditional(t,('maxspeed',)) and t.get('maxspeed:'+('forward' if forward else 'backward'),t.get('maxspeed','')).lower().strip()=='none' else 0)) for forward in (True,False) if f&(FWD if forward else BWD))
    last_way=None
    for e in range(start,len(cu)):
        u,v,d,f,wid=cu[e],cv[e],cd[e],cf[e-start],cw[e]
        if wid!=last_way:
            last_way=wid;road_index,profiles=car_profiles(tuple(ways[wid].get('tags',{}).items()),f)
        for forward,vmax,flag in profiles:
            ae.append(e);au.append(u if forward else v);av.append(v if forward else u);al.append(d);at.append(d/vmax);ar.append(road_index);af.append(flag)
    old_car=previous.car if previous is not None else None;old_arcs=len(old_car.arc_edge) if old_car is not None else 0
    added=range(old_arcs,len(ae))
    oo,oa=extend(len(ci),[(au[a],a) for a in added],old_car,('node_out_offsets','node_out_arcs'))
    io,ia=extend(len(ci),[(av[a],a) for a in added],old_car,('node_in_offsets','node_in_arcs'))
    eo,ea=extend(len(cu),[(ae[a],a) for a in added],old_car,('edge_arc_offsets','edge_arcs'))
    rules={};blocked=set()
    for rel in (() if profile=='walk' else relations.values()):
        t=rel.get('tags',{});kind=t.get('restriction:motorcar',t.get('restriction:motor_vehicle',t.get('restriction:vehicle',t.get('restriction',''))))
        if not car_restriction(t):continue
        members=rel.get('members',[]);fr=[m['ref'] for m in members if m.get('role')=='from' and m.get('type')=='way'];to=[m['ref'] for m in members if m.get('role')=='to' and m.get('type')=='way'];via=[m for m in members if m.get('role')=='via']
        conditional=next((t[k] for k in ('restriction:motorcar:conditional','restriction:motor_vehicle:conditional','restriction:vehicle:conditional','restriction:conditional') if k in t),'')
        if not kind and conditional:kind=conditional.split('@',1)[0].strip()
        if len(fr)==1 and len(to)==1 and len(via)==1 and via[0].get('type')=='node' and kind.startswith(('no_','only_')):
            rules.setdefault((fr[0],via[0]['ref']),[]).append((kind,to[0]))
            if conditional:issues.add('conditional_restriction_conservative')
            continue
        via_ways=[m['ref'] for m in via if m.get('type')=='way']
        if via_ways and kind.startswith('no_'):
            v=via_ways[0];junctions=set(ways.get(v,{}).get('nodes',()))
            for f in fr:
                for n in junctions.intersection(ways.get(f,{}).get('nodes',())):
                    rules.setdefault((f,n),[]).append(('no_turn',v))
        else:
            junctions={m['ref'] for m in via if m.get('type')=='node'}
            for v in via_ways:junctions.update(ways.get(v,{}).get('nodes',()))
            for f in fr:
                blocked.update((f,n) for n in junctions.intersection(ways.get(f,{}).get('nodes',())))
        issues.add('unsupported_restriction')
    turns=[];turn_base=old_car if old_car is not None and len(relations)==len(previous._raw_tables['relation']) and 'unsupported_restriction' not in issues else None
    plain=turn_base is None and not rules and not blocked
    changed={a for n in set(au[old_arcs:]) for a in row(io,ia,n) if a<old_arcs} if turn_base is not None else ()
    incoming=() if plain else chain(sorted(changed),added) if turn_base is not None else range(len(av))
    for a in incoming:
        n=av[a]
        fw=cw[ae[a]];key=(fw,ci[n])
        if key in blocked:continue
        restrictions=rules.get(key);outgoing=(b for b in row(oo,oa,n) if turn_base is None or a>=old_arcs or b>=old_arcs)
        if not restrictions:
            turns.extend((a,b) for b in outgoing);continue
        for b in outgoing:
            tw=cw[ae[b]];u_turn=ae[a]==ae[b] and au[a]==av[b];ok=True
            for kind,to in restrictions:
                match=tw==to and (fw!=tw or not kind.endswith('_u_turn') or u_turn) and (fw!=tw or not kind.endswith('_straight_on') or not u_turn)
                if (kind.startswith('only_') and not match) or (kind.startswith('no_') and match):ok=False;break
            if ok:turns.append((a,b))
    # Unrestricted full builds need no intermediate list containing
    # every (arrival,departure) pair, nor two counting-sort passes.
    def turn_rows(nodes,offsets,arcs):
        out=array('I');bounds=array('I',[0])
        for n in nodes:
            out.extend(arcs[offsets[n]:offsets[n+1]]);bounds.append(len(out))
        return bounds,out
    turn_data=(*turn_rows(av,oo,oa),*turn_rows(au,io,ia)) if plain else (
        *extend(len(ae),turns,turn_base,('turn_offsets','turn_targets')),
        *extend(len(ae),turns,turn_base,('turn_rev_offsets','turn_rev_targets'),True))
    parent=list(range(len(ci)))
    def root(n):
        while parent[n]!=n:parent[n]=parent[parent[n]];n=parent[n]
        return n
    representatives={}
    if old_car is not None:
        for i,k in enumerate(old_car.gps_components):
            if k>=0:parent[i]=representatives.setdefault(k,i)
    public={ae[a] for a in added if af[a]&GPS}
    for e in public:
        a,b=root(cu[e]),root(cv[e]);parent[max(a,b)]=min(a,b)
    totals={}
    if old_car is not None:
        for k,r in representatives.items():
            r=root(r);totals[r]=totals.get(r,0.)+old_car.component_lengths[k]
    for e in sorted(public):
        r=root(cu[e]);totals[r]=totals.get(r,0.)+cd[e]
    ordered=sorted(totals,key=lambda r:(-totals[r],r));rank={r:i for i,r in enumerate(ordered)}
    car=CarCSR(ci,cl,co,cu,cv,cd,cw,ae,au,av,al,at,ar,af,*turn_data,oo,oa,io,ia,eo,ea,array('i',(rank.get(root(i),-1) for i in range(len(ci)))),array('d',(totals[r] for r in ordered)),0 if ordered else -1)
    wmap={n:i for i,n in enumerate(wi) if n>=0};cmap={n:i for i,n in enumerate(ci) if n>=0}
    w2c=array('i',(cmap.get(n,-1) for n in wi));c2w=array('i',(wmap.get(n,-1) for n in ci))
    start_w=len(old_walk.edge_len) if old_walk is not None else 0;start_c=len(old_car.edge_len) if old_car is not None else 0
    shared={(ww[e],min(wu[e],wv[e]),max(wu[e],wv[e])):e for e in range(start_w,len(wu))}
    c2e=array('i',previous.car_to_walk_edge) if previous is not None else array('i');same=array('B',previous.car_to_walk_same_dir) if previous is not None else array('B')
    for e in range(start_c,len(cu)):
        a,b=c2w[cu[e]],c2w[cv[e]];j=shared.get((cw[e],min(a,b),max(a,b)),-1) if min(a,b)>=0 else -1
        c2e.append(j);same.append(int(j>=0 and wu[j]==a))
    for wid in new_ways:
        w=ways[wid]
        t=w.get('tags',{});ns=w.get('nodes',[])
        if t.get('barrier') in BARRIERS or t.get('highway') in ('motorway','motorway_link') or t.get('motorroad')=='yes':
            for a,b in zip(ns,ns[1:]):
                if a in nodes and b in nodes:obstacles.append(((nodes[a]['lat'],nodes[a]['lon']),(nodes[b]['lat'],nodes[b]['lon'])))
    wi=SpatialIndex(walk,previous.walk_index) if previous is not None else None
    shared_index=len(c2e)==len(wu) and all(e==w for e,w in enumerate(c2e))
    ci=SpatialIndex(car,previous.car_index) if previous is not None and not shared_index else None
    network=CSRNetwork(walk,car,w2c,c2w,c2e,same,not any(i.startswith('conflicting_') or i=='missing_node' for i in issues),tuple(sorted(issues)),tuple(obstacles),wi,ci,profile)
    network._raw_tables=tables
    if previous is not None:
        # A rebuilt restriction table can invalidate old ride witnesses.
        if previous.clean and network.clean:
            network._routing_cache={k:m for k,m in getattr(previous,'_routing_cache',{}).items()
                                    if turn_base is not None or k is None and all(s[0]=='walking' for s in m[0][0])}
            cached=getattr(previous,'_traffic_matcher',None)
            if cached is not None:network._traffic_matcher=(cached[0],cached[1].for_append(network))
    return network
