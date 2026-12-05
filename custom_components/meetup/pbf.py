"""Streaming OSM PBF decoder and optional full-way SQLite tile source.

The index is only an acquisition accelerator. Unsupported blob encodings
or incomplete coverage fail closed and allow Overpass fallback.
"""
from pathlib import Path
from array import array
from bisect import bisect_left
from hashlib import sha256
import json,os,sqlite3,struct,zlib,tempfile,logging
from threading import Lock,Thread,Event
from contextlib import closing
from time import monotonic
from .tiles import canonical
from .tile_grid import segment_hits,segment_hits_tile
from .csr_graph import car_restriction,_WAY_TAGS,_NODE_TAGS,selected_way


def varint(data,i):
    value=0
    for shift in range(0,70,7):
        if i>=len(data):raise ValueError('truncated protobuf')
        b=data[i];i+=1;value|=(b&127)<<shift
        if b<128:return value,i
    raise ValueError('oversized varint')


def fields(data):
    i=0
    while i<len(data):
        tag,i=varint(data,i);n,wire=tag>>3,tag&7
        if not n:raise ValueError('invalid protobuf tag')
        if wire==0:value,i=varint(data,i)
        elif wire in (1,5):
            size=8 if wire==1 else 4;value=data[i:i+size];i+=size
            if len(value)!=size:raise ValueError('truncated fixed field')
        elif wire==2:
            size,i=varint(data,i)
            if i+size>len(data):raise ValueError('truncated field')
            value=data[i:i+size];i+=size
        else:raise ValueError('unsupported protobuf wire type')
        yield n,value


def unpack(data):
    if isinstance(data,int):return [data]
    i=0;values=[]
    while i<len(data):v,i=varint(data,i);values.append(v)
    return values


def zig(v):return (v>>1)^-(v&1)
def signed(v):return v-(1<<64) if v>=1<<63 else v

def deltas(values):
    t=0
    for v in values:t+=zig(v);yield t


def groups(data):
    out={}
    for k,v in fields(data):out.setdefault(k,[]).append(v)
    return out


def packed(g,k):return [n for raw in g.get(k,()) for n in unpack(raw)]
def single(g,k,default=None):return g.get(k,[default])[-1]


def primitive(data,kinds=None,needed=None):
    b=groups(data);strings=None
    gran=single(b,17,100);la=signed(single(b,19,0));lo=signed(single(b,20,0))
    def tags(g):return {strings[k]:strings[v] for k,v in zip(packed(g,2),packed(g,3),strict=True)}
    def node(i,a,o,t):return dict(type='node',id=i,lat=(la+gran*a)/1_000_000_000,lon=(lo+gran*o)/1_000_000_000,tags=t)
    def required(i):
        if needed is None:return True
        j=bisect_left(needed,i)
        return j<len(needed) and needed[j]==i
    for raw in b.get(2,()):
        for k,value in fields(raw):
            if k not in (1,2,3,4) or kinds is not None and k not in kinds:continue
            if strings is None:
                strings=[x.decode('utf-8') for n,x in fields(single(b,1,b'')) if n==1]
                node_keys={i for i,t in enumerate(strings) if t in _NODE_TAGS}
                barrier_keys={i for i in node_keys if strings[i]=='barrier'}
            g=groups(value)
            if k==1:
                i=zig(single(g,1));t={k:v for k,v in zip(packed(g,2),packed(g,3),strict=True) if k in node_keys}
                if required(i) or barrier_keys&t.keys():
                    yield node(i,zig(single(g,8)),zig(single(g,9)),{strings[k]:strings[v] for k,v in t.items()})
            elif k==2:
                kv=packed(g,10);pos=0
                for i,a,o in zip(deltas(packed(g,1)),deltas(packed(g,8)),deltas(packed(g,9)),strict=True):
                    keep=required(i);t={}
                    while pos<len(kv) and kv[pos]!=0:
                        if pos+1>=len(kv):raise ValueError('dense tags truncated')
                        if kv[pos] in node_keys:t[kv[pos]]=kv[pos+1]
                        pos+=2
                    if kv:
                        if pos>=len(kv):raise ValueError('dense tags unterminated')
                        pos+=1
                    if keep or barrier_keys&t.keys():yield node(i,a,o,{strings[k]:strings[v] for k,v in t.items()})
                if pos!=len(kv):raise ValueError('extra dense tags')
            elif k==3:
                t=tags(g)
                if selected_way(t) or 'highway' in t:yield dict(type='way',id=signed(single(g,1)),nodes=list(deltas(packed(g,8))),tags={k:v for k,v in t.items() if k in _WAY_TAGS})
            elif k==4:
                t=tags(g)
                if car_restriction(t):
                    members=[dict(type=('node','way','relation')[kind],ref=ref,role=strings[role]) for kind,ref,role in zip(packed(g,10),deltas(packed(g,9)),packed(g,8),strict=True)]
                    yield dict(type='relation',id=signed(single(g,1)),members=members,tags=t)


def elements(path,cancel=None,*,kinds=None,needed=None):
    with open(path,'rb') as f:
        while True:
            size=f.read(4)
            if not size:break
            if len(size)!=4:raise ValueError('truncated PBF header')
            n=struct.unpack('>I',size)[0]
            if not 0<n<=65536:raise ValueError('PBF header size')
            h=groups(f.read(n));length=single(h,3,0)
            if not 0<length<=64*1024*1024:raise ValueError('PBF blob size')
            raw=f.read(length)
            if len(raw)!=length:raise ValueError('truncated PBF blob')
            b=groups(raw)
            if 1 in b:payload=single(b,1)
            elif 3 in b:
                d=zlib.decompressobj();payload=d.decompress(single(b,3),64*1024*1024+1)
                if not d.eof or d.unconsumed_tail or len(payload)!=single(b,2) or len(payload)>64*1024*1024:raise ValueError('invalid PBF compression')
            else:raise ValueError('unsupported PBF blob compression')
            if cancel:cancel()
            if single(h,1)==b'OSMData':yield from primitive(payload,kinds,needed)
            elif single(h,1)==b'OSMHeader':
                required=[x for k,x in fields(payload) if k==4]
                if any(x not in (b'OsmSchema-V0.6',b'DenseNodes') for x in required):raise ValueError('unsupported required PBF feature')


def polygons(path):
    p=Path(path)
    if p.suffix.lower() in ('.json','.geojson'):
        obj=json.loads(p.read_text());shapes=[]
        def visit(g):
            kind=g.get('type')
            if kind=='FeatureCollection':
                for f in g['features']:visit(f)
            elif kind=='Feature':visit(g['geometry'])
            elif kind=='Polygon':shapes.append(g['coordinates'])
            elif kind=='MultiPolygon':shapes.extend(g['coordinates'])
        visit(obj);return tuple(tuple(tuple(tuple(x[:2]) for x in ring) for ring in s) for s in shapes)
    shapes=[];current=None;ring=None
    for line in p.read_text().splitlines()[1:]:
        line=line.strip()
        if line=='END':
            if ring is None:break
            if len(ring)<3:raise ValueError('invalid poly ring')
            if ring[0]!=ring[-1]:ring.append(ring[0])
            current.append(tuple(ring));ring=None
        elif ring is not None:ring.append(tuple(map(float,line.split())))
        else:
            if not line.startswith('!'):current=[];shapes.append(current)
            if current is None:raise ValueError('poly hole without outer ring')
            ring=[]
    return tuple(tuple(s) for s in shapes)


def _inside(p,ring):
    x,y=p;inside=False
    for (a,b),(c,d) in zip(ring,ring[1:]+ring[:1]):
        if (b>y)!=(d>y) and x<(c-a)*(y-b)/(d-b)+a:inside=not inside
    return inside


def covered(bbox,shapes):
    """Strictly contained rectangle; reject every boundary/hole crossing."""
    s,w,n,e=bbox;corners=((w,s),(e,s),(e,n),(w,n))
    for shape in shapes:
        if not shape or any(not ring or max(x[0] for x in ring)-min(x[0] for x in ring)>180 for ring in shape):continue
        if not all(_inside(p,shape[0]) and not any(_inside(p,r) for r in shape[1:]) for p in corners):continue
        if any(segment_hits(a,b,bbox) for r in shape for a,b in zip(r,r[1:]+r[:1])):continue
        return True
    return False


def pack_refs(refs):
    out=bytearray();last=0
    for ref in refs:
        d=ref-last;last=ref;v=(d<<1) if d>=0 else (-d<<1)-1
        while v>=128:out.append((v&127)|128);v>>=7
        out.append(v)
    return bytes(out)


def unpack_refs(data):return list(deltas(unpack(data)))


def compact_coord(v):
    i=round(v*10_000_000)
    return i if i/10_000_000==v else v


def coord(v):return v/10_000_000 if type(v) is int else v


def rows_for(db,table,ids,column='id',cancel=None,columns='*'):
    ids=tuple(ids)
    for i in range(0,len(ids),900):
        if cancel:cancel()
        part=ids[i:i+900]
        yield from db.execute(f'select {columns} from {table} where {column} in ('+','.join('?'*len(part))+')',part)


def read_nodes(db,ids,cancel):
    return {i:dict(type='node',id=i,lat=coord(a),lon=coord(o),tags=json.loads(t) if t else {})
            for i,a,o,t in rows_for(db,'nodes',ids,cancel=cancel)}


def way_element(i,refs,tags):return dict(type='way',id=i,nodes=refs,tags=json.loads(tags))


def extract_tile(db,bbox,cancel=None):
    s,w,n,e=bbox;args=(n,s,e,w)
    query='select id from {} where minlat<=? and maxlat>=? and minlon<=? and maxlon>=?'
    ways={};nodes={}
    cursor=db.execute(query.format('way_boxes'),args)
    while batch:=cursor.fetchmany(128):
        decoded={i:(unpack_refs(r),t) for i,r,t in rows_for(db,'ways',(r[0] for r in batch),cancel=cancel)}
        refs={i for ids,_ in decoded.values() for i in ids}
        found=read_nodes(db,refs-nodes.keys(),cancel)
        found.update((i,nodes[i]) for i in refs&nodes.keys())
        if not refs<=found.keys():raise ValueError('incomplete_extract')
        for i,(ids,t) in decoded.items():
            points=[(found[k]['lon'],found[k]['lat']) for k in ids]
            if not any(w<=x<=e and s<=y<=n for x,y in points) and not any(segment_hits_tile(a,b,bbox) for a,b in zip(points,points[1:])):continue
            ways[i]=way_element(i,ids,t)
            nodes.update((k,found[k]) for k in ids)
    rel_ids={r for _,r in rows_for(db,'members',ways,'way',cancel)}
    relations={i:json.loads(t) for i,t in rows_for(db,'rels',rel_ids,cancel=cancel)}
    if rel_ids!=relations.keys():raise ValueError('incomplete_restriction_members')
    member_ways={m['ref'] for r in relations.values() for m in r['members'] if m['type']=='way'}
    for i,r,t in rows_for(db,'ways',member_ways-ways.keys(),cancel=cancel):
        ways[i]=way_element(i,unpack_refs(r),t)
    if not member_ways<=ways.keys() or any(not ways[i]['nodes'] for i in member_ways):raise ValueError('incomplete_restriction_members')
    refs={i for way in ways.values() for i in way['nodes']}
    refs.update(m['ref'] for r in relations.values() for m in r['members'] if m['type']=='node')
    nodes.update(read_nodes(db,refs-nodes.keys(),cancel))
    if not refs<=nodes.keys():raise ValueError('incomplete_restriction_members')
    barriers=read_nodes(db,(i for i, in db.execute(query.format('barrier_boxes'),args) if i not in nodes),cancel)
    nodes.update((i,x) for i,x in barriers.items() if s<=x['lat']<=n and w<=x['lon']<=e)
    return tuple(nodes.values())+tuple(ways.values())+tuple(relations.values())


class PBFIndex:
    SCHEMA=7
    _lock=Lock()
    _building=set()
    _retry={}
    def __init__(self,pbf,index):
        self.pbf=Path(pbf);self.index=Path(index);self.pbf.stat()
        stem=self.pbf.name.removesuffix('.osm.pbf').removesuffix('.pbf')
        names=(stem,stem.removesuffix('-latest'))
        coverage=next((self.pbf.with_name(n+ext) for n in names for ext in ('.geojson','.poly','.json') if self.pbf.with_name(n+ext).is_file()),None)
        if not coverage:raise ValueError('PBF coverage sidecar missing')
        self.coverage=Path(coverage);self._coverage_digest=None;self._coverage_stat=None;self._cancel=Event()
        self._refresh_coverage()
    def _refresh_coverage(self):
        st=self.coverage.stat();signature=(st.st_mtime_ns,st.st_ctime_ns,st.st_size)
        if signature!=self._coverage_stat:
            digest=sha256(self.coverage.read_bytes()).hexdigest()
            shapes=polygons(self.coverage)
            self.shapes=shapes;self._coverage_digest=digest;self._coverage_stat=signature;self._coverage_cache={}
    def close(self):self._cancel.set()
    def _check(self):
        if self._cancel.is_set():raise InterruptedError('PBF indexing cancelled')
    def start(self):
        """One background build per index, independent of routing cancellation."""
        if self._cancel.is_set() or self.ready():return
        key=str(self.index.resolve())
        with self._lock:
            if key in self._building or monotonic()<self._retry.get(key,0):return
            self._building.add(key)
        def run():
            try:self.build(self._check)
            except InterruptedError:pass
            except Exception:
                if self._cancel.is_set():return
                logging.getLogger(__name__).warning('PBF index build failed; using Overpass')
                with self._lock:self._retry[key]=monotonic()+300
            finally:
                with self._lock:self._building.discard(key)
        Thread(target=run,name='meetup-pbf-index',daemon=True).start()
    @property
    def version(self):
        self._refresh_coverage();st=self.pbf.stat()
        identity=(self.SCHEMA,str(self.pbf.resolve()),st.st_size,st.st_mtime_ns,self._coverage_digest)
        cached=getattr(self,'_version_cache',None)
        if cached is None or cached[0]!=identity:
            cached=(identity,sha256(canonical(identity)).hexdigest());self._version_cache=cached
        return cached[1]
    def covers(self,bbox):
        self._refresh_coverage();cache=self._coverage_cache
        if bbox not in cache:
            if len(cache)>=4096:cache.clear()
            cache[bbox]=covered(bbox,self.shapes)
        return cache[bbox]
    def status(self):
        with self._lock:
            if str(self.index.resolve()) in self._building:return 'building'
        return 'ready' if self.ready() else 'pending'
    def ready(self):
        try:
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:return db.execute('select version from meta').fetchone()==(self.version,)
        except sqlite3.Error:return False
    def build(self,cancel=None):
        version=self.version
        if self.ready():return
        self.index.parent.mkdir(parents=True,exist_ok=True);fd,name=tempfile.mkstemp(suffix='.sqlite',dir=self.index.parent);os.close(fd)
        try:
            with closing(sqlite3.connect(name)) as db:
                if cancel:
                    def progress():
                        try:cancel();return 0
                        except Exception:return 1
                    db.set_progress_handler(progress,10000)
                db.executescript('''pragma journal_mode=off;pragma synchronous=off;pragma cache_size=-65536;pragma temp_store=file;
                  create table nodes(id integer primary key,lat,lon,tags text);
                  create table ways(id integer primary key,refs blob,tags text);
                  create table rels(id integer primary key,data text);
                  create table members(way integer,rel integer);
                  create table meta(version text);
                  create table incomplete(way integer primary key);
                  create virtual table way_boxes using rtree(id,minlat,maxlat,minlon,maxlon);
                  create virtual table barrier_boxes using rtree(id,minlat,maxlat,minlon,maxlon);
                  create temp table needed(id integer primary key);''')
                ways=[];needed=[];rels=[];members=[]
                def flush():
                    db.executemany('insert into ways values(?,?,?)',ways);ways.clear()
                    db.executemany('insert or ignore into needed values(?)',needed);needed.clear()
                    db.executemany('insert into rels values(?,?)',rels);rels.clear()
                    db.executemany('insert into members values(?,?)',members);members.clear()
                for i,x in enumerate(elements(self.pbf,cancel,kinds={3,4})):
                    if cancel and i%4096==0:cancel()
                    k=x['id']
                    if x['type']=='way':
                        ways.append((k,pack_refs(x['nodes']),canonical(x['tags']).decode()))
                        needed.extend((n,) for n in x['nodes'])
                    else:
                        rels.append((k,canonical(x).decode()))
                        members.extend((m['ref'],k) for m in x['members'] if m['type']=='way')
                        needed.extend((m['ref'],) for m in x['members'] if m['type']=='node')
                    if len(ways)+len(rels)>=4096 or len(needed)>=16384:flush()
                flush()
                db.execute('create index members_way on members(way)')
                needed_ids=array('q',(i for i, in db.execute('select id from needed order by id')))
                db.execute('drop table needed')
                nodes=[];barriers=[]
                def store():
                    db.executemany('insert into nodes values(?,?,?,?)',nodes);nodes.clear()
                    db.executemany('insert into barrier_boxes values(?,?,?,?,?)',barriers);barriers.clear()
                for x in elements(self.pbf,cancel,kinds={1,2},needed=needed_ids):
                    k,a,o,t=x['id'],x['lat'],x['lon'],x['tags']
                    nodes.append((k,compact_coord(a),compact_coord(o),canonical(t).decode() if t else None))
                    if 'barrier' in t:barriers.append((k,a,a,o,o))
                    if len(nodes)>=8192:store()
                store();del needed_ids
                cursor=db.execute('select id,refs,tags from ways')
                while batch:=cursor.fetchmany(128):
                    if cancel:cancel()
                    decoded=[(i,set(unpack_refs(r))) for i,r,t in batch if selected_way(json.loads(t))]
                    found={i:(coord(a),coord(o)) for i,a,o in rows_for(db,'nodes',{n for _,refs in decoded for n in refs},cancel=cancel,columns='id,lat,lon')}
                    good=[];bad=[]
                    for i,refs in decoded:
                        if not refs:continue
                        if not refs<=found.keys():bad.append((i,));continue
                        lats,lons=zip(*(found[n] for n in refs))
                        w,e=min(lons),max(lons)
                        if e-w>180:w,e=-180.,180.
                        good.append((i,min(lats),max(lats),w,e))
                    db.executemany('insert into way_boxes values(?,?,?,?,?)',good)
                    db.executemany('insert into incomplete values(?)',bad)
                db.execute('insert into meta values(?)',(version,));db.commit()
            if cancel:cancel()
            if self.version!=version:raise ValueError('PBF changed during indexing')
            os.replace(name,self.index)
        finally:
            if os.path.exists(name):os.unlink(name)
    def tile_many(self,bboxes,cancel=None,*,build=False):
        if build:self.build(cancel)
        version=self.version
        try:
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                if db.execute('select version from meta').fetchone()!=(version,):raise ValueError('PBF index pending')
                if db.execute('select 1 from incomplete limit 1').fetchone():raise ValueError('incomplete_extract')
                for bbox in bboxes:
                    if cancel:cancel()
                    if not self.covers(bbox):yield bbox,None,version;continue
                    try:row=extract_tile(db,bbox,cancel)
                    except ValueError as exc:row=exc
                    if self.version!=version:raise ValueError('PBF changed during tile read')
                    yield bbox,row,version
        except sqlite3.Error as e:raise ValueError('PBF index unavailable') from e

    def tile(self,bbox,cancel=None,*,build=True):
        for _,row,_ in self.tile_many((bbox,),cancel,build=build):
            if isinstance(row,ValueError):raise row
            if row is None:raise ValueError('outside PBF coverage')
            yield from row
