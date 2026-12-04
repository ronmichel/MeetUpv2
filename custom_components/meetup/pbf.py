"""Streaming OSM PBF decoder and optional full-way SQLite tile source.

The index is only an acquisition accelerator. Unsupported blob encodings
or incomplete coverage fail closed and allow Overpass fallback.
"""
from pathlib import Path
from hashlib import sha256
import json,os,sqlite3,struct,zlib,tempfile,logging
from threading import Lock,Thread,Event
from contextlib import closing
from time import monotonic
from .tiles import canonical
from .csr_graph import car_restriction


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


def primitive(data,kinds=None):
    b=groups(data);strings=[x.decode('utf-8') for k,x in fields(single(b,1,b'')) if k==1];gran=single(b,17,100);la=signed(single(b,19,0));lo=signed(single(b,20,0))
    def tags(g):return {strings[k]:strings[v] for k,v in zip(packed(g,2),packed(g,3),strict=True)}
    def node(i,a,o,t):return dict(type='node',id=i,lat=(la+gran*a)*1e-9,lon=(lo+gran*o)*1e-9,tags=t)
    for raw in b.get(2,()):
        for k,value in fields(raw):
            if kinds is not None and k not in kinds:continue
            g=groups(value)
            if k==1:yield node(zig(single(g,1)),zig(single(g,8)),zig(single(g,9)),tags(g))
            elif k==2:
                kv=packed(g,10);pos=0
                for i,a,o in zip(deltas(packed(g,1)),deltas(packed(g,8)),deltas(packed(g,9)),strict=True):
                    t={}
                    while pos<len(kv) and kv[pos]!=0:
                        if pos+1>=len(kv):raise ValueError('dense tags truncated')
                        t[strings[kv[pos]]]=strings[kv[pos+1]];pos+=2
                    if kv:
                        if pos>=len(kv):raise ValueError('dense tags unterminated')
                        pos+=1
                    yield node(i,a,o,t)
            elif k==3:
                t=tags(g)
                if 'highway' in t or 'barrier' in t:yield dict(type='way',id=signed(single(g,1)),nodes=list(deltas(packed(g,8))),tags=t)
            elif k==4:
                t=tags(g)
                if car_restriction(t):
                    members=[dict(type=('node','way','relation')[kind],ref=ref,role=strings[role]) for kind,ref,role in zip(packed(g,10),deltas(packed(g,9)),packed(g,8),strict=True)]
                    yield dict(type='relation',id=signed(single(g,1)),members=members,tags=t)


def elements(path,cancel=None,*,kinds=None):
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
            if single(h,1)==b'OSMData':yield from primitive(payload,kinds)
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


def covered(bbox,shapes):
    """Strictly contained rectangle; reject every boundary/hole crossing."""
    s,w,n,e=bbox;corners=((w,s),(e,s),(e,n),(w,n))
    for shape in shapes:
        if not shape or any(not ring or max(x[0] for x in ring)-min(x[0] for x in ring)>180 for ring in shape):continue
        if not all(_inside(p,shape[0]) and not any(_inside(p,r) for r in shape[1:]) for p in corners):continue
        if any(segment_hits(a,b,bbox) for r in shape for a,b in zip(r,r[1:]+r[:1])):continue
        return True
    return False


class PBFIndex:
    SCHEMA=4
    _lock=Lock()
    _building=set()
    _retry={}
    def __init__(self,pbf,index,coverage=None):
        self.pbf=Path(pbf);self.index=Path(index);self.pbf.stat()
        if not coverage:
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
            self.shapes=shapes;self._coverage_digest=digest;self._coverage_stat=signature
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
        return sha256(canonical([self.SCHEMA,str(self.pbf.resolve()),st.st_size,st.st_mtime_ns,self._coverage_digest])).hexdigest()
    def covers(self,bbox):
        self._refresh_coverage();return covered(bbox,self.shapes)
    def status(self):
        with self._lock:
            if str(self.index.resolve()) in self._building:return 'building'
        return 'ready' if self.ready() else 'pending'
    def ready(self):
        try:
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro',uri=True)) as db:return db.execute('select version from meta').fetchone()==(self.version,)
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
                db.executescript('''pragma journal_mode=off;pragma synchronous=off;pragma cache_size=-65536;
                  create table nodes(id integer primary key,lat real,lon real,data text);
                  create table ways(id integer primary key,data text);
                  create table refs(node integer,way integer,seq integer);
                  create table rels(id integer primary key,data text);
                  create table members(way integer,rel integer);
                  create table meta(version text);
                  create table incomplete(way integer primary key);
                  create virtual table incomplete_space using rtree(id,minlat,maxlat,minlon,maxlon);
                  create virtual table way_boxes using rtree(id,minlat,maxlat,minlon,maxlon);''')
                # Pass 1: retain routing ways/relations and their node IDs only.
                ways=[];refs=[];rels=[];members=[]
                def flush():
                    db.executemany('insert into ways values(?,?)',ways);ways.clear()
                    db.executemany('insert into refs values(?,?,?)',refs);refs.clear()
                    db.executemany('insert into rels values(?,?)',rels);rels.clear()
                    db.executemany('insert into members values(?,?)',members);members.clear()
                for i,x in enumerate(elements(self.pbf,cancel,kinds={3,4})):
                    if cancel and i%4096==0:cancel()
                    data=canonical(x).decode();k=x['id']
                    if x['type']=='way':
                        ways.append((k,data));refs.extend((n,k,j) for j,n in enumerate(x['nodes']))
                    elif x['type']=='relation':
                        rels.append((k,data));members.extend((m['ref'],k) for m in x['members'] if m['type']=='way')
                    if len(ways)+len(rels)>=512 or len(refs)>=50000:flush()
                flush()
                db.executescript('create index refs_node on refs(node);create index refs_way on refs(way,seq);create index members_way on members(way);create index members_rel on members(rel);')
                # Pass 2: filter in small batches using the reference index.
                # No temporary database of all POIs and building nodes.
                def store(batch):
                    if not batch:return
                    ids=tuple(x['id'] for x in batch)
                    used={n for (n,) in db.execute('select distinct node from refs where node in ('+','.join('?'*len(ids))+')',ids)}
                    db.executemany('insert into nodes values(?,?,?,?)',((x['id'],x['lat'],x['lon'],canonical(x).decode()) for x in batch if x['id'] in used or 'barrier' in x.get('tags',{})))
                batch=[]
                for x in elements(self.pbf,cancel,kinds={1,2}):
                    batch.append(x)
                    if len(batch)>=900:store(batch);batch.clear()
                store(batch)
                db.execute('create index nodes_coord on nodes(lat,lon)')
                db.execute('insert into way_boxes select refs.way,min(lat),max(lat),case when max(lon)-min(lon)>180 then -180 else min(lon) end,case when max(lon)-min(lon)>180 then 180 else max(lon) end from refs join nodes on nodes.id=refs.node group by refs.way')
                db.execute('insert into incomplete select distinct refs.way from refs left join nodes on nodes.id=refs.node where nodes.id is null')
                # Missing coordinates cannot bound a segment: the safe extent is global.
                db.execute('insert into incomplete_space select way,-90,90,-180,180 from incomplete')
                db.execute('insert into meta values(?)',(version,));db.commit()
            if cancel:cancel()
            if self.version!=version:raise ValueError('PBF changed during indexing')
            os.replace(name,self.index)
        finally:
            if os.path.exists(name):os.unlink(name)
    def tile(self,bbox,cancel=None,*,build=True):
        if not self.covers(bbox):raise ValueError('outside PBF coverage')
        try:
            if build:self.build(cancel)
            elif not self.ready():raise ValueError('PBF index pending')
            s,w,n,e=bbox
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro',uri=True)) as db:
                if db.execute('select 1 from incomplete_space where minlat<=? and maxlat>=? and minlon<=? and maxlon>=? limit 1',(n,s,e,w)).fetchone():raise ValueError('incomplete_extract')
                db.execute('create temp table selected(id integer primary key)')
                # R-tree candidates include crossing ways even when neither
                # endpoint lies inside; test each original OSM segment.
                db.execute('insert or ignore into selected select id from way_boxes where minlat<=? and maxlat>=? and minlon<=? and maxlon>=?',(n,s,e,w))
                keep=set();prev=None;previous=None
                for j,(wid,lon,lat) in enumerate(db.execute('select refs.way,nodes.lon,nodes.lat from selected join refs on selected.id=refs.way left join nodes on nodes.id=refs.node order by refs.way,refs.seq')):
                    if cancel and j%4096==0:cancel()
                    if wid!=previous:prev=None;previous=wid
                    if lon is None:
                        keep.add(wid);prev=None;continue
                    point=(lon,lat)
                    if w<=lon<=e and s<=lat<=n or prev is not None and (abs(prev[0]-lon)>180 or segment_hits(prev,point,bbox)):keep.add(wid)
                    prev=point
                db.executemany('delete from selected where id=?',[(wid,) for (wid,) in db.execute('select id from selected') if wid not in keep])
                rels=[json.loads(r[0]) for r in db.execute('select distinct rels.data from rels join members on rels.id=members.rel join selected on selected.id=members.way')]
                db.executemany('insert or ignore into selected values(?)',((m['ref'],) for r in rels for m in r['members'] if m['type']=='way'))
                if db.execute('select 1 from selected left join ways on ways.id=selected.id where ways.id is null limit 1').fetchone():raise ValueError('incomplete_restriction_members')
                if cancel:cancel()
                # Also retain standalone barriers inside the tile.
                for (data,) in db.execute('select nodes.data from nodes where id in (select node from refs join selected on selected.id=refs.way) or (lat>=? and lat<=? and lon>=? and lon<=?)',(s,n,w,e)):yield json.loads(data)
                for (data,) in db.execute('select ways.data from ways join selected on selected.id=ways.id'):yield json.loads(data)
                yield from rels
        except sqlite3.Error as e:raise ValueError('PBF index unavailable') from e
