"""Clean-slate raw tile store and one provider-independent tile interface."""
from dataclasses import dataclass,field
from pathlib import Path
from threading import RLock
from weakref import WeakKeyDictionary
from hashlib import sha256
import gzip,json,os,tempfile,time
from .tile_grid import CACHE_SCHEMA,tile_bbox,tile_clusters


def atomic_write(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    fd,name=tempfile.mkstemp(prefix='.'+path.name+'-',dir=path.parent)
    try:
        with os.fdopen(fd,'wb') as f:f.write(data);f.flush();os.fsync(f.fileno())
        os.replace(name,path)
    finally:
        if os.path.exists(name):os.unlink(name)


def canonical(value):return json.dumps(value,ensure_ascii=True,sort_keys=True,separators=(',',':'),allow_nan=False).encode()


@dataclass(frozen=True)
class TileRecord:
    key:tuple
    elements:tuple
    fetched:float
    source:str
    source_version:str=''
    fingerprint:bytes=field(init=False,repr=False,compare=False)
    def __post_init__(self):
        object.__setattr__(self,'fingerprint',sha256(canonical([self.key,sorted(self.elements,key=lambda e:(e.get('type',''),e.get('id',0)))])).digest())


class TileDisk:
    _shared={}
    def __init__(self,root,max_mib=256):
        self.root=Path(root)/CACHE_SCHEMA;self.max_bytes=int(max_mib*1024*1024)
        self.lock,self.active=self._shared.setdefault(str(self.root.resolve()),(RLock(),WeakKeyDictionary()))
    def protect(self,keys):
        with self.lock:
            keys=frozenset(keys);removed=self.active.get(self,frozenset())-keys;self.active[self]=keys
            if removed:self.prune()
    def prune(self,extra=()):
        with self.lock:
            protected=set(extra).union(*self.active.values());limit=min([self.max_bytes]+[disk.max_bytes for disk in self.active])
            paths=[];total=0
            for path in self.root.glob('*.json.gz'):
                try:
                    st=path.stat();key=tuple(map(int,path.name.removesuffix('.json.gz').split('_')))
                    total+=st.st_size
                    if key not in protected:paths.append((st.st_mtime_ns,path,st.st_size))
                except (OSError,ValueError):continue
            for _,path,size in sorted(paths):
                if total<=limit:break
                try:path.unlink();total-=size
                except OSError:pass
    def path(self,key):return self.root/f'{key[0]}_{key[1]}.json.gz'
    def read(self,key):
        try:
            with self.lock:
                with gzip.open(self.path(key),'rb') as f:raw=f.read(256*1024*1024+1)
                if len(raw)>256*1024*1024:return None
                data=json.loads(raw)
                try:os.utime(self.path(key),None)
                except OSError:pass
            if data['schema']!=CACHE_SCHEMA or tuple(data['key'])!=tuple(key):return None
            return TileRecord(tuple(key),tuple(data['elements']),float(data['fetched']),data['source'],data.get('source_version',''))
        except (OSError,ValueError,TypeError,KeyError,EOFError):return None
    def write(self,record):
        data=dict(schema=CACHE_SCHEMA,key=record.key,elements=record.elements,fetched=record.fetched,source=record.source,source_version=record.source_version)
        with self.lock:
            atomic_write(self.path(record.key),gzip.compress(canonical(data),compresslevel=1,mtime=0));self.prune((record.key,))
    def clear(self):
        import shutil
        with self.lock:
            if self.root.is_dir():shutil.rmtree(self.root)


def records_key(records):
    h=sha256(CACHE_SCHEMA.encode())
    for key,record in sorted(records.items()):
        h.update(record.fingerprint)
    return h.digest()


class TileProvider:
    def __init__(self,disk,overpass=None,pbf=None,ttl=7*86400):
        self.disk=disk;self.overpass=overpass;self.pbf=pbf;self.ttl=ttl;self.repair_after={}
    def _local(self,key,*,cache_only=False,cancel=None):
        if cancel:cancel()
        old=self.disk.read(key)
        # A local PBF is a data source, not a routing policy. Its coverage
        # and version determine only whether it can supply this raw tile.
        if old and old.source=='pbf':
            try:
                if not self.pbf or old.source_version!=self.pbf.version or not self.pbf.covers(tile_bbox(key)):old=None
            except (OSError,ValueError):old=None
        if old and old.source_version=='conflict-repair' and time.time()-old.fetched<=self.ttl:return old,None
        if self.pbf:
            try:
                if not self.pbf.covers(tile_bbox(key)):raise ValueError('outside PBF coverage')
                if old and old.source=='pbf':return old,None
                if self.pbf.ready():
                    version=self.pbf.version
                    rec=TileRecord(key,tuple(self.pbf.tile(tile_bbox(key),cancel=cancel,build=False)),time.time(),'pbf',version)
                    if self.pbf.version!=version:raise ValueError('PBF changed during tile read')
                    self.disk.write(rec);return rec,None
                if not cache_only:self.pbf.start()
            except (OSError,ValueError):pass
        if old and (cache_only or time.time()-old.fetched<=self.ttl):return old,None
        if cache_only or not self.overpass:return old,None
        return None,old

    def get(self,key,*,cache_only=False,cancel=None):
        _,record,error=self.get_many((key,),cache_only=cache_only,cancel=cancel)[0]
        if record is None and error:raise ValueError(error)
        return record

    def get_many(self,keys,*,cache_only=False,cancel=None,deadline=None):
        from concurrent.futures import ThreadPoolExecutor
        keys=tuple(dict.fromkeys(keys));rows={};missing={}
        for key in keys:
            try:record,old=self._local(key,cache_only=cache_only,cancel=cancel)
            except (OSError,ValueError) as exc:
                rows[key]=(key,None,str(exc));continue
            if record is not None or cache_only or not self.overpass:rows[key]=(key,record,None)
            else:missing[key]=old
        if not missing:return tuple(rows[k] for k in keys)
        groups=list(tile_clusters(missing))
        workers=min(len(groups),getattr(self.overpass,'parallelism',1))
        def load(group,parallel=False,split=True):
            if cancel:cancel()
            try:
                if deadline is not None and time.monotonic()>=deadline:raise ValueError('map_time_limit')
                if hasattr(self.overpass,'fetch_batch'):
                    data=self.overpass.fetch_batch(group,cancel=cancel,parallel=parallel,deadline=deadline)
                else:
                    data={k:tuple(self.overpass.tile(tile_bbox(k),cancel=cancel)) for k in group}
                fetched=time.time();result=[]
                for k in group:
                    record=TileRecord(k,tuple(data[k]),fetched,'overpass')
                    self.disk.write(record);result.append((k,record,None))
                return result
            except (OSError,ValueError) as exc:
                reason=str(exc)
                if reason=='response_limit' and split and len(group)>1:
                    axis=max(range(2),key=lambda j:max(k[j] for k in group)-min(k[j] for k in group))
                    ordered=sorted(group,key=lambda k:k[axis]);mid=len(ordered)//2
                    return load(ordered[:mid],parallel,False)+load(ordered[mid:],parallel,False)
                return [(k,missing[k],None if missing[k] is not None else reason) for k in group]
        if workers>1:
            with ThreadPoolExecutor(max_workers=workers) as pool:
                batches=list(pool.map(lambda group:load(group,True),groups))
        else:batches=[load(group) for group in groups]
        for batch in batches:
            for k,record,error in batch:rows[k]=(k,record,error)
        for group in groups:
            busy=tuple(k for k in group if rows[k][2]=='overpass_busy')
            if busy:
                for k,record,error in load(busy):rows[k]=(k,record,error)
        return tuple(rows[k] for k in keys)

    def repair(self,key,*,cache_only=False,cancel=None):
        if cache_only or not self.overpass or time.monotonic()<self.repair_after.get(key,0):return None
        self.repair_after[key]=time.monotonic()+300
        try:
            data=self.overpass.fetch_batch((key,),cancel=cancel)[key] if hasattr(self.overpass,'fetch_batch') else self.overpass.tile(tile_bbox(key),cancel=cancel)
            rec=TileRecord(key,tuple(data),time.time(),'overpass','conflict-repair')
            self.disk.write(rec);return rec
        except (OSError,ValueError):return None
