"""Clean-slate raw tile store and one provider-independent tile interface."""
from dataclasses import dataclass,field
from pathlib import Path
from threading import RLock
from weakref import WeakKeyDictionary
from hashlib import sha256
import gzip,json,os,tempfile,time
from .tile_grid import CACHE_SCHEMA,tile_bbox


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
        object.__setattr__(self,'fingerprint',sha256(canonical([self.key,self.elements])).digest())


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
    def get(self,key,*,cache_only=False,cancel=None,parallel=False,deadline=None):
        if cancel:cancel()
        old=self.disk.read(key)
        # A local PBF is a data source, not a routing policy. Its coverage
        # and version determine only whether it can supply this raw tile.
        if old and old.source=='pbf':
            try:
                if not self.pbf or old.source_version!=self.pbf.version or not self.pbf.covers(tile_bbox(key)):old=None
            except (OSError,ValueError):old=None
        if old and old.source_version=='conflict-repair' and time.time()-old.fetched<=self.ttl:return old
        if self.pbf:
            try:
                if not self.pbf.covers(tile_bbox(key)):raise ValueError('outside PBF coverage')
                if old and old.source=='pbf':return old
                if self.pbf.ready():
                    version=self.pbf.version
                    rec=TileRecord(key,tuple(self.pbf.tile(tile_bbox(key),cancel=cancel,build=False)),time.time(),'pbf',version)
                    if self.pbf.version!=version:raise ValueError('PBF changed during tile read')
                    self.disk.write(rec);return rec
                if not cache_only:self.pbf.start()
            except (OSError,ValueError):pass
        if old and (cache_only or time.time()-old.fetched<=self.ttl):return old
        if cache_only or not self.overpass:return old
        try:
            kwargs={'parallel':True} if parallel else {}
            if deadline is not None and hasattr(self.overpass,'parallelism'):kwargs['deadline']=deadline
            rec=TileRecord(key,tuple(self.overpass.tile(tile_bbox(key),cancel=cancel,**kwargs)),time.time(),'overpass')
            self.disk.write(rec);return rec
        except (OSError,ValueError):
            if old:return old
            raise

    def get_many(self,keys,*,cache_only=False,cancel=None,deadline=None):
        keys=tuple(dict.fromkeys(keys))
        # Keep local PBF reads serial; only independent remote tiles need threads.
        workers=min(len(keys),getattr(self.overpass,'parallelism',1)) if not cache_only and not self.pbf else 1
        def load(key,parallel=None):
            if cancel:cancel()
            if deadline is not None and time.monotonic()>=deadline:return key,None,'map_time_limit'
            try:
                kwargs={'parallel':True} if (workers>1 if parallel is None else parallel) else {}
                if deadline is not None:kwargs['deadline']=deadline
                return key,self.get(key,cache_only=cache_only,cancel=cancel,**kwargs),None
            except (OSError,ValueError) as exc:return key,None,str(exc)
        if workers<=1:return tuple(map(load,keys))
        from concurrent.futures import ThreadPoolExecutor
        with ThreadPoolExecutor(max_workers=workers) as pool:rows=tuple(pool.map(load,keys))
        # If a peer went into cooldown mid-batch, its queued tiles may
        # have found the other host busy. Retry those once serially after
        # the in-flight reservation is released, within the same deadline.
        return tuple(load(k,False) if error=='overpass_busy' else (k,r,error) for k,r,error in rows)

    def repair(self,key,*,cache_only=False,cancel=None):
        if cache_only or not self.overpass or time.monotonic()<self.repair_after.get(key,0):return None
        self.repair_after[key]=time.monotonic()+300
        try:
            rec=TileRecord(key,tuple(self.overpass.tile(tile_bbox(key),cancel=cancel)),time.time(),'overpass','conflict-repair')
            self.disk.write(rec);return rec
        except (OSError,ValueError):return None
