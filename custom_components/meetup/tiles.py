"""Clean-slate raw tile store and one provider-independent tile interface."""
from dataclasses import dataclass,field
from pathlib import Path
from threading import RLock
from weakref import WeakKeyDictionary
from hashlib import sha256
import gzip,json,os,tempfile,time
from .tile_grid import CACHE_SCHEMA,tile_bbox,tile_clusters,rectangle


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
    h=sha256((CACHE_SCHEMA+'-normalized-graph-v2').encode())
    for key,record in sorted(records.items()):
        h.update(record.fingerprint)
    return h.digest()


class TileProvider:
    def __init__(self,disk,overpass=None,pbf=None,ttl=7*86400):
        self.disk=disk;self.overpass=overpass;self.pbf=pbf;self.ttl=ttl;self.repair_after={};self.batch_limit=12
    def blocked_budget(self):
        budget=getattr(self.overpass,'budget',None)
        try:return budget.blocked() if budget else {}
        except (OSError,ValueError):return {}

    def pbf_current(self,record):
        try:return bool(self.pbf and record.source_version==self.pbf.version and self.pbf.covers(tile_bbox(record.key)))
        except (OSError,ValueError):return False

    def current(self,record):
        return self.pbf_current(record) if record.source=='pbf' else time.time()-record.fetched<=self.ttl

    def _local(self,key,*,cache_only=False,cancel=None):
        if cancel:cancel()
        old=self.disk.read(key)
        # A local PBF is a data source, not a routing policy. Its coverage
        # and version determine only whether it can supply this raw tile.
        if old and old.source=='pbf':
            if self.pbf_current(old):return old,None
            old=None
        if old and old.source_version=='conflict-repair' and self.current(old):return old,None
        if self.pbf:
            try:
                if not self.pbf.covers(tile_bbox(key)):raise ValueError('outside PBF coverage')
                if self.pbf.ready():
                    version=self.pbf.version
                    rec=TileRecord(key,tuple(self.pbf.tile(tile_bbox(key),cancel=cancel,build=False)),time.time(),'pbf',version)
                    if self.pbf.version!=version:raise ValueError('PBF changed during tile read')
                    self.disk.write(rec);return rec,None
                if not cache_only:self.pbf.start()
            except (OSError,ValueError):pass
        if cache_only or not self.overpass or old and self.current(old):return old,None
        return None,old

    def get(self,key,*,cache_only=False,cancel=None):
        _,record,error=self.get_many((key,),cache_only=cache_only,cancel=cancel)[0]
        if record is None and error:raise ValueError(error)
        return record

    def _remote(self,keys,*,cancel=None,deadline=None,version='',retry=False):
        if deadline is not None and time.monotonic()>=deadline:raise ValueError('map_time_limit')
        keys=tuple(keys)
        extras=tuple(k for k in rectangle(keys) if k not in keys and not self.disk.path(k).exists())
        data=self.overpass.fetch_batch(keys+extras,cancel=cancel,deadline=deadline,retry=retry)
        fetched=time.time();records=[]
        for key in keys:
            record=TileRecord(key,tuple(data[key]),fetched,'overpass',version)
            self.disk.write(record);records.append(record)
        for key in extras:
            # Recheck under the shared lock: another provider may have written it.
            with self.disk.lock:
                if not self.disk.path(key).exists():
                    try:self.disk.write(TileRecord(key,tuple(data[key]),fetched,'overpass'))
                    except OSError:pass # speculative cache fill must not discard requested results
        return records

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
        groups=list(tile_clusters(missing,self.batch_limit))
        workers=min(len(groups),self.overpass.parallelism)
        def load(group,split=True):
            if cancel:cancel()
            if self.batch_limit==1 and len(group)>1:
                return [row for key in group for row in load((key,),False)]
            try:return [(r.key,r,None) for r in self._remote(group,cancel=cancel,deadline=deadline,retry=not split)]
            except (OSError,ValueError) as exc:
                reason=str(exc)
                if reason=='batch_transport_error' and len(group)>1:
                    # Ambiguous batch failure: probe the legacy singleton path
                    # instead of cooling every mirror before testing small queries.
                    self.batch_limit=1
                    return load(group,False)
                if reason=='response_limit' and split and len(group)>1:
                    # Carry a smaller request size into the next refresh if the
                    # current deadline leaves too little time for both halves.
                    if deadline is not None and deadline-time.monotonic()<getattr(self.overpass,'timeout',18)+4:
                        self.batch_limit=min(self.batch_limit,max(1,(len(rectangle(group))+1)//2))
                    axis=max(range(2),key=lambda j:max(k[j] for k in group)-min(k[j] for k in group))
                    ordered=sorted(group,key=lambda k:k[axis]);mid=len(ordered)//2
                    return load(ordered[:mid],False)+load(ordered[mid:],False)
                return [(k,missing[k],None if missing[k] is not None else reason) for k in group]
        if workers>1:
            with ThreadPoolExecutor(max_workers=workers) as pool:
                rows.update((row[0],row) for batch in pool.map(load,groups) for row in batch)
        else:
            rows.update((row[0],row) for group in groups for row in load(group))
        for group in groups:
            busy=tuple(k for k in group if rows[k][2]=='overpass_busy')
            if busy:rows.update((row[0],row) for row in load(busy))
        return tuple(rows[k] for k in keys)

    def repair_many(self,keys,*,cache_only=False,cancel=None,deadline=None):
        if cache_only or not self.overpass:return []
        now=time.monotonic();records=[]
        for group in tile_clusters(k for k in keys if now>=self.repair_after.get(k,0)):
            if deadline is not None and time.monotonic()>=deadline:break
            if self.blocked_budget():break
            try:records.extend(self._remote(group,cancel=cancel,deadline=deadline,version='conflict-repair'))
            except (OSError,ValueError) as exc:
                if str(exc) in ('request_budget','download_budget','map_time_limit'):break
            for key in group:self.repair_after[key]=now+300
        return records

    def repair(self,key,*,cache_only=False,cancel=None):
        return next(iter(self.repair_many((key,),cache_only=cache_only,cancel=cancel)),None)
