"""Clean-slate raw tile store and one provider-independent tile interface."""
from dataclasses import dataclass,field
from contextlib import closing
from contextvars import copy_context
from .flightlog import active,record as event,traced,error_code
from pathlib import Path
from threading import RLock
from weakref import WeakKeyDictionary
from hashlib import sha256
import gzip,json,os,tempfile,time,logging
from itertools import takewhile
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
        object.__setattr__(self,'elements',tuple(sorted(self.elements,key=lambda e:(e['type'],e['id']))))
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
    def write(self,record,*,prune=True):
        data=dict(schema=CACHE_SCHEMA,key=record.key,elements=record.elements,fetched=record.fetched,source=record.source,source_version=record.source_version)
        with self.lock:
            atomic_write(self.path(record.key),gzip.compress(canonical(data),compresslevel=1,mtime=0))
            if prune:self.prune((record.key,))
    def clear(self):
        import shutil
        with self.lock:
            if self.root.is_dir():shutil.rmtree(self.root)


def records_key(records):
    h=sha256(CACHE_SCHEMA.encode())
    for key,record in sorted(records.items()):
        h.update(record.fingerprint)
    return h.digest()


_LOGGER=logging.getLogger(__name__)


class TileProvider:
    def __init__(self,disk,overpass=None,pbf=None,ttl=7*86400):
        self.disk=disk;self.overpass=overpass;self.pbf=pbf;self.ttl=ttl;self.repair_after={}
    def pbf_current(self,record):
        try:return bool(self.pbf and record.source_version==self.pbf.version and self.pbf.covers(tile_bbox(record.key)))
        except (OSError,ValueError):return False

    def pbf_ready(self):
        try:return bool(self.pbf and self.pbf.ready())
        except (OSError,ValueError):return False

    def pbf_covers(self,key):
        try:return bool(self.pbf and self.pbf.covers(tile_bbox(key)))
        except (OSError,ValueError):return False

    def pbf_serves(self,key):return self.pbf_covers(key) and self.pbf_ready()

    def current(self,record):
        if record.source=='pbf':return self.pbf_current(record)
        return not self.pbf_serves(record.key) and time.time()-record.fetched<=self.ttl

    def _pbf_tiles(self,keys,*,cancel=None,deadline=None):
        if not keys:return
        boxes={tile_bbox(k):k for k in keys};written=None
        started=time.monotonic() if active() else None;requested=tuple(keys) if started is not None else ();hits=0;failure=None
        try:
            eligible=takewhile(lambda _:deadline is None or time.monotonic()<deadline,boxes)
            with closing(self.pbf.tile_many(eligible,cancel=cancel)) as batch:
                for box,row,version in batch:
                    if row is None or isinstance(row,ValueError):
                        event('pbf_tile_error',key=boxes[box],reason=error_code(row) if row is not None else 'outside_or_invalid')
                        _LOGGER.warning('Local PBF tile unavailable (%s)',str(row) if str(row) in ('incomplete_extract','incomplete_restriction_members') else 'outside_or_invalid');continue
                    record=TileRecord(boxes[box],row,time.time(),'pbf',version)
                    self.disk.write(record,prune=False);written=record.key;hits+=1;yield record
        except (OSError,ValueError) as exc:
            failure=error_code(exc)
            _LOGGER.warning('Local PBF batch unavailable (%s); using Overpass fallback',str(exc) if str(exc) in ('incomplete_extract','PBF index pending','PBF changed during tile read','PBF index unavailable') else type(exc).__name__)

        finally:
            if started is not None:event('pbf_batch',keys=requested,hits=hits,error=failure,duration_seconds=time.monotonic()-started)
            if written is not None:self.disk.prune((written,))

    def _remote(self,keys,*,cancel=None,deadline=None,version=''):
        keys=tuple(keys)
        extras=tuple(k for k in rectangle(keys) if k not in keys and not self.disk.path(k).exists())
        data=self.overpass.fetch_batch(keys+extras,cancel=cancel,deadline=deadline)
        fetched=time.time();records=[];written=None
        with self.disk.lock:
            try:
                for key in keys+extras:
                    required=key in keys
                    if not required and self.disk.path(key).exists():continue
                    record=TileRecord(key,tuple(data[key]),fetched,'overpass',version if required else '')
                    try:self.disk.write(record,prune=False);written=key
                    except OSError:
                        if required:raise
                    if required:records.append(record)
            finally:
                if written is not None:self.disk.prune((written,))
        return records

    @traced('tile_provider',lambda rows:dict(tiles=[dict(key=k,source=r.source if r else None,fingerprint=r.fingerprint.hex() if r else None,source_version=r.source_version if r else None,error=error_code(e) if e else None) for k,r,e in rows]))
    def get_many(self,keys,*,cache_only=False,cancel=None,deadline=None):
        from concurrent.futures import ThreadPoolExecutor
        keys=tuple(dict.fromkeys(keys));rows={};missing={};local={}
        if not keys:return ()
        ready=self.pbf_ready();start=False
        for key in keys:
            if cancel:cancel()
            old=self.disk.read(key)
            if old and old.source=='pbf':
                if self.pbf_current(old):rows[key]=(key,old,None);continue
                old=None
            if self.pbf_covers(key):
                if ready:local[key]=old;continue
                start=not cache_only
            missing[key]=old
        if active():event('tile_partition',cached_pbf=tuple(rows),pbf_requested=tuple(local),remote_candidates=tuple(missing))
        if start:
            try:self.pbf.start()
            except (OSError,ValueError):pass
        for record in self._pbf_tiles(local,cancel=cancel,deadline=deadline):
            rows[record.key]=(record.key,record,None);local.pop(record.key)
        if deadline is not None and time.monotonic()>=deadline:
            rows.update((key,(key,old if old and time.time()-old.fetched<=self.ttl else None,'map_time_limit')) for key,old in local.items())
        else:missing.update(local)
        for key,old in tuple(missing.items()):
            if old and time.time()-old.fetched<=self.ttl or cache_only or not self.overpass:
                rows[key]=(key,old,None if old is not None else 'osm_unavailable');missing.pop(key)
        if active():event('tile_remote_batch',keys=tuple(missing))
        if not missing:return tuple(rows[k] for k in keys)
        groups=list(tile_clusters(missing))
        workers=min(len(groups),self.overpass.parallelism)
        def load(group):
            if cancel:cancel()
            try:return [(r.key,r,None) for r in self._remote(group,cancel=cancel,deadline=deadline)]
            except (OSError,ValueError) as exc:
                reason=str(exc)
                if reason=='response_limit' and len(group)>1:
                    axis=max(range(2),key=lambda j:max(k[j] for k in group)-min(k[j] for k in group))
                    mid=(min(k[axis] for k in group)+max(k[axis] for k in group))//2
                    return load(tuple(k for k in group if k[axis]<=mid))+load(tuple(k for k in group if k[axis]>mid))
                return [(k,missing[k],None if missing[k] is not None else reason) for k in group]
        if workers>1:
            with ThreadPoolExecutor(max_workers=workers) as pool:
                batches=pool.map(lambda item:item[0].run(load,item[1]),((copy_context(),group) for group in groups)) if active() else pool.map(load,groups)
                rows.update((row[0],row) for batch in batches for row in batch)
        else:
            rows.update((row[0],row) for group in groups for row in load(group))
        for group in groups:
            busy=tuple(k for k in group if rows[k][2]=='overpass_busy')
            if busy:rows.update((row[0],row) for row in load(busy))
        return tuple(rows[k] for k in keys)

    def repair(self,key,*,cache_only=False,cancel=None,deadline=None):
        if cache_only or time.monotonic()<self.repair_after.get(key,0):return None
        if self.pbf_serves(key):
            with closing(self._pbf_tiles((key,),cancel=cancel,deadline=deadline)) as batch:record=next(batch,None)
            if record is not None:self.repair_after[key]=time.monotonic()+300;return record
        if not self.overpass:return None
        try:record=self._remote((key,),cancel=cancel,deadline=deadline,version='conflict-repair')[0]
        except (OSError,ValueError) as exc:
            if str(exc) in ('request_budget','download_budget','map_time_limit','overpass_cooldown','overpass_busy'):return None
            record=None
        self.repair_after[key]=time.monotonic()+300
        return record
