"""Clean-slate raw tile store and one provider-independent tile interface."""
from dataclasses import dataclass
from pathlib import Path
from threading import RLock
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


class TileDisk:
    def __init__(self,root):self.root=Path(root)/CACHE_SCHEMA;self.lock=RLock()
    def path(self,key):return self.root/f'{key[0]}_{key[1]}.json.gz'
    def read(self,key):
        try:
            with self.lock,gzip.open(self.path(key),'rb') as f:data=json.loads(f.read(256*1024*1024+1))
            if data['schema']!=CACHE_SCHEMA or tuple(data['key'])!=tuple(key):return None
            return TileRecord(tuple(key),tuple(data['elements']),float(data['fetched']),data['source'],data.get('source_version',''))
        except (OSError,ValueError,TypeError,KeyError,EOFError):return None
    def write(self,record):
        data=dict(schema=CACHE_SCHEMA,key=record.key,elements=record.elements,fetched=record.fetched,source=record.source,source_version=record.source_version)
        with self.lock:atomic_write(self.path(record.key),gzip.compress(canonical(data),compresslevel=1,mtime=0))
    def clear(self):
        import shutil
        with self.lock:
            if self.root.is_dir():shutil.rmtree(self.root)


def records_key(records):
    h=sha256(CACHE_SCHEMA.encode())
    for key,record in sorted(records.items()):
        h.update(canonical([key,record.elements]));h.update(b'\0')
    return h.digest()


class TileProvider:
    def __init__(self,disk,overpass=None,pbf=None,ttl=24*3600):
        self.disk=disk;self.overpass=overpass;self.pbf=pbf;self.ttl=ttl
    def get(self,key,*,cache_only=False,cancel=None):
        if cancel:cancel()
        old=self.disk.read(key)
        # A local PBF is a data source, not a routing policy. Its coverage
        # and version determine only whether it can supply this raw tile.
        if self.pbf and self.pbf.covers(tile_bbox(key)):
            try:
                if old and old.source=='pbf' and old.source_version==self.pbf.version:return old
                if self.pbf.ready():
                    version=self.pbf.version
                    rec=TileRecord(key,tuple(self.pbf.tile(tile_bbox(key),cancel=cancel,build=False)),time.time(),'pbf',version)
                    self.disk.write(rec);return rec
                if not cache_only:self.pbf.start()
            except (OSError,ValueError):pass
        if old and (cache_only or time.time()-old.fetched<=self.ttl):return old
        if cache_only or not self.overpass:return old
        try:
            rec=TileRecord(key,tuple(self.overpass.tile(tile_bbox(key),cancel=cancel)),time.time(),'overpass')
            self.disk.write(rec);return rec
        except (OSError,ValueError):
            if old:return old
            raise
