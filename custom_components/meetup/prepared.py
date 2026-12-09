"""Checksummed binary CSR snapshot, raw native-width arrays, no old cache import."""
from array import array
from dataclasses import fields
from hashlib import sha256
from pathlib import Path
import json,struct,sys,zlib
from math import isfinite,inf
from operator import gt
from .csr_graph import WalkCSR,CarCSR,CSRNetwork,SpatialIndex
from .tiles import atomic_write,records_key
from .tile_grid import CAR_CAP

MAGIC=b'MUPR\x06'
FORMAT='csr-v11'
MAX_BYTES=512*1024*1024


def encode(network,key):
    arrays=[];parts=[];meta={}
    def add(prefix,name,a):
        if sys.byteorder!='little':a=array(a.typecode,a);a.byteswap()
        arrays.append((prefix,name,a.typecode,a.itemsize,len(a)*a.itemsize));parts.append(a)
    for prefix,obj in (('walk',network.walk),('car',network.car),('network',network)):
        for f in fields(obj):
            value=getattr(obj,f.name)
            if isinstance(value,array):add(prefix,f.name,value)
            elif f.name not in ('walk','car','walk_index','car_index'):meta[prefix+'.'+f.name]=value
    for prefix,index in (('walk_index',network.walk_index),('car_index',network.car_index)):
        if prefix=='car_index' and index.lo is network.walk_index.lo:
            meta['network.shared_index']=True;continue
        meta[prefix+'.root']=index.root
        for name in SpatialIndex.ARRAY_NAMES:add(prefix,name,getattr(index,name))
    header=json.dumps({'format':FORMAT,'arrays':arrays,'meta':meta},separators=(',',':')).encode()
    compressor=zlib.compressobj(1)
    packed=b''.join((compressor.compress(struct.pack('<I',len(header))+header),*(compressor.compress(a) for a in parts),compressor.flush()))
    return MAGIC+key+sha256(key+packed).digest()+packed


def _validate(w,c,m):
    if not isfinite(m['max_speed_mps']) or m['max_speed_mps']<=0:raise ValueError('bad driving speed')
    for g in (w,c):
        n=len(g.osm_id);e=len(g.edge_u)
        if len(g.lat)!=n or len(g.lon)!=n or len(g.edge_v)!=e or len(g.edge_len)!=e or len(g.edge_way)!=e:raise ValueError('bad graph dimensions')
        if max(g.edge_u,default=-1)>=n or max(g.edge_v,default=-1)>=n or min(g.edge_len,default=inf)<=0 or not all(map(isfinite,g.edge_len)):raise ValueError('bad edge data')
    def index(offsets,values,n,limit):
        if len(offsets)!=n+1 or offsets[0]!=0 or offsets[-1]!=len(values) or any(map(gt,offsets,offsets[1:])) or max(values,default=-1)>=limit:raise ValueError('bad CSR index')
    nw,nc,na=len(w.osm_id),len(c.osm_id),len(c.arc_edge)
    for o,v in ((w.adj_offsets,w.adj_edges),(w.rev_offsets,w.rev_edges),(w.incidence_offsets,w.incidence_edges)):index(o,v,nw,len(w.edge_u))
    for a in (c.arc_u,c.arc_v,c.arc_len,c.arc_base_time,c.arc_road,c.arc_flags):
        if len(a)!=na:raise ValueError('bad arc dimensions')
    if max(c.arc_u,default=-1)>=nc or max(c.arc_v,default=-1)>=nc or max(c.arc_edge,default=-1)>=len(c.edge_u) or min(c.arc_base_time,default=inf)<=0 or not all(map(isfinite,c.arc_base_time)):raise ValueError('bad arc data')
    index(c.turn_offsets,c.turn_targets,na,na);index(c.turn_rev_offsets,c.turn_rev_targets,na,na);index(c.node_out_offsets,c.node_out_arcs,nc,na);index(c.node_in_offsets,c.node_in_arcs,nc,na);index(c.edge_arc_offsets,c.edge_arcs,len(c.edge_u),na)
    if len(c.gps_components)!=nc or len(w.edge_flags)!=len(w.edge_u):raise ValueError('bad components')
    for name,length,limit in (('walk_to_car_node',nw,nc),('car_to_walk_node',nc,nw),('car_to_walk_edge',len(c.edge_u),len(w.edge_u))):
        a=m[name]
        if len(a)!=length or min(a,default=-1)<-1 or max(a,default=-1)>=limit:raise ValueError('bad cross map')
    if len(m['car_to_walk_same_dir'])!=len(c.edge_u):raise ValueError('bad direction map')


def decode(blob,key):
    n=len(MAGIC)
    if blob[:n]!=MAGIC or blob[n:n+32]!=key or len(blob)<n+64:raise ValueError('snapshot identity mismatch')
    packed=blob[n+64:]
    if sha256(key+packed).digest()!=blob[n+32:n+64]:raise ValueError('snapshot checksum mismatch')
    d=zlib.decompressobj();payload=d.decompress(packed,MAX_BYTES+1)
    if len(payload)>MAX_BYTES or not d.eof or d.unused_data or d.unconsumed_tail:raise ValueError('invalid snapshot size')
    if len(payload)<4:raise ValueError('truncated snapshot')
    size=struct.unpack_from('<I',payload)[0]
    if size>len(payload)-4:raise ValueError('bad snapshot header')
    h=json.loads(payload[4:4+size]);offset=4+size
    if h['format']!=FORMAT:raise ValueError('unsupported CSR format')
    groups={'walk':{},'car':{},'network':{},'walk_index':{},'car_index':{}};data=memoryview(payload)
    for prefix,name,typ,width,length in h['arrays']:
        if typ not in 'qdiIB' or name in groups[prefix] or length<0 or offset+length>len(payload):raise ValueError('bad array descriptor')
        a=array(typ)
        if width!=a.itemsize or length%width:raise ValueError('bad array width')
        a.frombytes(data[offset:offset+length]);offset+=length
        if sys.byteorder!='little':a.byteswap()
        groups[prefix][name]=a
    if offset!=len(payload):raise ValueError('trailing snapshot data')
    for key,value in h['meta'].items():
        prefix,name=key.split('.',1);groups[prefix][name]=value
    m=groups['network'];m['issues']=tuple(m['issues']);m['obstacles']=tuple((tuple(a),tuple(b)) for a,b in m['obstacles'])
    w=WalkCSR(**groups['walk']);c=CarCSR(**groups['car']);_validate(w,c,m)
    shared=m.pop('shared_index',False)
    wi=SpatialIndex.restore(w,groups['walk_index'])
    if shared and (len(c.edge_len)!=len(w.edge_len) or any(e!=j for e,j in enumerate(m['car_to_walk_edge']))):raise ValueError('bad shared spatial index')
    ci=SpatialIndex.shared(c,wi) if shared else SpatialIndex.restore(c,groups['car_index'])
    return CSRNetwork(w,c,**m,walk_index=wi,car_index=ci)


class PreparedDisk:
    def __init__(self,root):self.path=Path(root)/'prepared-v2'/'network.bin'
    def load(self,records,*,max_speed_mps=CAR_CAP):
        try:
            if self.path.stat().st_size>MAX_BYTES:return None
            network=decode(self.path.read_bytes(),records_key(records))
            return network if network.max_speed_mps==max_speed_mps else None
        except (OSError,ValueError,TypeError,KeyError,IndexError,zlib.error,struct.error):return None
    def save(self,records,network):atomic_write(self.path,encode(network,records_key(records)))
    def clear(self):self.path.unlink(missing_ok=True)
