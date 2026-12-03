"""Bounded Mapbox Vector Tile decoder for TomTom Flow lines."""
from dataclasses import dataclass
from math import atan,sinh,pi,degrees,isfinite
import struct
from ..pbf import groups,packed,single,zig

MAX_BYTES=8*1024*1024

@dataclass(frozen=True,slots=True)
class Feature:
    points:tuple
    category:str
    relative:float|None
    absolute:float|None
    closed:bool
    two_way:bool
    openlr:str|None=None


def value(raw):
    g=groups(raw)
    if len(g)!=1 or len(next(iter(g.values())))!=1:raise ValueError('invalid MVT value')
    k,v=next((k,x[0]) for k,x in g.items())
    if k==1:return v.decode()
    if k==2:return struct.unpack('<f',v)[0]
    if k==3:return struct.unpack('<d',v)[0]
    if k in (4,5):return v
    if k==6:return zig(v)
    if k==7 and v in (0,1):return bool(v)
    raise ValueError('invalid MVT value type')


def lines(commands,extent):
    x=y=i=0;line=[]
    while i<len(commands):
        command=commands[i];i+=1;k,count=command&7,command>>3
        if k not in (1,2) or not count or i+2*count>len(commands) or k==1 and count!=1:raise ValueError('invalid line command')
        if k==1:
            if line:
                if len(line)<2:raise ValueError('short line')
                yield tuple(line)
            line=[]
        elif not line:raise ValueError('line without MoveTo')
        for _ in range(count):
            x+=zig(commands[i]);y+=zig(commands[i+1]);i+=2
            if not -extent*4<=x<=extent*5 or not -extent*4<=y<=extent*5:raise ValueError('MVT coordinate out of range')
            line.append((x,y))
    if len(line)<2:raise ValueError('short line')
    yield tuple(line)


def decode(data,tile):
    if len(data)>MAX_BYTES:raise ValueError('oversized MVT')
    z,x,y=tile;n=1<<z;features=[];found=False
    for raw in groups(data).get(3,()):
        layer=groups(raw)
        if single(layer,1)!=b'Traffic flow':continue
        if found:raise ValueError('duplicate flow layer')
        found=True;extent=single(layer,5,4096)
        if not 1<=extent<=65536:raise ValueError('invalid extent')
        keys=[v.decode() for v in layer.get(3,())];vals=[value(v) for v in layer.get(4,())]
        for raw_feature in layer.get(2,()):
            f=groups(raw_feature)
            if single(f,3)!=2:continue
            tags=packed(f,2)
            if len(tags)%2 or any(i>=len(keys) or j>=len(vals) for i,j in zip(tags[::2],tags[1::2])):raise ValueError('invalid MVT tags')
            props={keys[i]:vals[j] for i,j in zip(tags[::2],tags[1::2])}
            if len(props)!=len(tags)//2:raise ValueError('duplicate MVT property')
            def speed(k,limit):
                v=props.get(k)
                if v is None:return None
                if type(v) not in (int,float) or not isfinite(v) or not 0<=v<=limit+1e-4:raise ValueError('invalid flow speed')
                return min(float(v),limit)
            if any(k in props and type(props[k]) is not bool for k in ('road_closure','part_of_two_way_road')):raise ValueError('invalid flow boolean')
            category=props.get('road_subcategory') if props.get('road_category')=='street' else props.get('road_category')
            for line in lines(packed(f,4),extent):
                coords=tuple((degrees(atan(sinh(pi*(1-2*(y+b/extent)/n)))),(x+a/extent)/n*360-180) for a,b in line)
                features.append(Feature(coords,str(category or ''),speed('relative_speed',1.),speed('absolute_speed',500.),props.get('road_closure') is True,props.get('part_of_two_way_road') is True,props.get('openlr')))
    if data and not found:raise ValueError('Traffic flow layer missing')
    return tuple(features)
