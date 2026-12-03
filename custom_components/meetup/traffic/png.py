"""Strict 8-bit, non-interlaced traffic PNG -> RGBA, standard library only."""
import struct,zlib


def decode(data):
    if len(data)>8*1024*1024 or not data.startswith(b'\x89PNG\r\n\x1a\n'):raise ValueError('invalid PNG')
    pos=8;header=None;palette=None;alpha=None;compressed=[];ended=False
    while pos<len(data):
        if pos+12>len(data):raise ValueError('truncated PNG')
        size=struct.unpack_from('>I',data,pos)[0];kind=data[pos+4:pos+8];end=pos+8+size
        if end+4>len(data):raise ValueError('truncated PNG chunk')
        body=data[pos+8:end];crc=struct.unpack_from('>I',data,end)[0]
        if zlib.crc32(kind+body)&0xffffffff!=crc:raise ValueError('PNG checksum')
        pos=end+4
        if kind==b'IHDR':
            if header is not None or len(body)!=13:raise ValueError('invalid PNG header')
            header=struct.unpack('>IIBBBBB',body)
        elif kind==b'PLTE':palette=body
        elif kind==b'tRNS':alpha=body
        elif kind==b'IDAT':compressed.append(body)
        elif kind==b'IEND':ended=True;break
        elif kind[0]&32==0:raise ValueError('unsupported critical PNG chunk')
    if not header or not ended or pos!=len(data):raise ValueError('incomplete PNG')
    w,h,depth,color,comp,filt,interlace=header
    if w!=h or w not in (256,512) or depth!=8 or color not in (0,2,3,4,6) or any((comp,filt,interlace)):raise ValueError('unsupported traffic PNG')
    channels={0:1,2:3,3:1,4:2,6:4}[color];stride=w*channels;expected=h*(stride+1)
    d=zlib.decompressobj();raw=d.decompress(b''.join(compressed),expected+1)
    if len(raw)!=expected or not d.eof or d.unconsumed_tail or d.unused_data:raise ValueError('PNG inflate length')
    out=bytearray();prev=bytearray(stride)
    def paeth(a,b,c):
        p=a+b-c;da,db,dc=abs(p-a),abs(p-b),abs(p-c)
        return a if da<=db and da<=dc else b if db<=dc else c
    for y in range(h):
        p=y*(stride+1);f=raw[p];row=bytearray(raw[p+1:p+1+stride])
        if f>4:raise ValueError('PNG filter')
        if f:
            for x in range(stride):
                a=row[x-channels] if x>=channels else 0;b=prev[x];c=prev[x-channels] if x>=channels else 0
                row[x]=(row[x]+(a if f==1 else b if f==2 else (a+b)//2 if f==3 else paeth(a,b,c)))&255
        if color==6:out.extend(row)
        else:
            for x in range(0,stride,channels):
                px=row[x:x+channels]
                if color==3:
                    j=px[0];k=j*3
                    if palette is None or k+3>len(palette):raise ValueError('PNG palette index')
                    out.extend(palette[k:k+3]);out.append(alpha[j] if alpha and j<len(alpha) else 255)
                elif color==2:out.extend(px);out.append(0 if alpha and tuple(px)==struct.unpack('>HHH',alpha) else 255)
                elif color==4:out.extend((px[0],px[0],px[0],px[1]))
                else:out.extend((px[0],px[0],px[0],0 if alpha and px[0]==struct.unpack('>H',alpha)[0] else 255))
        prev=row
    return w,bytes(out)
