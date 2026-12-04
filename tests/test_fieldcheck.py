"""Exercise the field checker with a real tiny binary PBF, not live HTTP."""
import json
from scripts.fieldcheck import check
from test_storage import field,pack,zz,blob
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.tile_grid import point_tile,tile_bbox


def test_fieldcheck_readonly_and_explicit_build(tmp_path):
    pbf=tmp_path/'private.osm.pbf';idx=tmp_path/'private.sqlite';cov=tmp_path/'private.geojson'
    s,w,n,e=tile_bbox(point_tile((48.1,11.3)));a=((s+n)/2,(w+e)/2)
    la,lo=map(lambda x:round(x*1e7),a)
    dense=field(1,pack([zz(1),zz(1)]))+field(8,pack([zz(la),zz(0)]))+field(9,pack([zz(lo),zz(1000)]))+field(10,b'\0\0')
    way=field(1,100)+field(2,pack([1]))+field(3,pack([2]))+field(8,pack([zz(1),zz(1)]))
    st=b''.join(field(1,x) for x in (b'',b'highway',b'residential'))
    pbf.write_bytes(blob(b'OSMData',field(1,st)+field(2,field(2,dense)+field(3,way))))
    cov.write_text(json.dumps({'type':'Polygon','coordinates':[[[w-.1,s-.1],[e+.1,s-.1],[e+.1,n+.1],[w-.1,n+.1],[w-.1,s-.1]]]}))
    index=PBFIndex(pbf,idx,cov)
    report,ok=check(index,[a]);assert not ok and not idx.exists()
    report,ok=check(index,[a],(0.,0.),build=True)
    assert ok and report['prepared_matches'] and report['outside_fallback_dispatch']
    assert report['missing_reference_ways']==0
    before=idx.stat().st_mtime_ns
    report,ok=check(index,[a],(0.,0.))
    assert ok and report['index_ready_before'] and report['index_build_seconds'] is None
    assert idx.stat().st_mtime_ns==before and 'private' not in json.dumps(report)
