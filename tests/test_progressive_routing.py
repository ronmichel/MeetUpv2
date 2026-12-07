from types import SimpleNamespace
from custom_components.meetup.search import _witness_rank
from custom_components.meetup.flightlog import error_code
from urllib.error import URLError
from http.client import IncompleteRead


def test_complete_traffic_witness_precedes_faster_incomplete():
    complete=SimpleNamespace(incomplete=False)
    incomplete=SimpleNamespace(incomplete=True)
    assert _witness_rank(SimpleNamespace(seconds=843),complete)<_witness_rank(SimpleNamespace(seconds=674),incomplete)
    assert _witness_rank(SimpleNamespace(seconds=600),complete)<_witness_rank(SimpleNamespace(seconds=843),complete)
    assert _witness_rank(None,None)>_witness_rank(SimpleNamespace(seconds=843),incomplete)


def test_network_error_codes_do_not_leak_details():
    assert error_code(URLError('https://secret.example/token'))=='URLError'
    assert error_code(IncompleteRead(b'secret'))=='IncompleteRead'


def test_first_estimate_precedes_map_proof(tmp_path,monkeypatch):
    import time
    from custom_components.meetup import search
    from custom_components.meetup.tile_grid import point_tile,tile_bbox,destination
    from custom_components.meetup.tiles import TileDisk,TileProvider,TileRecord
    from custom_components.meetup.prepared import PreparedDisk
    from custom_components.meetup.proximity import Position
    from test_core import xy,osm
    key=point_tile(xy(0));s,w,n,e=tile_bbox(key);a=((s+n)/2,(w+e)/2);b=destination(a,90,100.)
    disk=TileDisk(tmp_path);disk.write(TileRecord(key,tuple(osm([a,b],[((1,2),{})])),time.time(),'test'))
    engine=search.SearchEngine(TileProvider(disk),PreparedDisk(tmp_path))
    previews=[];original=search.proof
    def proof(*args,**kwargs):
        assert previews and previews[0]['route_available'] and previews[0]['status']=='estimate'
        assert previews[0]['search_pending'] and not previews[0]['within_tolerance']
        return original(*args,**kwargs)
    monkeypatch.setattr(search,'proof',proof)
    result=engine.calculate((Position(a,'walking',1.4,0.),Position(b,'walking',1.4,0.)),(False,False),
                            radius=5.,cache_only=True,on_progress=previews.append)
    assert previews and result['route_available'] and result['within_tolerance']
