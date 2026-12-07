"""Checks for the new CI-only simulation and replay harness."""
from pathlib import Path
import json
from test_core import xy,osm
from custom_components.meetup.tile_grid import point_tile

SCRIPTS=Path(__file__).resolve().parents[1]/'scripts'


def test_seeded_traffic_on_osm_geometry(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from simulated_traffic import random_features,SimulatedTraffic
    from types import SimpleNamespace
    points=[xy(i*4) for i in range(201)]
    raw=osm(points,[((i,i+1),{}) for i in range(1,len(points))])
    key=point_tile(points[0])
    a=random_features(raw,key,123);b=random_features(raw,key,456)
    assert a and b and a!=b and a==random_features(tuple(reversed(raw)),key,123)
    assert all(f.category=='residential' and f.points[0]!=f.points[1] for f in a)
    engine=SimpleNamespace(records={key:SimpleNamespace(elements=raw)})
    client=SimulatedTraffic(engine,123);run=client.begin();tile=(13,key[1],key[0])
    assert client.fetch(run,'vector',tile)==a
    assert client.fetch(run,'vector',tile)==a and run.requests==1


def test_replay_preserves_failed_case_inputs(tmp_path,monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from replay_oberbayern import load_fixtures
    data={'cases':[{'case':{'case':0,'traffic_seed':7,'traffic_flags':[True,False]}},{'case':{'case':1}}],
          'failures':[{'case':0,'phase':'cold'}]}
    p=tmp_path/'random.json';p.write_text(json.dumps(data))
    assert load_fixtures(p)==[data['cases'][0]]


def test_all_vehicle_modes_rotate_traffic_profiles(monkeypatch):
    from random import Random
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from simulated_traffic import random_flags
    for mode in ('car','taxi'):
        modes=(mode,mode,'stationary')
        flags=[random_flags(modes,Random(seed),1,seed) for seed in range(3)]
        assert [False,False,False] in flags and [True,True,False] in flags
        assert all(not f[-1] for f in flags)
