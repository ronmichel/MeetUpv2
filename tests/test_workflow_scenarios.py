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


def test_replay_certification_deadline(monkeypatch):
    import asyncio
    import signal
    from types import SimpleNamespace
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from compare_legacy import replay_until_certified,ReplayDeadline
    import time
    monkeypatch.setattr(time,'sleep',lambda _:None)
    progress=[]
    answers=iter([dict(route_available=True,within_tolerance=False),dict(route_available=True,within_tolerance=True,status='optimal_model')])
    async def update():return next(answers)
    coordinator=SimpleNamespace(_async_update_data=update,_generation=1)
    result,attempts,timeout=replay_until_certified(coordinator,600,lambda n,r:progress.append(n))
    assert result['status']=='optimal_model' and attempts==2 and not timeout and progress==[1,2]
    assert coordinator._last_input is None
    async def interrupted():raise ReplayDeadline()
    coordinator._async_update_data=interrupted
    result,attempts,timeout=replay_until_certified(coordinator,600,lambda *_:None)
    assert result is None and attempts==1 and timeout
    assert signal.getitimer(signal.ITIMER_REAL)==(0.,0.)


def test_replay_accepts_only_explicit_uncertain_estimate(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from compare_legacy import replay_accepted
    base=dict(route_available=True,within_tolerance=False,estimate=True)
    assert not replay_accepted(base)
    assert not replay_accepted(dict(base,position_assumption_uncertain=True))
    assert replay_accepted(dict(base,position_assumption_uncertain=True,uncertainty_status='position_assumption_uncertain'))
    assert replay_accepted(dict(base,within_tolerance=True))
    assert not replay_accepted(dict(base,route_available=False,position_assumption_uncertain=True,uncertainty_status='position_assumption_uncertain'))


def test_paired_scenarios_cover_counts_modes_and_traffic():
    import sys
    from pathlib import Path
    from unittest.mock import patch
    with patch.object(sys,'path',[str(Path(__file__).parents[1]/'scripts'),*sys.path]):
        from cleanup_compare import scenarios, PHASES
    assert PHASES==('cold','unchanged','moved','restored')
    assert ('free',('walking','taxi','taxi'),True) in tuple(scenarios(3))
    for people in (2,3,4):
        cases=list(scenarios(people))
        assert len(cases)==len(set(cases))
        for mode in ('walking','car','taxi'):
            for fixed in (False,True):
                group=(mode,)*(people-int(fixed))+('stationary',)*int(fixed)
                assert ('fixed' if fixed else 'free',group,False) in cases
                if mode!='walking':assert ('fixed' if fixed else 'free',group,True) in cases


def test_paired_gate_uses_matched_timing_and_keeps_correctness_strict(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from cleanup_compare import compare_phase
    def row(seconds, **changes):
        return dict(phase='cold',seconds=seconds,route_available=True,route_geometry_present=True,
                    certified=True,eta=100.,uncertainty_status='estimated') | changes
    # The independent medians imply a regression; only one pair is slow.
    pairs=[dict(base=[row(b)],new=[row(n)]) for b,n in ((.1,.1),(.2,1.),(1.,1.))]
    assert not compare_phase(pairs,'cold',False)['failures']
    pairs=[dict(base=[row(.2)],new=[row(.4)]) for _ in range(10)]
    assert compare_phase(pairs,'cold',False)['failures']==['median_runtime_regression']
    same=compare_phase(pairs,'cold',True)
    assert not same['failures'] and same['warnings']==['median_runtime_regression']
    pairs[0]['new'][0]['route_available']=False
    pairs[0]['new'][0]['audit_errors']=['stale_start']
    assert {'missing_route','route_audit'}<=set(compare_phase(pairs,'cold',True)['failures'])


def test_paired_remeasures_only_suspect_scenarios(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    import cleanup_compare as compare
    calls=[]
    def run(root,*args):
        calls.append(root)
        seconds=.4 if root=='new' and len(calls)<=6 else .2
        return [dict(phase=p,seconds=seconds,route_available=True,route_geometry_present=True,eta=100.) for p in compare.PHASES]
    monkeypatch.setattr(compare,'run',run)
    roots=(('base','base'),('new','new'))
    pairs,initial=compare.paired_trials(roots,None,('car','stationary'),True,3)
    assert len(pairs)==10 and len(calls)==20
    assert calls[:6]==['base','new','new','base','base','new']
    assert initial['cold']['runtime_suspect'] and not initial['cold']['failures']
    assert not compare.compare_phase(pairs,'cold',False)['failures']
    calls.clear()
    monkeypatch.setattr(compare,'run',lambda *args:[dict(phase=p,seconds=.2,route_available=True,route_geometry_present=True,eta=100.) for p in compare.PHASES])
    pairs,_=compare.paired_trials(roots,None,('car','stationary'),True,3)
    assert len(pairs)==3


def test_offline_map_failure_requires_actual_missing_remote_tiles(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from compare_legacy import offline_map_failure
    base=dict(route_available=False,status='waiting_for_osm_tiles',map_reason='osm_unavailable',
              pending=True,offline_missing_tiles=[[2860,4368]],offline_other_tile_errors=[],audit_errors=[])
    assert offline_map_failure(base)
    for change in (dict(offline_missing_tiles=[]),dict(offline_other_tile_errors=[[1,2]]),
                   dict(status='search_area_exhausted'),dict(map_reason='map_time_limit'),
                   dict(pending=False),dict(route_available=True),dict(audit_errors=['stale_start']),
                   dict(error='exception'),dict(certification_timeout=True)):
        assert not offline_map_failure(dict(base,**change))
    assert not offline_map_failure({k:v for k,v in base.items() if k!='offline_missing_tiles'})
