"""The paired benchmark must reject reproducible regressions, not timer noise."""
from pathlib import Path
import sys
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from cleanup_compare import runtime_stats


def stats(old,new):
    return runtime_stats([{'seconds':v} for v in old],[{'seconds':v} for v in new])


def test_summary_uses_same_medians_as_percent_change():
    s=stats([.1,.301,.5],[.102,.303,.300])
    assert s['median_paired_ratio']>1.
    assert s['old_seconds']==.301 and s['new_seconds']==.300
    assert s['median_change_ratio']==pytest.approx(.300/.301)
    assert not s['runtime_regression']


@pytest.mark.parametrize('old,new',[(.0001,.0004),(.301,.302),(.300,.302),(3.,3.02)])
def test_irrelevant_runtime_difference(old,new):
    assert not stats([old]*10,[new]*10)['runtime_suspect']


def test_relevant_slowdown_requires_confirmation():
    assert stats([.3]*3,[.4]*3)['runtime_suspect']
    assert not stats([.3]*3,[.4]*3)['runtime_regression']
    assert not stats([.3]*10,[.4]*8+[.29]*2)['runtime_regression']
    assert stats([.3]*10,[.4]*9+[.29])['runtime_regression']
    assert stats([.004]*10,[.01]*10)['runtime_regression']


def test_zero_base_time_does_not_divide_by_zero():
    s=stats([0.]*10,[.0004]*10)
    assert s['median_change_ratio'] is None and not s['runtime_regression']
