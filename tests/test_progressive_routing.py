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
