"""Check that the offline-importable entry point delegates YAML validation."""
import sys
from types import ModuleType, SimpleNamespace

from custom_components.meetup import CONFIG_SCHEMA


def test_config_entry_only_schema(monkeypatch):
    calls = []

    def config_entry_only_config_schema(domain):
        def validate(config):
            calls.append((domain, config))
            return config
        return validate

    ha = ModuleType("homeassistant")
    helpers = ModuleType("homeassistant.helpers")
    helpers.config_validation = SimpleNamespace(
        config_entry_only_config_schema=config_entry_only_config_schema
    )
    monkeypatch.setitem(sys.modules, "homeassistant", ha)
    monkeypatch.setitem(sys.modules, "homeassistant.helpers", helpers)
    config = {"other": {}}
    assert CONFIG_SCHEMA(config) is config
    assert calls == [("meetup", config)]
