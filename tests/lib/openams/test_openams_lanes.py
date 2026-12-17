"""
Unit tests for afc_lib/openams/lanes.py

One test class per method: LaneInfo.__init__ and LaneRegistry's __init__,
for_printer, register_lane, _unregister_lane, get_by_spool,
resolve_lane_name.
"""

from __future__ import annotations

import pytest

from afc_lib.openams.events import AMSEventBus
from afc_lib.openams.lanes import LaneInfo, LaneRegistry
from tests.conftest import MockAFC, MockLogger, MockPrinter


@pytest.fixture(autouse=True)
def _isolated_singletons():
    """Fresh per-printer registries and event bus for each test; the originals
    are put back afterward so other test modules keep theirs."""
    saved_instances = LaneRegistry._instances
    saved_bus = AMSEventBus._instance
    LaneRegistry._instances = {}
    AMSEventBus._instance = None
    yield
    LaneRegistry._instances = saved_instances
    AMSEventBus._instance = saved_bus


def _registry():
    printer = MockPrinter(afc=MockAFC())
    return LaneRegistry(printer, logger=MockLogger())


class TestLaneInfoInit:
    def test_stores_all_fields(self):
        info = LaneInfo(
            "lane1", "ams1", 0, "extruder1",
            fps_name="fps1", hub_name="hub1", led_index=3
        )
        assert info.lane_name == "lane1"
        assert info.unit_name == "ams1"
        assert info.spool_index == 0
        assert info.extruder == "extruder1"
        assert info.fps_name == "fps1"
        assert info.hub_name == "hub1"
        assert info.led_index == 3

    def test_optional_fields_default_none(self):
        info = LaneInfo("lane1", "ams1", 0, "extruder1")
        assert info.fps_name is None
        assert info.hub_name is None
        assert info.led_index is None


class TestLaneRegistryInit:
    def test_sets_printer_logger_indexes_and_event_bus(self):
        printer = MockPrinter(afc=MockAFC())
        logger = MockLogger()
        reg = LaneRegistry(printer, logger=logger)
        assert reg.printer is printer
        assert reg.logger is logger
        assert reg._lanes == []
        assert reg._by_lane_name == {}
        assert reg._by_lane_name_lower == {}
        assert reg._by_spool == {}
        assert reg._by_extruder == {}
        assert reg.event_bus is AMSEventBus.get_instance()
        # The registry's logger is handed to the freshly created bus.
        assert reg.event_bus.logger is logger


class TestLaneRegistryForPrinter:
    def test_creates_and_caches_an_instance(self):
        printer = MockPrinter(afc=MockAFC())
        logger = MockLogger()
        reg = LaneRegistry.for_printer(printer, logger=logger)
        assert LaneRegistry._instances == {id(printer): reg}
        assert reg.printer is printer
        assert reg.logger is logger

    def test_returns_same_instance_for_same_printer(self):
        printer = MockPrinter(afc=MockAFC())
        r1 = LaneRegistry.for_printer(printer)
        r2 = LaneRegistry.for_printer(printer)
        assert r1 is r2

    def test_cached_instance_keeps_its_logger_when_none_given(self):
        printer = MockPrinter(afc=MockAFC())
        logger = MockLogger()
        r1 = LaneRegistry.for_printer(printer, logger=logger)
        r2 = LaneRegistry.for_printer(printer)
        assert r2 is r1
        assert r2.logger is logger

    def test_updates_logger_on_cached_instance(self):
        printer = MockPrinter(afc=MockAFC())
        r1 = LaneRegistry.for_printer(printer)
        new_logger = MockLogger()
        r2 = LaneRegistry.for_printer(printer, logger=new_logger)
        assert r1 is r2
        assert r2.logger is new_logger

    def test_returns_different_instance_for_different_printer(self):
        r1 = LaneRegistry.for_printer(MockPrinter(afc=MockAFC()))
        r2 = LaneRegistry.for_printer(MockPrinter(afc=MockAFC()))
        assert r1 is not r2


class TestLaneRegistryRegisterLane:
    def test_creates_lookup_entries(self):
        reg = _registry()
        info = reg.register_lane("Lane1", "ams1", 0, "extruder1",
                                 fps_name="fps1", hub_name="hub1", led_index=2)
        assert (info.lane_name, info.unit_name, info.spool_index, info.extruder) == (
            "Lane1", "ams1", 0, "extruder1")
        assert (info.fps_name, info.hub_name, info.led_index) == ("fps1", "hub1", 2)
        assert reg._lanes == [info]
        assert reg._by_lane_name == {"Lane1": info}
        assert reg._by_lane_name_lower == {"lane1": info}
        assert reg._by_spool == {("ams1", 0): info}
        assert reg._by_extruder == {"extruder1": [info]}

    def test_second_lane_on_same_extruder_joins_its_list(self):
        reg = _registry()
        info1 = reg.register_lane("lane1", "ams1", 0, "extruder1")
        info2 = reg.register_lane("lane2", "ams1", 1, "extruder1")
        assert reg._by_extruder == {"extruder1": [info1, info2]}

    def test_replaces_existing_registration(self):
        reg = _registry()
        reg.register_lane("lane1", "ams1", 0, "extruder1")
        new_info = reg.register_lane("lane1", "ams1", 1, "extruder1")
        assert reg._by_spool == {("ams1", 1): new_info}
        assert reg._lanes == [new_info]
        assert reg._by_extruder == {"extruder1": [new_info]}

    def test_reregistering_one_lane_leaves_extruder_index_populated(self):
        """When two lanes share an extruder and one is re-registered, the
        extruder's lookup list must stay populated (not popped) since the
        other lane is still indexed there."""
        reg = _registry()
        reg.register_lane("lane1", "ams1", 0, "extruder1")
        info2 = reg.register_lane("lane2", "ams1", 1, "extruder1")

        info1 = reg.register_lane("lane1", "ams1", 2, "extruder1")  # re-register lane1

        assert reg._by_extruder == {"extruder1": [info2, info1]}


class TestLaneRegistryUnregisterLane:
    def test_removes_all_lookup_entries(self):
        reg = _registry()
        info = reg.register_lane("Lane1", "ams1", 0, "extruder1")

        reg._unregister_lane(info)

        assert reg._lanes == []
        assert reg._by_lane_name == {}
        assert reg._by_lane_name_lower == {}
        assert reg._by_spool == {}
        # Last lane on the extruder: its list is dropped.
        assert reg._by_extruder == {}

    def test_keeps_extruder_list_while_other_lanes_remain(self):
        reg = _registry()
        info1 = reg.register_lane("lane1", "ams1", 0, "extruder1")
        info2 = reg.register_lane("lane2", "ams1", 1, "extruder1")

        reg._unregister_lane(info1)

        assert reg._by_extruder == {"extruder1": [info2]}
        assert reg._lanes == [info2]

    def test_record_not_in_lanes_list_still_clears_indexes(self):
        reg = _registry()
        info = reg.register_lane("lane1", "ams1", 0, "extruder1")
        other = LaneInfo("lane2", "ams1", 1, "extruder1")
        reg._lanes.remove(info)
        reg._lanes.append(other)

        reg._unregister_lane(info)

        assert reg._lanes == [other]  # untouched
        assert reg._by_lane_name == {}
        assert reg._by_spool == {}
        assert reg._by_extruder == {}

    def test_record_not_in_extruder_index_leaves_that_index_alone(self):
        reg = _registry()
        info = LaneInfo("lane1", "ams1", 0, "extruder1")
        other = LaneInfo("lane2", "ams1", 1, "extruder1")
        reg._lanes.append(info)
        reg._by_lane_name["lane1"] = info
        reg._by_extruder["extruder1"] = [other]

        reg._unregister_lane(info)

        assert reg._lanes == []
        assert reg._by_lane_name == {}
        assert reg._by_extruder == {"extruder1": [other]}


class TestLaneRegistryGetBySpool:
    def test_returns_registered_record(self):
        reg = _registry()
        info = reg.register_lane("lane1", "ams1", 0, "extruder1")
        assert reg.get_by_spool("ams1", 0) is info

    def test_missing_returns_none(self):
        reg = _registry()
        reg.register_lane("lane1", "ams1", 0, "extruder1")
        assert reg.get_by_spool("ams1", 5) is None
        assert reg.get_by_spool("ams2", 0) is None


class TestLaneRegistryResolveLaneName:
    def test_returns_lane_name(self):
        reg = _registry()
        reg.register_lane("lane1", "ams1", 0, "extruder1")
        assert reg.resolve_lane_name("ams1", 0) == "lane1"

    def test_missing_returns_none(self):
        reg = _registry()
        assert reg.resolve_lane_name("ams1", 5) is None
