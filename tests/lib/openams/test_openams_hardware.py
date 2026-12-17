"""
Unit tests for afc_lib/openams/hardware.py

One test class per AMSHardwareService method: __init__, for_printer,
attach_controller, resolve_controller, _monotonic, poll_status,
_update_status, update_lane_snapshot, resolve_lane_for_spool,
resolve_lane_for_spool_with_afc, _resolve_lane_name_from_afc.
"""

from __future__ import annotations

from unittest.mock import MagicMock

import pytest

from afc_lib.openams.events import AMSEventBus
from afc_lib.openams.hardware import AMSHardwareService
from afc_lib.openams.lanes import LaneRegistry
from tests.conftest import MockAFC, MockLogger, MockPrinter, MockReactor


@pytest.fixture(autouse=True)
def _isolated_singletons():
    """Fresh service/registry/bus singletons for each test; the originals are
    put back afterward so other test modules keep theirs."""
    saved = (AMSHardwareService._instances, LaneRegistry._instances, AMSEventBus._instance)
    AMSHardwareService._instances = {}
    LaneRegistry._instances = {}
    AMSEventBus._instance = None
    yield
    (AMSHardwareService._instances, LaneRegistry._instances,
     AMSEventBus._instance) = saved


def _service():
    printer = MockPrinter(afc=MockAFC())
    return AMSHardwareService(printer, "ams1", logger=MockLogger()), printer


def _afc_with_unit(printer, lanes, oams_name="ams1"):
    """Give the printer's AFC one OpenAMS unit holding `lanes` (name -> unit
    string such as "ams1:1")."""
    unit_obj = MagicMock()
    unit_obj.oams_name = oams_name
    unit_obj.lanes = {name: MagicMock(unit=unit) for name, unit in lanes.items()}
    printer._afc.units = {"unit1": unit_obj}
    return unit_obj


def _record_events(service, event_type):
    received = []
    service.event_bus.subscribe(
        event_type, lambda event_type, **kw: received.append((event_type, kw)))
    return received


class TestAMSHardwareServiceInit:
    def test_default_state_with_given_logger(self):
        printer = MockPrinter(afc=MockAFC())
        logger = MockLogger()
        service = AMSHardwareService(printer, "ams1", logger=logger)
        assert service.printer is printer
        assert service.name == "ams1"
        assert service.logger is logger
        assert service._status_callbacks == []
        assert service._reactor is None
        assert service._controller is None
        assert service._status == {}
        assert service._lane_snapshots == {}
        assert service.registry is LaneRegistry.for_printer(printer)
        assert service.event_bus is AMSEventBus.get_instance()

    def test_falls_back_to_the_afc_logger(self):
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        service = AMSHardwareService(printer, "ams1")
        assert service.logger is afc.logger
        assert service.registry.logger is afc.logger


class TestAMSHardwareServiceForPrinter:
    def test_creates_and_caches_an_instance(self):
        printer = MockPrinter(afc=MockAFC())
        logger = MockLogger()
        service = AMSHardwareService.for_printer(printer, "ams1", logger=logger)
        assert AMSHardwareService._instances == {(id(printer), "ams1"): service}
        assert service.name == "ams1"
        assert service.logger is logger

    def test_default_name(self):
        printer = MockPrinter(afc=MockAFC())
        service = AMSHardwareService.for_printer(printer)
        assert service.name == "default"

    def test_returns_cached_instance(self):
        printer = MockPrinter(afc=MockAFC())
        s1 = AMSHardwareService.for_printer(printer, "ams1")
        s2 = AMSHardwareService.for_printer(printer, "ams1")
        assert s1 is s2

    def test_cached_instance_keeps_its_logger_when_none_given(self):
        printer = MockPrinter(afc=MockAFC())
        logger = MockLogger()
        s1 = AMSHardwareService.for_printer(printer, "ams1", logger=logger)
        s2 = AMSHardwareService.for_printer(printer, "ams1")
        assert s2 is s1
        assert s2.logger is logger

    def test_different_name_creates_new_instance(self):
        printer = MockPrinter(afc=MockAFC())
        s1 = AMSHardwareService.for_printer(printer, "ams1")
        s2 = AMSHardwareService.for_printer(printer, "ams2")
        assert s1 is not s2

    def test_updates_logger_on_cached_instance(self):
        printer = MockPrinter(afc=MockAFC())
        s1 = AMSHardwareService.for_printer(printer, "ams1")
        new_logger = MockLogger()
        s2 = AMSHardwareService.for_printer(printer, "ams1", logger=new_logger)
        assert s1 is s2
        assert s2.logger is new_logger


class TestAMSHardwareServiceAttachController:
    def test_seeds_status(self):
        service, printer = _service()
        controller = MagicMock()
        controller.get_status.return_value = {"current_spool": 1}
        service.attach_controller(controller)
        assert service._controller is controller
        assert service._status == {"current_spool": 1}
        # The status is read at the reactor's current time.
        controller.get_status.assert_called_once_with(printer._reactor.monotonic())

    def test_get_status_exception_leaves_status_empty(self):
        service, printer = _service()
        controller = MagicMock()
        controller.get_status.side_effect = Exception("boom")
        service.attach_controller(controller)  # must not raise
        assert service._controller is controller
        assert service._status == {}

    def test_empty_status_is_not_cached(self):
        service, printer = _service()
        service._status = {"old": 1}
        controller = MagicMock()
        controller.get_status.return_value = {}
        service.attach_controller(controller)
        assert service._controller is controller
        assert service._status == {"old": 1}

    def test_none_skips_status_seed(self):
        service, printer = _service()
        service._controller = MagicMock()
        service._status = {"old": 1}
        service.attach_controller(None)
        assert service._controller is None
        assert service._status == {"old": 1}
        # No status read means no reactor was ever looked up.
        assert service._reactor is None


class TestAMSHardwareServiceResolveController:
    def test_uses_cached_controller(self):
        service, printer = _service()
        controller = MagicMock()
        service.attach_controller(controller)
        printer.lookup_object = MagicMock()
        result = service.resolve_controller()
        assert result is controller
        printer.lookup_object.assert_not_called()

    def test_looks_up_and_attaches_when_uncached(self):
        service, printer = _service()
        controller = MagicMock()
        controller.get_status.return_value = {"fps_value": 0.4}
        printer._objects["AFC_OAMS ams1"] = controller
        result = service.resolve_controller()
        assert result is controller
        assert service._controller is controller
        assert service._status == {"fps_value": 0.4}

    def test_returns_none_when_missing(self):
        service, printer = _service()
        result = service.resolve_controller()
        assert result is None
        assert service._controller is None

    def test_lookup_exception_returns_none(self):
        service, printer = _service()
        printer.lookup_object = MagicMock(side_effect=Exception("boom"))
        result = service.resolve_controller()
        assert result is None
        assert service._controller is None
        printer.lookup_object.assert_called_once_with("AFC_OAMS ams1", None)


class TestAMSHardwareServiceMonotonic:
    def test_looks_up_reactor_once_and_returns_its_time(self):
        service, printer = _service()
        reactor = MockReactor(monotonic_value=42.5)
        printer.get_reactor = MagicMock(return_value=reactor)

        assert service._monotonic() == 42.5
        assert service._reactor is reactor
        reactor._monotonic = 43.0
        assert service._monotonic() == 43.0

        printer.get_reactor.assert_called_once_with()


class TestAMSHardwareServicePollStatus:
    def test_no_controller_returns_none(self):
        service, printer = _service()
        assert service.poll_status() is None
        assert service._status == {}

    def test_uses_controller_get_status(self):
        service, printer = _service()
        controller = MagicMock()
        # Distinct values for the attach-time seed vs. the actual poll, so
        # the assertion below can only pass if poll_status's own call to
        # _update_status runs (attach_controller seeds its own value first).
        controller.get_status.side_effect = [
            {"fps_value": 0.1}, {"fps_value": 0.5}]
        service.attach_controller(controller)
        status = service.poll_status()
        assert status == {"fps_value": 0.5}
        assert service._status == {"fps_value": 0.5}

    def test_falls_back_to_attribute_reads_on_exception(self):
        service, printer = _service()
        controller = MagicMock()
        controller.get_status.side_effect = Exception("no get_status")
        controller.current_spool = 2
        controller.f1s_hes_value = (1, 0, 0, 0)
        controller.hub_hes_value = (0, 1, 0, 0)
        controller.fps_value = 0.3
        controller.encoder_clicks = 77
        service.attach_controller(controller)

        status = service.poll_status()

        expected = {
            "current_spool": 2,
            "f1s_hes_value": [1, 0, 0, 0],
            "hub_hes_value": [0, 1, 0, 0],
            "fps_value": 0.3,
            "encoder_clicks": 77,
        }
        assert status == expected
        assert service._status == expected

    def test_fallback_without_optional_attrs(self):
        service, printer = _service()
        controller = MagicMock(spec=["get_status"])
        controller.get_status.side_effect = Exception("no get_status")
        service.attach_controller(controller)

        status = service.poll_status()

        assert status == {
            "current_spool": None,
            "f1s_hes_value": [],
            "hub_hes_value": [],
            "fps_value": 0.0,
        }

    def test_fallback_none_sensor_arrays_read_empty(self):
        service, printer = _service()
        controller = MagicMock(spec=["get_status", "f1s_hes_value", "hub_hes_value",
                                     "encoder_clicks"])
        controller.get_status.side_effect = Exception("no get_status")
        controller.f1s_hes_value = None
        controller.hub_hes_value = None
        controller.encoder_clicks = None
        service.attach_controller(controller)

        status = service.poll_status()

        # encoder_clicks of None is left out, like a missing attribute.
        assert status == {
            "current_spool": None,
            "f1s_hes_value": [],
            "hub_hes_value": [],
            "fps_value": 0.0,
        }


class TestAMSHardwareServiceUpdateStatus:
    def test_replaces_cache_with_a_copy(self):
        service, printer = _service()
        service._status = {"old": 1}
        status = {"fps_value": 0.2}
        service._update_status(status)
        assert service._status == {"fps_value": 0.2}
        status["fps_value"] = 0.9
        assert service._status == {"fps_value": 0.2}


class TestAMSHardwareServiceUpdateLaneSnapshot:
    def test_stores_snapshot(self):
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", 1, False, 10.0, spool_index=0)
        # hub_state=False (not None) is coerced through bool(), not left as-is.
        assert service._lane_snapshots == {"ams1:lane1": {
            "unit": "ams1", "lane": "lane1", "lane_state": True,
            "hub_state": False, "timestamp": 10.0, "spool_index": 0,
        }}

    def test_hub_state_none_stays_none(self):
        """hub_state=None must be stored as None, not bool(None) (=False):
        the two are distinguishable downstream (unknown vs known-absent)."""
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", True, None, 10.0, spool_index=0)
        assert service._lane_snapshots["ams1:lane1"]["hub_state"] is None

    def test_hub_state_truthy_non_bool_is_coerced(self):
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", True, 1, 10.0, spool_index=0)
        assert service._lane_snapshots["ams1:lane1"]["hub_state"] is True

    def test_string_spool_index_is_converted(self):
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", True, False, 10.0, spool_index="3")
        assert service._lane_snapshots["ams1:lane1"]["spool_index"] == 3

    def test_negative_spool_index_ignored(self):
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", True, False, 10.0, spool_index=-1)
        assert "spool_index" not in service._lane_snapshots["ams1:lane1"]

    def test_unparseable_spool_index_ignored(self):
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", True, False, 10.0, spool_index="not-a-number")
        assert "spool_index" not in service._lane_snapshots["ams1:lane1"]

    def test_wrong_type_spool_index_ignored(self):
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", True, False, 10.0, spool_index=[1])
        assert "spool_index" not in service._lane_snapshots["ams1:lane1"]

    def test_carries_forward_spool_index(self):
        service, printer = _service()
        service.update_lane_snapshot("ams1", "lane1", True, True, 1.0, spool_index=2)
        service.update_lane_snapshot("ams1", "lane1", True, False, 2.0)
        assert service._lane_snapshots["ams1:lane1"]["spool_index"] == 2

    def test_new_spool_index_replaces_old(self):
        service, printer = _service()
        service.update_lane_snapshot("ams1", "lane1", True, True, 1.0, spool_index=2)
        service.update_lane_snapshot("ams1", "lane1", True, True, 2.0, spool_index=1)
        assert service._lane_snapshots["ams1:lane1"]["spool_index"] == 1

    def test_records_tool_state_when_given(self):
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", True, True, 1.0, spool_index=0, tool_state=0)
        assert service._lane_snapshots["ams1:lane1"]["tool_state"] is False

    def test_tool_state_not_given_is_left_out(self):
        service, printer = _service()
        service.update_lane_snapshot(
            "ams1", "lane1", True, True, 1.0, spool_index=0)
        assert "tool_state" not in service._lane_snapshots["ams1:lane1"]

    def test_publishes_spool_loaded_on_transition(self):
        service, printer = _service()
        received = _record_events(service, "spool_loaded")
        service.update_lane_snapshot(
            "ams1", "lane1", False, False, 1.0, spool_index=0)
        service.update_lane_snapshot(
            "ams1", "lane1", True, True, 2.0, spool_index=0)
        assert received == [("spool_loaded", {
            "unit_name": "ams1", "lane_name": "lane1", "spool_index": 0,
            "eventtime": 2.0})]

    def test_publishes_spool_unloaded_on_transition(self):
        service, printer = _service()
        received = _record_events(service, "spool_unloaded")
        service.update_lane_snapshot(
            "ams1", "lane1", True, True, 1.0, spool_index=0)
        service.update_lane_snapshot(
            "ams1", "lane1", False, False, 2.0, spool_index=0)
        assert received == [("spool_unloaded", {
            "unit_name": "ams1", "lane_name": "lane1", "spool_index": 0,
            "eventtime": 2.0})]

    def test_event_falls_back_to_old_spool_index(self):
        """When the triggering call omits spool_index, the published event's
        spool_index must come from the previously-stored snapshot rather than
        being None."""
        service, printer = _service()
        received = _record_events(service, "spool_loaded")
        service.update_lane_snapshot("ams1", "lane1", False, False, 1.0, spool_index=3)
        service.update_lane_snapshot("ams1", "lane1", True, True, 2.0)
        assert [kw["spool_index"] for _, kw in received] == [3]

    def test_no_event_when_suppressed(self):
        service, printer = _service()
        received = _record_events(service, "spool_loaded")
        service.update_lane_snapshot(
            "ams1", "lane1", False, False, 1.0, spool_index=0)
        service.update_lane_snapshot(
            "ams1", "lane1", True, True, 2.0, spool_index=0, emit_spool_event=False)
        assert received == []
        assert service._lane_snapshots["ams1:lane1"]["lane_state"] is True

    def test_no_event_on_first_snapshot(self):
        service, printer = _service()
        received = _record_events(service, "spool_loaded")
        service.update_lane_snapshot(
            "ams1", "lane1", True, True, 1.0, spool_index=0)
        assert received == []

    def test_no_event_without_state_change(self):
        service, printer = _service()
        received = _record_events(service, "spool_loaded")
        service.update_lane_snapshot("ams1", "lane1", True, True, 1.0, spool_index=0)
        service.update_lane_snapshot("ams1", "lane1", True, False, 2.0, spool_index=0)
        assert received == []

    def test_no_event_without_any_spool_index(self):
        service, printer = _service()
        received = _record_events(service, "spool_loaded")
        service.update_lane_snapshot("ams1", "lane1", False, False, 1.0)
        service.update_lane_snapshot("ams1", "lane1", True, True, 2.0)
        assert received == []
        assert service._lane_snapshots["ams1:lane1"]["lane_state"] is True


class TestAMSHardwareServiceResolveLaneForSpool:
    def test_none_index_returns_none(self):
        service, printer = _service()
        service.registry.resolve_lane_name = MagicMock(return_value="lane1")
        assert service.resolve_lane_for_spool("ams1", None) is None
        service.registry.resolve_lane_name.assert_not_called()

    def test_invalid_index_returns_none(self):
        service, printer = _service()
        service.registry.resolve_lane_name = MagicMock(return_value="lane1")
        assert service.resolve_lane_for_spool("ams1", "not-a-number") is None
        assert service.resolve_lane_for_spool("ams1", [0]) is None
        service.registry.resolve_lane_name.assert_not_called()

    def test_uses_registry(self):
        service, printer = _service()
        service.registry.register_lane("lane1", "ams1", 0, "extruder1")
        assert service.resolve_lane_for_spool("ams1", "0") == "lane1"

    def test_unregistered_spool_returns_none(self):
        service, printer = _service()
        service.registry.register_lane("lane1", "ams1", 0, "extruder1")
        assert service.resolve_lane_for_spool("ams1", 1) is None


class TestAMSHardwareServiceResolveLaneForSpoolWithAfc:
    def test_uses_registry_when_available(self):
        service, printer = _service()
        service.registry.register_lane("lane1", "ams1", 0, "extruder1")
        _afc_with_unit(printer, {"lane_from_afc": "ams1:1"})

        assert service.resolve_lane_for_spool_with_afc("ams1", 0) == "lane1"

    def test_falls_back_to_afc_scan(self):
        service, printer = _service()
        _afc_with_unit(printer, {"lane1": "ams1:1"})  # slot = spool_index(0) + 1

        assert service.resolve_lane_for_spool_with_afc("ams1", 0) == "lane1"

    def test_no_afc_object_returns_none(self):
        service, printer = _service()
        printer.lookup_object = MagicMock(return_value=None)
        assert service.resolve_lane_for_spool_with_afc("ams1", 0) is None


class TestAMSHardwareServiceResolveLaneNameFromAfc:
    def test_matching_slot_returns_lane(self):
        service, printer = _service()
        _afc_with_unit(printer, {"lane1": "ams1:1", "lane2": "ams1:2"})
        assert service._resolve_lane_name_from_afc("ams1", "1") == "lane2"

    def test_none_spool_index_returns_none(self):
        service, printer = _service()
        _afc_with_unit(printer, {"lane1": "ams1:1"})
        assert service._resolve_lane_name_from_afc("ams1", None) is None

    def test_bad_spool_index_returns_none(self):
        service, printer = _service()
        _afc_with_unit(printer, {"lane1": "ams1:1"})
        assert service._resolve_lane_name_from_afc("ams1", "nope") is None
        assert service._resolve_lane_name_from_afc("ams1", [0]) is None

    def test_lookup_exception_returns_none(self):
        service, printer = _service()
        _afc_with_unit(printer, {"lane1": "ams1:1"})
        printer.lookup_object = MagicMock(side_effect=Exception("boom"))
        assert service._resolve_lane_name_from_afc("ams1", 0) is None

    def test_no_afc_returns_none(self):
        service, printer = _service()
        printer.lookup_object = MagicMock(return_value=None)
        assert service._resolve_lane_name_from_afc("ams1", 0) is None

    def test_no_units_attr_returns_none(self):
        service, printer = _service()
        printer.lookup_object = MagicMock(return_value=MagicMock(spec=[]))
        assert service._resolve_lane_name_from_afc("ams1", 0) is None

    def test_skips_unit_without_oams_name(self):
        service, printer = _service()
        unit_no_name = MagicMock(spec=["lanes"])
        unit_no_name.lanes = {"lane1": MagicMock(unit="ams1:1")}
        printer._afc.units = {"u1": unit_no_name}
        assert service._resolve_lane_name_from_afc("ams1", 0) is None

    def test_skips_mismatched_unit_name(self):
        service, printer = _service()
        other_unit = MagicMock()
        other_unit.oams_name = "other_ams"
        other_unit.lanes = {"other_lane": MagicMock(unit="ams1:1")}
        matching_unit = MagicMock()
        matching_unit.oams_name = "ams1"
        matching_unit.lanes = {"lane1": MagicMock(unit="ams1:1")}
        # `other_unit` is scanned (and skipped) before the matching one.
        printer._afc.units = {"u_other": other_unit, "u_match": matching_unit}

        assert service._resolve_lane_name_from_afc("ams1", 0) == "lane1"

    def test_unit_without_lanes_attr_returns_none(self):
        service, printer = _service()
        unit_obj = MagicMock(spec=["oams_name"])
        unit_obj.oams_name = "ams1"
        printer._afc.units = {"u1": unit_obj}
        assert service._resolve_lane_name_from_afc("ams1", 0) is None

    def test_lane_without_unit_is_skipped(self):
        service, printer = _service()
        _afc_with_unit(printer, {"no_unit": None, "empty_unit": "", "lane1": "ams1:1"})
        assert service._resolve_lane_name_from_afc("ams1", 0) == "lane1"

    def test_lane_without_colon_is_skipped(self):
        service, printer = _service()
        _afc_with_unit(printer, {"bad_lane": "no-colon-here"})
        assert service._resolve_lane_name_from_afc("ams1", 0) is None

    def test_unparseable_slot_is_skipped(self):
        service, printer = _service()
        _afc_with_unit(printer, {"bad_lane": "ams1:not-a-number", "lane1": "ams1:1"})
        assert service._resolve_lane_name_from_afc("ams1", 0) == "lane1"

    def test_slot_mismatch_returns_none(self):
        service, printer = _service()
        _afc_with_unit(printer, {"lane1": "ams1:99"})  # target slot is 0 + 1 = 1
        assert service._resolve_lane_name_from_afc("ams1", 0) is None

    def test_no_units_returns_none(self):
        service, printer = _service()
        printer._afc.units = {}
        assert service._resolve_lane_name_from_afc("ams1", 0) is None
