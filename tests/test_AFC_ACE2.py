"""Unit tests for extras/AFC_ACE2.py."""

from __future__ import annotations

import configparser
import importlib.util
import sys
import types
from typing import Any, Dict, List, Optional, Tuple

import pytest

from afc_lib.unit.ace.v1 import ACESerialError, ACETimeoutError
from extras.AFC_ACE2 import ACE2Connection, afcACE2, load_config_prefix
from tests.ace_helpers import (
    ace2_jam_message, AceConfig, AcePrinter, FakeAce2Connection, LaneSpec, make_ace2_unit,
    make_fake_ace_connection, make_gcmd,
)


def _exec_afc_ace2_with_blocked_dependency(blocked_module_name: str) -> None:
    """Execute a throw-away copy of extras/AFC_ACE2.py's module-level code with
    `blocked_module_name` forced to fail import, to exercise the file's top-level
    ``try: from X import Y / except: raise error(...)`` guards.

    This never touches the real, already-imported ``extras.AFC_ACE2`` module that
    the rest of this test suite depends on: the copy is loaded under a throwaway
    module name and discarded afterward, whether or not it raises. Blocking an
    import via ``sys.modules[name] = None`` makes any import of that name raise
    ImportError immediately, without touching the module itself.

    :param blocked_module_name: dotted module name to block
    """
    import extras.AFC_ACE2 as real_module
    fresh_name = "extras.AFC_ACE2_import_guard_probe"
    original_blocked_module = sys.modules.get(blocked_module_name)
    sys.modules[blocked_module_name] = None
    try:
        spec = importlib.util.spec_from_file_location(fresh_name, real_module.__file__)
        fresh = importlib.util.module_from_spec(spec)
        sys.modules[fresh_name] = fresh
        try:
            spec.loader.exec_module(fresh)
        finally:
            sys.modules.pop(fresh_name, None)
    finally:
        if original_blocked_module is not None:
            sys.modules[blocked_module_name] = original_blocked_module
        else:
            sys.modules.pop(blocked_module_name, None)


class TestModuleImportGuards:
    """Covers the module-level `try/except: raise error(...)` guards in
    AFC_ACE2.py, one per dependency import."""

    def test_afc_utils_error_str_import_failure_raises_configparser_error(self):
        """The very first guard imports ERROR_STR itself from afc_lib.utils, so it
        can't use ERROR_STR.format(...) in its own except clause."""
        with pytest.raises(configparser.Error) as exc_info:
            _exec_afc_ace2_with_blocked_dependency("afc_lib.utils")
        assert str(exc_info.value).startswith(
            "Error when trying to import afc_lib.utils.ERROR_STR")

    def test_afc_ace_v2_import_failure_raises_configparser_error(self):
        with pytest.raises(configparser.Error) as exc_info:
            _exec_afc_ace2_with_blocked_dependency("afc_lib.unit.ace.v2")
        assert str(exc_info.value).startswith(
            "Error trying to import afc_lib.unit.ace.v2, please rerun install-afc.sh")


class TestAfcACE2Init:
    def test_ace_uid_non_integer_raises_config_error(self):
        # "abc" cannot parse as int: the except ValueError branch leaves nums
        # empty, which then also fails the length-3 check below it.
        with pytest.raises(configparser.Error) as excinfo:
            make_ace2_unit(values={"ace_uid": "11,abc,33"})

        assert str(excinfo.value) == (
            "[AFC_ACE2 Ace2_1] ace_uid must be three integers 'uid1,uid2,uid3' "
            "(copy them from the discover line in AFC_ACE_serial.log); "
            "got '11,abc,33'")

    def test_ace_uid_wrong_count_raises_config_error(self):
        # Two valid integers parse fine, but still fail the length-3 check
        # without ever raising ValueError.
        with pytest.raises(configparser.Error) as excinfo:
            make_ace2_unit(values={"ace_uid": "11,22"})

        assert str(excinfo.value) == (
            "[AFC_ACE2 Ace2_1] ace_uid must be three integers 'uid1,uid2,uid3' "
            "(copy them from the discover line in AFC_ACE_serial.log); "
            "got '11,22'")


class TestLoadConfigPrefix:
    def test_returns_configured_afcace2_instance(self):
        # Reuses the first unit's already-registered hub/extruder section
        # names; load_config_prefix only constructs the instance, it does not
        # dereference them (that happens later, on handle_connect).
        unit = make_ace2_unit()
        printer = unit.printer
        cfg = {"serial_port": "/dev/ttyACM9", "hub": f"{unit.name}_hub",
              "extruder": "extruder", "ace_index": 3}
        config = AceConfig("AFC_ACE2 Ace2_2", printer, cfg)

        result = load_config_prefix(config)

        assert isinstance(result, afcACE2)
        assert result.name == "Ace2_2"
        assert result.serial_port == "/dev/ttyACM9"
        assert result.ace_index == 3


class TestAfcACE2ApplyFeedCheck:
    class RefusingLink(FakeAce2Connection):
        """A scripted link whose fire-and-forget sends raise, as a wedged port does."""
        error: Optional[BaseException] = None

        def send_command_async(self, method: str,
                               params: Optional[Dict[str, Any]] = None) -> None:
            """
            Record the send as the scripted link does, then raise .error.

            :param method: method name
            :param params: params dict
            """
            super().send_command_async(method, params)
            if self.error is not None:
                raise self.error

    def test_no_ace_returns_without_send(self):
        unit = make_ace2_unit(connection=None)

        unit._apply_feed_check()

        # Neither the info line of a send nor the warning of a failed one.
        assert unit.printer.logger.messages == []
        assert unit.printer.timeline == []

    def test_success_sends_and_logs_info(self):
        unit = make_ace2_unit(values={"feed_check_length": 150, "feed_error_length": 130})

        unit._apply_feed_check()

        assert unit._ace.async_commands == [
            ("set_feed_check", {"check_length": 150, "error_length": 130})]
        assert unit.printer.logger.messages == [
            ("info", "ACE2 Ace2_1: feed check set check_length=150 error_length=130")]

    def test_send_failure_logs_warning(self):
        printer = AcePrinter()
        link = make_fake_ace_connection(ace2=True, printer=printer, cls=self.RefusingLink)
        link.error = RuntimeError("serial down")
        unit = make_ace2_unit(printer=printer, connection=link)

        unit._apply_feed_check()

        assert link.async_commands == [
            ("set_feed_check", {"check_length": 200, "error_length": 185})]
        assert printer.logger.messages == [
            ("warning", "ACE2 Ace2_1: set_feed_check failed (non-fatal): serial down")]


class TestAfcACE2Staging:
    OFF = [("set_rfid_enable", {"index": s, "enable": False}) for s in range(4)]

    def test_defaults_skip_the_factory_autostage(self):
        unit = make_ace2_unit()
        assert (unit.skip_factory_autostage, unit.stage_initial_dist) == (True, 330.0)
        # Derived default: stage_initial_dist - 25.
        assert unit.eject_buffer == 305.0

    def test_eject_buffer_override_wins_over_the_derived_default(self):
        unit = make_ace2_unit(values={"eject_buffer": 200.0})
        assert (unit.stage_initial_dist, unit.eject_buffer) == (330.0, 200.0)

    def test_short_stage_initial_dist_clamps_eject_buffer_to_zero(self):
        # stage_initial_dist - 25 would be negative; the derived default clamps
        # to 0 instead of handing getfloat's minval=0.0 a rejected default.
        unit = make_ace2_unit(values={"stage_initial_dist": 5.0})
        assert (unit.stage_initial_dist, unit.eject_buffer) == (5.0, 25.0)

    def test_factory_staging_has_no_initial_load(self):
        unit = make_ace2_unit(values={"skip_factory_autostage": False,
                                      "stage_initial_dist": 300.0})
        assert unit.stage_initial_dist == 0.0
        # Factory autostaging (stage_initial_dist 0) keeps afcACE's own eject_buffer
        # default rather than deriving one from stage_initial_dist.
        assert unit.eject_buffer == 475.0

    def test_the_rfid_section_still_sets_them_for_the_unit(self):
        printer = AcePrinter()
        printer.add_section("AFC_ACE2_rfid", object(), {"skip_factory_autostage": False,
                                                        "stage_initial_dist": 300.0})
        unit = make_ace2_unit(printer=printer)
        # Its skip_factory_autostage False leaves staging to the firmware, so no distance.
        assert (unit.skip_factory_autostage, unit.stage_initial_dist) == (False, 0.0)

    def test_the_rfid_sections_distance_when_the_unit_skips(self):
        printer = AcePrinter()
        printer.add_section("AFC_ACE2_rfid", object(), {"stage_initial_dist": 300.0})
        unit = make_ace2_unit(printer=printer)
        assert (unit.skip_factory_autostage, unit.stage_initial_dist) == (True, 300.0)

    def test_the_unit_wins_over_the_rfid_section(self):
        printer = AcePrinter()
        printer.add_section("AFC_ACE2_rfid", object(), {"skip_factory_autostage": False,
                                                        "stage_initial_dist": 300.0})
        unit = make_ace2_unit(printer=printer, values={"skip_factory_autostage": True,
                                                       "stage_initial_dist": 400.0})
        assert (unit.skip_factory_autostage, unit.stage_initial_dist) == (True, 400.0)

    def test_identify_off_on_every_slot(self):
        unit = make_ace2_unit()

        unit._handle_ace_connected(unit, False)

        assert unit._ace.async_commands == self.OFF
        assert unit.printer.logger.messages == [
            ("info", "ACE2 Ace2_1: factory identify off for every slot")]

    def test_factory_staging_turns_identify_on(self):
        unit = make_ace2_unit(values={"skip_factory_autostage": False})

        unit._handle_ace_connected(unit, False)

        assert unit._ace.async_commands == [
            ("set_rfid_enable", {"index": s, "enable": True}) for s in range(4)]
        assert unit.printer.logger.messages == [
            ("info", "ACE2 Ace2_1: factory identify on for every slot")]

    def test_identify_left_alone_while_disconnected(self):
        unit = make_ace2_unit(connection=None)

        unit._handle_ace_connected(unit, False)

        assert unit._ace is None
        assert unit.printer.logger.messages == []

    def test_identify_failure_is_logged(self):
        printer = AcePrinter()
        link = make_fake_ace_connection(ace2=True, printer=printer,
                                        cls=TestAfcACE2ApplyFeedCheck.RefusingLink)
        link.error = RuntimeError("serial down")
        unit = make_ace2_unit(printer=printer, connection=link)

        unit._handle_ace_connected(unit, False)

        # The first send raised, so the rest of the slots were not sent.
        assert link.async_commands == [self.OFF[0]]
        assert printer.logger.messages == [
            ("warning", "ACE2 Ace2_1: factory identify off failed (non-fatal): serial down")]

    def test_another_units_connect_is_left_alone(self):
        unit = make_ace2_unit()

        unit._handle_ace_connected(object(), False)

        assert unit._ace.async_commands == []

    def test_connect_turns_identify_off(self):
        unit = make_ace2_unit(connect=False)

        with unit.printer.connections.routed():
            unit._deferred_ace_connect(unit.printer.reactor.monotonic())

        sent = [cmd for cmd in unit._ace.async_commands if cmd[0] == "set_rfid_enable"]
        assert sent == self.OFF
        assert ("afc_ace:connected", (unit, False)) in unit.printer.events

    @pytest.mark.parametrize("values,initial", [
        ({}, 330.0), ({"stage_initial_dist": 250.0}, 250.0),
        ({"skip_factory_autostage": False}, 0.0)])
    def test_staging_starts_from_the_initial_load(self, values, initial):
        unit = make_ace2_unit(lanes=[LaneSpec("lane0", prep=True)], values=values)
        seen = []

        def begin(lane: Any, ctx: Dict[str, Any], gcmd: Any) -> None:
            """
            :param lane: lane being staged
            :param ctx: the stage context
            :param gcmd: command context of the load
            """
            seen.append(ctx["initial"])
            ctx["removed"] = True                        # stop before any feed

        unit.printer.register_event_handler("afc_ace:stage_probe_begin", begin)

        assert unit._feed_to_hub_probing(unit.lanes["lane0"], 0, dist_hub=200.0,
                                         gcmd="callback") is False
        assert seen == [initial]


class TestAfcACE2CheckStuck:
    STUCK = "stuck spool (encoder saw no movement while feeding)"

    @staticmethod
    def _unit(**kwargs: Any) -> afcACE2:
        """
        :param kwargs: make_ace2_unit keywords over the defaults
        :return afcACE2: printing, lane1 (slot 0) loaded in the tool, lane2 (slot 1) prepped
        """
        options: Dict[str, Any] = {
            "lanes": [LaneSpec("lane1", prep=True, tool_loaded=True),
                      LaneSpec("lane2", prep=True)],
            "in_print": True}
        options.update(kwargs)
        return make_ace2_unit(**options)

    @staticmethod
    def _status(*slot_states: str) -> Dict[str, Any]:
        """
        :param slot_states: each slot's slot_status
        :return dict: a decoded GET_STATUS result
        """
        return {"status": "ready",
                "slots": [{"index": index, "slot_status": state}
                          for index, state in enumerate(slot_states)]}

    def test_jam_on_active_slot_schedules_handler_once(self):
        unit = self._unit(feed_assist_active=[0])
        printer = unit.printer

        unit._check_stuck(self._status("stuck_error", "ready"))
        unit._check_stuck(self._status("stuck_error", "ready"))

        assert unit._stuck_tripped is True
        # Deferred once for both heartbeats, and nothing paused yet.
        assert len(printer.reactor.pending) == 1
        assert printer.afc.error.AFC_error.calls == []
        printer.reactor.run_callbacks()
        assert unit._ace.commands == [("get_status", {}), ("stop_feed_assist", {"index": 0})]
        assert printer.afc.error.AFC_error.calls == [
            ((ace2_jam_message("lane1", self.STUCK),), {"pause": True, "gcmd": "callback"})]
        assert printer.logger.messages == []

    @pytest.mark.parametrize("state,what", [
        ("stuck_error", STUCK),
        ("tangled_error", "tangled spool"),
        ("assist_error", "feed-assist slip (encoder fell behind the motor)"),
        ("motor_error", "motor error"),
    ])
    def test_all_jam_states_trip(self, state, what):
        unit = self._unit()

        unit._check_stuck(self._status(state, "ready"))

        assert unit._stuck_tripped is True
        assert len(unit.printer.reactor.pending) == 1
        # The deferred handler is told the lane and the state that tripped.
        unit.printer.reactor.run_callbacks()
        assert unit.printer.afc.error.AFC_error.calls == [
            ((ace2_jam_message("lane1", what),), {"pause": True, "gcmd": "callback"})]
        assert unit.printer.logger.messages == []

    def test_recovery_rearms_latch(self):
        unit = self._unit()

        unit._check_stuck(self._status("tangled_error"))
        assert unit._stuck_tripped is True
        unit._check_stuck(self._status("ready"))
        assert unit._stuck_tripped is False
        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is True
        assert len(unit.printer.reactor.pending) == 2
        assert unit.printer.logger.messages == []

    @pytest.mark.parametrize("state", [
        "ready", "assisting", "feeding", "feed_error", "rollback_error", "preload_error",
        "unknown"])
    def test_healthy_slot_never_trips(self, state):
        # Feed, rollback and preload errors belong to loading, not to a jam.
        unit = self._unit()
        unit._stuck_tripped = True

        unit._check_stuck(self._status(state))

        # Re-armed for the next jam.
        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_idle_slot_error_never_trips(self):
        # Only the active lane's slot counts: a stale error on idle lane2
        # cannot pause a healthy print.
        unit = self._unit()
        unit._stuck_tripped = True

        unit._check_stuck(self._status("ready", "stuck_error"))

        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_detection_disabled_by_config(self):
        # Not printing, so reaching the print-state check would clear the latch.
        unit = self._unit(values={"stuck_spool_detection": False}, in_print=False)
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is True
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_not_printing_resets_and_skips(self):
        unit = self._unit(in_print=False)
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_paused_print_resets_and_skips(self):
        unit = self._unit(paused=True)
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_no_active_lane_resets_and_skips(self):
        unit = self._unit(lanes=[LaneSpec("lane1", prep=True), LaneSpec("lane2", prep=True)])
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_active_lane_missing_from_slot_map_skips(self):
        unit = self._unit()
        del unit._slot_map["lane1"]
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        # Returned without touching the latch: no slot to read.
        assert unit._stuck_tripped is True
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_malformed_status_is_ignored(self):
        unit = self._unit()
        unit._stuck_tripped = True

        # Each returns without reading a state, so the latch is not re-armed:
        # no slots key, slots not a list (even a tuple of healthy entries), the
        # active slot out of range, and a slot entry that is not a dict.
        for result in ({}, {"slots": "garbage"}, {"slots": ({"slot_status": "ready"},)},
                       {"slots": []}, {"slots": ["not-a-dict"]}):
            unit._check_stuck(result)
            assert unit._stuck_tripped is True

        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []


class TestAfcACE2HandleEncoderJam:
    class UnreadableLink(FakeAce2Connection):
        """A scripted link whose state cannot be read, as a port torn down mid-call."""

        @property
        def connected(self) -> bool:
            """
            :return bool: never; reading it raises
            """
            error_str = "link state unreadable"
            raise OSError(error_str)

    @staticmethod
    def _unit(**kwargs: Any) -> afcACE2:
        """
        :param kwargs: make_ace2_unit keywords over the defaults
        :return afcACE2: lane1 (slot 0) and lane2 (slot 1), both assisting
        """
        options: Dict[str, Any] = {
            "lanes": [LaneSpec("lane1", prep=True, tool_loaded=True),
                      LaneSpec("lane2", prep=True)],
            "in_print": True, "feed_assist_active": [0, 1]}
        options.update(kwargs)
        return make_ace2_unit(**options)

    def test_stuck_error_stops_assist_and_pauses_via_afc(self):
        unit = self._unit()
        printer = unit.printer
        message = ace2_jam_message(
            "lane1", "stuck spool (encoder saw no movement while feeding)")

        unit._handle_encoder_jam("lane1", 0, "stuck_error")

        # Assist on the jammed slot stops before the pause.
        assert unit._feed_assist_active == {1}
        assert printer.timeline == [("send_command", ("get_status", {})),
                                    ("send_command", ("stop_feed_assist", {"index": 0})),
                                    ("AFC_error", message)]
        assert printer.afc.error.AFC_error.calls == [
            ((message,), {"pause": True, "gcmd": "callback"})]
        assert printer.gcode.run_script_from_command.calls == []
        assert printer.logger.messages == []

    @pytest.mark.parametrize("state,what", [
        ("tangled_error", "tangled spool"),
        ("assist_error", "feed-assist slip (encoder fell behind the motor)"),
        ("motor_error", "motor error"),
        ("weird_error", "weird_error"),
    ])
    def test_pretty_message_per_state(self, state, what):
        # An unknown state is named as the firmware gave it.
        unit = self._unit()

        unit._handle_encoder_jam("lane2", 1, state)

        assert unit._feed_assist_active == {0}
        assert unit.printer.afc.error.AFC_error.calls == [
            ((ace2_jam_message("lane2", what),), {"pause": True, "gcmd": "callback"})]
        assert unit.printer.logger.messages == []

    def test_stop_assist_exception_is_swallowed(self):
        printer = AcePrinter()
        link = make_fake_ace_connection(ace2=True, printer=printer, cls=self.UnreadableLink)
        unit = self._unit(printer=printer, connection=link)

        unit._handle_encoder_jam("lane1", 0, "stuck_error")

        # Stopping assist raised, and the pause still went through AFC.
        assert unit._feed_assist_active == {0, 1}
        assert link.commands == []
        assert printer.afc.error.AFC_error.calls == [
            ((ace2_jam_message("lane1", "stuck spool (encoder saw no movement while "
                                        "feeding)"),), {"pause": True, "gcmd": "callback"})]
        assert printer.gcode.run_script_from_command.calls == []
        assert printer.logger.messages == []

    def test_afc_error_failure_falls_back_to_gcode_pause(self):
        unit = self._unit()
        printer = unit.printer
        printer.afc.error.AFC_error.raises = RuntimeError("afc down")
        message = ace2_jam_message(
            "lane1", "stuck spool (encoder saw no movement while feeding)")

        unit._handle_encoder_jam("lane1", 0, "stuck_error")

        assert printer.afc.error.AFC_error.calls == [
            ((message,), {"pause": True, "gcmd": "callback"})]
        assert printer.logger.messages == [("error", message)]
        assert printer.gcode.run_script_from_command.calls == [(("PAUSE",), {})]
        assert printer.gcode.run_script.calls == []
        assert unit._feed_assist_active == {1}


class TestAfcACE2MakeConnection:
    def test_builds_ace2_connection(self):
        unit = make_ace2_unit(values={"ace_index": 2, "ace_uid": "11, 22, 33"})
        printer = unit.printer

        conn = unit._make_connection(printer.reactor, "/dev/ttyACE2", printer.logger, 230400)

        assert type(conn) is ACE2Connection
        assert conn._serial_port == "/dev/ttyACE2"
        assert conn._baud_rate == 230400
        # The unit's autodetect binding travels with the connection.
        assert conn._ace_index == 2
        assert conn._ace_uid == (11, 22, 33)
        assert conn._reactor is printer.reactor
        assert conn._logger is printer.logger
        assert conn.connected is False
        assert printer.logger.messages == []


class TestAfcACE2ReaderSiblingSlot:
    def test_pairs_within_range(self):
        # Two readers: slots 0 and 1 share one, slots 2 and 3 the other.
        unit = make_ace2_unit()

        assert [unit._reader_sibling_slot(slot) for slot in range(4)] == [1, 0, 3, 2]

    def test_out_of_range_sibling_returns_none(self):
        unit = make_ace2_unit()

        assert unit._reader_sibling_slot(100) is None
        assert unit._reader_sibling_slot(4) is None
        assert unit._reader_sibling_slot(-1) is None


class TestAce2EncoderScale:
    def test_encoder_scale_constant(self):
        # The encoder reads 1.2342 per commanded mm, so at feed_error_length 185
        # it reaches 228.3: a feed_check_length of 228 fits, 229 never could.
        unit = make_ace2_unit(values={"feed_check_length": 228, "feed_error_length": 185})
        assert (unit.feed_check_length, unit.feed_error_length) == (228, 185)

        with pytest.raises(configparser.Error) as excinfo:
            make_ace2_unit(values={"feed_check_length": 229, "feed_error_length": 185})

        assert str(excinfo.value) == (
            "[AFC_ACE2 Ace2_1] feed_check_length (229) must be < feed_error_length * 1.2342 "
            "= 228, otherwise the encoder can never reach it and every feed raises "
            "FEED_ERROR. Lower feed_check_length to widen tolerance (tolerance_mm ~= "
            "feed_error_length - feed_check_length / 1.2342).")


class TestAfcACE2UsesFirmwareRfid:
    def test_v2_uses_firmware_rfid_false(self):
        # The ACE 2 reads tags host-side, so even on a live link with tag data
        # to give, the startup inventory sends no firmware get_filament_info.
        unit = make_ace2_unit(lanes=["lane1", "lane2"])
        unit._ace.set_reply("get_filament_info", {"index": 0, "sku": "PLA-1", "type": "PLA"})

        unit._sync_inventory()

        assert unit._ace.connected is True
        assert unit._ace.commands == []
        assert unit._slot_inventory == [{}, {}, {}, {}]
        assert unit.printer.logger.messages == []


class TestAfcACE2CmdIdentify:
    def test_registered_for_the_unit(self):
        unit = make_ace2_unit()

        handler = unit.printer.gcode.mux_commands[("AFC_ACE_IDENTIFY", "UNIT", "Ace2_1")]

        assert handler == unit.cmd_AFC_ACE_IDENTIFY

    def test_not_connected(self):
        unit = make_ace2_unit()
        unit._ace.connected = False
        gcmd = make_gcmd()

        unit.cmd_AFC_ACE_IDENTIFY(gcmd)

        assert gcmd.messages == [("info", "ACE not connected")]
        assert unit._ace.commands == []

    def test_without_link(self):
        unit = make_ace2_unit(connection=None)
        gcmd = make_gcmd()

        unit.cmd_AFC_ACE_IDENTIFY(gcmd)

        assert gcmd.messages == [("info", "ACE not connected")]

    def test_success_sends_flash_led(self):
        unit = make_ace2_unit()
        gcmd = make_gcmd()

        unit.cmd_AFC_ACE_IDENTIFY(gcmd)

        assert unit._ace.commands == [("flash_led", {})]
        assert gcmd.messages == [("info", "Ace2_1: blinking its lane LEDs")]
        assert unit.printer.logger.messages == []

    def test_error(self):
        unit = make_ace2_unit()
        unit._ace.set_reply("flash_led", RuntimeError("timed out"))
        gcmd = make_gcmd()

        unit.cmd_AFC_ACE_IDENTIFY(gcmd)

        assert gcmd.messages == [("info", "Error blinking Ace2_1: timed out")]
        assert unit._ace.commands == [("flash_led", {})]


class TestAfcACE2ClearTipSnag:
    #: GET_SENSOR_STATE with slot 3 dragged to the full end, then back at rest.
    CAUGHT = {"slot_sensors": [{"buf_rst": True, "buf_back": False}] * 3
              + [{"buf_rst": False, "buf_back": False}], "buf_feed": True}
    REST = {"slot_sensors": [{"buf_rst": True, "buf_back": False}] * 4, "buf_feed": False}

    @staticmethod
    def _unit(**values: Any) -> Tuple[afcACE2, Any]:
        """
        :param values: [AFC_ACE2] options
        :return tuple: the unit and lane3 (slot 3)
        """
        unit = make_ace2_unit(lanes=[LaneSpec("lane3", slot=3, prep=True)], values=values)
        return unit, unit.lanes["lane3"]

    def test_backs_off_and_logs_the_buffer_before_and_after(self):
        unit, lane = self._unit()
        unit._ace.set_reply("get_sensor_state", self.CAUGHT, self.REST)

        unit._clear_tip_snag(3, lane)

        assert [c for c in unit._ace.commands if c[0] == "unwind_filament"] == [
            ("unwind_filament", {"index": 3, "length": 5.0, "speed": 100.0, "mode": "normal"})]
        assert unit.logger.messages == [
            ("info", "ACE load: lane3 backing off 5mm to free a caught tip "
                     "(buffer buf_rst=0 buf_back=0 bit16=1)"),
            ("debug", "ACE wait: slot 3 short move (5mm) completed before motion was "
                      "observed, treating as done"),
            ("info", "ACE load: lane3 after back-off, buffer buf_rst=1 buf_back=0 bit16=0")]

    def test_settles_before_the_second_read(self):
        unit, lane = self._unit()
        unit._ace.set_reply("get_sensor_state", self.CAUGHT)
        start = unit.afc.reactor.monotonic()

        unit._clear_tip_snag(3, lane)

        reads = [c for c in unit._ace.commands if c[0] == "get_sensor_state"]
        assert len(reads) == 2
        assert unit.afc.reactor.monotonic() - start >= 0.5
        assert unit.logger.messages[-1] == (
            "info", "ACE load: lane3 after back-off, buffer buf_rst=0 buf_back=0 bit16=1")

    def test_unreadable_sensors_still_back_off(self):
        unit, lane = self._unit()
        unit._ace.set_reply("get_sensor_state", RuntimeError("no reply"), self.REST)

        unit._clear_tip_snag(3, lane)

        assert [c[0] for c in unit._ace.commands].count("unwind_filament") == 1
        assert unit.logger.messages[0] == (
            "info", "ACE load: lane3 backing off 5mm to free a caught tip (buffer unread)")

    def test_failed_back_off_warns_and_returns(self):
        unit, lane = self._unit()
        unit._ace.set_reply("get_sensor_state", self.REST)
        unit._ace.set_reply("unwind_filament", RuntimeError("refused"))

        unit._clear_tip_snag(3, lane)

        assert unit.logger.messages[-1] == (
            "warning", "ACE load: lane3 back-off failed: refused")

    def test_zero_length_turns_it_off(self):
        unit, lane = self._unit(snag_backoff_length=0)

        unit._clear_tip_snag(3, lane)

        assert unit._ace.commands == []
        assert unit.logger.messages == []

    def test_not_connected_does_nothing(self):
        unit, lane = self._unit()
        unit._ace.connected = False

        unit._clear_tip_snag(3, lane)

        assert unit._ace.commands == []
        assert unit.logger.messages == []

    def test_load_backs_off_before_each_resend(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane = self._unit(load_approach_length=0, load_retry_timeout=1.0, feed_speed=80)
        lane.hub_obj.afc_bowden_length = 3900.0
        unit._ace.set_reply("get_sensor_state", self.REST)

        def on_move(method: str, params: Dict[str, Any]) -> None:
            """
            :param method: the move
            :param params: its params
            """
            if len([m for m in wire.moves() if m[0] == "feed_filament"]) == 2:
                lane.extruder_obj.tool_start_state = True
        wire = AceP1Wire(unit, on_move=on_move)
        wire.stall(True, False, False)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        feed = ("feed_filament", {"index": 3, "length": 3960.0, "speed": 80.0})
        back = ("unwind_filament", {"index": 3, "length": 5.0, "speed": 100.0, "mode": "normal"})
        push = ("feed_filament", {"index": 3, "length": 20.0, "speed": 25.0})
        assert wire.moves() == [feed, back, feed, push]


class RamStubBuffer:
    """An [AFC_buffer] with type: ace as _ram_to_buffer reads it."""

    type = "ace"

    def __init__(self, **values: Any) -> None:
        self.approach_length = 100.0
        self.poll_interval = 0.1
        self.still_seconds = 0.3
        self.still_eps_mm = 1.0
        self.stall_seconds = 3.0
        self.max_extra_length = 150.0
        self.arrival_timeout = 30.0
        self.engage_extra_seconds = 2.0
        self.engage_push_length = 50.0
        self.engage_retries = 2
        self.advance_state = False
        self.__dict__.update(values)
        self.arrivals: List[Tuple[str, int, float]] = []

    def mark_arrival(self, lane: Any, unit: Any, slot: int, pushed_mm: float) -> None:
        self.arrivals.append((lane.name, slot, pushed_mm))


class TestAfcACE2RamToBuffer:
    @staticmethod
    def sensors(full: bool) -> Dict[str, Any]:
        """
        :param full: the shared full switch
        :return dict: a GET_SENSOR_STATE result
        """
        return {"slot_sensors": [{"buf_rst": not full, "buf_back": False}] * 4,
                "buf_feed": full}

    @staticmethod
    def held(pressed: bool) -> Dict[str, Any]:
        """
        :param pressed: slot 3's own buffer is pressed forward
        :return dict: a GET_SENSOR_STATE result with slot 1 resting full, which holds
            the shared full switch on
        """
        rest = {"buf_rst": True, "buf_back": False}
        forward = {"buf_rst": False, "buf_back": False}
        return {"slot_sensors": [rest, forward, rest, forward if pressed else rest],
                "buf_feed": True}

    @staticmethod
    def feed(*decoders: int) -> List[Dict[str, Any]]:
        """
        :param decoders: slot 3's encoder count, one per read
        :return list: GET_FEED_INFO results
        """
        return [{"feed_info": [{}, {}, {}, {"length": d, "decoder": d, "steps": 0}]}
                for d in decoders]

    def _unit(self, **values: Any) -> Tuple[afcACE2, Any, RamStubBuffer]:
        """
        :param values: RamStubBuffer overrides
        :return tuple: the unit, lane3 and its buffer
        """
        unit = make_ace2_unit(lanes=[LaneSpec("lane3", slot=3, prep=True)])
        lane = unit.lanes["lane3"]
        buf = RamStubBuffer(**values)
        lane.buffer_obj = buf
        lane.extruder_obj.tool_start = "buffer"
        return unit, lane, buf

    def test_ram_buffer_only_for_an_ace_buffer_as_tool_start(self):
        unit, lane, buf = self._unit()
        assert unit._ram_buffer(lane) is buf

        lane.extruder_obj.tool_start = "tool_start_pin"
        assert unit._ram_buffer(lane) is None

        lane.extruder_obj.tool_start = "buffer"
        buf.type = "FPS_PSF"
        assert unit._ram_buffer(lane) is None

    def test_full_and_still_is_arrival(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", *([self.sensors(False)] * 3
                                                 + [self.sensors(True)]))
        unit._ace.set_reply("get_feed_info", *self.feed(0, 20, 40, 45, 45, 45, 45, 45))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 45.0)]
        assert ("start_feed_assist", {"index": 3}) in unit._ace.commands
        assert unit.logger.messages == [
            ("info", "ACE Ace2_1: lane3 reached the extruder, buffer full after 45mm "
                     "of feed assist")]

    def test_a_feed_that_already_filled_the_buffer_is_arrival(self):
        # The assist has nothing left to push: its motor stays at 0 and the
        # encoder springs back a step, which the unit reports as 80883mm.
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(True))
        unit._ace.set_reply("get_feed_info",
                            {"feed_info": [{}, {}, {}, {"steps": 6, "decoder": 80883}]})

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 0.0)]
        assert unit.logger.messages == [
            ("info", "ACE Ace2_1: lane3 reached the extruder, buffer full after 0mm "
                     "of feed assist")]

    def test_another_lane_resting_full_is_not_arrival(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", *([self.held(False)] * 9 + [self.held(True)]))
        # the pause at 10mm is long enough to count as still
        unit._ace.set_reply("get_feed_info",
                            *self.feed(0, 10, 10, 10, 10, 10, 10, 10, 30, 45, 45))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 45.0)]
        assert unit.logger.messages == [
            ("info", "ACE Ace2_1: lane3 reached the extruder, buffer full after 45mm "
                     "of feed assist")]

    def test_full_while_still_moving_is_not_arrival_yet(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(True))
        unit._ace.set_reply("get_feed_info", *self.feed(0, 10, 20, 30, 30, 30, 30, 30))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 30.0)]

    def test_a_new_push_counting_from_zero_adds_on(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", *([self.sensors(False)] * 4
                                                 + [self.sensors(True)]))
        unit._ace.set_reply("get_feed_info", *self.feed(0, 20, 25, 5, 12, 12, 12, 12, 12))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 37.0)]

    def test_still_without_full_is_a_jam(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(False))
        unit._ace.set_reply("get_feed_info", *self.feed(0, 15, 15))

        reason = unit._ram_to_buffer(3, lane, 100.0)

        assert reason == ("the filament stopped after 15mm of feed assist without filling "
                          "the buffer, check for a jam")
        assert buf.arrivals == []
        assert ("stop_feed_assist", {"index": 3}) in unit._ace.commands

    def test_pushing_past_the_approach_gives_up(self):
        unit, lane, buf = self._unit(max_extra_length=20.0)
        unit._ace.set_reply("get_sensor_state", self.sensors(False))
        unit._ace.set_reply("get_feed_info", *self.feed(*range(0, 400, 10)))

        reason = unit._ram_to_buffer(3, lane, 50.0)

        assert reason == ("feed assist pushed 80mm without filling the buffer, check the "
                          "bowden length")
        assert buf.arrivals == []

    def test_times_out_without_readings(self):
        unit, lane, buf = self._unit(arrival_timeout=2.0)
        unit._ace.set_reply("get_sensor_state", RuntimeError("no reply"))

        assert unit._ram_to_buffer(3, lane, 100.0) == (
            "the buffer did not fill within 2s (0mm pushed)")

    def test_assist_that_will_not_start(self):
        unit, lane, buf = self._unit()
        unit._ace.connected = False

        assert unit._ram_to_buffer(3, lane, 100.0) == "feed assist would not start on slot 3"

    def test_load_stops_short_and_skips_the_retry_pulses(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = self._unit()
        unit.load_approach_length = 30.0
        lane.hub_obj.afc_bowden_length = 1800.0
        rams: List[float] = []

        def ram(slot: int, cur_lane: Any, approach: float) -> str:
            rams.append(approach)
            buf.advance_state = True
            return ""
        unit._ram_to_buffer = ram
        unit._confirm_engaged = lambda slot, cur_lane, distance, speed: ""
        wire = AceP1Wire(unit)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        feeds = [m for m in wire.moves() if m[0] == "feed_filament"]
        # The bowden feed stops approach_length short; no approach feed or pulses follow.
        assert [m[1]["length"] for m in feeds] == [1760.0]
        assert rams == [100.0]

    def test_load_fails_when_the_ram_does(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = self._unit()
        lane.hub_obj.afc_bowden_length = 1800.0
        unit._ram_to_buffer = lambda slot, cur_lane, approach: "jammed"
        AceP1Wire(unit)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is False

        failures = unit.afc.error.handle_lane_failure.calls
        assert failures[-1][0][1] == "lane3 did not reach the extruder: jammed"


class TestAfcACE2AdvanceToolStn:
    @staticmethod
    def _unit() -> Tuple[afcACE2, Any, List[Tuple[Any, ...]]]:
        """
        :return tuple: the unit, lane3 with the unit's buffer as its toolhead sensor, and
            the extruder moves made
        """
        unit, lane, _buf = TestAfcACE2RamToBuffer()._unit()
        moves: List[Tuple[Any, ...]] = []
        unit.afc.move_e_pos = lambda *args: moves.append(args)
        return unit, lane, moves

    def test_a_lane_on_the_buffer_gets_the_extruder_move_and_no_feed(self):
        unit, lane, moves = self._unit()
        unit._feed_assist_active.add(3)

        unit._advance_tool_stn(lane, lane.extruder_obj, 3, 72.0)

        assert moves == [(72.0, 25.0, "tool stn")]
        assert unit._ace.commands == []
        assert unit._feed_assist_active == {3}
        assert unit.logger.messages == []

    def test_a_lane_with_its_own_toolhead_sensor_is_fed_alongside(self):
        unit, lane, moves = self._unit()
        lane.extruder_obj.tool_start = "tool_start_pin"

        unit._advance_tool_stn(lane, lane.extruder_obj, 3, 72.0)

        assert moves == [(72.0, 25.0, "tool stn")]
        assert unit._ace.commands[:2] == [
            ("get_status", {}),
            ("feed_filament", {"index": 3, "length": 20.0, "speed": 25.0})]
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 short move (20mm) completed before motion was "
                      "observed, treating as done")]


class TestAfcACE2ConfirmEngaged:
    sensors = staticmethod(TestAfcACE2RamToBuffer.sensors)
    feed = staticmethod(TestAfcACE2RamToBuffer.feed)

    def _unit(self) -> Tuple[afcACE2, Any, RamStubBuffer]:
        """
        :return tuple: the unit, lane3 with assist running on slot 3, and its buffer
        """
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        unit._feed_assist_active.add(3)
        unit._ace.set_reply("get_feed_info", *self.feed(10))
        return unit, lane, buf

    def test_a_drain_confirms_it(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(True), self.sensors(True),
                            self.sensors(False))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == ""

        assert unit.logger.messages == [
            ("info", "ACE Ace2_1: lane3 taken by the extruder, the buffer drained")]

    def test_a_drain_shows_while_another_lane_holds_the_full_switch(self):
        unit, lane, buf = self._unit()
        held = TestAfcACE2RamToBuffer.held
        unit._ace.set_reply("get_sensor_state", held(True), held(True), held(False))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == ""

        assert not [c for c in unit._ace.commands if c[0] == "feed_filament"]
        assert unit.logger.messages == [
            ("info", "ACE Ace2_1: lane3 taken by the extruder, the buffer drained")]

    def test_staying_full_pushes_again_then_fails(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(True))
        moves: List[Tuple[float, float, str]] = []
        unit.afc.move_e_pos = lambda dist, speed, label="", wait_tool=False: moves.append(
            (dist, speed, label))
        start = unit.afc.reactor.monotonic()

        reason = unit._confirm_engaged(3, lane, 36.0, 25.0)

        assert reason == ("the buffer stayed full while the extruder pulled 36mm and after "
                          "2 more pushes, so the filament is stopped short of the gears "
                          "(check for a catch or snag)")
        assert moves == [(36.0, 25.0, "engage retry"), (36.0, 25.0, "engage check")] * 2
        pushes = [c for c in unit._ace.commands if c[0] == "feed_filament"]
        assert pushes == [("feed_filament", {"index": 3, "length": 50.0, "speed": 50.0})] * 2
        # each watch gave the whole tool_stn move (1.44s) plus engage_extra_seconds
        assert unit.afc.reactor.monotonic() - start >= 3 * 3.44
        assert unit._ace.commands[-1] == ("stop_feed_assist", {"index": 3})
        assert [m for m in unit.logger.messages if m[0] == "info"] == [
            ("info", "ACE Ace2_1: lane3 not taken by the extruder yet, pushing 50mm again "
                     "(try 1/2)"),
            ("info", "ACE Ace2_1: lane3 not taken by the extruder yet, pushing 50mm again "
                     "(try 2/2)")]

    def test_a_push_that_gets_it_through_passes(self):
        unit, lane, buf = self._unit()
        unit.afc.move_e_pos = lambda *a, **k: None
        full = [self.sensors(True)] * 40
        unit._ace.set_reply("get_sensor_state", *(full + [self.sensors(False)]))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == ""

        assert len([c for c in unit._ace.commands if c[0] == "feed_filament"]) == 1
        assert unit.logger.messages[-1] == (
            "info", "ACE Ace2_1: lane3 taken by the extruder, the buffer drained")

    def test_a_push_that_stalls_is_stopped(self):
        # The filament is against the gears from the start, so the encoder
        # never counts: at 50mm/s the read 0.125s in shows 6mm of motor alone.
        unit, lane, buf = self._unit()
        buf.poll_interval = 0.125
        run = Ace2GearsRun(unit, speed=50.0, gears=0.0)
        unit.afc.move_e_pos = lambda *a, **k: None

        reason = unit._confirm_engaged(3, lane, 36.0, 25.0)

        assert reason == ("the buffer stayed full while the extruder pulled 36mm and after "
                          "2 more pushes, so the filament is stopped short of the gears "
                          "(check for a catch or snag)")
        push = ("feed_filament", {"index": 3, "length": 50.0, "speed": 50.0})
        assert [c for c in unit._ace.commands
                if c[0] in ("feed_filament", "stop_feed_filament")] == [push, FEED_STOP] * 2
        assert run.count == 6.0

    def test_a_push_that_moves_the_filament_runs_its_length(self):
        unit, lane, buf = self._unit()
        buf.poll_interval = 0.125
        run = Ace2GearsRun(unit, speed=50.0, switches=Ace2GearsRun.FORWARD)
        unit.afc.move_e_pos = lambda *a, **k: None

        unit._confirm_engaged(3, lane, 36.0, 25.0)

        assert len(run.moves()) == 2
        assert run.sent("stop_feed_filament") == 0
        assert (run.count, run.decoder) == (50.0, 50.0)

    def test_no_retries_fails_at_once(self):
        unit, lane, buf = self._unit()
        buf.engage_retries = 0
        unit._ace.set_reply("get_sensor_state", self.sensors(True))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == (
            "the buffer stayed full while the extruder pulled 36mm, so the filament is "
            "stopped short of the gears (check for a catch or snag)")
        assert not [c for c in unit._ace.commands if c[0] == "feed_filament"]

    def test_no_readings_fails(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", RuntimeError("no reply"))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == (
            "the unit's buffer could not be read")

    def test_no_tool_stn_warns_and_passes(self):
        unit, lane, buf = self._unit()

        assert unit._confirm_engaged(3, lane, 0.0, 25.0) == ""

        assert unit.logger.messages[0] == (
            "warning", "ACE Ace2_1: lane3 has no tool_stn move, so there is nothing to "
                       "confirm the extruder took it")

    def test_no_tool_stn_stops_an_assist_the_lane_does_not_keep(self):
        unit, lane, buf = self._unit()
        lane.use_feed_assist = False

        assert unit._confirm_engaged(3, lane, 0.0, 25.0) == ""

        assert unit._ace.commands[-1] == ("stop_feed_assist", {"index": 3})

    def test_a_push_that_fails_is_logged_and_the_check_goes_on(self):
        unit, lane, buf = self._unit()
        buf.engage_retries = 1
        unit._ace.set_reply("get_sensor_state", self.sensors(True))

        def no_move(*args: Any, **kwargs: Any) -> None:
            raise RuntimeError("no extruder")
        unit.afc.move_e_pos = no_move

        reason = unit._confirm_engaged(3, lane, 36.0, 25.0)

        assert reason == ("the buffer stayed full while the extruder pulled 36mm and after "
                          "1 more push, so the filament is stopped short of the gears "
                          "(check for a catch or snag)")
        assert unit.logger.messages == [
            ("info", "ACE Ace2_1: lane3 not taken by the extruder yet, pushing 50mm again "
                     "(try 1/1)"),
            ("warning", "ACE Ace2_1: lane3 push retry failed: no extruder")]
        assert not [c for c in unit._ace.commands if c[0] == "feed_filament"]

    def test_load_fails_when_the_extruder_did_not_take_it(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        lane.hub_obj.afc_bowden_length = 1800.0

        def ram(slot: int, cur_lane: Any, approach: float) -> str:
            buf.advance_state = True
            return ""
        unit._ram_to_buffer = ram
        unit._confirm_engaged = lambda slot, cur_lane, distance, speed: "stayed full"
        AceP1Wire(unit)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is False

        failures = unit.afc.error.handle_lane_failure.calls
        assert failures[-1][0][1] == "lane3 did not take the filament: stayed full"

    @pytest.mark.parametrize("load_to_gears, pulled", [(False, 36.0), (True, 0)])
    def test_load_confirms_over_what_the_extruder_pulled(self, load_to_gears, pulled):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        lane.hub_obj.afc_bowden_length = 1800.0
        lane.extruder_obj.tool_stn = 36.0
        confirmed: List[float] = []

        def ram(slot: int, cur_lane: Any, approach: float) -> str:
            buf.advance_state = True
            return ""

        def confirm(slot: int, cur_lane: Any, distance: float, speed: float) -> str:
            confirmed.append(distance)
            return ""
        unit._ram_to_buffer = ram
        unit._confirm_engaged = confirm
        AceP1Wire(unit)

        assert unit._ace_load_inner(lane, lane.extruder_obj, load_to_gears,
                                    gcmd=make_gcmd()) is True

        # A gear-only load makes no tool_stn move, so it has no pull to confirm.
        assert confirmed == [pulled]


class Ace2GearsRun:
    """
    An ACE 2 feeding slot 3 toward a stop on its path (the extruder gears),
    on the reactor's clock. A feed's motor count runs speed mm a second from
    its command until its length is done, a stop is sent or it reaches
    errors_at, where the slot goes to feed_error. The filament tip follows
    the motor as far as gears, and the encoder counts what the tip moved. Slot
    3's buffer reads pressed forward, with the full switch on, while the tip
    is at the gears (switches instead, when given). An unwind pulls the tip
    back at once and shows as moving for one get_status poll.
    """
    REST = {"buf_rst": True, "buf_back": False}
    FORWARD = {"buf_rst": False, "buf_back": False}
    BACK = {"buf_rst": False, "buf_back": True}

    def __init__(self, unit: afcACE2, speed: float = 80.0, gears: Optional[float] = None,
                 switches: Optional[Dict[str, bool]] = None, starts: bool = True,
                 errors_at: Optional[float] = None) -> None:
        """
        :param unit: unit whose scripted link to drive
        :param speed: mm of motor count a second
        :param gears: mm from the tip's start to the stop, None for no stop
        :param switches: slot 3's buffer switches whatever the tip does
        :param starts: False for a unit that accepts a feed and never runs it
        :param errors_at: motor count at which the feed ends in feed_error
        """
        self.clock = unit.afc.reactor
        self.link = unit._ace
        self.speed = speed
        self.gears = gears
        self.switches = switches
        self.starts = starts
        self.errors_at = errors_at
        self.tip = 0.0
        self.count = 0.0
        self.decoder = 0.0
        self.errored = False
        self._feed: Optional[Tuple[float, float, int, float]] = None
        self._unwind_polls = 0
        self.link.set_reply("feed_filament", self._start_feed)
        self.link.set_reply("unwind_filament", self._unwind)
        self.link.set_reply("get_status", self._status)
        self.link.set_reply("get_sensor_state", self._sensors)
        self.link.set_reply("get_feed_info", self._feed_info)

    def moves(self) -> List[Tuple[str, Dict[str, Any]]]:
        """
        :return list: the feed and unwind commands sent
        """
        return [(m, p) for m, p in self.link.commands
                if m in ("feed_filament", "unwind_filament")]

    def sent(self, method: str) -> int:
        """
        :param method: a command name
        :return int: how many of them were sent
        """
        return len([m for m, _ in self.link.commands if m == method])

    def _advance(self) -> None:
        """
        Bring the running feed up to the reactor's clock.
        """
        if self._feed is None:
            return
        began, total, mark, tip = self._feed
        if any(m == "stop_feed_filament" for m, _ in self.link.commands[mark:]):
            self._feed = None
            return
        count = min(float(int((self.clock.monotonic() - began) * self.speed + 1e-6)), total)
        if (self.errors_at is not None
            and count >= self.errors_at):
            count = self.errors_at
            self.errored = True
        self.count = count
        self.decoder = count if self.gears is None else min(count, max(self.gears - tip, 0.0))
        self.tip = tip + self.decoder
        if (self.errored
            or count >= total):
            self._feed = None

    def _start_feed(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: the feed's params
        :return dict: an empty result
        """
        self._advance()
        self.count = 0.0
        self.decoder = 0.0
        self.errored = False
        self._feed = None
        if self.starts:
            self._feed = (self.clock.monotonic(), float(params["length"]),
                          len(self.link.commands), self.tip)
        return {}

    def _unwind(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: the unwind's params
        :return dict: an empty result
        """
        self._advance()
        self._feed = None
        self.tip -= float(params["length"])
        self._unwind_polls = 1
        return {}

    def _status(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_status params, unused
        :return dict: the unit's status now
        """
        self._advance()
        slots: List[Dict[str, Any]] = [{"index": i, "status": "ready"} for i in range(4)]
        if self.errored:
            slots[3]["slot_status"] = "feed_error"
        if self._unwind_polls:
            self._unwind_polls -= 1
            slots[3]["slot_status"] = "rollback"
            return {"status": "busy", "slots": slots}
        if self._feed is not None:
            slots[3]["slot_status"] = "feeding"
            return {"status": "busy", "slots": slots}
        return {"status": "ready", "slots": slots}

    def _sensors(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_sensor_state params, unused
        :return dict: the buffer switches now
        """
        self._advance()
        at_gears = self.gears is not None and self.tip >= self.gears
        slot = self.switches or (self.FORWARD if at_gears else self.REST)
        return {"slot_sensors": [self.REST] * 3 + [slot], "buf_feed": slot == self.FORWARD}

    def _feed_info(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_feed_info params, unused
        :return dict: slot 3's counts for its current feed
        """
        self._advance()
        return {"feed_info": [{}, {}, {}, {"length": self.count, "decoder": self.decoder}]}


#: _stop_feed_at_sensor's line once a stopped feed reads idle.
FEED_STOPPED = ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor")
FEED_STOP = ("stop_feed_filament", {"index": 3})


def ace2_ram_unit(**values: Any) -> Tuple[afcACE2, Any, RamStubBuffer]:
    """
    :param values: RamStubBuffer overrides
    :return tuple: a unit, its lane3 (slot 3) and the lane's buffer, read
        every 0.125s so a simulated feed's counts come out whole
    """
    return TestAfcACE2RamToBuffer()._unit(**{"poll_interval": 0.125, **values})


class TestAfcACE2WaitForFeedComplete:
    def test_move_without_a_lane_waits_as_the_base_does(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = ace2_ram_unit()
        AceP1Wire(unit)
        unit._ace.unwind_filament(3, 50.0, 100.0)

        assert unit._wait_for_feed_complete(3, 50.0, 100.0) is True

        assert not [c for c in unit._ace.commands if c[0] == "get_feed_info"]

    def test_lane_with_a_toolhead_sensor_waits_as_the_base_does(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = ace2_ram_unit()
        lane.extruder_obj.tool_start = "tool_start_pin"
        AceP1Wire(unit)
        unit._ace.feed_filament(3, 50.0, 100.0)

        assert unit._wait_for_feed_complete(3, 50.0, 100.0, lane) is True

        assert not [c for c in unit._ace.commands if c[0] == "get_feed_info"]

    def test_feed_that_runs_out_is_done(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit)
        unit._ace.feed_filament(3, 200.0, 80.0)

        assert unit._wait_for_feed_complete(3, 200.0, 80.0, lane) is True

        assert run.sent("get_feed_info") > 0
        assert run.sent("stop_feed_filament") == 0
        assert unit._last_move_error is None
        assert unit.logger.messages == []

    def test_feed_that_never_starts_fails(self):
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit, starts=False)
        unit._ace.feed_filament(3, 500.0, 80.0)

        assert unit._wait_for_feed_complete(3, 500.0, 80.0, lane) is False

        assert unit._last_move_error is None
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    @pytest.mark.parametrize("tool_start, line", [
        ("tool_start_pin", "ACE wait: slot 3 never reported motion after feed/unwind command, "
                           "motor may not have started"),
        ("buffer", "ACE wait: slot 3 never reported motion after its feed command")])
    def test_short_feed_with_its_reply_lost_is_not_done(self, tool_start, line):
        unit, lane, buf = ace2_ram_unit()
        lane.extruder_obj.tool_start = tool_start
        Ace2GearsRun(unit, starts=False)
        unit._ace.feed_filament(3, 50.0, 80.0)

        assert unit._wait_for_feed_complete(3, 50.0, 80.0, lane, command_timed_out=True) is False

        assert unit._last_move_error is None
        assert unit.logger.messages == [("debug", line)]

    @pytest.mark.parametrize("max_extra_length", [150.0, 30.0])
    def test_stall_near_the_end_of_the_feed_is_the_extruder(self, max_extra_length):
        # The gears stop the filament at 1000mm; the next read, at 1010mm, shows it.
        unit, lane, buf = ace2_ram_unit(max_extra_length=max_extra_length)
        run = Ace2GearsRun(unit, gears=1000.0)
        unit._ace.feed_filament(3, 1040.0, 80.0)

        assert unit._wait_for_feed_complete(3, 1040.0, 80.0, lane) is True

        assert run.sent("stop_feed_filament") == 1
        assert unit._last_move_error is None
        assert unit.logger.messages == [
            FEED_STOPPED,
            ("info", "ACE Ace2_1: lane3 stopped by the extruder 30mm before the end of its "
                     "feed")]

    def test_stall_further_from_the_end_is_a_feed_error(self):
        unit, lane, buf = ace2_ram_unit(max_extra_length=29.0)
        run = Ace2GearsRun(unit, gears=1000.0)
        unit._ace.feed_filament(3, 1040.0, 80.0)

        assert unit._wait_for_feed_complete(3, 1040.0, 80.0, lane) is True

        assert run.sent("stop_feed_filament") == 1
        assert unit._last_move_error == "feed_error"
        assert unit.logger.messages == [
            FEED_STOPPED,
            ("warning", "ACE Ace2_1: lane3 stalled against its buffer 1010mm into a 1040mm "
                        "feed")]

    def _load_unit(self, bowden: float) -> Tuple[afcACE2, Any, List[float]]:
        """
        :param bowden: lane3's hub afc_bowden_length
        :return tuple: a unit feeding at 80mm/s, its lane3 and the approach
            lengths _ram_to_buffer was called with
        """
        unit, lane, buf = ace2_ram_unit()
        unit.feed_speed = 80.0
        lane.hub_obj.afc_bowden_length = bowden
        rams: List[float] = []

        def ram(slot: int, cur_lane: Any, approach: float) -> str:
            rams.append(approach)
            buf.advance_state = True
            return ""
        unit._ram_to_buffer = ram
        unit._confirm_engaged = lambda slot, cur_lane, distance, speed: ""
        return unit, lane, rams

    def test_load_takes_a_stall_at_the_extruder_as_arrival(self):
        # lane3 is not staged, so its 60mm dist_hub is added: a 1000mm feed
        # that the gears stop at 980mm.
        unit, lane, rams = self._load_unit(1040.0)
        run = Ace2GearsRun(unit, gears=980.0)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        assert run.moves() == [("feed_filament", {"index": 3, "length": 1000.0, "speed": 80.0})]
        assert run.sent("stop_feed_filament") == 1
        assert rams == [100.0]
        assert unit.logger.messages == [
            ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor"),
            ("info", "ACE Ace2_1: lane3 stopped by the extruder 10mm before the end of its "
                     "feed"),
            ("info", "ACE load: advancing tool_stn 72mm to nozzle for lane3")]

    def test_load_backs_off_and_resends_after_a_stall_far_from_the_end(self):
        # A 1900mm feed the gears stop at 1000mm: stopped at 1010mm, backed off
        # 5mm, and each resend of what is left stalls 20mm in.
        unit, lane, rams = self._load_unit(1940.0)
        run = Ace2GearsRun(unit, gears=1000.0)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        back = ("unwind_filament", {"index": 3, "length": 5.0, "speed": 100.0, "mode": "normal"})
        assert run.moves() == [
            ("feed_filament", {"index": 3, "length": 1900.0, "speed": 80.0}), back,
            ("feed_filament", {"index": 3, "length": 890.0, "speed": 80.0}), back,
            ("feed_filament", {"index": 3, "length": 870.0, "speed": 80.0})]
        assert run.sent("stop_feed_filament") == 3
        assert rams == [100.0]
        infos = [m for level, m in unit.logger.messages
                 if level == "info" and "feed error" in m]
        assert infos == [
            "ACE load: lane3 hit a feed error after 1010mm, feeding the remaining 890mm again",
            "ACE load: lane3 hit a feed error after 20mm, feeding the remaining 870mm again"]


class TestAfcACE2SmartLoadRetry:
    def test_lane_with_a_toolhead_sensor_retries_as_the_base_does(self):
        unit, lane, buf = ace2_ram_unit()
        lane.extruder_obj.tool_start = "tool_start_pin"
        lane.extruder_obj.tool_start_state = True
        run = Ace2GearsRun(unit)

        assert unit._smart_load_retry(lane, 3, 500.0, 80.0) is True

        assert run.moves() == [("feed_filament", {"index": 3, "length": 500.0, "speed": 80.0})]
        assert unit.logger.messages == [("info", "Feed retry 1/3 for lane3 (500mm)"),
                                        FEED_STOPPED]

    @pytest.mark.parametrize("approach, ram_approach, dist", [(50.0, 100.0, 400.0),
                                                              (120.0, 100.0, 380.0)])
    def test_first_resend_that_runs_is_enough(self, approach, ram_approach, dist):
        unit, lane, buf = ace2_ram_unit(approach_length=ram_approach)
        unit.load_approach_length = approach
        run = Ace2GearsRun(unit, gears=500.0)

        assert unit._smart_load_retry(lane, 3, 500.0, 80.0) is True

        assert run.moves() == [("feed_filament", {"index": 3, "length": dist, "speed": 80.0})]
        assert run.sent("stop_feed_filament") == 0
        assert unit.logger.messages == [("info", f"Feed retry 1/3 for lane3 ({dist:.0f}mm)")]

    def test_gives_up_after_the_last_resend(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, starts=False)
        start = unit.afc.reactor.monotonic()

        assert unit._smart_load_retry(lane, 3, 500.0, 80.0, max_retries=2) is False

        assert run.sent("feed_filament") == 2
        # 3s each for a feed that never starts, and 1s after it.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(8.0)
        never = ("debug", "ACE wait: slot 3 never reported motion after its feed command")
        assert unit.logger.messages == [
            ("info", "Feed retry 1/2 for lane3 (400mm)"), never,
            ("info", "Feed retry 2/2 for lane3 (400mm)"), never]

    def test_a_refused_resend_is_sent_again(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, gears=500.0)
        unit._ace.set_reply("feed_filament", ACESerialError("FORBIDDEN"), run._start_feed)

        assert unit._smart_load_retry(lane, 3, 500.0, 80.0) is True

        assert run.moves() == [
            ("feed_filament", {"index": 3, "length": 400.0, "speed": 80.0})] * 2
        assert unit.logger.messages == [
            ("info", "Feed retry 1/3 for lane3 (400mm)"),
            ("debug", "ACE Ace2_1: feed retry 1 for lane3 failed: FORBIDDEN"),
            ("info", "Feed retry 2/3 for lane3 (400mm)")]

    @pytest.mark.parametrize("known, left", [(True, 250.0), (False, 400.0)])
    def test_a_resend_that_ends_in_a_feed_error_is_sent_on(self, known, left):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, errors_at=150.0)
        if not known:
            unit._ace.set_reply("get_feed_info", ACESerialError("no reply"))

        def back_off(params):
            run.errors_at = None
            return run._unwind(params)
        unit._ace.set_reply("unwind_filament", back_off)

        assert unit._smart_load_retry(lane, 3, 500.0, 80.0) is True

        assert run.moves() == [
            ("feed_filament", {"index": 3, "length": 400.0, "speed": 80.0}),
            ("unwind_filament", {"index": 3, "length": 5.0, "speed": 100.0,
                                 "mode": "normal"}),
            ("feed_filament", {"index": 3, "length": left, "speed": 80.0})]
        assert [msg for kind, msg in unit.logger.messages
                if kind == "info" and msg.startswith("Feed retry")] == [
            "Feed retry 1/3 for lane3 (400mm)", f"Feed retry 2/3 for lane3 ({left:.0f}mm)"]

    def test_a_feed_error_at_the_very_end_of_a_resend_is_enough(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, errors_at=399.7)

        assert unit._smart_load_retry(lane, 3, 500.0, 80.0) is True

        assert run.moves() == [
            ("feed_filament", {"index": 3, "length": 400.0, "speed": 80.0})]

    def test_a_feed_error_on_the_last_resend_is_left_to_the_buffer(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, errors_at=150.0)

        assert unit._smart_load_retry(lane, 3, 500.0, 80.0, max_retries=1) is True

        assert run.moves() == [
            ("feed_filament", {"index": 3, "length": 400.0, "speed": 80.0})]

    @pytest.mark.parametrize("bowden", [100.0, 1040.0])
    def test_load_goes_on_after_a_feed_the_unit_never_got(self, bowden):
        # lane3 is not staged, so its 60mm dist_hub is added, and the last
        # 100mm are left to _ram_to_buffer.
        unit, lane, rams = TestAfcACE2WaitForFeedComplete()._load_unit(bowden)
        run = Ace2GearsRun(unit, gears=bowden + 60.0)
        unit._ace.set_reply("feed_filament", ACETimeoutError("no reply"), run._start_feed)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        dist = bowden - 40.0
        assert run.moves() == [
            ("feed_filament", {"index": 3, "length": dist, "speed": 80.0})] * 2
        assert run.tip == dist
        assert rams == [100.0]
        assert unit.logger.messages == [
            ("warning", "no reply, checking lane3 before retrying"),
            ("debug", "ACE wait: slot 3 never reported motion after its feed command"),
            ("info", f"Feed retry 1/3 for lane3 ({dist:.0f}mm)"),
            ("info", "ACE load: advancing tool_stn 72mm to nozzle for lane3")]


class TestAfcACE2WatchFeed:
    @staticmethod
    def frame(moving: bool, error: bool = False) -> Dict[str, Any]:
        """
        :param moving: slot 3 is feeding
        :param error: slot 3 reports feed_error
        :return dict: a get_status result
        """
        slots: List[Dict[str, Any]] = [{"index": i, "status": "ready"} for i in range(4)]
        if moving:
            slots[3]["slot_status"] = "feeding"
        if error:
            slots[3]["slot_status"] = "feed_error"
        return {"status": "busy" if moving else "ready", "slots": slots}

    def test_stall_with_the_buffer_pressed_stops_the_feed(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, gears=200.0)
        unit._last_move_error = "feed_error"
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 500.0, 80.0)

        done, stall = unit._watch_feed(3, 500.0, 80.0, buf)

        # 10mm a read: the read at 210mm is the first with the encoder stopped.
        assert done is True
        assert stall == {"full": True, "rest": False, "back": False, "decoder": 200,
                         "length": 210.0}
        assert run.sent("stop_feed_filament") == 1
        # 21 reads apart 0.125s, then the 0.3s the stop takes to confirm.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(2.925)
        assert unit._last_move_error is None
        assert unit.logger.messages == [FEED_STOPPED]

    @pytest.mark.parametrize("switches", [Ace2GearsRun.REST, Ace2GearsRun.BACK])
    def test_stall_without_the_buffer_pressed_runs_on(self, switches):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, gears=200.0, switches=switches)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 300.0, 80.0)

        assert unit._watch_feed(3, 300.0, 80.0, buf) == (True, None)

        assert run.sent("stop_feed_filament") == 0
        assert run.count == 300.0
        # The motor is done at 3.75s; the polls at 4.0s and 4.5s read idle.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(4.5)
        assert unit.logger.messages == []

    def test_buffer_pressed_with_the_filament_moving_runs_on(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, switches=Ace2GearsRun.FORWARD)
        unit._ace.feed_filament(3, 300.0, 80.0)

        assert unit._watch_feed(3, 300.0, 80.0, buf) == (True, None)

        assert run.sent("stop_feed_filament") == 0
        assert (run.count, run.decoder) == (300.0, 300.0)

    def test_unreadable_buffer_runs_on(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, gears=200.0)
        unit._ace.set_reply("get_sensor_state", RuntimeError("no answer"))
        unit._ace.feed_filament(3, 300.0, 80.0)

        assert unit._watch_feed(3, 300.0, 80.0, buf) == (True, None)

        assert run.sent("stop_feed_filament") == 0
        assert unit.logger.messages == []

    def test_link_down_fails_at_once(self):
        unit, lane, buf = ace2_ram_unit()
        unit._last_move_error = "feed_error"
        unit._ace.connected = False

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (False, None)

        assert unit._last_move_error is None
        assert unit._ace.commands == []

    def test_no_link_fails_at_once(self):
        unit, lane, buf = ace2_ram_unit()
        start = unit.afc.reactor.monotonic()
        unit._ace = None

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (False, None)

        assert unit.afc.reactor.monotonic() == start

    def test_feed_that_never_moves_fails_after_the_departure_timeout(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, starts=False)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 500.0, 80.0)

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (False, None)

        assert unit.afc.reactor.monotonic() - start == pytest.approx(3.0)
        # Before motion shows the status is due every 0.2s, so on every other read.
        assert run.sent("get_status") == 13
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    @pytest.mark.parametrize("length", [20.0, 160.0])
    def test_short_feed_that_was_never_seen_moving_is_done(self, length):
        # Up to 2s of feed at 80mm/s can run between two reads of a slow link.
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit, starts=False)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, length, 80.0)

        assert unit._watch_feed(3, length, 80.0, buf) == (True, None)

        assert unit.afc.reactor.monotonic() - start == pytest.approx(3.0)
        assert unit.logger.messages == [
            ("debug", f"ACE wait: slot 3 short feed ({int(length)}mm) completed before motion "
                      f"was observed, treating as done")]

    def test_short_feed_with_its_reply_lost_fails(self):
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit, starts=False)
        unit._ace.feed_filament(3, 20.0, 80.0)

        assert unit._watch_feed(3, 20.0, 80.0, buf, command_timed_out=True) == (False, None)

        assert unit._last_move_error is None
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    def test_short_feed_seen_moving_is_done_with_its_reply_lost(self):
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit)
        unit._ace.feed_filament(3, 100.0, 80.0)

        assert unit._watch_feed(3, 100.0, 80.0, buf, command_timed_out=True) == (True, None)

        assert unit.logger.messages == []

    def test_short_feed_with_the_slot_in_error_fails(self):
        unit, lane, buf = ace2_ram_unit()
        unit._ace.set_reply("get_status", self.frame(False, error=True))

        assert unit._watch_feed(3, 20.0, 80.0, buf) == (False, None)

        assert unit._last_move_error == "feed_error"
        assert unit.logger.messages == [
            ("warning", "ACE Ace2_1: slot 3 reported feed_error"),
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    def test_short_feed_with_the_status_unreadable_fails(self):
        unit, lane, buf = ace2_ram_unit()
        unit._ace.set_reply("get_status", RuntimeError("no answer"))

        assert unit._watch_feed(3, 20.0, 80.0, buf) == (False, None)

        assert unit._last_move_error is None
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    def test_error_the_unit_reports_during_the_feed_is_noted(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, errors_at=100.0)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 500.0, 80.0)

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (True, None)

        # The unit ends the feed at 1.25s; the polls at 1.5s and 2.0s read idle.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(2.0)
        assert run.sent("stop_feed_filament") == 0
        assert unit._last_move_error == "feed_error"
        assert unit.logger.messages == [("warning", "ACE Ace2_1: slot 3 reported feed_error")]

    def test_error_only_the_heartbeat_saw_is_noted(self):
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit)
        unit._cached_hw_status = self.frame(False, error=True)
        unit._hw_status_time = unit.afc.reactor.monotonic() + 0.001
        unit._ace.feed_filament(3, 100.0, 80.0)

        assert unit._watch_feed(3, 100.0, 80.0, buf) == (True, None)

        assert unit._last_move_error == "feed_error"
        assert unit.logger.messages == [("warning", "ACE Ace2_1: slot 3 reported feed_error")]

    @pytest.mark.parametrize("age", [0.0, None])
    def test_heartbeat_frame_from_before_the_feed_is_ignored(self, age):
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit)
        unit._cached_hw_status = self.frame(False, error=True)
        unit._hw_status_time = None if age is None else unit.afc.reactor.monotonic() - age
        unit._ace.feed_filament(3, 100.0, 80.0)

        assert unit._watch_feed(3, 100.0, 80.0, buf) == (True, None)

        assert unit._last_move_error is None
        assert unit.logger.messages == []

    @pytest.mark.parametrize("speed, max_wait", [
        (500.0, 16.5),      # bounded by the 100mm/s ceiling: 1s of feed
        (50.0, 18.0),       # 2s of feed
        (0.5, 165.0),       # never slower than 1mm/s: 100s of feed
    ])
    def test_feed_that_never_ends_times_out(self, speed, max_wait):
        unit, lane, buf = ace2_ram_unit()
        unit._ace.set_reply("get_status", self.frame(True))
        start = unit.afc.reactor.monotonic()

        assert unit._watch_feed(3, 100.0, speed, buf) == (False, None)

        # The first read past half as long again as the feed should take, plus 15s.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(max_wait + 0.125)
        assert unit.logger.messages == [
            ("debug", f"ACE wait: timeout waiting for slot 3 movement ({max_wait}s)")]

    def test_one_idle_read_between_moving_ones_does_not_end_it(self):
        unit, lane, buf = ace2_ram_unit()
        unit._ace.set_reply("get_status", self.frame(True), self.frame(False), self.frame(True),
                            self.frame(False))
        start = unit.afc.reactor.monotonic()

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (True, None)

        # Polled every 0.5s once moving: the fourth and fifth polls read idle.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(2.0)
        assert len([c for c in unit._ace.commands if c[0] == "get_status"]) == 5

    @pytest.mark.parametrize("poll_interval, polls, seconds", [(0.5, 7, 3.0), (1.0, 5, 4.0)])
    def test_status_is_polled_at_the_poll_interval_once_moving(self, poll_interval, polls,
                                                                seconds):
        # A 200mm feed is done at 2.5s; two idle polls after that end the wait.
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 200.0, 80.0)

        assert unit._watch_feed(3, 200.0, 80.0, buf, poll_interval) == (True, None)

        assert unit.afc.reactor.monotonic() - start == pytest.approx(seconds)
        assert run.sent("get_status") == polls

    @pytest.mark.parametrize("read_every, reads", [(0.125, 25), (0.25, 13)])
    def test_buffer_is_read_at_its_own_poll_interval(self, read_every, reads):
        unit, lane, buf = ace2_ram_unit(poll_interval=read_every)
        run = Ace2GearsRun(unit)
        unit._ace.feed_filament(3, 200.0, 80.0)

        assert unit._watch_feed(3, 200.0, 80.0, buf) == (True, None)

        # 3s of waiting, read at both ends.
        assert run.sent("get_feed_info") == reads


class TestAfcACE2CalibrateBowdenInner:
    def _unit(self, staged: bool = True) -> Tuple[afcACE2, Any, RamStubBuffer, List[Any]]:
        """
        A unit whose feed to the gears and measured unwind are stand-ins: the
        filament touches the gears 1735mm into the feed, the encoder counts
        1669mm in all, and an unwind covers 1mm for every 1.02 it is told.

        :param staged: lane3 is staged at its hub
        :return tuple: the unit, lane3, its buffer and the stand-ins' calls
        """
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit(approach_length=30.0)
        lane.loaded_to_hub = staged
        lane.hub_obj.fullname = "AFC_hub Ace2_1_hub"
        calls: List[Any] = []

        def feed_to_gears(slot: int, buffer: Any, max_distance: float) -> Tuple[float, float, str]:
            calls.append(("feed", slot, buffer, max_distance))
            return 1735.0, 1669.0, ""

        def unwind_measured(slot: int, distance: float) -> float:
            calls.append(("unwind", slot, distance))
            return 1.02
        unit._feed_to_gears = feed_to_gears
        unit._unwind_measured = unwind_measured
        return unit, lane, buf, calls

    def test_lane_with_a_toolhead_sensor_calibrates_to_it(self):
        unit, lane, buf, calls = self._unit()
        lane.extruder_obj.tool_start = "tool_start_pin"
        lane.extruder_obj.fila_tool_start = types.SimpleNamespace(
            runout_buttun_state=1, runout_helper=types.SimpleNamespace(filament_present=False))

        result = unit._calibrate_bowden_inner(lane, lane.hub_obj, 3)

        # The base calibration ran and found its sensor already triggered.
        assert result == (False, "Toolhead sensor already triggered, unload first", 0)
        assert calls == []

    def test_filament_already_at_the_extruder_bails(self):
        unit, lane, buf, calls = self._unit()
        buf.advance_state = True

        result = unit._calibrate_bowden_inner(lane, lane.hub_obj, 3)

        assert result == (False, "Filament is already at the extruder, unload first", 0)
        assert calls == []
        assert unit.logger.messages == []

    def test_staged_lane_saves_both_lengths(self):
        unit, lane, buf, calls = self._unit()
        hub = lane.hub_obj

        ok, msg, dist = unit._calibrate_bowden_inner(lane, hub, 3)

        # Load: contact 1735 + 35 of press + the 30mm approach the load holds back.
        # Unload: (1669 counted - 40 of take-up) * 1.02.
        assert (ok, dist) == (True, 1800.0)
        assert msg == ("afc_bowden_length calibration: 1800.0mm (was 900.0mm), "
                       "afc_unload_bowden_length: 1661.58mm (was 900.0mm)")
        assert hub.afc_bowden_length == 1800.0
        assert hub.afc_unload_bowden_length == 1661.58
        # All the encoder counted is unwound, then the 2% that unwind fell short.
        assert calls == [("feed", 3, buf, 6000), ("unwind", 3, 1669.0),
                         ("unwind", 3, pytest.approx(33.38))]
        assert unit.afc.function.ConfigRewrite.calls == [
            (("AFC_hub Ace2_1_hub", "afc_bowden_length", 1800.0,
              "\n afc_bowden_length: New: 1800.0 Old: 900.0"), {}),
            (("AFC_hub Ace2_1_hub", "afc_unload_bowden_length", 1661.58,
              "\n afc_unload_bowden_length: New: 1661.58 Old: 900.0"), {})]
        assert unit.logger.messages == [
            ("raw", "Calibrating afc_bowden_length for lane3 on its buffer and encoder "
                    "(max 6000mm)")]

    def test_lane_not_staged_takes_dist_hub_off_both(self):
        unit, lane, buf, calls = self._unit(staged=False)
        hub = lane.hub_obj

        ok, msg, dist = unit._calibrate_bowden_inner(lane, hub, 3)

        # Its loads and unloads add dist_hub (60) to the saved lengths.
        assert (ok, dist) == (True, 1740.0)
        assert hub.afc_bowden_length == 1740.0
        assert hub.afc_unload_bowden_length == 1601.58

    def test_failed_feed_unwinds_and_saves_nothing(self):
        unit, lane, buf, calls = self._unit()
        hub = lane.hub_obj
        unit._feed_to_gears = lambda slot, buffer, max_distance: (
            820.0, 790.0, "the feed stopped after 830mm")

        result = unit._calibrate_bowden_inner(lane, hub, 3)

        assert result == (
            False, "lane3 did not reach the extruder: the feed stopped after 830mm", 820.0)
        assert calls == [("unwind", 3, 790.0), ("unwind", 3, pytest.approx(15.8))]
        assert hub.afc_bowden_length == 900.0
        assert hub.afc_unload_bowden_length == 900.0
        assert unit.afc.function.ConfigRewrite.calls == []

    def test_stops_feed_assist_on_the_other_slots_only(self):
        unit, lane, buf, calls = self._unit()
        unit._feed_assist_active.update({1, 3})

        unit._calibrate_bowden_inner(lane, lane.hub_obj, 3)

        assert [c for c in unit._ace.commands if c[0] == "stop_feed_assist"] == [
            ("stop_feed_assist", {"index": 1})]
        assert unit._feed_assist_active == {3}


class TestAfcACE2FeedToGears:
    REST = {"buf_rst": True, "buf_back": False}
    FORWARD = {"buf_rst": False, "buf_back": False}
    BACK = {"buf_rst": False, "buf_back": True}
    #: The feed a calibration sends: the whole cap at the default feed_speed.
    FEED = ("feed_filament", {"index": 3, "length": 6000, "speed": 100.0})
    STOPPED = ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor")

    def _unit(self, switches: List[Dict[str, bool]], counts: List[Tuple[int, int]],
              after_stop: Tuple[int, int] = (0, 0)) -> Tuple[afcACE2, RamStubBuffer, Any]:
        """
        A unit with lane3 on slot 3 whose buffer and feed counts are read from
        the lists, one entry per read with the last repeating. The first read
        is the one before the feed.

        :param switches: slot 3's buffer switches per read
        :param counts: slot 3's (length, decoder) per read
        :param after_stop: its (length, decoder) once the feed is stopped
        :return tuple: the unit, lane3's buffer and the wire
        """
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        wire = AceP1Wire(unit)
        queue = list(counts)

        def feed_info(params: Dict[str, Any]) -> Dict[str, Any]:
            if ("stop_feed_filament", {"index": 3}) in unit._ace.commands:
                length, decoder = after_stop
            else:
                length, decoder = queue.pop(0) if len(queue) > 1 else queue[0]
            return {"feed_info": [{}, {}, {}, {"length": length, "decoder": decoder}]}
        unit._ace.set_reply("get_sensor_state", *[
            {"slot_sensors": [self.REST] * 3 + [state], "buf_feed": False} for state in switches])
        unit._ace.set_reply("get_feed_info", feed_info)
        return unit, buf, wire

    def test_pressed_with_the_encoder_stopped_under_the_motor_is_arrival(self):
        # Free to 200mm, pressed by drag at 300mm, then the encoder all but
        # stops while the motor runs on.
        unit, buf, wire = self._unit(
            [self.REST, self.REST, self.REST, self.FORWARD],
            [(0, 0), (100, 96), (200, 192), (300, 288), (310, 290), (320, 291), (330, 291),
             (340, 291), (350, 291), (360, 291)],
            after_stop=(365, 292))

        # 300mm is the last count with the filament moving freely; the encoder's
        # total is read once the feed has stopped.
        assert unit._feed_to_gears(3, buf, 6000) == (300.0, 292.0, "")

        assert wire.moves() == [self.FEED]
        assert ("stop_feed_filament", {"index": 3}) in unit._ace.commands
        assert unit.logger.messages == [self.STOPPED]

    def test_a_check_that_sees_the_filament_ends_the_feed(self):
        unit, buf, wire = self._unit(
            [self.REST], [(0, 0), (100, 96), (200, 192), (300, 288)], after_stop=(215, 205))
        looks = iter([False, False, True])

        # Seen on the third look, after two reads of filament that moves freely.
        assert unit._feed_to_gears(3, buf, 6000, lambda: next(looks)) == (200.0, 205.0, "")

        assert wire.moves() == [self.FEED]
        assert ("stop_feed_filament", {"index": 3}) in unit._ace.commands
        assert unit.logger.messages == [self.STOPPED]

    def test_a_check_that_sees_nothing_leaves_the_feed_to_end_at_the_gears(self):
        unit, buf, wire = self._unit(
            [self.REST, self.REST, self.REST, self.FORWARD],
            [(0, 0), (100, 96), (200, 192), (300, 288), (310, 290), (320, 291), (330, 291),
             (340, 291), (350, 291), (360, 291)],
            after_stop=(365, 292))

        assert unit._feed_to_gears(3, buf, 6000, lambda: False) == (300.0, 292.0, "")

    def test_buffer_not_at_rest_before_the_feed_bails(self):
        unit, buf, wire = self._unit([self.FORWARD], [(0, 0)])

        assert unit._feed_to_gears(3, buf, 6000) == (
            0.0, 0.0, "its buffer is not at rest, unload the lane first")

        assert wire.moves() == []
        assert unit.logger.messages == []

    def test_unreadable_buffer_before_the_feed_bails(self):
        unit, buf, wire = self._unit([self.REST], [(0, 0)])
        unit._ace.set_reply("get_sensor_state", RuntimeError("no answer"))

        assert unit._feed_to_gears(3, buf, 6000) == (
            0.0, 0.0, "its buffer is not at rest, unload the lane first")

        assert wire.moves() == []

    def test_refused_feed_is_reported(self):
        unit, buf, wire = self._unit([self.REST], [(0, 0)])
        wire.fail("feed_filament", RuntimeError("FORBIDDEN"))

        assert unit._feed_to_gears(3, buf, 6000) == (
            0.0, 0.0, "the feed did not start: FORBIDDEN")

        assert ("stop_feed_filament", {"index": 3}) not in unit._ace.commands

    def test_encoder_stopping_with_the_motor_is_not_arrival(self):
        # The unit ends the feed at 500mm with the buffer pressed by drag: the
        # motor and the encoder stop together, so nothing slipped.
        unit, buf, wire = self._unit(
            [self.REST, self.REST, self.FORWARD],
            [(0, 0), (250, 240), (500, 480)], after_stop=(500, 480))

        assert unit._feed_to_gears(3, buf, 6000) == (
            500.0, 480.0, "the feed stopped after 500mm")

        assert unit.logger.messages == [self.STOPPED]

    def test_slipping_without_the_buffer_pressed_is_not_arrival(self):
        # The motor runs on to 530mm with the encoder stopped and the buffer at
        # rest: the filament is held before the buffer, not at the gears.
        unit, buf, wire = self._unit(
            [self.REST],
            [(0, 0), (250, 240), (500, 480), (510, 480), (520, 480), (530, 480)],
            after_stop=(530, 480))

        assert unit._feed_to_gears(3, buf, 6000) == (
            500.0, 480.0, "the feed stopped after 530mm")

    def test_buffer_pulled_back_is_not_pressed(self):
        unit, buf, wire = self._unit(
            [self.REST, self.REST, self.BACK],
            [(0, 0), (250, 240), (500, 480), (510, 480), (520, 480), (530, 480)],
            after_stop=(530, 480))

        assert unit._feed_to_gears(3, buf, 6000) == (
            500.0, 480.0, "the feed stopped after 530mm")

    def test_slip_that_ends_starts_the_wait_over(self):
        # One slow read at 310mm, then the filament moves freely again to 500mm
        # before it stops for good.
        unit, buf, wire = self._unit(
            [self.REST, self.FORWARD],
            [(0, 0), (300, 288), (310, 290), (400, 380), (500, 476), (510, 477), (520, 477),
             (530, 477), (540, 477), (550, 477), (560, 477)],
            after_stop=(565, 478))

        assert unit._feed_to_gears(3, buf, 6000) == (500.0, 478.0, "")

    def test_unreadable_reads_are_skipped(self):
        unit, buf, wire = self._unit(
            [self.REST, self.FORWARD],
            [(0, 0), (300, 288), (310, 290), (320, 291), (330, 291), (340, 291), (350, 291),
             (360, 291)],
            after_stop=(365, 292))
        sensors = {"slot_sensors": [self.REST] * 3 + [self.FORWARD], "buf_feed": False}
        rest = {"slot_sensors": [self.REST] * 4, "buf_feed": False}
        unit._ace.set_reply("get_sensor_state", rest, sensors, RuntimeError("no answer"),
                            sensors)

        assert unit._feed_to_gears(3, buf, 6000) == (300.0, 292.0, "")

    def test_buffer_never_readable_gives_up_at_the_deadline(self):
        unit, buf, wire = self._unit([self.REST], [(0, 0)])
        rest = {"slot_sensors": [self.REST] * 4, "buf_feed": False}
        unit._ace.set_reply("get_sensor_state", rest, RuntimeError("no answer"))
        start = unit.afc.reactor.monotonic()

        assert unit._feed_to_gears(3, buf, 100) == (
            0.0, 0.0, "no arrival after 0mm, the unit's buffer could not be read")

        # Twice the 1s the feed should take, plus 15s, then the 0.3s stop check.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(17.4, abs=0.15)
        assert ("stop_feed_filament", {"index": 3}) in unit._ace.commands

    def test_unreadable_after_the_stop_keeps_the_last_count(self):
        unit, buf, wire = self._unit(
            [self.REST, self.FORWARD],
            [(0, 0), (300, 288), (310, 290), (320, 291), (330, 291), (340, 291), (350, 291),
             (360, 291)])
        feed_info = unit._ace.replies["get_feed_info"][0]

        def until_stopped(params: Dict[str, Any]) -> Dict[str, Any]:
            if ("stop_feed_filament", {"index": 3}) in unit._ace.commands:
                raise RuntimeError("no answer")
            return feed_info(params)
        unit._ace.set_reply("get_feed_info", until_stopped)

        assert unit._feed_to_gears(3, buf, 6000) == (300.0, 291.0, "")


class TestAfcACE2UnwindMeasured:
    UNWIND = ("unwind_filament", {"index": 3, "length": 1000.0, "speed": 100.0,
                                  "mode": "normal"})

    def _unit(self, decoder: Any = -980) -> Tuple[afcACE2, Any]:
        """
        :param decoder: slot 3's encoder count read after the unwind
        :return tuple: the unit with lane3 on slot 3, and the wire
        """
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        wire = AceP1Wire(unit)
        unit._ace.set_reply("get_sensor_state", TestAfcACE2ClearTipSnag.REST)
        # The unit counts the 1000mm unwind on its motor as well.
        unit._ace.set_reply("get_feed_info", {"feed_info": [{}, {}, {},
                                                            {"length": 1000, "decoder": decoder}]})
        return unit, wire

    def test_under_a_millimetre_is_left(self):
        unit, wire = self._unit()

        assert unit._unwind_measured(3, 0.5) == 1.0

        assert wire.moves() == []
        assert unit.logger.messages == []

    def test_returns_commanded_per_counted(self):
        unit, wire = self._unit(decoder=-980)

        # Told 1000mm, the encoder counted 980 back.
        assert unit._unwind_measured(3, 1000.0) == 1000.0 / 980.0

        assert wire.moves() == [self.UNWIND]
        assert unit.logger.messages == [("info", "ACE calibrate: unwinding 1000mm")]

    def test_reads_the_count_as_the_unit_reports_it(self):
        # A backwards count arrives wrapped as an unsigned 64-bit value.
        unit, wire = self._unit(decoder=(1 << 64) - 980)

        assert unit._unwind_measured(3, 1000.0) == 1000.0 / 980.0

    def test_failed_unwind_is_logged(self):
        unit, wire = self._unit()
        wire.fail("unwind_filament", RuntimeError("unwind boom"))

        assert unit._unwind_measured(3, 1000.0) == 1.0

        assert unit.logger.messages == [
            ("info", "ACE calibrate: unwinding 1000mm"),
            ("error", "ACE calibrate: unwind failed: unwind boom")]

    def test_unreadable_count_reads_one(self):
        unit, wire = self._unit()
        unit._ace.set_reply("get_feed_info", RuntimeError("no answer"))

        assert unit._unwind_measured(3, 1000.0) == 1.0

        assert wire.moves() == [self.UNWIND]

    def test_count_that_did_not_go_back_reads_one(self):
        unit, wire = self._unit(decoder=12)

        assert unit._unwind_measured(3, 1000.0) == 1.0

    @pytest.mark.parametrize("decoder", [-1200, -800])
    def test_implausible_count_reads_one(self, decoder):
        # More than a tenth over or under what the unwind was told.
        unit, wire = self._unit(decoder=decoder)

        assert unit._unwind_measured(3, 1000.0) == 1.0


class Ace2MeasuredRun:
    """
    An ACE 2 moving slot 3's filament, a step per get_status poll: each poll of
    a running move turns the motor per_poll mm until the move's length is done
    or a stop was sent. get_feed_info reports the motor's and the encoder's
    count of the slot's last move, which start from zero with each move.
    """
    _MOVES = ("feed_filament", "unwind_filament")

    def __init__(self, unit: afcACE2, per_poll: float = 10.0, grip: float = 1.0,
                 starts: bool = True, gives_up_at: Optional[float] = None,
                 counts: Tuple[float, float] = (480.0, 471.0)) -> None:
        """
        :param unit: unit whose scripted link to drive
        :param per_poll: mm the motor turns per get_status poll
        :param grip: mm the encoder counts per mm of the motor
        :param starts: False for a unit that takes a move and never runs it
        :param gives_up_at: mm of the motor after which the unit ends a move
        :param counts: the motor's and the encoder's count of the move before
        """
        self.link = unit._ace
        self.per_poll = per_poll
        self.grip = grip
        self.starts = starts
        self.gives_up_at = gives_up_at
        self.length, self.decoder = counts
        self._move: Optional[List[Any]] = None
        for method in self._MOVES:
            self.link.set_reply(method, self.mover(method))
        self.link.set_reply("get_status", self.status)
        self.link.set_reply("get_sensor_state", TestAfcACE2ClearTipSnag.REST)
        self.link.set_reply("get_feed_info", self.feed_info)

    def moves(self) -> List[Tuple[str, Dict[str, Any]]]:
        """
        :return list: the feed and unwind commands sent
        """
        return [(m, p) for m, p in self.link.commands if m in self._MOVES]

    def sent(self, method: str) -> int:
        """
        :param method: a command name
        :return int: how many of them were sent
        """
        return len([m for m, _ in self.link.commands if m == method])

    def mover(self, method: str) -> Any:
        """
        :param method: the move method the reply answers
        :return Callable: the scripted reply
        """
        def reply(params: Dict[str, Any]) -> Dict[str, Any]:
            """
            :param params: the move's params
            :return dict: an empty result
            """
            if self.starts:
                self.length = self.decoder = 0.0
                direction = 1.0 if method == "feed_filament" else -1.0
                self._move = [direction, float(params["length"]), len(self.link.commands)]
            return {}
        return reply

    def status(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_status params, unused
        :return dict: the unit's status now, after the running move's next step
        """
        slots: List[Dict[str, Any]] = [{"index": i, "status": "ready"} for i in range(4)]
        if self._move is not None:
            direction, length, mark = self._move
            stopped = any(m == "stop_feed_filament" for m, _ in self.link.commands[mark:])
            step = min(self.per_poll, length - self.length)
            if (stopped
                or step <= 0
                or (self.gives_up_at is not None
                    and self.length >= self.gives_up_at)):
                self._move = None
            else:
                self.length += step
                self.decoder += direction * step * self.grip
                slots[3]["slot_status"] = "feeding" if direction > 0 else "rollback"
                return {"status": "busy", "slots": slots}
        return {"status": "ready", "slots": slots}

    def feed_info(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_feed_info params, unused
        :return dict: slot 3's counts of its last move, as the unit reports them
        """
        return {"feed_info": [{}, {}, {}, {"length": self.length,
                                           "decoder": int(self.decoder) % (1 << 64)}]}


class TestAfcACE2SettledCounts:
    @staticmethod
    def _unit(*decoders: Any) -> Tuple[afcACE2, List[Any]]:
        """
        :param decoders: slot 3's encoder count at each read, None for no
            answer; the last one repeats
        :return tuple: the unit and the reads that are left
        """
        unit = make_ace2_unit(lanes=[LaneSpec("lane3", slot=3, prep=True)])
        left = list(decoders)

        def feed_info(params: Dict[str, Any]) -> Dict[str, Any]:
            """
            :param params: get_feed_info params, unused
            :return dict: the next count
            """
            count = left.pop(0) if len(left) > 1 else left[0]
            if count is None:
                error_str = "no answer"
                raise RuntimeError(error_str)
            return {"feed_info": [{}, {}, {}, {"length": 50.0, "decoder": count}]}
        unit._ace.set_reply("get_sensor_state", TestAfcACE2ClearTipSnag.REST)
        unit._ace.set_reply("get_feed_info", feed_info)
        return unit, left

    def test_reads_until_two_counts_agree(self):
        unit, left = self._unit(52, 50, 49, 49, 12)
        start = unit.afc.reactor.now

        assert unit._settled_counts(3)["decoder"] == 49

        assert left == [12]
        assert unit.afc.reactor.now - start == pytest.approx(0.3)

    def test_a_read_without_an_answer_agrees_with_none(self):
        unit, left = self._unit(49, None, 49, 49, 12)

        assert unit._settled_counts(3)["decoder"] == 49

        assert left == [12]

    def test_a_unit_that_does_not_answer_is_none(self):
        unit, left = self._unit(None)
        start = unit.afc.reactor.now

        assert unit._settled_counts(3) is None

        assert unit.afc.reactor.now - start == pytest.approx(1.0)

    def test_counts_that_never_agree_give_the_last_one(self):
        unit, left = self._unit(*range(100, 80, -1))

        # One read and ten more.
        assert unit._settled_counts(3)["decoder"] == 90


class TestAfcACE2RunUntil:
    STOPPED = ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor")
    #: The test reactor's clock when a unit is built.
    T0 = 100.0

    @staticmethod
    def _unit(**kwargs: Any) -> Tuple[afcACE2, Ace2MeasuredRun]:
        """
        :param kwargs: Ace2MeasuredRun keywords
        :return tuple: the unit and its moves
        """
        unit = make_ace2_unit(lanes=[LaneSpec("lane3", slot=3, prep=True)])
        return unit, Ace2MeasuredRun(unit, **kwargs)

    def test_feed_is_stopped_once_the_check_says_so(self):
        unit, run = self._unit()

        # 10mm a poll: the fifth poll is the first past 45mm.
        assert unit._run_until(3, 4000.0, 100.0, lambda: run.decoder >= 45.0) == (50.0, "")

        assert run.moves() == [("feed_filament", {"index": 3, "length": 4000.0, "speed": 100.0})]
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    def test_unwind_is_stopped_the_same_way_and_counts_down(self):
        unit, run = self._unit()

        assert unit._run_until(3, -300.0, 25.0, lambda: run.decoder <= -25.0) == (-30.0, "")

        assert run.moves() == [("unwind_filament", {"index": 3, "length": 300.0, "speed": 25.0,
                                                    "mode": "normal"})]
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    def test_check_that_is_true_at_once_stops_the_move_before_a_poll(self):
        unit, run = self._unit()

        assert unit._run_until(3, 4000.0, 100.0, lambda: True) == (0.0, "")

        # One status read before the move and one to confirm the stop, none between.
        assert run.sent("get_status") == 2
        assert run.sent("stop_feed_filament") == 1

    def test_the_encoder_says_how_far_not_the_motor(self):
        unit, run = self._unit(grip=0.9)

        assert unit._run_until(3, 200.0, 100.0) == (180.0, "")

        assert run.length == 200.0

    @pytest.mark.parametrize("distance", [650.0, 65.0, 5.0, -65.0])
    def test_move_that_ran_out_ends_without_a_wait(self, distance):
        unit, run = self._unit(per_poll=10.0)

        assert unit._run_until(3, distance, 100.0) == (distance, "")

        # Its polls and one more read of the counts.
        polls = -(-abs(distance) // 10.0)
        took = unit.afc.reactor.now - self.T0
        assert took == pytest.approx(0.1 * polls + 0.1, abs=0.05)
        assert run.sent("stop_feed_filament") == 0
        assert unit.logger.messages == []

    @pytest.mark.parametrize("departure", [3.0, 1.0])
    def test_same_move_again_counts_once_it_was_seen_to_run(self, departure):
        # The counts are what the move before left, so they can't end the wait.
        unit, run = self._unit(counts=(20.0, 20.0))
        unit.feed_departure_timeout = departure

        assert unit._run_until(3, 20.0, 100.0) == (20.0, "")

        assert departure < unit.afc.reactor.now - self.T0 < departure + 1.0

    @pytest.mark.parametrize("departure", [3.0, 1.0])
    def test_move_that_never_starts_ends_on_the_departure_timeout(self, departure):
        unit, run = self._unit(starts=False)
        unit.feed_departure_timeout = departure

        assert unit._run_until(3, 4000.0, 100.0) == (0.0, "the unit did not run it")

        assert departure <= unit.afc.reactor.now - self.T0 < departure + 0.7
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    def test_move_that_never_starts_is_no_fault_of_a_check_that_ended_it(self):
        unit, run = self._unit(starts=False)

        assert unit._run_until(3, 4000.0, 100.0, lambda: True) == (0.0, "")

    def test_move_the_unit_ended_early_is_as_far_as_it_went(self):
        unit, run = self._unit(gives_up_at=120.0)

        assert unit._run_until(3, 400.0, 100.0) == (120.0, "")

        # Too short to have run out, so the unit's departure timeout ends it.
        assert 4.0 < unit.afc.reactor.now - self.T0 < 5.0

    @pytest.mark.parametrize("distance, length, grip, went", [
        (400.0, 250.0, 0.0, 0.0),      # the encoder saw nothing
        (400.0, 250.0, 0.4, 100.0),    # it saw less than half
        (-60.0, 60.0, 0.0, 0.0),       # unwound past the end of the filament
    ])
    def test_filament_that_did_not_follow_is_told(self, distance, length, grip, went):
        unit, run = self._unit(gives_up_at=length, grip=grip)

        assert unit._run_until(3, distance, 100.0) == (went, "the filament did not follow")

    def test_a_short_step_may_count_a_few_mm_less(self):
        unit, run = self._unit(grip=0.0)

        assert unit._run_until(3, 5.0, 100.0) == (0.0, "")

    @pytest.mark.parametrize("distance, speed, per_poll, given", [
        (100.0, 100.0, 0.1, 16.5),     # 1.5 x 100mm / 100mm/s + 15
        (100.0, 200.0, 0.1, 16.5),     # no faster than the unit's 100mm/s ceiling
        (2.0, 0.5, 0.005, 18.0),       # no slower than 1mm/s
    ])
    def test_move_still_running_is_stopped_at_its_deadline(self, distance, speed, per_poll,
                                                           given):
        unit, run = self._unit(per_poll=per_poll)

        moved, reason = unit._run_until(3, distance, speed)

        # The stop, its 0.3s check and one more read of the counts.
        assert given + 0.4 < unit.afc.reactor.now - self.T0 < given + 0.7
        assert run.sent("stop_feed_filament") == 1
        assert moved == int(run.decoder)
        assert (moved < distance, reason) == (True, "")

    def test_unanswered_status_reads_as_still_moving(self):
        unit, run = self._unit()
        reads: List[int] = []

        def status(params: Dict[str, Any]) -> Dict[str, Any]:
            """
            :param params: get_status params, unused
            :return dict: the unit's status, but for 5s without an answer
            """
            reads.append(1)
            if 4 <= len(reads) < 54:
                error_str = "no answer"
                raise RuntimeError(error_str)
            return run.status(params)
        unit._ace.set_reply("get_status", status)

        # Read as idle, those 5s would have ended the move after 3.
        assert unit._run_until(3, -65.0, 100.0) == (-65.0, "")

        assert unit.afc.reactor.now - self.T0 > 5.0
        assert unit.logger.messages == []

    @pytest.mark.parametrize("method, distance", [("feed_filament", 4000.0),
                                                  ("unwind_filament", -300.0)])
    def test_refused_move_is_told_and_stopped_all_the_same(self, method, distance):
        unit, run = self._unit()
        unit._ace.set_reply(method, RuntimeError("FORBIDDEN"))
        looks: List[int] = []

        assert unit._run_until(3, distance, 100.0, lambda: bool(looks.append(1))) == (
            0.0, "FORBIDDEN")

        assert looks == []
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    def test_move_whose_answer_got_lost_counts_what_it_ran(self):
        unit, run = self._unit()
        take = run.mover("feed_filament")

        def lost(params: Dict[str, Any]) -> Dict[str, Any]:
            """
            :param params: the feed's params
            :return dict: never
            """
            take(params)
            run.status({})
            error_str = "timeout"
            raise RuntimeError(error_str)
        unit._ace.set_reply("feed_filament", lost)

        assert unit._run_until(3, 4000.0, 100.0) == (10.0, "timeout")

        assert run.status({})["status"] == "ready"

    def test_unit_that_gives_no_counts_is_not_moved(self):
        unit, run = self._unit()
        unit._ace.set_reply("get_feed_info", RuntimeError("no answer"))

        assert unit._run_until(3, 4000.0, 100.0) == (
            0.0, "the unit's encoder could not be read")

        assert run.moves() == []
        assert run.sent("stop_feed_filament") == 0
        assert unit.logger.messages == []

    @pytest.mark.parametrize("refusal, told", [
        ("", "the unit's encoder could not be read"), ("FORBIDDEN", "FORBIDDEN")])
    def test_counts_that_are_gone_after_the_move_leave_it_unknown(self, refusal, told):
        unit, run = self._unit()

        def feed(params: Dict[str, Any]) -> Dict[str, Any]:
            """
            :param params: the feed's params
            :return dict: an empty result, unless the feed is refused
            """
            unit._ace.set_reply("get_feed_info", RuntimeError("no answer"))
            if refusal:
                raise RuntimeError(refusal)
            return run.mover("feed_filament")(params)
        unit._ace.set_reply("feed_filament", feed)

        assert unit._run_until(3, 100.0, 100.0, lambda: run.decoder >= 40.0) == (None, told)


class TestAfcACE2FeedTo:
    def _unit(self, ram: bool = True, reason: str = ""
              ) -> Tuple[afcACE2, Any, RamStubBuffer, List[Any]]:
        """
        A unit whose feeds and measured unwind are stand-ins: a feed towards
        the gears has the encoder count 640mm, one towards the toolhead sensor
        512mm, and an unwind covers 1mm for every 1.02 it is told.

        :param ram: lane3's toolhead sensor is the unit's buffer
        :param reason: why a feed ended early, '' for one that did not; such
            a feed counted nothing
        :return tuple: the unit, lane3 (dist_hub 60, a 900mm tube), its buffer
            and the stand-ins' calls
        """
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        if not ram:
            lane.extruder_obj.tool_start = "tool_start_pin"
        calls: List[Any] = []

        def feed_to_gears(slot: int, buffer: Any, max_distance: float,
                          seen: Any) -> Tuple[float, float, str]:
            calls.append(("gears", slot, buffer, max_distance, seen, unit._operation_active))
            return (0.0, 0.0, reason) if reason else (600.0, 640.0, "")

        def feed_to_sensor(slot: int, cur_lane: Any, max_distance: float,
                           seen: Any) -> Tuple[float, str]:
            calls.append(("sensor", slot, cur_lane, max_distance, seen,
                          unit._operation_active))
            return (0.0, reason) if reason else (512.0, "")

        def unwind_measured(slot: int, distance: float) -> float:
            calls.append(("unwind", slot, distance))
            return 1.02
        unit._feed_to_gears = feed_to_gears
        unit._feed_to_sensor = feed_to_sensor
        unit._unwind_measured = unwind_measured
        return unit, lane, buf, calls

    @staticmethod
    def _seen(found: bool = True) -> Any:
        """
        :param found: what the check answers
        :return Callable: a check that counts its looks in `looks`
        """
        def seen() -> bool:
            seen.looks += 1
            return found
        seen.looks = 0
        return seen

    def test_lane_on_the_units_buffer_is_fed_towards_the_gears_and_unwound(self):
        unit, lane, buf, calls = self._unit()
        seen = self._seen()

        assert unit.feed_to(lane, seen, make_gcmd()) is True

        # At the most dist_hub 60 + the 900mm tube + 500mm past it, inside an
        # operation. All the encoder counted is unwound, then the 2% that
        # unwind fell short.
        assert calls == [("gears", 3, buf, 1460.0, seen, True), ("unwind", 3, 640.0),
                         ("unwind", 3, pytest.approx(12.8))]
        # The stand-in feed never looked: the one look is the answer.
        assert seen.looks == 1
        assert unit.logger.messages == []
        assert unit._operation_active is False
        assert unit._prev_states_stale is True

    def test_lane_with_a_toolhead_sensor_is_fed_towards_it(self):
        unit, lane, buf, calls = self._unit(ram=False)
        seen = self._seen()

        assert unit.feed_to(lane, seen, make_gcmd()) is True

        assert calls == [("sensor", 3, lane, 1460.0, seen, True), ("unwind", 3, 512.0),
                         ("unwind", 3, pytest.approx(10.24))]

    def test_lane_without_a_hub_is_fed_500mm_past_its_dist_hub(self):
        unit, lane, buf, calls = self._unit()
        lane.hub_obj = None

        unit.feed_to(lane, self._seen(), make_gcmd())

        assert calls[0][3] == 560.0

    def test_lane_nothing_saw_is_unwound_all_the_same(self):
        unit, lane, buf, calls = self._unit()

        assert unit.feed_to(lane, self._seen(False), make_gcmd()) is False

        assert calls[1:] == [("unwind", 3, 640.0), ("unwind", 3, pytest.approx(12.8))]
        assert unit.logger.messages == []

    @pytest.mark.parametrize("ram", [True, False])
    def test_why_a_feed_ended_early_is_warned_of(self, ram):
        unit, lane, buf, calls = self._unit(ram=ram, reason="the feed did not start: FORBIDDEN")

        assert unit.feed_to(lane, self._seen(False), make_gcmd()) is False

        # Nothing was counted, so there is nothing to unwind or to cover.
        assert calls[1:] == [("unwind", 3, 0.0), ("unwind", 3, 0.0)]
        assert unit.logger.messages == [
            ("warning", "ACE Ace2_1: feed of lane3 to a sensor: the feed did not start: "
                        "FORBIDDEN")]

    def test_stops_feed_assist_on_the_other_slots_only(self):
        unit, lane, buf, calls = self._unit()
        unit._feed_assist_active.update({1, 3})

        unit.feed_to(lane, self._seen(), make_gcmd())

        assert [c for c in unit._ace.commands if c[0] == "stop_feed_assist"] == [
            ("stop_feed_assist", {"index": 1})]
        assert unit._feed_assist_active == {3}

    def test_unit_with_no_link_feeds_nothing(self):
        unit, lane, buf, calls = self._unit()
        unit._ace = None
        seen = self._seen()

        assert unit.feed_to(lane, seen, make_gcmd()) is False

        assert (calls, seen.looks) == ([], 0)
        assert unit.logger.messages == [
            ("warning", "ACE Ace2_1: not connected, lane3 is not fed")]

    def test_unit_whose_link_is_down_feeds_nothing(self):
        unit, lane, buf, calls = self._unit()
        unit._ace.connected = False
        seen = self._seen()

        assert unit.feed_to(lane, seen, make_gcmd()) is False

        assert (calls, seen.looks) == ([], 0)
        assert unit.logger.messages == [
            ("warning", "ACE Ace2_1: not connected, lane3 is not fed")]


class TestAfcACE2FeedToSensor:
    @staticmethod
    def _unit(moved: Optional[float] = 512.0, reason: str = "") -> Tuple[afcACE2, Any, List[Any]]:
        """
        A unit whose move is a stand-in.

        :param moved: mm the encoder counts for the move, None for one it does
            not report
        :param reason: why the move did not run as asked
        :return tuple: the unit, lane3 and the stand-in's calls
        """
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        calls: List[Any] = []

        def run_until(slot: int, distance: float, speed: float,
                      stop: Any) -> Tuple[Optional[float], str]:
            calls.append((slot, distance, speed, stop))
            return moved, reason
        unit._run_until = run_until
        return unit, lane, calls

    def test_the_encoders_count_of_the_feed_is_what_was_fed(self):
        unit, lane, calls = self._unit()

        assert unit._feed_to_sensor(3, lane, 1460.0, lambda: False) == (512.0, "")

        # One feed of the whole distance at the default feed_speed.
        assert [call[:3] for call in calls] == [(3, 1460.0, 100.0)]

    def test_the_feed_is_stopped_by_the_check_and_by_the_lanes_toolhead_sensor(self):
        unit, lane, calls = self._unit()
        reads = {"check": False, "toolhead": False}
        lane.get_toolhead_pre_sensor_state = lambda: reads["toolhead"]

        unit._feed_to_sensor(3, lane, 1460.0, lambda: reads["check"])

        stop = calls[0][3]
        assert stop() is False
        reads["check"] = True
        assert stop() is True
        reads.update(check=False, toolhead=True)
        assert stop() is True

    @pytest.mark.parametrize("moved, fed", [(None, 0.0), (140.0, 140.0)])
    def test_why_the_feed_did_not_run_as_asked_is_passed_on(self, moved, fed):
        unit, lane, calls = self._unit(moved, "the filament did not follow")

        # Without a count there is nothing to unwind.
        assert unit._feed_to_sensor(3, lane, 1460.0, lambda: False) == (
            fed, "the filament did not follow")


class TestAfcACE2FedFarEnough:
    @pytest.mark.parametrize("seen, toolhead, enough", [
        (False, False, False), (True, False, True), (False, True, True), (0, 0, False),
        (1, 0, True), (0, 1, True)])
    def test_the_check_or_the_lanes_toolhead_sensor_ends_a_feed(self, seen, toolhead, enough):
        lane = types.SimpleNamespace(get_toolhead_pre_sensor_state=lambda: toolhead)

        assert afcACE2._fed_far_enough(lane, lambda: seen) is enough
