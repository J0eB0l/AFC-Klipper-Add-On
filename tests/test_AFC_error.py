"""
Unit tests for extras/AFC_error.py

Covers:
  - set_error_state: sets error_state and current_state on AFC
  - reset_failure: resets error_state, pause, position_saved, in_toolchange
  - PauseUserIntervention: only pauses when homed and not already paused
  - pause_print: calls PAUSE script
  - handle_lane_failure: disables stepper, sets lane status, calls AFC_error
  - AFC_error: logs error, optionally calls pause_print
"""

from __future__ import annotations

import sys
import itertools
import importlib.util
import configparser
from types import SimpleNamespace
from unittest.mock import MagicMock, patch, call, PropertyMock
import pytest

from extras.AFC_error import MissingTool, afcError, load_config
from tests.conftest import MockGCodeCommand


# ── Helpers ───────────────────────────────────────────────────────────────────

def _make_afc_error():
    """Create an afcError instance through its real __init__ and
    handle_connect (fired via the klippy:connect event), mocking only the
    Klipper collaborators (config/printer/AFC/reactor)."""
    from extras.AFC_error import afcError
    from extras.AFC import State
    from tests.conftest import MockAFC, MockPrinter, MockConfig

    afc = MockAFC()
    afc.error_state = False
    afc.current_state = State.IDLE
    afc.auto_home = False
    afc.function = MagicMock()
    afc.function.is_homed = MagicMock(return_value=True)
    afc.function.is_paused = MagicMock(return_value=False)
    afc.save_pos = MagicMock()
    afc.save_vars = MagicMock()

    pause_resume = MagicMock()
    idle_timeout = MagicMock()
    idle_timeout.idle_timeout = 600

    printer = MockPrinter(afc=afc)
    printer._objects["pause_resume"] = pause_resume
    printer._objects["idle_timeout"] = idle_timeout

    config = MockConfig(name="AFC_error", printer=printer)
    err = afcError(config)
    printer.send_event("klippy:connect")

    return err, afc


def _make_real_unit_obj(afc):
    """Build a real afcUnit via its actual __init__, reusing the given afc
    object so lane.unit_obj.afc is the same instance the test already
    wired up, for tests that need lane_fault()'s LED logic to run for
    real rather than as a mocked call."""
    from afc_lib.unit import afcUnit
    from tests.conftest import MockConfig, MockPrinter

    printer = MockPrinter(afc=afc)
    config = MockConfig(name="afcUnit test_unit", printer=printer)
    return afcUnit(config)


# ── load_config ───────────────────────────────────────────────────────────────

class TestLoadConfig:
    def test_load_config_returns_afc_error_instance(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        result = load_config(config)
        assert isinstance(result, afcError)


# ── afcError.__init__ and handle_connect ──────────────────────────────────────

class TestAfcErrorInit:
    def test_init_sets_error_log_empty(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        assert err.errorLog == {}

    def test_init_sets_pause_false(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        assert err.pause is False

    def test_init_sets_pause_in_toolchange_false(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        assert err.pause_in_toolchange is False

    def test_init_has_no_missing_tool(self):
        err, _ = _make_afc_error()
        assert err.missing_tool is None

    def test_init_registers_klippy_connect_handler(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        assert "klippy:connect" in printer._event_handlers


class TestAfcErrorHandleConnect:
    def test_handle_connect_sets_afc(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        printer.send_event("klippy:connect")
        assert err.afc is afc

    def test_handle_connect_sets_logger(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        printer.send_event("klippy:connect")
        assert err.logger is afc.logger

    def test_handle_connect_registers_reset_failure_command(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        printer.send_event("klippy:connect")
        assert "RESET_FAILURE" in afc.gcode._commands

    def test_handle_connect_registers_afc_resume_command(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        printer.send_event("klippy:connect")
        assert "AFC_RESUME" in afc.gcode._commands

    def test_handle_connect_sets_rename_macros(self):
        from tests.conftest import MockConfig, MockPrinter, MockAFC
        afc = MockAFC()
        printer = MockPrinter(afc=afc)
        config = MockConfig(name="AFC_error", printer=printer)
        err = afcError(config)
        printer.send_event("klippy:connect")
        assert err.BASE_RESUME_NAME == "RESUME"
        assert "_AFC_RENAMED_RESUME_" in err.AFC_RENAME_RESUME_NAME


# ── set_error_state ───────────────────────────────────────────────────────────

class TestSetErrorState:
    def test_set_true_sets_error_state(self):
        err, afc = _make_afc_error()
        err.set_error_state(True)
        assert afc.error_state is True

    def test_set_true_changes_current_state_to_error(self):
        from extras.AFC import State
        err, afc = _make_afc_error()
        err.set_error_state(True)
        assert afc.current_state == State.ERROR

    def test_set_false_clears_error_state(self):
        err, afc = _make_afc_error()
        afc.error_state = True
        err.set_error_state(False)
        assert afc.error_state is False

    def test_set_false_changes_current_state_to_idle(self):
        from extras.AFC import State
        err, afc = _make_afc_error()
        afc.error_state = True
        err.set_error_state(False)
        assert afc.current_state == State.IDLE

    def test_set_true_when_not_yet_error_calls_save_pos(self):
        err, afc = _make_afc_error()
        afc.error_state = False
        err.set_error_state(True)
        afc.save_pos.assert_called_once()

    def test_set_true_when_already_error_does_not_duplicate_save_pos(self):
        err, afc = _make_afc_error()
        afc.error_state = True
        err.set_error_state(True)
        afc.save_pos.assert_not_called()

    def test_set_false_does_not_call_save_pos(self):
        """state=False alone must skip save_pos, even though `not
        afc.error_state` is satisfied (error_state is False beforehand)."""
        err, afc = _make_afc_error()
        afc.error_state = False
        err.set_error_state(False)
        afc.save_pos.assert_not_called()


# ── reset_failure ─────────────────────────────────────────────────────────────

class TestResetFailure:
    def test_reset_failure_clears_error_state(self):
        err, afc = _make_afc_error()
        afc.error_state = True
        err.reset_failure()
        assert afc.error_state is False

    def test_reset_failure_clears_pause_flag(self):
        err, afc = _make_afc_error()
        err.pause = True
        err.reset_failure()
        assert err.pause is False

    def test_reset_failure_clears_position_saved(self):
        err, afc = _make_afc_error()
        afc.position_saved = True
        err.reset_failure()
        assert afc.position_saved is False

    def test_reset_failure_clears_position_saved_for_pause(self):
        err, afc = _make_afc_error()
        afc.position_saved_for_pause = True
        err.reset_failure()
        assert afc.position_saved_for_pause is False

    def test_reset_failure_clears_in_toolchange(self):
        err, afc = _make_afc_error()
        afc.in_toolchange = True
        err.reset_failure()
        assert afc.in_toolchange is False

    def test_reset_failure_clears_missing_tool(self):
        err, afc = _make_afc_error()
        err.missing_tool = MagicMock()
        err.reset_failure()
        assert err.missing_tool is None

    def test_reset_failure_logs_debug(self):
        err, afc = _make_afc_error()
        err.reset_failure()
        assert err.logger.messages == [("debug", "Resetting failures")]


# ── PauseUserIntervention ─────────────────────────────────────────────────────

class TestPauseUserIntervention:
    def test_pause_when_homed_and_not_paused(self):
        err, afc = _make_afc_error()
        err.pause = True
        err.pause_print = MagicMock()
        afc.function.is_homed.return_value = True
        afc.function.is_paused.return_value = False
        gcmd = MagicMock()
        err.PauseUserIntervention("Some message", gcmd=gcmd)
        err.pause_print.assert_called_once_with(gcmd=gcmd)

    def test_no_pause_when_not_homed(self):
        err, afc = _make_afc_error()
        err.pause = True
        err.pause_print = MagicMock()
        afc.function.is_homed.return_value = False
        err.PauseUserIntervention("Some message", gcmd=MagicMock())
        err.pause_print.assert_not_called()

    def test_no_pause_when_already_paused(self):
        err, afc = _make_afc_error()
        err.pause = True
        err.pause_print = MagicMock()
        afc.function.is_homed.return_value = True
        afc.function.is_paused.return_value = True
        err.PauseUserIntervention("Some message", gcmd=MagicMock())
        err.pause_print.assert_not_called()

    def test_error_is_logged(self):
        err, afc = _make_afc_error()
        err.pause_print = MagicMock()
        afc.function.is_homed.return_value = True
        afc.function.is_paused.return_value = False
        err.PauseUserIntervention("Bad thing happened", gcmd=MagicMock())
        assert err.logger.messages == [("error", "Bad thing happened")]


# ── pause_print ───────────────────────────────────────────────────────────────

class TestPausePrint:
    def test_pause_print_calls_gcode_pause(self):
        err, afc = _make_afc_error()
        err.set_error_state = MagicMock()
        afc.function.log_toolhead_pos = MagicMock()
        afc.gcode.run_script_from_command = MagicMock()
        err.pause_print(gcmd=MagicMock())
        afc.gcode.run_script_from_command.assert_called()
        script_arg = afc.gcode.run_script_from_command.call_args[0][0]
        assert "PAUSE" in script_arg

    def test_pause_print_sets_error_state(self):
        err, afc = _make_afc_error()
        err.set_error_state = MagicMock()
        afc.function.log_toolhead_pos = MagicMock()
        afc.gcode.run_script_from_command = MagicMock()
        err.pause_print(gcmd=MagicMock())
        err.set_error_state.assert_called_once_with(True)

    def test_pause_print_logs_pausing_and_after_pause(self):
        err, afc = _make_afc_error()
        err.set_error_state = MagicMock()
        afc.function.log_toolhead_pos = MagicMock()
        afc.gcode.run_script_from_command = MagicMock()
        err.pause_print(gcmd=MagicMock())
        assert err.logger.messages == [
            ("info", "PAUSING"),
            ("debug", "After User Pause"),
        ]


# ── handle_lane_failure ───────────────────────────────────────────────────────

class TestHandleLaneFailure:
    def test_disables_lane_stepper(self):
        from extras.AFC_lane import AFCLaneState
        err, afc = _make_afc_error()
        err.AFC_error = MagicMock()
        cur_lane = MagicMock()
        cur_lane.name = "lane1"
        cur_lane.do_enable = MagicMock()
        cur_lane.led_index = "1"
        err.handle_lane_failure(cur_lane, "jammed", pause=False, gcmd=MagicMock())
        cur_lane.do_enable.assert_called_once_with(False)

    def test_sets_lane_status_to_error(self):
        from extras.AFC_lane import AFCLaneState
        err, afc = _make_afc_error()
        err.AFC_error = MagicMock()
        cur_lane = MagicMock()
        cur_lane.name = "lane1"
        err.handle_lane_failure(cur_lane, "jammed", pause=False, gcmd=MagicMock())
        assert cur_lane.status == AFCLaneState.ERROR

    def test_calls_lane_fault(self):
        err, afc = _make_afc_error()
        err.AFC_error = MagicMock()
        cur_lane = MagicMock()
        cur_lane.name = "lane1"
        gcmd = MagicMock()
        err.handle_lane_failure(cur_lane, "jammed", pause=False, gcmd=gcmd)
        cur_lane.unit_obj.lane_fault.assert_called_once_with(cur_lane, gcmd=gcmd)

    def test_calls_afc_error_with_lane_name_in_message(self):
        err, afc = _make_afc_error()
        err.AFC_error = MagicMock()
        cur_lane = MagicMock()
        cur_lane.name = "lane2"
        cur_lane.led_index = "2"
        err.handle_lane_failure(cur_lane, "overheated", pause=False, gcmd=MagicMock())
        called_msg = err.AFC_error.call_args[0][0]
        assert "lane2" in called_msg
        assert "overheated" in called_msg

    def test_calls_afc_error_with_real_caller_function_name(self):
        """Frame inspection resolves stack_name to the name of the function
        that called handle_lane_failure."""
        err, afc = _make_afc_error()
        err.AFC_error = MagicMock()
        cur_lane = MagicMock()
        cur_lane.name = "lane2"
        cur_lane.led_index = "2"
        err.handle_lane_failure(cur_lane, "overheated", pause=False, gcmd=MagicMock())
        assert err.AFC_error.call_args.kwargs["stack_name"] == \
            "test_calls_afc_error_with_real_caller_function_name"

    def test_stack_name_falls_back_to_empty_when_currentframe_is_none(self):
        """inspect.currentframe() returning None (interpreters without frame
        support) must fall back to an empty stack_name, not crash on
        frame.f_back."""
        err, afc = _make_afc_error()
        err.AFC_error = MagicMock()
        cur_lane = MagicMock()
        cur_lane.name = "lane2"
        cur_lane.led_index = "2"
        with patch("extras.AFC_error.inspect.currentframe", return_value=None):
            err.handle_lane_failure(cur_lane, "overheated", pause=False, gcmd=MagicMock())
        assert err.AFC_error.call_args.kwargs["stack_name"] == ""

    def test_stack_name_falls_back_to_empty_when_no_caller_frame(self):
        """A frame with no caller (f_back is None) must also fall back to an
        empty stack_name, not crash on None.f_code."""
        err, afc = _make_afc_error()
        err.AFC_error = MagicMock()
        cur_lane = MagicMock()
        cur_lane.name = "lane2"
        cur_lane.led_index = "2"
        fake_frame = MagicMock()
        fake_frame.f_back = None
        with patch("extras.AFC_error.inspect.currentframe", return_value=fake_frame):
            err.handle_lane_failure(cur_lane, "overheated", pause=False, gcmd=MagicMock())
        assert err.AFC_error.call_args.kwargs["stack_name"] == ""


# ── AFC_error (the method) ────────────────────────────────────────────────────

class TestAFCErrorMethod:
    def test_logs_error_message(self):
        err, afc = _make_afc_error()
        err.pause_print = MagicMock()
        err.AFC_error("Catastrophic failure", pause=False, gcmd=MagicMock())
        assert err.logger.messages == [("error", "Catastrophic failure")]

    def test_explicit_stack_name_skips_frame_inspection(self):
        """A caller-supplied stack_name is passed through as-is, instead of
        being overwritten by inspect.currentframe() lookup."""
        err, afc = _make_afc_error()
        err.pause_print = MagicMock()
        err.logger = MagicMock()
        err.AFC_error("Uh oh", pause=False, stack_name="custom_caller", gcmd=MagicMock())
        err.logger.error.assert_called_once_with(message="Uh oh", stack_name="custom_caller")

    def test_no_stack_name_uses_real_caller_function_name(self):
        """stack_name=None triggers frame inspection, resolving to the name
        of the function that called AFC_error."""
        err, afc = _make_afc_error()
        err.pause_print = MagicMock()
        err.logger = MagicMock()
        err.AFC_error("Uh oh", pause=False, gcmd=MagicMock())
        err.logger.error.assert_called_once_with(
            message="Uh oh",
            stack_name="test_no_stack_name_uses_real_caller_function_name",
        )

    def test_no_stack_name_falls_back_to_empty_when_currentframe_is_none(self):
        """inspect.currentframe() returning None (interpreters without frame
        support) must fall back to an empty stack_name, not crash on
        frame.f_back."""
        err, afc = _make_afc_error()
        err.pause_print = MagicMock()
        err.logger = MagicMock()
        with patch("extras.AFC_error.inspect.currentframe", return_value=None):
            err.AFC_error("Uh oh", pause=False, gcmd=MagicMock())
        err.logger.error.assert_called_once_with(message="Uh oh", stack_name="")

    def test_no_stack_name_falls_back_to_empty_when_no_caller_frame(self):
        """A frame with no caller (f_back is None) must also fall back to an
        empty stack_name, not crash on None.f_code."""
        err, afc = _make_afc_error()
        err.pause_print = MagicMock()
        err.logger = MagicMock()
        fake_frame = MagicMock()
        fake_frame.f_back = None
        with patch("extras.AFC_error.inspect.currentframe", return_value=fake_frame):
            err.AFC_error("Uh oh", pause=False, gcmd=MagicMock())
        err.logger.error.assert_called_once_with(message="Uh oh", stack_name="")

    def test_pause_true_calls_pause_print(self):
        err, afc = _make_afc_error()
        err.pause_print = MagicMock()
        err.AFC_error("Uh oh", pause=True, gcmd=MagicMock())
        err.pause_print.assert_called_once()

    def test_pause_false_skips_pause_print(self):
        err, afc = _make_afc_error()
        err.pause_print = MagicMock()
        err.AFC_error("Uh oh", pause=False, gcmd=MagicMock())
        err.pause_print.assert_not_called()


# ── cmd_RESET_FAILURE ─────────────────────────────────────────────────────────

class TestCmdResetFailure:
    def test_delegates_to_reset_failure(self):
        err, afc = _make_afc_error()
        err.reset_failure = MagicMock()
        gcmd = MagicMock()
        err.cmd_RESET_FAILURE(gcmd)
        err.reset_failure.assert_called_once()

    def test_reset_failure_called_with_no_args(self):
        err, afc = _make_afc_error()
        err.reset_failure = MagicMock()
        err.cmd_RESET_FAILURE(MagicMock())
        err.reset_failure.assert_called_once_with()


# ── fix ───────────────────────────────────────────────────────────────────────

class TestFix:
    def test_fix_sets_pause_true(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        err.ToolHeadFix = MagicMock(return_value=False)
        lane = MagicMock()
        err.fix("toolhead", lane, gcmd=MagicMock())
        assert err.pause is True

    def test_fix_toolhead_calls_toolhead_fix(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        err.ToolHeadFix = MagicMock(return_value=True)
        lane = MagicMock()
        gcmd = MagicMock()
        err.fix("toolhead", lane, gcmd=gcmd)
        err.ToolHeadFix.assert_called_once_with(lane, gcmd=gcmd)

    def test_fix_toolhead_success_skips_led_fault(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        err.ToolHeadFix = MagicMock(return_value=True)
        lane = MagicMock()
        err.fix("toolhead", lane, gcmd=MagicMock())
        afc.function.afc_led.assert_not_called()

    def test_fix_toolhead_failure_calls_led_fault(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        err.ToolHeadFix = MagicMock(return_value=False)
        lane = MagicMock()
        lane.led_index = "1"
        lane.unit_obj = _make_real_unit_obj(afc)
        result = err.fix("toolhead", lane, gcmd=MagicMock())
        assert result is False
        afc.function.afc_led.assert_called_with(lane.led_fault, lane.led_index)

    def test_fix_other_problem_calls_pause_user_intervention(self):
        """A real lane object alone isn't enough to reach ToolHeadFix -
        problem must also equal 'toolhead'."""
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        err.ToolHeadFix = MagicMock()
        lane = MagicMock()
        lane.led_index = "2"
        gcmd = MagicMock()
        err.fix("jam", lane, gcmd=gcmd)
        err.PauseUserIntervention.assert_called_with("jam", gcmd=gcmd)
        err.ToolHeadFix.assert_not_called()

    def test_fix_none_problem_calls_pause_user_intervention_with_unknown_message(self):
        """problem is None -> PauseUserIntervention('Paused for unknown error')
        exactly once; the elif chain must not also fall into the else branch
        and call PauseUserIntervention(None) a second time."""
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        lane = MagicMock()
        lane.led_index = "1"
        gcmd = MagicMock()
        err.fix(None, lane, gcmd=gcmd)
        assert err.PauseUserIntervention.call_args_list == [
            call('Paused for unknown error', gcmd=gcmd),
        ]

    def test_fix_returns_error_handled_from_toolhead_fix(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        err.ToolHeadFix = MagicMock(return_value=True)
        lane = MagicMock()
        result = err.fix("toolhead", lane, gcmd=MagicMock())
        assert result is True

    def test_fix_returns_false_for_non_toolhead_problem(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        lane = MagicMock()
        lane.led_index = "1"
        result = err.fix("jam", lane, gcmd=MagicMock())
        assert result is False

    def test_fix_resolves_lane_name_string_via_afc_lanes(self):
        """A string LANE argument is looked up in afc.lanes before dispatch."""
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        err.ToolHeadFix = MagicMock(return_value=False)
        lane = MagicMock()
        lane.led_index = "1"
        lane.unit_obj = _make_real_unit_obj(afc)
        afc.lanes = {"lane1": lane}
        gcmd = MagicMock()
        err.fix("toolhead", "lane1", gcmd=gcmd)
        err.ToolHeadFix.assert_called_once_with(lane, gcmd=gcmd)
        afc.function.afc_led.assert_called_with(lane.led_fault, lane.led_index)

    def test_fix_unmatched_lane_name_string_does_not_crash(self):
        """A string LANE that doesn't match any key in afc.lanes resolves to
        None via dict.get()'s fallback default. fix() must treat that as a
        graceful no-match: skip ToolHeadFix (no lane to hand it), fall into
        the PauseUserIntervention(problem) branch instead, skip lane_fault
        (nothing to fault), and return False without raising."""
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        err.ToolHeadFix = MagicMock(return_value=False)
        afc.lanes = {}  # "missing_lane" is not a registered lane
        gcmd = MagicMock()
        result = err.fix("toolhead", "missing_lane", gcmd=gcmd)
        assert result is False
        err.ToolHeadFix.assert_not_called()
        err.PauseUserIntervention.assert_called_once_with(
            "Unknown lane 'missing_lane' reported for problem: toolhead", gcmd=gcmd
        )
        afc.function.afc_led.assert_not_called()


# ── ToolHeadFix ───────────────────────────────────────────────────────────────

class TestToolHeadFix:
    def test_toolhead_has_filament_matching_lane_but_not_loaded_pauses(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        lane = MagicMock()
        lane.name = "lane1"
        lane.get_toolhead_pre_sensor_state.return_value = True
        lane.extruder_obj.lane_loaded = "lane1"
        lane.raw_load_state = False  # load sensor not active
        gcmd = MagicMock()
        err.ToolHeadFix(lane, gcmd=gcmd)
        err.PauseUserIntervention.assert_called_with("Filament not loaded in Lane", gcmd=gcmd)

    def test_toolhead_has_filament_matching_lane_and_loaded_pauses_no_error(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        lane = MagicMock()
        lane.name = "lane1"
        lane.get_toolhead_pre_sensor_state.return_value = True
        lane.extruder_obj.lane_loaded = "lane1"
        lane.raw_load_state = True
        gcmd = MagicMock()
        err.ToolHeadFix(lane, gcmd=gcmd)
        err.PauseUserIntervention.assert_called_with("no error detected", gcmd=gcmd)

    def test_toolhead_has_filament_wrong_lane_pauses(self):
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        lane = MagicMock()
        lane.name = "lane1"
        lane.get_toolhead_pre_sensor_state.return_value = True
        lane.extruder_obj.lane_loaded = "lane2"  # Mismatch
        gcmd = MagicMock()
        err.ToolHeadFix(lane, gcmd=gcmd)
        err.PauseUserIntervention.assert_called_with("laneloaded does not match extruder", gcmd=gcmd)

    def test_toolhead_empty_with_lane_filament_returns_true_no_homing(self):
        """Filament is retracted to lane and reloaded; returns True."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = False
        lane = _make_afc_lane()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        # Sequence: if check(True→enter), while check(True→loop), while check(False→exit),
        #           while-not check(False→enter), while-not check(True→exit)
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect = [True, True, False, False, True]
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is True
        assert err.pause is False
        afc.save_vars.assert_called_once()
        assert err.logger.messages == [
            ("info", "Retracting lane1 back to load switch"),
            ("info", "Done resetting lane1"),
        ]

    def test_toolhead_empty_with_lane_filament_clears_flags_no_homing(self):
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = False
        lane = _make_afc_lane()
        lane.get_toolhead_pre_sensor_state.return_value = False
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect=[True, True, False, False, True]
            gcmd = MagicMock()
            err.ToolHeadFix(lane, gcmd=gcmd)
        assert lane.tool_loaded is False
        assert lane.loaded_to_hub is False
        assert lane.extruder_obj.lane_loaded == None
        assert err.logger.messages == [
            ("info", "Retracting lane1 back to load switch"),
            ("info", "Done resetting lane1"),
        ]

    def test_toolhead_empty_with_lane_filament_returns_true_homing(self):
        """Filament is retracted to lane and reloaded; returns True."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = True
        lane = _make_afc_lane()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        lane.hub_obj = MagicMock()
        lane.hub_obj.afc_bowden_length = 1300
        # Sequence: if check(True→enter), while check(True→loop), while check(False→exit),
        #           while-not check(False→enter), while-not check(True→exit)
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect=[True, True, False]
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is True
        assert err.pause is False
        afc.save_vars.assert_called_once()
        assert err.logger.messages == [
            ("info", "Retracting lane1 back to load switch"),
            ("info", "Done resetting lane1"),
        ]

    def test_toolhead_empty_with_lane_filament_clears_flags_homing(self):
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = True
        lane = _make_afc_lane()
        lane.hub_obj = MagicMock()
        lane.hub_obj.afc_bowden_length = 1300
        lane.get_toolhead_pre_sensor_state.return_value = False
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect=[True, True, False]
            gcmd = MagicMock()
            err.ToolHeadFix(lane, gcmd=gcmd)
        assert lane.tool_loaded is False
        assert lane.loaded_to_hub is False
        assert lane.extruder_obj.lane_loaded == None
        assert err.logger.messages == [
            ("info", "Retracting lane1 back to load switch"),
            ("info", "Done resetting lane1"),
        ]

    def test_toolhead_empty_homing_no_hub_obj_excludes_bowden_length(self):
        """When hub_obj is None during the homing retract loop, the move
        distance must fall back to dist_hub + 500 without touching
        hub_obj.afc_bowden_length (which would crash on None)."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = True
        lane = _make_afc_lane()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        lane.hub_obj = None
        # Sequence: outer if check(True→enter), while check(True→loop), while check(False→exit)
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect = [True, True, False]
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is True
        lane.unit_obj.move_to_load.assert_called_once()
        total_move_dist = lane.unit_obj.move_to_load.call_args[0][1]
        assert total_move_dist == lane.dist_hub + 500

    def test_toolhead_empty_homing_with_hub_obj_includes_bowden_length(self):
        """When hub_obj is set, the move distance must include
        hub_obj.afc_bowden_length on top of dist_hub + 500."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = True
        lane = _make_afc_lane()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        lane.hub_obj = MagicMock()
        lane.hub_obj.afc_bowden_length = 1300
        # Sequence: outer if check(True→enter), while check(True→loop), while check(False→exit)
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect = [True, True, False]
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is True
        lane.unit_obj.move_to_load.assert_called_once()
        total_move_dist = lane.unit_obj.move_to_load.call_args[0][1]
        assert total_move_dist == 2700

    def test_toolhead_empty_with_lane_filament_returns_false_timed_out_homing(self):
        """Homing retract never sees raw_load_state clear -> 5 tries exhausted,
        pauses and returns False."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = True
        lane = _make_afc_lane()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        lane.hub_obj = MagicMock()
        lane.hub_obj.afc_bowden_length = 1300
        # Sequence: if check(True→enter), while check(True→loop), while check(False→exit),
        #           while-not check(False→enter), while-not check(True→exit)
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.side_effect=[True, True, True, True, True, True]
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is False
        assert err.pause is False
        err.PauseUserIntervention.assert_called_with("Failed to retract lane1 to load sensor", gcmd=gcmd)
        assert err.logger.messages == [("info", "Retracting lane1 back to load switch")]

    def test_toolhead_empty_retract_loop_times_out_no_homing(self):
        """No-homing retract loop exhausts its max_length budget without ever
        clearing raw_load_state, so it must pause and return False."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = False
        lane = _make_afc_lane()
        lane.move = MagicMock()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.return_value = True  # never clears -> loop runs until max_length exhausted
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is False
        err.PauseUserIntervention.assert_called_with("Failed to retract lane1 to load sensor", gcmd=gcmd)
        assert err.logger.messages == [("info", "Retracting lane1 back to load switch")]

    def test_toolhead_empty_reload_loop_times_out_no_homing(self):
        """No-homing reload loop exhausts its max_length budget because
        raw_load_state never goes True, so it must pause and return False."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        afc.homing_enabled = False
        lane = _make_afc_lane()
        lane.move = MagicMock()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            # First read is the outer `if cur_lane.raw_load_state` guard, which
            # must be True to enter this branch at all; the first while loop's
            # own check then reads False so it exits with zero iterations; the
            # second loop ("while not raw_load_state") then never sees it go
            # True, exhausting max_length.
            mock_prop.side_effect = itertools.chain([True, False], itertools.repeat(False))
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is False
        err.PauseUserIntervention.assert_called_with(
            "Failed to move back lane1 to load sensor", gcmd=gcmd)
        assert err.logger.messages == [("info", "Retracting lane1 back to load switch")]

    def test_toolhead_empty_already_at_lane_extruder_takes_no_action(self):
        """When raw_load_state is already False, neither retract nor reload
        is needed -> no PauseUserIntervention call, no move, and the method
        returns False (falls off the end of the outer if)."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        lane = _make_afc_lane()
        lane.move = MagicMock()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.return_value = False
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is False
        err.PauseUserIntervention.assert_not_called()
        lane.move.assert_not_called()
        assert err.logger.messages == []

    def test_toolhead_empty_direct_hub_takes_no_action(self):
        """raw_load_state alone isn't enough: a direct hub (is_direct_hub()
        True) skips retract/reload even though raw_load_state is True and
        tool_start != 'buffer'."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        lane = _make_afc_lane()
        lane.hub = "direct"  # VALID_DIRECT_HUB -> is_direct_hub() is True
        lane.move = MagicMock()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.return_value = True
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is False
        err.PauseUserIntervention.assert_not_called()
        lane.move.assert_not_called()
        assert err.logger.messages == []

    def test_toolhead_empty_buffer_tool_start_takes_no_action(self):
        """raw_load_state and a non-direct hub alone aren't enough: a
        tool_start of 'buffer' skips retract/reload even with raw_load_state
        True and is_direct_hub() False."""
        from unittest.mock import PropertyMock
        from tests.test_AFC_lane import _make_afc_lane
        err, afc = _make_afc_error()
        err.PauseUserIntervention = MagicMock()
        lane = _make_afc_lane()
        lane.hub = "PB1"  # not in VALID_DIRECT_HUB -> is_direct_hub() is False
        lane.extruder_obj.tool_start = "buffer"
        lane.move = MagicMock()
        lane.get_toolhead_pre_sensor_state.return_value = False  # toolhead empty
        with patch.object(type(lane), "raw_load_state", new_callable=PropertyMock) as mock_prop:
            mock_prop.return_value = True
            gcmd = MagicMock()
            result = err.ToolHeadFix(lane, gcmd=gcmd)
        assert result is False
        err.PauseUserIntervention.assert_not_called()
        lane.move.assert_not_called()
        assert err.logger.messages == []


REMAP_HINT = " To continue with another tool, remap T3 with SET_MAP first."


def _not_resuming(name, hint=REMAP_HINT):
    return (f"Not resuming after a failed tool change, {name} is not mounted. To continue: "
            f"mount {name}, run AFC_SET_ACTIVE_TOOL EXTRUDER={name}, heat it with M109, "
            f"then resume.{hint}")


def _tool(name, mounted, standalone=True, lane_loaded=None):
    tool = MagicMock()
    tool.th_extruder_name = name
    tool.on_shuttle.return_value = mounted
    tool.is_standalone.return_value = standalone
    tool.lane_loaded = lane_loaded
    return tool


def _lane(name, tool):
    return SimpleNamespace(name=name, extruder_obj=tool)


def _map_command(afc, command, tool, lane="lane4"):
    afc.tool_cmds[command] = lane
    afc.lanes[lane] = _lane(lane, tool)
    if tool.on_shuttle():
        afc.function.get_current_extruder.return_value = tool.th_extruder_name
    return afc.lanes[lane]


class TestMissingToolReady:
    def test_no_failed_tool_change(self):
        err, _ = _make_afc_error()
        assert err._missing_tool_ready(MagicMock()) is True
        assert err.logger.messages == []

    @pytest.mark.parametrize("mounted", [True, False])
    def test_standalone_tool_only_has_to_be_mounted(self, mounted):
        err, afc = _make_afc_error()
        tool = _tool("extruder3", mounted)
        missing = err.missing_tool = MissingTool("T3", _map_command(afc, "T3", tool))
        err.pause_print = MagicMock()
        assert err._missing_tool_ready(MagicMock()) is mounted
        assert err.missing_tool == missing
        err.pause_print.assert_not_called()
        assert err.logger.messages == ([] if mounted else [("error", _not_resuming("extruder3"))])

    @pytest.mark.parametrize("mounted", [True, False])
    def test_loaded_lane_only_needs_its_tool_mounted(self, mounted):
        err, afc = _make_afc_error()
        tool = _tool("extruder3", mounted, standalone=False, lane_loaded="lane4")
        missing = err.missing_tool = MissingTool("T3", _map_command(afc, "T3", tool))
        assert err._missing_tool_ready(MagicMock()) is mounted
        assert err.logger.messages == ([] if mounted else [("error", _not_resuming("extruder3"))])

    @pytest.mark.parametrize("lane_loaded", [None, "lane2"])
    def test_mounted_tool_without_its_lane_is_refused(self, lane_loaded):
        err, afc = _make_afc_error()
        tool = _tool("extruder3", True, standalone=False, lane_loaded=lane_loaded)
        missing = err.missing_tool = MissingTool("T3", _map_command(afc, "T3", tool))
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", (
            "Not resuming after a failed tool change, lane4 is not loaded in extruder3. "
            "To continue: heat it with M109, run T3 to load lane4, then resume."
            f"{REMAP_HINT}"))]

    @pytest.mark.parametrize("seated", [True, False])
    def test_an_unfinished_pickup_is_refused_even_with_the_tool_seated(self, seated):
        """The toolhead is still in the dock, so the seated tool alone is not enough."""
        err, afc = _make_afc_error()
        tool = _tool("extruder3", seated)
        tool.tc_unit_obj.failed_pickup = tool
        err.missing_tool = MissingTool("T3", _map_command(afc, "T3", tool))
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", (
            "Not resuming after a failed tool change, the pickup of extruder3 is not finished. "
            "To continue: seat extruder3 on the shuttle and run AFC_FINISH_TOOL_PICKUP, or move "
            "the toolhead out of the dock by hand and run AFC_SET_ACTIVE_TOOL EXTRUDER=extruder3, "
            f"heat it with M109, then resume.{REMAP_HINT}"))]

    def test_docked_tool_without_its_lane_lists_every_step(self):
        err, afc = _make_afc_error()
        tool = _tool("extruder3", False, standalone=False)
        missing = err.missing_tool = MissingTool("T3", _map_command(afc, "T3", tool))
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", (
            "Not resuming after a failed tool change, extruder3 is not mounted and lane4 is not "
            "loaded in extruder3. To continue: mount extruder3, run AFC_SET_ACTIVE_TOOL "
            "EXTRUDER=extruder3, heat it with M109, run T3 to load lane4, then resume."
            f"{REMAP_HINT}"))]

    @pytest.mark.parametrize("active", ["extruder", None])
    def test_mounted_tool_has_to_be_the_active_extruder(self, active):
        err, afc = _make_afc_error()
        err.missing_tool = MissingTool("T3", _map_command(afc, "T3", _tool("extruder3", True)))
        afc.function.get_current_extruder.return_value = active
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", (
            "Not resuming after a failed tool change, extruder3 is not the active extruder. "
            "To continue: run AFC_SET_ACTIVE_TOOL EXTRUDER=extruder3, heat it with M109, "
            f"then resume.{REMAP_HINT}"))]

    @pytest.mark.parametrize("new_mounted", [True, False])
    def test_remapped_command_needs_the_new_tool(self, new_mounted):
        err, afc = _make_afc_error()
        old = _map_command(afc, "T3", _tool("extruder3", not new_mounted))
        _map_command(afc, "T3", _tool("extruder1", new_mounted), lane="lane1")
        err.missing_tool = MissingTool("T3", old)
        assert err._missing_tool_ready(MagicMock()) is new_mounted
        assert err.logger.messages == (
            [] if new_mounted else [("error", _not_resuming("extruder1"))])

    @pytest.mark.parametrize("remapped_to, ready", [("lane2", True), ("lane3", False)])
    def test_remapped_command_needs_the_new_lane(self, remapped_to, ready):
        err, afc = _make_afc_error()
        tool = _tool("extruder3", True, standalone=False, lane_loaded="lane2")
        err.missing_tool = MissingTool("T3", _map_command(afc, "T3", tool))
        _map_command(afc, "T3", tool, lane=remapped_to)
        assert err._missing_tool_ready(MagicMock()) is ready
        assert err.logger.messages == ([] if ready else [("error", (
            "Not resuming after a failed tool change, lane3 is not loaded in extruder3. "
            "To continue: heat it with M109, run T3 to load lane3, then resume."
            f"{REMAP_HINT}"))])

    @pytest.mark.parametrize("mounted", [True, False])
    def test_tool_selected_without_a_lane_only_has_to_be_mounted(self, mounted):
        err, afc = _make_afc_error()
        assert "extruder3" not in afc.lanes
        tool = _tool("extruder3", mounted, standalone=False)
        afc.function.get_current_extruder.return_value = "extruder3" if mounted else None
        err.missing_tool = MissingTool("", _lane("extruder3", tool))
        assert err._missing_tool_ready(MagicMock()) is mounted
        assert err.logger.messages == (
            [] if mounted else [("error", _not_resuming("extruder3", hint=""))])

    @staticmethod
    def _after_failed_runout(replacement_loaded=None, empty_mounted=False):
        """
        T3 ran out of filament on lane4, lane1 of another tool was to replace it.

        :param replacement_loaded: lane loaded in the tool of the replacement
        :param empty_mounted: True if the tool of the empty lane is mounted instead
        :return tuple: afcError, afc and the replacement lane
        """
        err, afc = _make_afc_error()
        empty = _map_command(afc, "T3", _tool("extruder3", empty_mounted, standalone=False,
                                              lane_loaded="lane4"))
        lane = _map_command(afc, "T1", _tool("extruder1", not empty_mounted, standalone=False,
                                             lane_loaded=replacement_loaded), lane="lane1")
        err.missing_tool = MissingTool("T3", lane, empty)
        return err, afc, lane

    SWAP = "run AFC_SWAP_MAPPING FROM=lane4 TO=lane1"

    def test_failed_runout_is_ready_with_the_replacement_and_its_mapping(self):
        err, afc, _ = self._after_failed_runout(replacement_loaded="lane1")
        afc.tool_cmds.update(T3="lane1", T1="lane4")
        assert err._missing_tool_ready(MagicMock()) is True
        assert err.logger.messages == []

    def test_failed_runout_needs_the_mapping_swapped(self):
        err, _, _ = self._after_failed_runout(replacement_loaded="lane1")
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", (
            "Not resuming after a failed tool change, T3 still uses lane4, which ran out. "
            f"To continue: heat it with M109, {self.SWAP}, then resume.{REMAP_HINT}"))]

    def test_failed_runout_does_not_accept_the_empty_lane(self):
        err, afc, _ = self._after_failed_runout(replacement_loaded="lane1", empty_mounted=True)
        afc.tool_cmds.update(T3="lane1", T1="lane4")
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", _not_resuming("extruder1"))]

    def test_failed_runout_lists_loading_the_replacement_and_swapping_the_mapping(self):
        err, _, _ = self._after_failed_runout()
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", (
            "Not resuming after a failed tool change, lane1 is not loaded in extruder1 and T3 "
            "still uses lane4, which ran out. To continue: heat it with M109, run CHANGE_TOOL "
            f"LANE=lane1 to load lane1, {self.SWAP}, then resume.{REMAP_HINT}"))]

    def test_failed_runout_loads_the_replacement_with_its_swapped_command(self):
        err, afc, _ = self._after_failed_runout()
        afc.tool_cmds.update(T3="lane1", T1="lane4")
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", (
            "Not resuming after a failed tool change, lane1 is not loaded in extruder1. "
            "To continue: heat it with M109, run T3 to load lane1, then resume."
            f"{REMAP_HINT}"))]

    def test_failed_runout_follows_a_remap_to_a_third_lane(self):
        err, afc, _ = self._after_failed_runout(replacement_loaded="lane1")
        _map_command(afc, "T3", _tool("extruder2", False), lane="lane7")
        assert err._missing_tool_ready(MagicMock()) is False
        assert err.logger.messages == [("error", _not_resuming("extruder2"))]


# ── cmd_AFC_RESUME ────────────────────────────────────────────────────────────

SAVE_PAUSE = "SAVE_GCODE_STATE NAME=PAUSE_STATE"


class TestCmdAfcResume:
    @staticmethod
    def _after_failed_swap(mounted=True, position_saved=True, resumes=True):
        """
        :param mounted: True if the tool the print needs is mounted
        :param position_saved: AFC has the position from before the tool change
        :param resumes: False if the user's RESUME macro refuses and stays paused
        :return tuple: afcError, afc, the missing tool and the scripts that were run
        """
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.error_state = True
        afc.position_saved = position_saved
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        afc.function.get_current_extruder.return_value = "extruder3" if mounted else None
        missing = err.missing_tool = MissingTool(
            "T3", _lane("extruder3", _tool("extruder3", mounted)))
        scripts = []

        def _run(script, *_a, **_k):
            scripts.append(script.strip())
            if script.startswith(err.AFC_RENAME_RESUME_NAME):
                afc.function.is_paused.return_value = not resumes

        afc.gcode.run_script_from_command = MagicMock(side_effect=_run)
        return err, afc, missing, scripts

    def test_without_the_needed_tool_stays_paused(self):
        err, afc, missing, scripts = self._after_failed_swap(mounted=False)
        err.cmd_AFC_RESUME(MagicMock())
        assert scripts == []
        afc.move_z_pos.assert_not_called()
        afc.restore_pos.assert_not_called()
        assert afc.error_state is True
        assert err.missing_tool == missing
        assert err.logger.messages == [("error", _not_resuming("extruder3"))]

    def test_failed_swap_does_not_resume_at_the_dock(self):
        from tests.conftest import MockGCodeCommand
        err, afc, _, scripts = self._after_failed_swap()
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert scripts == [SAVE_PAUSE, err.AFC_RENAME_RESUME_NAME]
        afc.restore_pos.assert_called_once_with(False)
        assert err.missing_tool is None
        assert afc.error_state is False

    def test_pause_position_is_kept_without_a_saved_position(self):
        from tests.conftest import MockGCodeCommand
        err, _, _, scripts = self._after_failed_swap(position_saved=False)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert scripts == [err.AFC_RENAME_RESUME_NAME]

    def test_pause_position_is_kept_without_a_failed_swap(self):
        from tests.conftest import MockGCodeCommand
        err, _, _, scripts = self._after_failed_swap()
        err.missing_tool = None
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert scripts == [err.AFC_RENAME_RESUME_NAME]

    def test_refused_resume_after_a_failed_swap_can_be_repeated(self):
        from tests.conftest import MockGCodeCommand
        err, afc, missing, _ = self._after_failed_swap(resumes=False)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        afc.restore_pos.assert_not_called()
        assert afc.error_state is True
        assert afc.position_saved is True
        assert err.missing_tool == missing
        assert err.logger.messages == [
            ("debug", "AFC_RESUME: Before User Restore"),
            ("info", "Still paused, the RESUME macro did not resume the print")]

    def test_not_paused_does_not_check_for_the_needed_tool(self):
        err, afc, missing, _ = self._after_failed_swap(mounted=False)
        afc.function.is_paused.return_value = False
        err.cmd_AFC_RESUME(MagicMock())
        assert err.missing_tool == missing
        assert err.logger.messages == [
            ("debug", "AFC_RESUME: Printer not paused, not executing resume code")]

    def test_not_paused_sets_in_toolchange_false_and_returns_early(self):
        err, afc = _make_afc_error()
        afc.in_toolchange = True
        afc.function.is_paused.return_value = False
        gcmd = MagicMock()
        err.cmd_AFC_RESUME(gcmd)
        assert afc.in_toolchange is False
        afc.gcode.run_script_from_command.assert_not_called()

    def test_not_paused_logs_debug(self):
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        err.cmd_AFC_RESUME(MagicMock())
        assert err.logger.messages == [
            ("debug", "AFC_RESUME: Printer not paused, not executing resume code"),
        ]

    def test_paused_calls_renamed_resume_macro(self):
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.cmd_AFC_RESUME(gcmd)
        afc.gcode.run_script_from_command.assert_called_once()
        call_arg = afc.gcode.run_script_from_command.call_args[0][0]
        assert err.AFC_RENAME_RESUME_NAME in call_arg

    def test_paused_z_below_threshold_calls_move_z_pos(self):
        """Independent coverage of the `last_position[2] <= move_z_pos`
        operand of `is_homed(for_move=True) and last_position[2] <= move_z_pos`
        (is_homed defaults to True via _make_afc_error)."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.z_hop = 0.5
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]  # z=0 ≤ 0+0.5
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.cmd_AFC_RESUME(gcmd)
        afc.move_z_pos.assert_called_once()

    def test_paused_z_above_threshold_skips_move_z_pos(self):
        """Independent coverage of the `last_position[2] <= move_z_pos`
        operand failing while is_homed stays True (default)."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.z_hop = 0.5
        afc.gcode_move.last_position = [0.0, 0.0, 10.0]  # z=10 > 0+0.5
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        # Paused at the guard and the capture; the user's RESUME then unpauses
        afc.function.is_paused.side_effect = [True, True, False, False]
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.cmd_AFC_RESUME(gcmd)
        afc.move_z_pos.assert_not_called()
        assert err.logger.messages == [
            ("debug", "AFC_RESUME: not moving in z cur_pos:[0.0, 0.0, 10.0] move_z_pos:0.5"),
            ("debug", "AFC_RESUME: Before User Restore"),
            ("debug", "RESUME-Error State: False, Is Paused False, "
                      "Position_saved False, in toolchange: False"),
        ]

    def test_paused_not_homed_skips_move_z_pos_even_when_z_below_threshold(self):
        """Independent coverage of the `is_homed(for_move=True)` operand of
        `is_homed(for_move=True) and last_position[2] <= move_z_pos`: the z
        condition alone (held True, as in the "below threshold" test above)
        is not enough when the printer isn't homed."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.function.is_homed.return_value = False
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.z_hop = 0.5
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]  # z=0 ≤ 0+0.5, same as the "below threshold" case
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.cmd_AFC_RESUME(gcmd)
        afc.move_z_pos.assert_not_called()

    def test_paused_with_error_state_calls_restore_pos(self):
        """error_state alone, independent of temp_is_paused, is sufficient to
        trigger the restore branch."""
        err, afc = _make_afc_error()
        # is_paused(): True at the entry guard (bypasses the early return),
        # then False for the temp_is_paused capture, the still-paused check
        # and the final debug log, so error_state is the only reason the
        # restore branch runs here.
        afc.function.is_paused.side_effect = [True, False, False, False]
        afc.error_state = True
        afc.position_saved = False
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.pause = True
        err.cmd_AFC_RESUME(gcmd)
        afc.restore_pos.assert_called_once_with(False)
        assert err.pause is False

    def test_paused_with_position_saved_calls_restore_pos(self):
        """position_saved alone, independent of error_state and
        temp_is_paused, is sufficient to trigger the restore branch."""
        err, afc = _make_afc_error()
        afc.function.is_paused.side_effect = [True, False, False, False]
        afc.error_state = False
        afc.position_saved = True
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.pause = True
        err.cmd_AFC_RESUME(gcmd)
        afc.restore_pos.assert_called_once_with(False)
        assert err.pause is False

    def test_paused_with_temp_is_paused_alone_calls_restore_pos(self):
        """temp_is_paused alone, independent of error_state and
        position_saved, is sufficient to trigger the restore branch."""
        err, afc = _make_afc_error()
        # The entry guard and the temp_is_paused capture see the printer as
        # paused; the user's RESUME then unpauses it.
        afc.function.is_paused.side_effect = [True, True, False, False]
        afc.error_state = False
        afc.position_saved = False
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.pause = True
        err.cmd_AFC_RESUME(gcmd)
        afc.restore_pos.assert_called_once_with(False)
        assert err.pause is False

    def test_paused_without_error_or_saved_position_skips_restore_pos(self):
        """Printer was paused at entry (temp_is_paused captured as True) but by
        the time the resume block runs there's no error_state, the paused flag
        has since cleared, and no position was saved -> restore branch must
        not run."""
        err, afc = _make_afc_error()
        # 4 reads of is_paused(): early-return guard, temp_is_paused capture,
        # the still-paused check after the user's RESUME, final debug log.
        afc.function.is_paused.side_effect = [True, False, False, False]
        afc.error_state = False
        afc.position_saved = False
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.pause = True
        err.cmd_AFC_RESUME(gcmd)
        afc.restore_pos.assert_not_called()
        err.set_error_state.assert_not_called()
        assert err.pause is True

    def test_paused_with_error_state_but_not_homed_skips_restore_pos(self):
        """Entering the resume block (error_state True) but not homed must
        still clear set_error_state/pause, just without restoring position."""
        err, afc = _make_afc_error()
        afc.function.is_paused.side_effect = [True, True, False, False]
        afc.function.is_homed.return_value = False
        afc.error_state = True
        afc.position_saved = False
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.set_error_state = MagicMock()
        err.pause = True
        err.cmd_AFC_RESUME(gcmd)
        afc.restore_pos.assert_not_called()
        err.set_error_state.assert_called_once_with(False)
        assert err.pause is False

    @pytest.mark.parametrize("current_z, lifted", [(308.0, True), (309.5, False)])
    def test_lift_limited_by_max_z_never_lowers_toolhead(self, current_z, lifted):
        """The check uses the limited target, 309, not the full lift of 5mm."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.last_gcode_position = [0.0, 0.0, current_z, 0.0]
        afc.z_hop = 5.0
        afc.gcode_move.last_position = [0.0, 0.0, current_z]
        afc.limit_z_height = MagicMock(return_value=309.0)
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        err.set_error_state = MagicMock()
        from tests.conftest import MockGCodeCommand
        err.cmd_AFC_RESUME(MockGCodeCommand())
        afc.limit_z_height.assert_called_once_with(current_z + 5.0)
        skipped = [("debug", "AFC_RESUME: not moving in z cur_pos:[0.0, 0.0, 309.5] "
                             "move_z_pos:309.0")]
        if lifted:
            afc.move_z_pos.assert_called_once_with(309.0, "AFC_RESUME")
        else:
            afc.move_z_pos.assert_not_called()
        assert err.logger.messages == ([] if lifted else skipped) + [
            ("debug", "AFC_RESUME: Before User Restore"),
            ("info", "AFC_RESUME: the print is still paused, keeping the saved position for the "
                     "next resume"),
        ]


class TestCmdAfcResume_FileRetract:
    """AFC_RESUME evens out a tool change that was finished during the pause, after the user's
    RESUME and around the move back to the print."""

    LOGS = [
        ("debug", "AFC_RESUME: not moving in z cur_pos:[0.0, 0.0, 10.0] move_z_pos:0.5"),
        ("debug", "AFC_RESUME: Before User Restore"),
        ("debug", "RESUME-Error State: False, Is Paused False, "
                  "Position_saved False, in toolchange: False"),
    ]

    def _make(self, extra, homed=True, still_paused=False):
        err, afc = _make_afc_error()
        # Paused at the guard and the capture; the user's RESUME then unpauses, or refuses
        afc.function.is_paused.side_effect = [True, True, still_paused, still_paused]
        afc.function.is_homed.return_value = homed
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 10.0]
        afc.move_z_pos = MagicMock()
        # The order the user's RESUME, the filament moves and the move back happen in
        order = []
        afc.gcode.run_script_from_command.side_effect = lambda *args: order.append("resume")
        afc.file_retraction_left_at_resume = MagicMock(return_value=extra)
        afc.extrude_outside_file = MagicMock(side_effect=lambda mm: order.append(mm))
        afc.restore_pos = MagicMock(side_effect=lambda move_z_first: order.append("restore"))
        return err, afc, order

    def test_a_retraction_is_made_before_the_head_goes_back(self):
        err, afc, order = self._make(-4.0)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert order == ["resume", -4.0, "restore"]
        afc.file_retraction_left_at_resume.assert_called_once_with()
        assert err.logger.messages == self.LOGS

    def test_an_extrusion_is_made_after_the_head_is_back(self):
        err, afc, order = self._make(3.0)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert order == ["resume", "restore", 3.0]
        afc.file_retraction_left_at_resume.assert_called_once_with()
        assert err.logger.messages == self.LOGS

    def test_a_change_made_as_sliced_moves_no_filament(self):
        err, afc, order = self._make(0.0)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert order == ["resume", "restore"]
        afc.file_retraction_left_at_resume.assert_called_once_with()
        assert err.logger.messages == self.LOGS

    def test_an_unhomed_printer_still_gets_its_retraction(self):
        err, afc, order = self._make(-4.0, homed=False)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert order == ["resume", -4.0]
        assert err.logger.messages == self.LOGS

    def test_an_unhomed_printer_still_gets_its_extrusion(self):
        err, afc, order = self._make(3.0, homed=False)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert order == ["resume", 3.0]
        assert err.logger.messages == self.LOGS

    def test_a_refused_user_resume_leaves_it_for_the_next_resume(self):
        err, afc, order = self._make(-4.0, still_paused=True)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert order == ["resume"]
        afc.file_retraction_left_at_resume.assert_not_called()
        assert err.logger.messages == self.LOGS[:2] + [
            ("info", "AFC_RESUME: the print is still paused, keeping the saved "
                     "position for the next resume")]


# ── cmd_AFC_PAUSE ─────────────────────────────────────────────────────────────

    def _pending_toolchange(self, afc, loads):
        """Record an interrupted tool change to lane28 in pizza.gcode, whose
        CHANGE_TOOL loads the lane when ``loads`` and fails otherwise."""
        lane = MagicMock()
        lane.name = "lane28"
        lane.tool_loaded = False
        afc.lanes = {"lane28": lane}
        afc.tool_cmds = {"T16": "lane28"}
        afc.get_bypass_state = MagicMock(return_value=False)
        afc.resume_toolchange = ("T16", "lane28", 269.0, "pizza.gcode")
        afc.function.in_print = MagicMock(return_value=(True, "pizza.gcode"))

        def change_tool(cur_lane, purge_length=None, restore_pos=True, count_change=True,
                        gcmd=None):
            if loads:
                cur_lane.tool_loaded = True
                afc.resume_toolchange = None
            else:
                afc.error_state = True
        afc.CHANGE_TOOL = MagicMock(side_effect=change_tool)
        return lane

    def test_a_refused_user_resume_keeps_the_saved_position(self):
        # A Snapmaker U1's RESUME refuses while its toolhead sensor reads
        # empty, and the print stays paused
        from tests.conftest import MockGCodeCommand
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.error_state = True
        afc.position_saved = True
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 10.0]
        afc.z_hop = 0.5
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        err.pause_modes = (True, False)
        err.pause = True
        err.cmd_AFC_RESUME(MockGCodeCommand())
        afc.gcode.run_script_from_command.assert_called_once()
        afc.restore_pos.assert_not_called()
        assert afc.error_state is True
        assert afc.position_saved is True
        assert err.pause is True
        assert err.pause_modes == (True, False)
        assert err.logger.messages == [
            ("debug", "AFC_RESUME: not moving in z cur_pos:[0.0, 0.0, 10.0] move_z_pos:0.5"),
            ("debug", "AFC_RESUME: Before User Restore"),
            ("info", "AFC_RESUME: the print is still paused, keeping the saved "
                     "position for the next resume"),
        ]

    def test_an_interrupted_tool_change_is_finished_before_the_user_resume(self):
        from tests.conftest import MockGCodeCommand
        err, afc = _make_afc_error()
        afc.function.is_paused.side_effect = [True, True, False, False]
        afc.error_state = True
        afc.position_saved = True
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 10.0]
        afc.z_hop = 0.5
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()
        order = []
        lane = self._pending_toolchange(afc, loads=True)
        change_tool = afc.CHANGE_TOOL.side_effect
        afc.CHANGE_TOOL.side_effect = lambda *a, **k: (order.append("CHANGE_TOOL"),
                                                       change_tool(*a, **k))
        afc.gcode.run_script_from_command.side_effect = lambda script: order.append(script)
        gcmd = MockGCodeCommand()
        err.cmd_AFC_RESUME(gcmd)
        afc.CHANGE_TOOL.assert_called_once_with(lane, 269.0, restore_pos=False, count_change=False,
                                                gcmd=gcmd)
        assert order == ["CHANGE_TOOL", f"{err.AFC_RENAME_RESUME_NAME} "]
        afc.restore_pos.assert_called_once_with(False)
        assert afc.position_saved is True       # restore_pos is mocked
        assert afc.error_state is False
        assert afc.resume_toolchange is None
        assert err.logger.messages == [
            ("info", "AFC_RESUME: finishing the tool change to lane28"),
            ("debug", "AFC_RESUME: not moving in z cur_pos:[0.0, 0.0, 10.0] move_z_pos:0.5"),
            ("debug", "AFC_RESUME: Before User Restore"),
            ("debug", "RESUME-Error State: False, Is Paused False, "
                      "Position_saved True, in toolchange: False"),
        ]

    def test_a_tool_change_that_fails_again_stays_paused(self):
        from tests.conftest import MockGCodeCommand
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.position_saved = True
        afc.restore_pos = MagicMock()
        afc.move_z_pos = MagicMock()
        err.pause_modes = (True, False)
        self._pending_toolchange(afc, loads=False)
        err.cmd_AFC_RESUME(MockGCodeCommand())
        afc.gcode.run_script_from_command.assert_not_called()
        afc.move_z_pos.assert_not_called()
        afc.restore_pos.assert_not_called()
        assert afc.position_saved is True
        assert err.pause_modes == (True, False)
        assert afc.resume_toolchange == ("T16", "lane28", 269.0, "pizza.gcode")
        assert err.logger.messages == [
            ("info", "AFC_RESUME: finishing the tool change to lane28"),
            ("error", "AFC_RESUME: lane28 did not load, so the print stays "
                      "paused. Clear the fault and resume again."),
        ]


    def _resume_after_pause(self, in_toolchange, macro="EXIT_BIN"):
        from tests.conftest import MockGCodeCommand
        err, afc = _make_afc_error()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 10.0]
        afc.move_z_pos = MagicMock()
        afc.in_toolchange = in_toolchange
        afc.pre_resume_macro = macro
        err.cmd_AFC_PAUSE(MockGCodeCommand())
        afc.gcode.run_script_from_command.reset_mock()
        order = []
        afc.gcode.run_script_from_command.side_effect = lambda s: order.append(s)
        afc.restore_pos = MagicMock(side_effect=lambda *a: order.append("restore_pos"))
        afc.function.is_paused.side_effect = [True, True, False, False]
        err.set_error_state = MagicMock()
        err.cmd_AFC_RESUME(MockGCodeCommand())
        return err, order

    def test_pause_in_a_tool_change_runs_pre_resume_macro_before_restoring(self):
        err, order = self._resume_after_pause(in_toolchange=True)
        assert order == [f"{err.AFC_RENAME_RESUME_NAME} ", "EXIT_BIN", "restore_pos"]
        assert err.pause_in_toolchange is False

    def test_pause_outside_a_tool_change_skips_pre_resume_macro(self):
        err, order = self._resume_after_pause(in_toolchange=False)
        assert order == [f"{err.AFC_RENAME_RESUME_NAME} ", "restore_pos"]
        assert err.pause_in_toolchange is False

    def test_no_pre_resume_macro_configured_skips_it(self):
        err, order = self._resume_after_pause(in_toolchange=True, macro=None)
        assert order == [f"{err.AFC_RENAME_RESUME_NAME} ", "restore_pos"]
        assert err.pause_in_toolchange is False


class TestCmdAfcPause:
    @pytest.mark.parametrize("in_toolchange", [True, False])
    def test_records_whether_the_pause_came_during_a_tool_change(self, in_toolchange):
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.save_pos = MagicMock()
        afc.move_z_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.in_toolchange = in_toolchange
        err.pause_in_toolchange = not in_toolchange
        err.cmd_AFC_PAUSE(MagicMock())
        assert err.pause_in_toolchange is in_toolchange

    def test_not_paused_saves_position(self):
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.save_pos = MagicMock()
        afc.move_z_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        err.cmd_AFC_PAUSE(MagicMock())
        afc.save_pos.assert_called_once()

    def test_not_paused_sends_pause_command(self):
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.save_pos = MagicMock()
        afc.move_z_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        err.cmd_AFC_PAUSE(MagicMock())
        err.pause_resume.send_pause_command.assert_called_once()

    def test_not_paused_marks_position_saved_for_pause_when_save_succeeded(self):
        """The saved snapshot is tagged as owned by this pause once it engages, but only
        when save_pos() actually saved one."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.save_pos = MagicMock(side_effect=lambda: setattr(afc, "position_saved", True))
        afc.absolute_coord = True
        afc.absolute_extrude = True
        afc.move_z_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.position_saved_for_pause = False
        err.cmd_AFC_PAUSE(MagicMock())
        assert afc.position_saved_for_pause is True

    def test_not_paused_does_not_mark_position_saved_for_pause_when_save_pos_declines(self):
        """An unhomed AFC_PAUSE makes save_pos() return without saving; position_saved_for_pause
        must stay False too, so a later unrelated snapshot is never mistaken for this pause's."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.save_pos = MagicMock()
        afc.move_z_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.position_saved = False
        afc.position_saved_for_pause = True
        err.cmd_AFC_PAUSE(MagicMock())
        assert afc.position_saved_for_pause is False

    def test_already_paused_does_not_mark_position_saved_for_pause(self):
        """AFC_PAUSE does nothing when already paused, so nothing gets tagged."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        afc.position_saved_for_pause = False
        err.cmd_AFC_PAUSE(MagicMock())
        assert afc.position_saved_for_pause is False

    def test_not_paused_calls_renamed_pause_macro(self):
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.save_pos = MagicMock()
        afc.move_z_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.cmd_AFC_PAUSE(gcmd)
        # run_script_from_command called at least twice: PAUSE macro + SET_IDLE_TIMEOUT
        assert afc.gcode.run_script_from_command.call_count >= 1
        calls = [c[0][0] for c in afc.gcode.run_script_from_command.call_args_list]
        assert any(err.AFC_RENAME_PAUSE_NAME in c for c in calls)

    def _refusing_pause(self, in_print):
        from tests.conftest import CommandError
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.function.in_print.return_value = in_print
        afc.save_pos = MagicMock()
        afc.move_z_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]
        afc.gcode.error = CommandError

        def run(script):
            if script.startswith(err.AFC_RENAME_PAUSE_NAME):
                raise CommandError("!! Cannot pause while not printing: standby")
        afc.gcode.run_script_from_command.side_effect = run
        return err, afc, MagicMock()

    def test_a_pause_refused_outside_a_print_is_only_logged(self):
        # A Snapmaker U1 refuses PAUSE outside a print; the failure that asked
        # for the pause is already reported
        err, afc, gcmd = self._refusing_pause(in_print=False)
        err.cmd_AFC_PAUSE(gcmd)
        assert err.logger.messages == [
            ("debug", "AFC_PAUSE: Pausing"),
            ("debug", "AFC_PAUSE: the printer refused PAUSE outside a print: "
                      "!! Cannot pause while not printing: standby"),
            ("debug", "PAUSE-Error State: False, Is Paused False, "
                      "Position_saved False, in toolchange: False")]

    def test_a_pause_refused_during_a_print_still_raises(self):
        from tests.conftest import CommandError
        err, afc, gcmd = self._refusing_pause(in_print=True)
        with pytest.raises(CommandError):
            err.cmd_AFC_PAUSE(gcmd)

    def test_already_paused_logs_not_pausing(self):
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        err.cmd_AFC_PAUSE(MagicMock())
        assert err.logger.messages == [
            ("debug", "AFC_PAUSE: Not Pausing"),
            ("debug", "PAUSE-Error State: False, Is Paused True, "
                      "Position_saved False, in toolchange: False"),
        ]

    def test_already_paused_skips_pause_command(self):
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = True
        err.cmd_AFC_PAUSE(MagicMock())
        err.pause_resume.send_pause_command.assert_not_called()

    def test_not_paused_z_below_threshold_calls_move_z_pos(self):
        """Independent coverage of the `last_position[2] <= move_z_pos`
        operand of `is_homed(for_move=True) and last_position[2] <= move_z_pos`
        (is_homed defaults to True via _make_afc_error)."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.save_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.z_hop = 0.5
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]  # z=0 ≤ 0+0.5
        afc.move_z_pos = MagicMock()
        err.cmd_AFC_PAUSE(MagicMock())
        afc.move_z_pos.assert_called_once()

    def test_not_paused_not_homed_skips_move_z_pos_even_when_z_below_threshold(self):
        """Independent coverage of the `is_homed(for_move=True)` operand: the
        z condition alone (held True, as above) is not enough when the
        printer isn't homed."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.function.is_homed.return_value = False
        afc.save_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.z_hop = 0.5
        afc.gcode_move.last_position = [0.0, 0.0, 0.0]  # z=0 ≤ 0+0.5, same as above
        afc.move_z_pos = MagicMock()
        err.cmd_AFC_PAUSE(MagicMock())
        afc.move_z_pos.assert_not_called()

    def test_not_paused_z_above_threshold_skips_move_z_pos(self):
        """Current z already above the z-hop target -> log debug, skip move_z_pos."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.save_pos = MagicMock()
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]  # saved z = 0
        afc.z_hop = 0.5  # target = 0 + 0.5 = 0.5
        afc.gcode_move.last_position = [0.0, 0.0, 1.0]  # current z = 1.0 > 0.5
        afc.move_z_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        gcmd = MockGCodeCommand()
        err.cmd_AFC_PAUSE(gcmd)
        afc.move_z_pos.assert_not_called()
        assert err.logger.messages == [
            ("debug", "AFC_PAUSE: Pausing"),
            ("debug", "AFC_PAUSE: not moving in z cur_pos:[0.0, 0.0, 1.0] move_z_pos:0.5"),
            ("debug", "PAUSE-Error State: False, Is Paused False, "
                      "Position_saved False, in toolchange: False"),
        ]

    @pytest.mark.parametrize("current_z, lifted", [(308.0, True), (309.5, False)])
    def test_lift_limited_by_max_z_never_lowers_toolhead(self, current_z, lifted):
        """The check uses the limited target, 309, not the full lift of 5mm."""
        err, afc = _make_afc_error()
        afc.function.is_paused.return_value = False
        afc.last_gcode_position = [0.0, 0.0, current_z, 0.0]
        afc.z_hop = 5.0
        afc.gcode_move.last_position = [0.0, 0.0, current_z]
        afc.limit_z_height = MagicMock(return_value=309.0)
        afc.move_z_pos = MagicMock()
        from tests.conftest import MockGCodeCommand
        err.cmd_AFC_PAUSE(MockGCodeCommand())
        afc.limit_z_height.assert_called_once_with(current_z + 5.0)
        skipped = [("debug", "AFC_PAUSE: not moving in z cur_pos:[0.0, 0.0, 309.5] "
                             "move_z_pos:309.0")]
        if lifted:
            afc.move_z_pos.assert_called_once_with(309.0, "AFC_PAUSE")
        else:
            afc.move_z_pos.assert_not_called()
        assert err.logger.messages == [("debug", "AFC_PAUSE: Pausing")] + (
            [] if lifted else skipped) + [
            ("debug", "PAUSE-Error State: False, Is Paused False, "
                      "Position_saved False, in toolchange: False"),
        ]


# ═════════════════════════════════════════════════════════════════════════
# Module-level import guards
# ═════════════════════════════════════════════════════════════════════════

def _exec_afc_error_with_blocked_dependency(blocked_module_name):
    """Execute a throw-away copy of extras/AFC_error.py's module-level code
    with `blocked_module_name` forced to fail import, to exercise the file's
    top-level ``try: from X import Y / except: raise error(...)`` guards.

    This never touches the real, already-imported ``extras.AFC_error``
    module that the rest of this test suite depends on: the copy is loaded
    under a throwaway module name and discarded afterward, whether or not it
    raises. Blocking an import via ``sys.modules[name] = None`` is a standard
    Python mechanism -- it makes any ``import``/``from ... import`` of that
    name raise ImportError immediately, without touching the module itself.

    Cleanup restores the *exact same* pre-existing module object in
    sys.modules (not just removes the block) -- simply deleting the entry
    would let it get re-imported fresh the next time anything touches it,
    producing new, distinct class objects that no longer match what other
    test files already imported and bound references to.
    """
    import extras.AFC_error as real_module
    fresh_name = "extras.AFC_error_import_guard_probe"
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
    """Covers the three module-level `try/except: raise error(...)` guards in
    AFC_error.py, one per dependency import."""

    def test_afc_utils_import_failure_raises_configparser_error(self):
        """The very first guard imports ERROR_STR itself from afc_lib.utils, so
        it can't use ERROR_STR.format(...) in its own except clause."""
        with pytest.raises(configparser.Error) as exc_info:
            _exec_afc_error_with_blocked_dependency("afc_lib.utils")
        assert str(exc_info.value).startswith(
            "Error when trying to import afc_lib.utils.ERROR_STR"
        )

    def test_afc_import_failure_raises_configparser_error(self):
        with pytest.raises(configparser.Error) as exc_info:
            _exec_afc_error_with_blocked_dependency("extras.AFC")
        assert str(exc_info.value).startswith(
            "Error trying to import AFC, please rerun install-afc.sh"
        )

    def test_afc_lane_import_failure_raises_configparser_error(self):
        with pytest.raises(configparser.Error) as exc_info:
            _exec_afc_error_with_blocked_dependency("extras.AFC_lane")
        assert str(exc_info.value).startswith(
            "Error trying to import AFC_lane, please rerun install-afc.sh"
        )


class TestPauseResumeExtrudeMode:
    """AFC_PAUSE switches to absolute mode before the user's PAUSE saves its
    state, so the user's RESUME brings absolute mode back. AFC_RESUME must put
    the print's own modes back even when restore_pos does not run (a tool
    change during the pause already used the saved position)."""

    def _make(self, absolute_coord=True, absolute_extrude=False):
        from types import SimpleNamespace
        err, afc = _make_afc_error()
        afc.gcode_move = SimpleNamespace(absolute_coord=absolute_coord,
                                         allow_absolute_extrude=absolute_extrude,
                                         last_position=[0.0, 0.0, 10.0, 0.0])
        afc.last_gcode_position = [0.0, 0.0, 0.0, 0.0]
        afc.z_hop = 0.0
        afc.move_z_pos = MagicMock()
        afc.restore_pos = MagicMock()

        def check_absolute_mode(func_name=""):
            afc.gcode_move.absolute_coord = True
            afc.gcode_move.allow_absolute_extrude = True
        afc.function.check_absolute_mode.side_effect = check_absolute_mode

        def run_script(script):
            # The user's RESUME restores PAUSE_STATE, saved in absolute mode
            if script.startswith(err.AFC_RENAME_RESUME_NAME):
                afc.gcode_move.absolute_coord = True
                afc.gcode_move.allow_absolute_extrude = True
                afc.function.is_paused.return_value = False
        afc.gcode.run_script_from_command.side_effect = run_script
        return err, afc

    @staticmethod
    def _paused_and_resumed(saved):
        """
        :param saved: position_saved through the pause and the resume
        :return list: the log of a pause, then a resume that puts back absolute_coord True and
            absolute_extrude False
        """
        return [
            ("debug", "AFC_PAUSE: Pausing"),
            ("debug", "AFC_PAUSE: not moving in z cur_pos:[0.0, 0.0, 10.0, 0.0] move_z_pos:0.0"),
            ("debug", f"PAUSE-Error State: False, Is Paused False, Position_saved {saved}, "
                      "in toolchange: False"),
            ("debug", "AFC_RESUME: not moving in z cur_pos:[0.0, 0.0, 10.0, 0.0] move_z_pos:0.0"),
            ("debug", "AFC_RESUME: Before User Restore"),
            ("debug", "AFC_RESUME: restored absolute_coord True, absolute_extrude False"),
            ("debug", f"RESUME-Error State: False, Is Paused False, Position_saved {saved}, "
                      "in toolchange: False")]

    def _pause_then_resume(self, err, afc):
        from tests.conftest import MockGCodeCommand
        afc.function.is_paused.return_value = False
        err.cmd_AFC_PAUSE(MockGCodeCommand())
        afc.function.is_paused.return_value = True
        err.cmd_AFC_RESUME(MockGCodeCommand())

    def test_relative_extrude_restored_after_resume(self):
        err, afc = self._make(absolute_coord=True, absolute_extrude=False)
        self._pause_then_resume(err, afc)
        assert afc.gcode_move.allow_absolute_extrude is False
        assert afc.gcode_move.absolute_coord is True
        assert err.pause_modes is None
        assert err.logger.messages == self._paused_and_resumed(saved=False)

    def test_relative_coords_restored_after_resume(self):
        err, afc = self._make(absolute_coord=False, absolute_extrude=False)
        self._pause_then_resume(err, afc)
        assert afc.gcode_move.absolute_coord is False
        assert afc.gcode_move.allow_absolute_extrude is False

    def test_absolute_print_stays_absolute(self):
        err, afc = self._make(absolute_coord=True, absolute_extrude=True)
        self._pause_then_resume(err, afc)
        assert afc.gcode_move.absolute_coord is True
        assert afc.gcode_move.allow_absolute_extrude is True

    def test_pause_records_modes_before_forcing_absolute(self):
        from tests.conftest import MockGCodeCommand
        err, afc = self._make(absolute_coord=True, absolute_extrude=False)
        afc.function.is_paused.return_value = False
        err.cmd_AFC_PAUSE(MockGCodeCommand())
        assert err.pause_modes == (True, False)
        assert afc.gcode_move.allow_absolute_extrude is True

    def test_a_pause_inside_a_tool_change_keeps_the_print_modes(self):
        # A tool change saved the print's position, then switched to absolute
        # mode, then failed and paused
        err, afc = self._make(absolute_coord=True, absolute_extrude=True)
        afc.position_saved = True
        afc.absolute_coord = True
        afc.absolute_extrude = False
        self._pause_then_resume(err, afc)
        assert afc.gcode_move.allow_absolute_extrude is False
        assert afc.gcode_move.absolute_coord is True
        assert err.logger.messages == self._paused_and_resumed(saved=True)

    def test_resume_without_pause_snapshot_leaves_modes(self):
        from tests.conftest import MockGCodeCommand
        err, afc = self._make(absolute_coord=True, absolute_extrude=False)
        afc.function.is_paused.return_value = True
        err.cmd_AFC_RESUME(MockGCodeCommand())
        assert afc.gcode_move.allow_absolute_extrude is True

    def test_refused_resume_keeps_pause_modes_and_position(self):
        # A Snapmaker U1's RESUME refuses while its toolhead sensor reads empty
        # and leaves the print paused
        from tests.conftest import MockGCodeCommand
        err, afc = self._make(absolute_coord=True, absolute_extrude=False)

        def refuse(script):
            if script.startswith(err.AFC_RENAME_RESUME_NAME):
                afc.gcode_move.absolute_coord = True
                afc.gcode_move.allow_absolute_extrude = True
        afc.gcode.run_script_from_command.side_effect = refuse
        afc.function.is_paused.return_value = False
        err.cmd_AFC_PAUSE(MockGCodeCommand())
        afc.position_saved = True
        afc.function.is_paused.return_value = True
        err.logger.messages.clear()
        err.cmd_AFC_RESUME(MockGCodeCommand())

        afc.restore_pos.assert_not_called()
        assert afc.position_saved is True
        assert err.pause_modes == (True, False)
        assert err.logger.messages == [
            ("debug", "AFC_RESUME: not moving in z cur_pos:[0.0, 0.0, 10.0, 0.0] move_z_pos:0.0"),
            ("debug", "AFC_RESUME: Before User Restore"),
            ("info", "AFC_RESUME: the print is still paused, keeping the saved "
                     "position for the next resume"),
        ]

        # The next resume goes through and puts everything back
        def accept(script):
            if script.startswith(err.AFC_RENAME_RESUME_NAME):
                afc.function.is_paused.return_value = False
        afc.gcode.run_script_from_command.side_effect = accept
        err.logger.messages.clear()
        err.cmd_AFC_RESUME(MockGCodeCommand())
        afc.restore_pos.assert_called_once_with(False)
        assert afc.gcode_move.allow_absolute_extrude is False
        assert err.pause_modes is None
        assert err.logger.messages == [
            ("debug", "AFC_RESUME: not moving in z cur_pos:[0.0, 0.0, 10.0, 0.0] move_z_pos:0.0"),
            ("debug", "AFC_RESUME: Before User Restore"),
            ("debug", "AFC_RESUME: restored absolute_coord True, absolute_extrude False"),
            ("debug", "RESUME-Error State: False, Is Paused False, "
                      "Position_saved True, in toolchange: False"),
        ]


class TestFinishInterruptedToolchange:
    """A tool change whose unload or load failed is remembered, and AFC_RESUME
    finishes it before the user's RESUME, since the print file is already past
    that T(n)."""

    FINISHING = ("info", "AFC_RESUME: finishing the tool change to lane28")
    NOT_LOADED = ("error", "AFC_RESUME: lane28 did not load, so the print stays "
                           "paused. Clear the fault and resume again.")

    def _make(self, tool_loaded=False, in_print=True, print_file="pizza.gcode"):
        err, afc = _make_afc_error()
        lane = MagicMock()
        lane.name = "lane28"
        lane.tool_loaded = tool_loaded
        afc.lanes = {"lane28": lane}
        afc.tool_cmds = {"T16": "lane28"}
        afc.get_bypass_state = MagicMock(return_value=False)
        afc.resume_toolchange = ("T16", "lane28", 269.0, "pizza.gcode")
        afc.function.in_print = MagicMock(return_value=(in_print, print_file))
        afc.CHANGE_TOOL = MagicMock()
        err._home_xy_if_lost = MagicMock()
        self.gcmd = MockGCodeCommand()
        return err, afc, lane

    def test_nothing_pending_goes_on(self):
        err, afc, lane = self._make()
        afc.resume_toolchange = None
        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_not_called()
        afc.function.in_print.assert_not_called()
        err._home_xy_if_lost.assert_not_called()
        assert err.logger.messages == []

    def test_not_printing_drops_it(self):
        err, afc, lane = self._make(in_print=False)
        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_not_called()
        err._home_xy_if_lost.assert_not_called()
        assert afc.resume_toolchange is None
        assert err.logger.messages == []

    def test_another_print_file_drops_it(self):
        err, afc, lane = self._make(print_file="other.gcode")
        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_not_called()
        err._home_xy_if_lost.assert_not_called()
        assert afc.resume_toolchange is None
        assert err.logger.messages == []

    def test_unknown_lane_drops_it(self):
        err, afc, lane = self._make()
        afc.lanes = {}
        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_not_called()
        err._home_xy_if_lost.assert_not_called()
        assert afc.resume_toolchange is None
        assert err.logger.messages == []

    def test_a_failed_tool_swap_drops_it(self):
        """RESUME only gets here once the tool is mounted and loaded. A standalone lane never
        reads loaded, so finishing the change would keep the print paused for good."""
        err, afc, lane = self._make()
        err.missing_tool = MissingTool("T16", lane)
        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_not_called()
        err._home_xy_if_lost.assert_not_called()
        assert afc.resume_toolchange is None
        assert err.logger.messages == []

    def test_lane_loaded_by_hand_drops_it(self):
        err, afc, lane = self._make(tool_loaded=True)
        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_not_called()
        err._home_xy_if_lost.assert_not_called()
        assert afc.resume_toolchange is None
        assert err.logger.messages == []

    def test_filament_in_the_bypass_drops_it(self):
        err, afc, lane = self._make()
        afc.get_bypass_state.return_value = True
        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_not_called()
        err._home_xy_if_lost.assert_not_called()
        assert afc.resume_toolchange is None
        assert err.logger.messages == []

    def test_a_remapped_tool_finishes_on_its_new_lane(self):
        err, afc, lane = self._make()
        other = MagicMock()
        other.name = "lane29"
        other.tool_loaded = False
        afc.lanes["lane29"] = other
        afc.tool_cmds = {"T16": "lane29"}
        assert err._finish_interrupted_toolchange(self.gcmd) is False
        afc.CHANGE_TOOL.assert_called_once_with(other, 269.0, restore_pos=False,
                                                count_change=False, gcmd=self.gcmd)
        assert err.logger.messages == [
            ("info", "AFC_RESUME: finishing the tool change to lane29"),
            ("error", "AFC_RESUME: lane29 did not load, so the print stays "
                      "paused. Clear the fault and resume again.")]

    def test_a_remapped_tool_loaded_by_hand_drops_it(self):
        err, afc, lane = self._make()
        other = MagicMock()
        other.name = "lane29"
        other.tool_loaded = True
        afc.lanes["lane29"] = other
        afc.tool_cmds = {"T16": "lane29"}
        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_not_called()
        err._home_xy_if_lost.assert_not_called()
        assert afc.resume_toolchange is None
        assert err.logger.messages == []

    def test_an_unmapped_tool_falls_back_to_the_lane(self):
        err, afc, lane = self._make()
        afc.tool_cmds = {}
        assert err._finish_interrupted_toolchange(self.gcmd) is False
        afc.CHANGE_TOOL.assert_called_once_with(lane, 269.0, restore_pos=False,
                                                count_change=False, gcmd=self.gcmd)
        assert err.logger.messages == [self.FINISHING, self.NOT_LOADED]

    def test_finishes_the_tool_change(self):
        err, afc, lane = self._make()
        afc.error_state = True

        def home(gcmd):
            # X and Y are homed while the error still stands, so a homing failure
            # leaves the state as it was
            assert afc.error_state is True
        err._home_xy_if_lost.side_effect = home

        def change_tool(cur_lane, purge_length=None, restore_pos=True, count_change=True,
                        gcmd=None):
            # CHANGE_TOOL runs with the error cleared and X/Y homed, like a normal change
            assert afc.error_state is False
            err._home_xy_if_lost.assert_called_once_with(self.gcmd)
            cur_lane.tool_loaded = True
            afc.resume_toolchange = None
        afc.CHANGE_TOOL.side_effect = change_tool

        assert err._finish_interrupted_toolchange(self.gcmd) is True
        afc.CHANGE_TOOL.assert_called_once_with(lane, 269.0, restore_pos=False, count_change=False,
                                                gcmd=self.gcmd)
        assert afc.error_state is False
        assert afc.resume_toolchange is None
        assert err.logger.messages == [self.FINISHING]

    def test_a_load_that_sets_the_error_stays_paused(self):
        err, afc, lane = self._make()

        def change_tool(cur_lane, purge_length=None, restore_pos=True, count_change=True,
                        gcmd=None):
            cur_lane.tool_loaded = True
            afc.error_state = True
        afc.CHANGE_TOOL.side_effect = change_tool

        assert err._finish_interrupted_toolchange(self.gcmd) is False
        assert err.logger.messages == [self.FINISHING, self.NOT_LOADED]

    def test_a_load_that_leaves_the_lane_unloaded_stays_paused(self):
        err, afc, lane = self._make()
        assert err._finish_interrupted_toolchange(self.gcmd) is False
        assert afc.error_state is False
        err._home_xy_if_lost.assert_called_once_with(self.gcmd)
        assert err.logger.messages == [self.FINISHING, self.NOT_LOADED]


class TestHomeXyIfLost:
    """Finishing a tool change needs X and Y homed; a U1 drops them when a head
    fails to dock. Z is never homed here."""

    HOMING = ("info", "AFC_RESUME: homing X and Y before finishing the tool change")

    def _make(self, homed_axes, auto_home=True):
        err, afc = _make_afc_error()
        afc.auto_home = auto_home
        kin = afc.toolhead.get_kinematics.return_value
        kin.get_status.return_value = {"homed_axes": homed_axes}
        self.gcmd = MockGCodeCommand()
        return err, afc, kin

    def test_without_auto_home_the_change_decides(self):
        err, afc, kin = self._make("z", auto_home=False)
        err._home_xy_if_lost(self.gcmd)
        kin.get_status.assert_not_called()
        afc.gcode.run_script_from_command.assert_not_called()
        afc.toolhead.wait_moves.assert_not_called()
        assert err.logger.messages == []

    def test_a_homed_printer_is_left_alone(self):
        err, afc, kin = self._make("xyz")
        err._home_xy_if_lost(self.gcmd)
        kin.get_status.assert_called_once_with(afc.reactor.monotonic())
        afc.gcode.run_script_from_command.assert_not_called()
        afc.toolhead.wait_moves.assert_not_called()
        assert err.logger.messages == []

    def test_lost_x_and_y_are_homed(self):
        err, afc, kin = self._make("z")
        err._home_xy_if_lost(self.gcmd)
        afc.gcode.run_script_from_command.assert_called_once_with("G28 X Y")
        afc.toolhead.wait_moves.assert_called_once_with()
        assert err.logger.messages == [self.HOMING]

    def test_a_lost_x_alone_is_homed(self):
        err, afc, kin = self._make("yz")
        err._home_xy_if_lost(self.gcmd)
        afc.gcode.run_script_from_command.assert_called_once_with("G28 X Y")
        afc.toolhead.wait_moves.assert_called_once_with()
        assert err.logger.messages == [self.HOMING]

    def test_a_lost_y_alone_is_homed(self):
        err, afc, kin = self._make("xz")
        err._home_xy_if_lost(self.gcmd)
        afc.gcode.run_script_from_command.assert_called_once_with("G28 X Y")
        afc.toolhead.wait_moves.assert_called_once_with()
        assert err.logger.messages == [self.HOMING]

    def test_a_lost_z_leaves_homing_to_the_change(self):
        err, afc, kin = self._make("y")
        err._home_xy_if_lost(self.gcmd)
        afc.gcode.run_script_from_command.assert_not_called()
        afc.toolhead.wait_moves.assert_not_called()
        assert err.logger.messages == []

    def test_a_lost_z_with_x_and_y_homed_does_nothing(self):
        err, afc, kin = self._make("xy")
        err._home_xy_if_lost(self.gcmd)
        afc.gcode.run_script_from_command.assert_not_called()
        afc.toolhead.wait_moves.assert_not_called()
        assert err.logger.messages == []


class TestPointSnapmakerResumeAt:
    """A Snapmaker U1's INNER_RESUME resumes on the extruder its INNER_PAUSE saw,
    so a load during the pause tells it the new one, at the highest of the
    slicer's, the saved and the heater's temperature."""

    def _make(self, snapmaker=True, macro=True, name="extruder", index=0, tool="T0",
              heater=220.0, saved=0, slicer=None):
        err, afc = _make_afc_error()
        afc.snapmaker_printer = snapmaker
        afc.print_tool_temperatures = slicer
        if macro:
            inner_resume = MagicMock()
            inner_resume.variables = {f"extruder{index}_temp": saved}
            err.printer._objects["gcode_macro INNER_RESUME"] = inner_resume
        lane = MagicMock()
        lane.lane_extruder_index = index
        lane.current_map = tool
        lane.extruder_obj.th_extruder_name = name
        lane.extruder_obj.get_heater.return_value.target_temp = heater
        self.gcmd = MockGCodeCommand()
        return err, afc, lane

    @staticmethod
    def _set(variable, value):
        return call(f"SET_GCODE_VARIABLE MACRO=INNER_RESUME VARIABLE={variable} VALUE={value}")

    def _resumes_on(self, name, degrees):
        return [("debug", f"AFC_RESUME: INNER_RESUME now resumes on {name} at {degrees}C")]

    def test_another_printer_is_left_alone(self):
        err, afc, lane = self._make(snapmaker=False)
        err.point_snapmaker_resume_at(lane, self.gcmd)
        afc.gcode.run_script_from_command.assert_not_called()
        assert err.logger.messages == []

    def test_a_snapmaker_without_the_macro_is_left_alone(self):
        err, afc, lane = self._make(macro=False)
        err.point_snapmaker_resume_at(lane, self.gcmd)
        afc.gcode.run_script_from_command.assert_not_called()
        assert err.logger.messages == []

    def test_the_heater_target_is_used_when_nothing_else_is_higher(self):
        err, afc, lane = self._make(heater=220.0, saved=70, slicer=None)
        err.point_snapmaker_resume_at(lane, self.gcmd)
        assert afc.gcode.run_script_from_command.call_args_list == [
            self._set("last_extruder_index", 0),
            self._set("last_extruder_temp", 220.0),
            self._set("extruder0_temp", 220.0)]
        assert err.logger.messages == self._resumes_on("extruder", 220)

    def test_the_saved_pause_temperature_wins_over_a_lower_load(self):
        """A load during the pause heats to the lane's material default, which
        must not lower the print's temperature INNER_PAUSE saved."""
        err, afc, lane = self._make(name="extruder2", index=2, tool="T5", heater=210.0,
                                    saved=220, slicer=None)
        err.point_snapmaker_resume_at(lane, self.gcmd)
        assert afc.gcode.run_script_from_command.call_args_list == [
            self._set("last_extruder_index", 2),
            self._set("last_extruder_temp", 220.0),
            self._set("extruder2_temp", 220.0)]
        assert err.logger.messages == self._resumes_on("extruder2", 220)

    def test_the_slicer_temperature_for_the_tool_wins_when_highest(self):
        err, afc, lane = self._make(name="extruder2", index=2, tool="T5", heater=210.0,
                                    saved=40, slicer=[200, 200, 200, 200, 200, 235.0])
        err.point_snapmaker_resume_at(lane, self.gcmd)
        assert afc.gcode.run_script_from_command.call_args_list == [
            self._set("last_extruder_index", 2),
            self._set("last_extruder_temp", 235.0),
            self._set("extruder2_temp", 235.0)]
        assert err.logger.messages == self._resumes_on("extruder2", 235)

    def test_a_tool_the_slicer_did_not_list_is_skipped(self):
        err, afc, lane = self._make(tool="T5", heater=210.0, saved=0, slicer=[250.0])
        err.point_snapmaker_resume_at(lane, self.gcmd)
        assert afc.gcode.run_script_from_command.call_args_list == [
            self._set("last_extruder_index", 0),
            self._set("last_extruder_temp", 210.0),
            self._set("extruder0_temp", 210.0)]
        assert err.logger.messages == self._resumes_on("extruder", 210)

    def test_a_map_that_is_not_a_tool_number_is_skipped(self):
        err, afc, lane = self._make(tool="RED", heater=210.0, saved=0, slicer=[250.0])
        err.point_snapmaker_resume_at(lane, self.gcmd)
        assert afc.gcode.run_script_from_command.call_args_list == [
            self._set("last_extruder_index", 0),
            self._set("last_extruder_temp", 210.0),
            self._set("extruder0_temp", 210.0)]
        assert err.logger.messages == self._resumes_on("extruder", 210)

    def test_a_negative_tool_number_is_skipped(self):
        err, afc, lane = self._make(tool="T-1", heater=210.0, saved=0, slicer=[250.0])
        err.point_snapmaker_resume_at(lane, self.gcmd)
        assert afc.gcode.run_script_from_command.call_args_list == [
            self._set("last_extruder_index", 0),
            self._set("last_extruder_temp", 210.0),
            self._set("extruder0_temp", 210.0)]
        assert err.logger.messages == self._resumes_on("extruder", 210)
