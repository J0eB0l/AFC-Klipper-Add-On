"""
Unit tests for afc_lib/openams/follower.py

One test class per method: FollowerState.__init__ and FollowerController's
__init__, get_follower_state, is_mcu_ready, enable_follower,
set_follower_state, _set_follower_if_changed, set_led_error_if_changed,
clear_error_led, rate_limited_mcu_command, _process_mcu_command_queue,
cleanup.
"""

from __future__ import annotations

from unittest.mock import MagicMock

from afc_lib.openams.follower import FollowerController, FollowerState
from afc_lib.openams.protocol import OAMSStatus
from tests.conftest import MockLogger, MockReactor
from tests.openams_helpers import FakeLogger, FakeReactor


def _make_follower_controller(oams_dict=None):
    reactor = MockReactor()
    logger = MockLogger()
    return FollowerController(oams_dict or {}, reactor, logger), reactor, logger


def _ready_oams(name="ams1", action_status=None):
    """An OAMS double whose MCU reads ready and which is idle unless an
    action_status is given."""
    oams = MagicMock()
    oams.name = name
    oams.mcu.is_shutdown.return_value = False
    oams.action_status = action_status
    return oams


def _capture_timers(reactor):
    """Make reactor.register_timer record (callback, waketime) pairs and
    return a distinct handle per call."""
    timers = []

    def register_timer(cb, waketime=None):
        timers.append((cb, waketime))
        return f"timer{len(timers)}"

    reactor.register_timer = register_timer
    return timers


def _follower_logs(name, enable, direction, context, forced, word):
    return [
        ("debug", f"Follower command for {name}: enable={enable} direction={direction} "
                  f"context={context} forced={forced}"),
        ("debug", f"Follower {word} for {name} ({context})"),
    ]


class TestFollowerStateInit:
    def test_defaults(self):
        state = FollowerState()
        assert state.coasting is False
        assert state.last_state is None


class TestFollowerControllerInit:
    def test_stores_collaborators_and_empty_tracking(self):
        oams_dict = {"ams1": MagicMock()}
        reactor = MockReactor()
        logger = MockLogger()
        fc = FollowerController(oams_dict, reactor, logger)
        assert fc.oams is oams_dict
        assert fc.reactor is reactor
        assert fc.logger is logger
        assert fc.follower_state == {}
        assert fc._mcu_command_queue == {}
        assert fc._mcu_command_in_flight == {}
        assert fc._mcu_command_poll_timers == {}
        assert fc._led_error_state == {}

    # The e1a2da0 bug was a call-site/constructor mismatch:
    # FollowerController(oams_obj, printer, logger) vs (oams_dict, reactor, logger).
    def test_follower_controller_constructed_like_call_site(self):
        oams = object()
        reactor = FakeReactor()
        logger = FakeLogger()

        follower = FollowerController({"oams1": oams}, reactor, logger)

        assert follower.oams == {"oams1": oams}
        assert follower.reactor is reactor
        assert follower.logger is logger
        assert follower.follower_state == {}
        assert follower._mcu_command_queue == {}
        assert follower._mcu_command_in_flight == {}
        assert follower._led_error_state == {}


class TestFollowerControllerGetFollowerState:
    def test_creates_on_first_access(self):
        fc, reactor, logger = _make_follower_controller()
        state = fc.get_follower_state("ams1")
        assert isinstance(state, FollowerState)
        assert fc.follower_state == {"ams1": state}

    def test_returns_same_instance(self):
        fc, reactor, logger = _make_follower_controller()
        s1 = fc.get_follower_state("ams1")
        s2 = fc.get_follower_state("ams1")
        assert s1 is s2

    def test_follower_state_created_on_demand(self):
        follower = FollowerController({"oams1": object()}, FakeReactor(), FakeLogger())
        state = follower.get_follower_state("oams1")
        assert isinstance(state, FollowerState)
        assert follower.get_follower_state("oams1") is state
        assert follower.follower_state == {"oams1": state}


class TestFollowerControllerIsMcuReady:
    def test_none_oams_false(self):
        fc, reactor, logger = _make_follower_controller()
        assert fc.is_mcu_ready(None) is False

    def test_no_mcu_attribute_false(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock(spec=[])
        assert fc.is_mcu_ready(oams) is False

    def test_mcu_none_false(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        oams.mcu = None
        assert fc.is_mcu_ready(oams) is False

    def test_uses_is_shutdown(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        oams.mcu.is_shutdown.return_value = False
        assert fc.is_mcu_ready(oams) is True
        oams.mcu.is_shutdown.return_value = True
        assert fc.is_mcu_ready(oams) is False

    def test_falls_back_to_last_clock(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock(spec=["mcu"])
        oams.mcu = MagicMock(spec=["get_last_clock"])
        oams.mcu.get_last_clock.return_value = 5
        assert fc.is_mcu_ready(oams) is True
        oams.mcu.get_last_clock.return_value = 0
        assert fc.is_mcu_ready(oams) is False
        oams.mcu.get_last_clock.return_value = None
        assert fc.is_mcu_ready(oams) is False

    def test_no_recognized_attrs_defaults_true(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock(spec=["mcu"])
        oams.mcu = MagicMock(spec=[])
        assert fc.is_mcu_ready(oams) is True

    def test_exception_returns_false(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        oams.mcu.is_shutdown.side_effect = Exception("boom")
        assert fc.is_mcu_ready(oams) is False


class TestFollowerControllerEnableFollower:
    def test_none_oams_is_noop(self):
        fc, reactor, logger = _make_follower_controller()
        fc.enable_follower(None, None, 1, "ctx")
        assert fc.follower_state == {}
        assert logger.messages == []

    def test_direction_out_of_range_defaults_to_1(self):
        fc, reactor, logger = _make_follower_controller()
        oams = _ready_oams()
        fc.enable_follower(None, oams, 5, "ctx")
        oams.set_oams_follower.assert_called_once_with(1, 1)
        assert fc.get_follower_state("ams1").last_state == (1, 1)

    def test_sends_enable_1_with_direction(self):
        fc, reactor, logger = _make_follower_controller()
        oams = _ready_oams()
        fc.enable_follower(None, oams, 0, "ctx")
        oams.set_oams_follower.assert_called_once_with(1, 0)
        assert fc.get_follower_state("ams1").last_state == (1, 0)
        assert logger.messages == _follower_logs("ams1", 1, 0, "ctx", False, "enabled")

    def test_force_is_passed_through(self):
        fc, reactor, logger = _make_follower_controller()
        oams = _ready_oams()
        fc.enable_follower(None, oams, 1, "ctx")
        fc.enable_follower(None, oams, 1, "ctx", force=True)
        assert oams.set_oams_follower.call_count == 2

    def test_no_oams_name_is_noop(self):
        fc, reactor, logger = _make_follower_controller()
        oams = _ready_oams(name=None)
        fc.enable_follower(None, oams, 1, "ctx")
        oams.set_oams_follower.assert_not_called()
        assert fc.follower_state == {}


class TestFollowerControllerSetFollowerState:
    def test_none_oams_is_noop(self):
        fc, reactor, logger = _make_follower_controller()
        fc.set_follower_state(None, None, 1, 1, "ctx")
        assert fc.follower_state == {}
        assert logger.messages == []

    def test_sends_enable_and_direction(self):
        fc, reactor, logger = _make_follower_controller()
        oams = _ready_oams()
        fc.set_follower_state(None, oams, 0, 0, "ctx")
        oams.set_oams_follower.assert_called_once_with(0, 0)
        assert fc.get_follower_state("ams1").last_state == (0, 0)
        assert logger.messages == _follower_logs("ams1", 0, 0, "ctx", False, "disabled")

    def test_direction_out_of_range_defaults_to_1(self):
        fc, reactor, logger = _make_follower_controller()
        oams = _ready_oams()
        fc.set_follower_state(None, oams, 1, 9, "ctx")
        oams.set_oams_follower.assert_called_once_with(1, 1)

    def test_force_is_passed_through(self):
        fc, reactor, logger = _make_follower_controller()
        oams = _ready_oams()
        fc.set_follower_state(None, oams, 1, 1, "ctx")
        fc.set_follower_state(None, oams, 1, 1, "ctx", force=True)
        assert oams.set_oams_follower.call_count == 2

    def test_empty_oams_name_is_noop(self):
        fc, reactor, logger = _make_follower_controller()
        oams = _ready_oams(name="")
        fc.set_follower_state(None, oams, 1, 1, "ctx")
        oams.set_oams_follower.assert_not_called()
        assert fc.follower_state == {}


class TestFollowerControllerSetFollowerIfChanged:
    def test_sends_and_records_new_state(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        fc._set_follower_if_changed("ams1", oams, 1, 0, "ctx")
        oams.set_oams_follower.assert_called_once_with(1, 0)
        assert fc.get_follower_state("ams1").last_state == (1, 0)
        assert logger.messages == _follower_logs("ams1", 1, 0, "ctx", False, "enabled")

    def test_skips_when_state_unchanged_and_not_forced(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        fc._set_follower_if_changed("ams1", oams, 1, 1, "ctx")
        oams.set_oams_follower.reset_mock()
        logger.messages.clear()
        fc._set_follower_if_changed("ams1", oams, 1, 1, "ctx")
        oams.set_oams_follower.assert_not_called()
        assert logger.messages == []

    def test_sends_when_state_changed(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        fc._set_follower_if_changed("ams1", oams, 1, 1, "ctx")
        fc._set_follower_if_changed("ams1", oams, 0, 0, "ctx")
        assert oams.set_oams_follower.call_args_list == [((1, 1),), ((0, 0),)]
        assert fc.get_follower_state("ams1").last_state == (0, 0)
        assert logger.messages == (
            _follower_logs("ams1", 1, 1, "ctx", False, "enabled")
            + _follower_logs("ams1", 0, 0, "ctx", False, "disabled"))

    def test_direction_change_alone_is_sent(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        fc._set_follower_if_changed("ams1", oams, 1, 1, "ctx")
        fc._set_follower_if_changed("ams1", oams, 1, 0, "ctx")
        assert oams.set_oams_follower.call_count == 2

    def test_forced_sends_even_when_unchanged(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        fc._set_follower_if_changed("ams1", oams, 1, 1, "ctx")
        logger.messages.clear()
        fc._set_follower_if_changed("ams1", oams, 1, 1, "ctx", force=True)
        assert oams.set_oams_follower.call_count == 2
        assert logger.messages == _follower_logs("ams1", 1, 1, "ctx", True, "enabled")

    def test_empty_context_logs_no_context(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        fc._set_follower_if_changed("ams1", oams, 1, 1, "")
        assert logger.messages == [
            ("debug", "Follower command for ams1: enable=1 direction=1 "
                      "context=no context forced=False"),
            ("debug", "Follower enabled for ams1 ()"),
        ]

    def test_mcu_command_failure_is_logged(self):
        fc, reactor, logger = _make_follower_controller()
        oams = MagicMock()
        oams.set_oams_follower.side_effect = Exception("mcu error")
        fc._set_follower_if_changed("ams1", oams, 1, 0, "ctx")
        assert logger.messages == [
            ("debug", "Follower command for ams1: enable=1 direction=0 "
                      "context=ctx forced=False"),
            ("error", "Failed to set follower on ams1: mcu error"),
        ]
        # last_state not updated on failure
        assert fc.get_follower_state("ams1").last_state is None


class TestFollowerControllerSetLedErrorIfChanged:
    def test_sends_and_dedups(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})

        fc.set_led_error_if_changed(oams, "ams1", 0, 1, "ctx")
        # Simulate the first MCU command completing so the *in-flight* queue
        # guard can't be what's masking a duplicate send here: only the
        # _led_error_state dedup itself should prevent the second call.
        fc._mcu_command_in_flight["ams1"] = False
        fc.set_led_error_if_changed(oams, "ams1", 0, 1, "ctx")  # duplicate, skipped

        oams.set_led_error.assert_called_once_with(0, 1)
        assert fc._led_error_state == {"ams1_0": 1}
        assert logger.messages == [("debug", "LED error set for ams1 spool 0 (ctx)")]

    def test_sends_again_when_state_differs(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})

        fc.set_led_error_if_changed(oams, "ams1", 0, 1, "ctx")
        # Simulate the reactor timer marking the first command complete
        # (MockReactor.register_timer is a no-op, so the real completion
        # timer never fires on its own).
        fc._mcu_command_in_flight["ams1"] = False
        fc.set_led_error_if_changed(oams, "ams1", 0, 0, "ctx")

        assert oams.set_led_error.call_args_list == [((0, 1),), ((0, 0),)]
        assert fc._led_error_state == {"ams1_0": 0}
        assert logger.messages == [
            ("debug", "LED error set for ams1 spool 0 (ctx)"),
            ("debug", "LED error cleared for ams1 spool 0 (ctx)"),
        ]

    def test_bays_are_tracked_separately(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        fc.set_led_error_if_changed(oams, "ams1", 0, 1)
        fc.set_led_error_if_changed(oams, "ams1", 1, 1)
        assert fc._led_error_state == {"ams1_0": 1, "ams1_1": 1}

    def test_command_failure_is_logged_by_the_queue(self):
        oams = _ready_oams()
        oams.set_led_error.side_effect = Exception("mcu offline")
        fc, reactor, logger = _make_follower_controller({"ams1": oams})

        fc.set_led_error_if_changed(oams, "ams1", 0, 1, "ctx")

        assert logger.messages == [
            ("error", "MCU command failed for ams1: mcu offline"),
            ("debug", "LED error set for ams1 spool 0 (ctx)"),
        ]

    def test_dispatch_failure_logged(self):
        """Covers the outer try/except in set_led_error_if_changed itself
        (as opposed to the MCU-command-level failure above)."""
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        fc.rate_limited_mcu_command = MagicMock(side_effect=Exception("dispatch failed"))

        fc.set_led_error_if_changed(oams, "ams1", 0, 1, "ctx")

        assert logger.messages == [
            ("error", "Failed to set LED error on ams1: dispatch failed")]
        # The state is recorded before the dispatch is tried.
        assert fc._led_error_state == {"ams1_0": 1}


class TestFollowerControllerClearErrorLed:
    def test_sends_zero_for_the_bay(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})

        fc.clear_error_led(oams, "ams1", 2, "ctx")

        oams.set_led_error.assert_called_once_with(2, 0)
        assert fc._led_error_state == {"ams1_2": 0}
        assert logger.messages == [("debug", "LED error cleared for ams1 spool 2 (ctx)")]

    def test_default_context_is_empty(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        fc.clear_error_led(oams, "ams1", 1)
        assert logger.messages == [("debug", "LED error cleared for ams1 spool 1 ()")]


class TestFollowerControllerRateLimitedMcuCommand:
    def test_no_oams_is_noop(self):
        fc, reactor, logger = _make_follower_controller()
        cmd = MagicMock()
        fc.rate_limited_mcu_command("missing", cmd)
        cmd.assert_not_called()
        assert fc._mcu_command_queue == {}

    def test_mcu_not_ready_is_noop(self):
        oams = MagicMock()
        oams.mcu = None
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        cmd = MagicMock()
        fc.rate_limited_mcu_command("ams1", cmd)
        cmd.assert_not_called()
        assert fc._mcu_command_queue == {}

    def test_ready_mcu_processes_command_immediately(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        cmd = MagicMock()
        fc.rate_limited_mcu_command("ams1", cmd, 1, key="value")
        cmd.assert_called_once_with(1, key="value")
        assert fc._mcu_command_queue == {"ams1": []}
        assert fc._mcu_command_in_flight == {"ams1": True}

    def test_first_command_seeds_queue_state_even_when_deferred(self):
        oams = _ready_oams(action_status=OAMSStatus.LOADING)
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        cmd = MagicMock()

        fc.rate_limited_mcu_command("ams1", cmd, 3)

        cmd.assert_not_called()
        assert fc._mcu_command_queue == {"ams1": [(cmd, (3,), {})]}
        assert fc._mcu_command_in_flight == {"ams1": False}

    def test_second_command_joins_existing_queue(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        cmd1 = MagicMock()
        cmd2 = MagicMock()

        fc.rate_limited_mcu_command("ams1", cmd1)
        fc.rate_limited_mcu_command("ams1", cmd2, "x")

        cmd1.assert_called_once()
        cmd2.assert_not_called()  # still queued behind in-flight cmd1
        assert fc._mcu_command_queue == {"ams1": [(cmd2, ("x",), {})]}
        assert fc._mcu_command_in_flight == {"ams1": True}


class TestFollowerControllerProcessMcuCommandQueue:
    def test_unknown_oams_name_is_noop(self):
        fc, reactor, logger = _make_follower_controller()
        cmd = MagicMock()
        fc._mcu_command_queue["missing"] = [(cmd, (), {})]
        fc._process_mcu_command_queue("missing")
        cmd.assert_not_called()
        assert fc._mcu_command_queue == {"missing": [(cmd, (), {})]}

    def test_in_flight_is_noop(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        cmd = MagicMock()
        fc._mcu_command_queue["ams1"] = [(cmd, (), {})]
        fc._mcu_command_in_flight["ams1"] = True
        fc._process_mcu_command_queue("ams1")
        cmd.assert_not_called()
        assert fc._mcu_command_queue == {"ams1": [(cmd, (), {})]}

    def test_empty_queue_is_noop(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        timers = _capture_timers(reactor)
        fc._mcu_command_queue["ams1"] = []
        fc._mcu_command_in_flight["ams1"] = False
        fc._process_mcu_command_queue("ams1")
        assert fc._mcu_command_in_flight == {"ams1": False}
        assert timers == []

    def test_missing_queue_is_noop(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        timers = _capture_timers(reactor)
        fc._process_mcu_command_queue("ams1")
        assert fc._mcu_command_in_flight == {}
        assert timers == []

    def test_runs_command_and_schedules_completion(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        timers = _capture_timers(reactor)
        cmd = MagicMock()
        fc._mcu_command_queue["ams1"] = [(cmd, (1, 2), {"k": "v"})]

        fc._process_mcu_command_queue("ams1")

        cmd.assert_called_once_with(1, 2, k="v")
        assert fc._mcu_command_queue == {"ams1": []}
        assert fc._mcu_command_in_flight == {"ams1": True}
        assert [waketime for _, waketime in timers] == [MockReactor.NOW + 0.05]
        assert logger.messages == []

    def test_command_exception_is_logged_not_raised(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        timers = _capture_timers(reactor)
        fc._mcu_command_queue["ams1"] = [(MagicMock(side_effect=Exception("boom")), (), {})]

        fc._process_mcu_command_queue("ams1")

        assert logger.messages == [("error", "MCU command failed for ams1: boom")]
        assert fc._mcu_command_in_flight == {"ams1": True}
        assert len(timers) == 1  # completion is still scheduled

    def test_done_timer_callback_processes_next_queued_command(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        timers = _capture_timers(reactor)
        cmd = MagicMock()
        cmd2 = MagicMock()
        fc._mcu_command_queue["ams1"] = [(cmd, (), {}), (cmd2, (), {})]

        fc._process_mcu_command_queue("ams1")
        cmd.assert_called_once()
        cmd2.assert_not_called()

        done_cb = timers[0][0]
        result = done_cb(0.0)

        assert result == reactor.NEVER
        # Proves _done's call to _process_mcu_command_queue actually dequeued
        # and ran the second command (rather than just resetting the flag):
        # in_flight ends up True again because cmd2 is now the one running.
        cmd2.assert_called_once()
        assert fc._mcu_command_in_flight == {"ams1": True}
        assert fc._mcu_command_queue == {"ams1": []}

    def test_done_timer_callback_with_empty_queue_clears_in_flight(self):
        oams = _ready_oams()
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        timers = _capture_timers(reactor)
        fc._mcu_command_queue["ams1"] = [(MagicMock(), (), {})]

        fc._process_mcu_command_queue("ams1")
        timers[0][0](0.0)

        assert fc._mcu_command_in_flight == {"ams1": False}

    def test_busy_oams_defers_via_timer(self):
        oams = _ready_oams(action_status=OAMSStatus.LOADING)
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        timers = _capture_timers(reactor)
        reactor.unregister_timer = MagicMock()
        cmd = MagicMock()
        fc._mcu_command_queue["ams1"] = [(cmd, (), {})]

        fc._process_mcu_command_queue("ams1")

        cmd.assert_not_called()
        assert fc._mcu_command_queue == {"ams1": [(cmd, (), {})]}
        assert fc._mcu_command_poll_timers == {"ams1": "timer1"}
        assert [waketime for _, waketime in timers] == [MockReactor.NOW + 0.1]
        # No earlier poll timer, so nothing is unregistered.
        reactor.unregister_timer.assert_not_called()

    def test_busy_with_stopped_status_still_defers(self):
        """Any action_status other than None counts as busy, STOPPED included."""
        oams = _ready_oams(action_status=OAMSStatus.STOPPED)
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        cmd = MagicMock()
        fc._mcu_command_queue["ams1"] = [(cmd, (), {})]
        fc._process_mcu_command_queue("ams1")
        cmd.assert_not_called()

    def test_retry_replaces_existing_poll_timer(self):
        oams = _ready_oams(action_status=OAMSStatus.LOADING)
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        _capture_timers(reactor)
        old_timer = MagicMock()
        fc._mcu_command_poll_timers["ams1"] = old_timer
        reactor.unregister_timer = MagicMock()
        fc._mcu_command_queue["ams1"] = [(MagicMock(), (), {})]

        fc._process_mcu_command_queue("ams1")

        reactor.unregister_timer.assert_called_once_with(old_timer)
        assert fc._mcu_command_poll_timers == {"ams1": "timer1"}

    def test_retry_unregister_failure_is_swallowed(self):
        oams = _ready_oams(action_status=OAMSStatus.LOADING)
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        _capture_timers(reactor)
        fc._mcu_command_poll_timers["ams1"] = MagicMock()
        reactor.unregister_timer = MagicMock(side_effect=Exception("boom"))
        fc._mcu_command_queue["ams1"] = [(MagicMock(), (), {})]

        fc._process_mcu_command_queue("ams1")  # must not raise

        assert fc._mcu_command_poll_timers == {"ams1": "timer1"}
        assert logger.messages == []

    def test_retry_timer_callback_reprocesses_when_no_longer_busy(self):
        oams = _ready_oams(action_status=OAMSStatus.LOADING)
        fc, reactor, logger = _make_follower_controller({"ams1": oams})
        timers = _capture_timers(reactor)
        cmd = MagicMock()
        fc._mcu_command_queue["ams1"] = [(cmd, (), {})]

        fc._process_mcu_command_queue("ams1")
        cmd.assert_not_called()

        oams.action_status = None  # now idle
        fc._mcu_command_in_flight["ams1"] = True  # the retry must clear this
        result = timers[0][0](0.0)

        cmd.assert_called_once()
        assert result == reactor.NEVER
        assert fc._mcu_command_queue == {"ams1": []}


class TestFollowerControllerCleanup:
    def test_clears_all_queue_state(self):
        fc, reactor, logger = _make_follower_controller({"ams1": _ready_oams()})
        reactor.unregister_timer = MagicMock()
        fc._mcu_command_poll_timers = {"ams1": "t1", "ams2": "t2"}
        fc._mcu_command_queue = {"ams1": [(MagicMock(), (), {})]}
        fc._mcu_command_in_flight = {"ams1": True}

        fc.cleanup()

        assert reactor.unregister_timer.call_args_list == [(("t1",),), (("t2",),)]
        assert fc._mcu_command_poll_timers == {}
        assert fc._mcu_command_queue == {}
        assert fc._mcu_command_in_flight == {}

    def test_unregister_failure_is_swallowed(self):
        fc, reactor, logger = _make_follower_controller({"ams1": _ready_oams()})
        reactor.unregister_timer = MagicMock(side_effect=Exception("boom"))
        fc._mcu_command_poll_timers = {"ams1": "t1", "ams2": "t2"}

        fc.cleanup()  # must not raise

        # A failure on the first timer does not stop the second being tried.
        assert reactor.unregister_timer.call_count == 2
        assert fc._mcu_command_poll_timers == {}
        assert logger.messages == []

    def test_nothing_to_clean_is_fine(self):
        fc, reactor, logger = _make_follower_controller()
        reactor.unregister_timer = MagicMock()
        fc.cleanup()
        reactor.unregister_timer.assert_not_called()
        assert fc._mcu_command_poll_timers == {}
