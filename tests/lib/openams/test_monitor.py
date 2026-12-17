"""
Unit tests for afc_lib/openams/monitor.py

One test class per method: FPSState's __init__, reset,
clear_encoder_samples and OAMSMonitor's __init__, start, stop,
notify_load_complete, notify_unload_complete, notify_engagement_start,
notify_engagement_end, _monitor_tick, _check_stuck_spool, _check_clog.

Two builders: _make_monitor uses the typed fakes from openams_helpers
(no MagicMock); _make_mock_monitor uses the conftest mocks and MagicMock
callbacks.
"""

from __future__ import annotations

from unittest.mock import MagicMock

from afc_lib.openams.monitor import (
    FPSLoadState,
    FPSState,
    OAMSMonitor,
    CLOG_PRESSURE_TARGET,
    CLOG_EXTRUSION_WINDOW,
    CLOG_DWELL,
    CLOG_ENCODER_SLACK,
    STUCK_PRESSURE_LOW,
    STUCK_PRESSURE_CLEAR,
    STUCK_DWELL,
    STUCK_MIN_ENCODER,
)

from tests.conftest import MockLogger, MockReactor
from tests.openams_helpers import FakeLogger, FakeReactor, Recorder


# Fakes

class _FakeExtruder:
    """A Klipper extruder stand-in: identity + its own position counter."""

    def __init__(self, name, last_position=0.0):
        self.name = name
        self.last_position = last_position


class _FakeFps:
    """Minimal fps object: fps_value + an `extruder` attribute the test can
    swap to emulate a toolchange (the real property resolves the ACTIVE
    toolhead extruder). Pass extruder=None to omit the attribute entirely."""

    def __init__(self, extruder=None):
        if extruder is not None:
            self.extruder = extruder
        self.fps_value = CLOG_PRESSURE_TARGET


def _make_monitor(fps=None):
    on_clog = Recorder()
    on_stuck = Recorder()
    on_cleared = Recorder()
    monitor = OAMSMonitor(
        fps_name="FPS_test",
        fps_obj=fps if fps is not None else _FakeFps(_FakeExtruder("extruder")),
        reactor=FakeReactor(),
        logger=FakeLogger(),
        on_clog=on_clog,
        on_stuck_spool=on_stuck,
        on_stuck_cleared=on_cleared,
        clog_sensitivity="medium",
        is_printing_fn=lambda: True,
    )
    # _check_clog reads st.last_encoder (normally fed by the timer loop)
    monitor.state.last_encoder = 0
    return monitor, on_clog, on_stuck, on_cleared


def _lines(info=(), debug=(), warning=(), error=()):
    """The FakeLogger.lines dict holding exactly the given messages."""
    return {"info": list(info), "debug": list(debug),
            "warning": list(warning), "error": list(error)}


def _make_mock_monitor(**overrides):
    reactor = MockReactor()
    logger = MockLogger()
    fps_obj = MagicMock()
    fps_obj.fps_value = 0.5
    kwargs = dict(
        fps_name="FPS_buffer1", fps_obj=fps_obj, reactor=reactor, logger=logger,
        on_stuck_spool=MagicMock(), on_clog=MagicMock(), on_stuck_cleared=MagicMock(),
        clog_sensitivity="medium", is_printing_fn=lambda: True,
        is_lane_loaded_fn=lambda: True,
    )
    kwargs.update(overrides)
    monitor = OAMSMonitor(**kwargs)
    return monitor, reactor, fps_obj


def _loaded_tick_monitor(**overrides):
    """A running, LOADED, toolhead-confirmed monitor past its load grace, with
    both detection checks replaced by MagicMocks."""
    monitor, reactor, fps = _make_mock_monitor(**overrides)
    monitor._running = True
    oams = MagicMock()
    oams.encoder_clicks = 10
    monitor._oams = oams
    monitor.state.state = FPSLoadState.LOADED
    monitor.state.toolhead_confirmed = True
    monitor.state.since = 50.0
    monitor._check_stuck_spool = MagicMock()
    monitor._check_clog = MagicMock()
    return monitor, reactor, fps, oams


# FPSLoadState

class TestFPSLoadState:
    def test_values(self):
        assert FPSLoadState.UNLOADED == 0
        assert FPSLoadState.LOADED == 1
        assert FPSLoadState.LOADING == 2
        assert FPSLoadState.UNLOADING == 3


# FPSState

class TestFPSStateInit:
    def test_defaults(self):
        st = FPSState()
        assert st.state == FPSLoadState.UNLOADED
        assert st.current_lane is None
        assert st.current_oams is None
        assert st.current_spool_idx is None
        assert st.since is None
        assert st.toolhead_confirmed is False
        assert st.last_encoder is None
        assert st.stuck_active is False
        assert st.stuck_start_time is None
        assert st.clog_active is False
        assert st.clog_start_time is None
        assert st.clog_start_extruder is None
        assert st.clog_start_extruder_obj is None
        assert st.clog_start_encoder is None
        assert st.engagement_in_progress is False
        assert st.engagement_checked_at is None
        assert st.last_lane_change_time is None


class TestFPSStateReset:
    def test_restores_defaults_after_mutation(self):
        st = FPSState()
        st.state = FPSLoadState.LOADED
        st.current_lane = "lane1"
        st.current_oams = "ams1"
        st.current_spool_idx = 2
        st.since = 10.0
        st.toolhead_confirmed = True
        st.stuck_active = True
        st.stuck_start_time = 20.0
        st.clog_active = True
        st.clog_start_time = 30.0
        st.clog_start_extruder = 40.0
        st.clog_start_extruder_obj = MagicMock()
        st.clog_start_encoder = 50
        st.engagement_in_progress = True
        st.last_encoder = 7
        st.engagement_checked_at = 8.0
        st.last_lane_change_time = 9.0

        st.reset()

        assert st.state == FPSLoadState.UNLOADED
        assert st.current_lane is None
        assert st.current_oams is None
        assert st.current_spool_idx is None
        assert st.since is None
        assert st.toolhead_confirmed is False
        assert st.stuck_active is False
        assert st.stuck_start_time is None
        assert st.clog_active is False
        assert st.clog_start_time is None
        assert st.clog_start_extruder is None
        assert st.clog_start_extruder_obj is None
        assert st.clog_start_encoder is None
        assert st.engagement_in_progress is False
        # Fields reset() does not touch keep their values.
        assert st.last_encoder == 7
        assert st.engagement_checked_at == 8.0
        assert st.last_lane_change_time == 9.0

    def test_clears_clog_window(self):
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, _, _, _ = _make_monitor(fps=_FakeFps(extruder))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        assert monitor.state.clog_start_extruder_obj is extruder

        monitor.state.reset()

        assert monitor.state.clog_start_time is None
        assert monitor.state.clog_start_extruder is None
        assert monitor.state.clog_start_extruder_obj is None
        assert monitor.state.clog_start_encoder is None
        assert monitor.state.clog_active is False
        assert monitor.state.stuck_active is False
        assert monitor.state.stuck_start_time is None


class TestFPSStateClearEncoderSamples:
    def test_forgets_last_encoder(self):
        st = FPSState()
        st.last_encoder = 42
        st.clog_start_encoder = 40
        st.clear_encoder_samples()
        assert st.last_encoder is None
        assert st.clog_start_encoder == 40  # only the last sample is dropped


# OAMSMonitor

class TestOAMSMonitorInit:
    def test_stores_collaborators_and_callbacks(self):
        on_stuck = MagicMock()
        on_clog = MagicMock()
        on_cleared = MagicMock()
        printing = MagicMock()
        loaded = MagicMock()
        monitor, reactor, fps = _make_mock_monitor(
            on_stuck_spool=on_stuck, on_clog=on_clog, on_stuck_cleared=on_cleared,
            is_printing_fn=printing, is_lane_loaded_fn=loaded)
        assert monitor.fps_name == "FPS_buffer1"
        assert monitor.fps is fps
        assert monitor.reactor is reactor
        assert isinstance(monitor.logger, MockLogger)
        assert monitor._on_stuck_spool is on_stuck
        assert monitor._on_clog is on_clog
        assert monitor._on_stuck_cleared is on_cleared
        assert monitor._is_printing is printing
        assert monitor._is_lane_loaded is loaded
        assert isinstance(monitor.state, FPSState)

    def test_optional_callbacks_default_none(self):
        monitor = OAMSMonitor("FPS_buffer1", MagicMock(), MockReactor(), MockLogger())
        assert monitor._on_stuck_spool is None
        assert monitor._on_clog is None
        assert monitor._on_stuck_cleared is None
        assert monitor._is_printing is None
        assert monitor._is_lane_loaded is None
        # The default sensitivity is "medium".
        assert monitor.clog_multiplier == 1.0

    def test_clog_sensitivity_medium_multiplier(self):
        monitor, reactor, fps = _make_mock_monitor(clog_sensitivity="medium")
        assert monitor.clog_multiplier == 1.0
        assert monitor.enable_clog is True

    def test_clog_sensitivity_off_disables_clog(self):
        monitor, reactor, fps = _make_mock_monitor(clog_sensitivity="off")
        assert monitor.clog_multiplier is None
        assert monitor.enable_clog is False
        # No multiplier: clog_dwell falls back to the unscaled default.
        assert monitor.clog_dwell == 10.0

    def test_unknown_sensitivity_defaults_to_1(self):
        monitor, reactor, fps = _make_mock_monitor(clog_sensitivity="bogus")
        assert monitor.clog_multiplier == 1.0
        assert monitor.enable_clog is True

    def test_custom_thresholds_override_defaults(self):
        monitor, reactor, fps = _make_mock_monitor(
            stuck_pressure_low=0.05, stuck_load_grace=3.0)
        assert monitor.stuck_pressure_low == 0.05
        assert monitor.stuck_load_grace == 3.0

    def test_zero_thresholds_are_kept(self):
        """0.0 is a given value, not a missing one."""
        monitor, reactor, fps = _make_mock_monitor(
            stuck_pressure_low=0.0, stuck_load_grace=0.0)
        assert monitor.stuck_pressure_low == 0.0
        assert monitor.stuck_load_grace == 0.0

    def test_default_runtime_state_and_thresholds(self):
        monitor, reactor, fps = _make_mock_monitor(clog_sensitivity="medium")
        assert monitor._timer is None
        assert monitor._running is False
        assert monitor._oams is None
        assert monitor.stuck_pressure_clear == 0.12
        assert monitor.stuck_dwell == 2.0
        assert monitor.stuck_min_encoder == 3
        assert monitor.clog_extrusion_window == 24.0
        assert monitor.clog_post_load_grace == 12.0
        # clog_dwell scales by the sensitivity multiplier (1.0 for "medium")
        assert monitor.clog_dwell == 10.0
        # stuck_pressure_low/stuck_load_grace omitted (None) fall back to
        # the module-level constants.
        assert monitor.stuck_pressure_low == 0.08
        assert monitor.stuck_load_grace == 8.0

    def test_clog_dwell_scales_with_clog_multiplier(self):
        monitor, reactor, fps = _make_mock_monitor(clog_sensitivity="high")
        assert monitor.clog_multiplier == 0.7
        assert monitor.clog_dwell == 7.0

    def test_low_sensitivity_lengthens_clog_dwell(self):
        monitor, reactor, fps = _make_mock_monitor(clog_sensitivity="low")
        assert monitor.clog_dwell == 15.0


class TestOAMSMonitorStart:
    def test_sets_running_and_oams_and_registers_timer(self):
        monitor, reactor, fps = _make_mock_monitor()
        timer = MagicMock()
        reactor.register_timer = MagicMock(return_value=timer)
        oams = MagicMock()
        monitor.start(oams)
        assert monitor._running is True
        assert monitor._oams is oams
        assert monitor._timer is timer
        reactor.register_timer.assert_called_once_with(
            monitor._monitor_tick, MockReactor.NOW + 2.0)
        assert monitor.logger.messages == [("debug", "Monitor started for FPS_buffer1")]

    def test_resets_detection_state(self):
        monitor, reactor, fps = _make_mock_monitor()
        monitor.state.stuck_start_time = 5.0
        monitor.state.clog_start_time = 5.0
        monitor.state.clog_start_extruder = 6.0
        monitor.state.clog_start_encoder = 7
        monitor.state.last_encoder = 42  # seed so clear_encoder_samples is proven
        monitor.start(MagicMock())
        assert monitor.state.stuck_start_time is None
        assert monitor.state.clog_start_time is None
        assert monitor.state.clog_start_extruder is None
        assert monitor.state.clog_start_encoder is None
        assert monitor.state.last_encoder is None

    def test_when_timer_exists_does_not_replace_it(self):
        monitor, reactor, fps = _make_mock_monitor()
        monitor.start(MagicMock())
        first_timer = monitor._timer
        reactor.register_timer = MagicMock()
        second_oams = MagicMock()
        monitor.start(second_oams)
        assert monitor._timer is first_timer
        assert monitor._oams is second_oams
        reactor.register_timer.assert_not_called()
        assert monitor.logger.messages == [
            ("debug", "Monitor started for FPS_buffer1"),
            ("debug", "Monitor started for FPS_buffer1"),
        ]


class TestOAMSMonitorStop:
    def test_clears_running_and_timer(self):
        monitor, reactor, fps = _make_mock_monitor()
        monitor.start(MagicMock())
        timer = monitor._timer
        reactor.unregister_timer = MagicMock()
        monitor.logger.messages.clear()
        monitor.stop()
        assert monitor._running is False
        assert monitor._timer is None
        reactor.unregister_timer.assert_called_once_with(timer)
        assert monitor.logger.messages == [("debug", "Monitor stopped for FPS_buffer1")]

    def test_without_timer_only_clears_running(self):
        monitor, reactor, fps = _make_mock_monitor()
        monitor._running = True
        reactor.unregister_timer = MagicMock()
        monitor.stop()
        assert monitor._running is False
        assert monitor._timer is None
        reactor.unregister_timer.assert_not_called()
        assert monitor.logger.messages == [("debug", "Monitor stopped for FPS_buffer1")]


class TestOAMSMonitorNotifyLoadComplete:
    def test_sets_loaded_state(self):
        monitor, reactor, fps = _make_mock_monitor()
        reactor._monotonic = 123.0
        monitor.state.last_encoder = 42  # seed so clear_encoder_samples is proven
        monitor.state.toolhead_confirmed = True
        monitor.state.stuck_active = True
        monitor.state.clog_active = True
        monitor.notify_load_complete("lane1", "ams1", 2)
        assert monitor.state.state == FPSLoadState.LOADED
        assert monitor.state.current_lane == "lane1"
        assert monitor.state.current_oams == "ams1"
        assert monitor.state.current_spool_idx == 2
        assert monitor.state.since == 123.0
        assert monitor.state.last_lane_change_time == 123.0
        assert monitor.state.toolhead_confirmed is False
        assert monitor.state.stuck_active is False
        assert monitor.state.clog_active is False
        assert monitor.state.last_encoder is None


class TestOAMSMonitorNotifyUnloadComplete:
    def test_resets_state(self):
        monitor, reactor, fps = _make_mock_monitor()
        monitor.notify_load_complete("lane1", "ams1", 0)
        monitor.notify_unload_complete()
        assert monitor.state.state == FPSLoadState.UNLOADED
        assert monitor.state.current_lane is None
        assert monitor.state.current_oams is None
        assert monitor.state.current_spool_idx is None
        assert monitor.state.since is None


class TestOAMSMonitorNotifyEngagementStart:
    def test_sets_engagement_in_progress(self):
        monitor, reactor, fps = _make_mock_monitor()
        monitor.notify_engagement_start()
        assert monitor.state.engagement_in_progress is True
        assert monitor.state.engagement_checked_at is None


class TestOAMSMonitorNotifyEngagementEnd:
    def test_clears_engagement_and_stamps_time(self):
        monitor, reactor, fps = _make_mock_monitor()
        reactor._monotonic = 77.0
        monitor.state.engagement_in_progress = True
        monitor.notify_engagement_end()
        assert monitor.state.engagement_in_progress is False
        assert monitor.state.engagement_checked_at == 77.0


class TestOAMSMonitorMonitorTick:
    def test_not_running_returns_never(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        monitor._running = False
        assert monitor._monitor_tick(100.0) == MockReactor.NEVER
        monitor._check_stuck_spool.assert_not_called()

    def test_no_oams_returns_never(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        monitor._oams = None
        assert monitor._monitor_tick(100.0) == MockReactor.NEVER
        monitor._check_stuck_spool.assert_not_called()

    def test_not_loaded_state_reschedules_idle(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        monitor.state.state = FPSLoadState.LOADING
        result = monitor._monitor_tick(100.0)
        assert result == 100.0 + 4.0
        monitor._check_stuck_spool.assert_not_called()

    def test_no_is_lane_loaded_fn_skips_toolhead_confirmation(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor(is_lane_loaded_fn=None)
        monitor.state.toolhead_confirmed = False

        result = monitor._monitor_tick(100.0)

        # No toolhead-confirmation gate: detection runs straight away.
        assert result == 100.0 + 2.0
        monitor._check_stuck_spool.assert_called_once_with(100.0, 0, 0.5)
        assert monitor.state.toolhead_confirmed is False

    def test_lane_loaded_confirms_toolhead(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor(is_lane_loaded_fn=lambda: True)
        monitor.state.toolhead_confirmed = False
        monitor._monitor_tick(100.0)
        assert monitor.state.toolhead_confirmed is True
        monitor._check_stuck_spool.assert_called_once()

    def test_lane_not_confirmed_yet_waits(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor(is_lane_loaded_fn=lambda: False)
        monitor.state.toolhead_confirmed = False
        result = monitor._monitor_tick(100.0)
        assert result == 100.0 + 2.0
        assert monitor._running is True
        assert monitor.state.state == FPSLoadState.LOADED
        monitor._check_stuck_spool.assert_not_called()
        assert monitor.logger.messages == []

    def test_desync_stops_monitor(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor(is_lane_loaded_fn=lambda: False)
        monitor.state.toolhead_confirmed = True  # was confirmed, now gone
        monitor.state.current_lane = "lane1"  # seed so reset() below is proven
        result = monitor._monitor_tick(100.0)
        assert result == MockReactor.NEVER
        assert monitor._running is False
        assert monitor.state.current_lane is None
        assert monitor.state.state == FPSLoadState.UNLOADED
        assert monitor.logger.messages == [
            ("debug", "FPS_buffer1: lane no longer loaded to toolhead, stopping monitor")]
        monitor._check_stuck_spool.assert_not_called()

    def test_not_printing_resets_clog_and_idles(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor(is_printing_fn=lambda: False)
        monitor.state.clog_start_time = 5.0
        monitor.state.clog_start_extruder = 6.0
        monitor.state.clog_start_encoder = 7
        monitor.state.clog_active = True
        result = monitor._monitor_tick(100.0)
        assert result == 100.0 + 4.0
        assert monitor.state.clog_start_time is None
        assert monitor.state.clog_start_extruder is None
        assert monitor.state.clog_start_encoder is None
        assert monitor.state.clog_active is False
        monitor._check_stuck_spool.assert_not_called()

    def test_no_is_printing_fn_runs_detection(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor(is_printing_fn=None)
        monitor.state.clog_start_time = 5.0
        result = monitor._monitor_tick(100.0)
        assert result == 100.0 + 2.0
        assert monitor.state.clog_start_time == 5.0
        monitor._check_stuck_spool.assert_called_once()

    def test_a_pause_ends_the_clog_window(self):
        """A paused print's ticks never count toward the clog window, so a
        RESUME starts a new one instead of firing at once on the old one."""
        printing = {"on": True}
        monitor, reactor, fps = _make_mock_monitor(is_printing_fn=lambda: printing["on"])
        monitor._running = True
        monitor._oams = MagicMock(encoder_clicks=2618)
        monitor.state.state = FPSLoadState.LOADED
        monitor.state.toolhead_confirmed = True
        monitor.state.clog_start_time = 5.0
        monitor.state.clog_start_extruder = 0.0
        monitor.state.clog_start_encoder = 2618
        monitor.state.clog_active = True
        printing["on"] = False
        monitor._monitor_tick(100.0)
        assert monitor.state.clog_start_time is None
        assert monitor.state.clog_start_encoder is None
        assert monitor.state.clog_active is False
        printing["on"] = True
        fps.extruder = MagicMock(last_position=24.2)
        monitor._monitor_tick(300.0)
        assert monitor.state.clog_start_time == 300.0
        monitor._on_clog.assert_not_called()

    def test_engagement_in_progress_skips_detection(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        monitor.state.engagement_in_progress = True
        result = monitor._monitor_tick(100.0)
        assert result == 100.0 + 2.0
        monitor._check_stuck_spool.assert_not_called()
        assert monitor.state.last_encoder is None

    def test_load_grace_period_skips_detection(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        monitor.state.since = 99.0  # within the 8s grace of 100.0
        result = monitor._monitor_tick(100.0)
        assert result == 100.0 + 2.0
        monitor._check_stuck_spool.assert_not_called()
        assert monitor.state.last_encoder is None

    def test_since_unset_skips_grace(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        monitor.state.since = None
        monitor._monitor_tick(100.0)
        monitor._check_stuck_spool.assert_called_once()

    def test_runs_stuck_and_clog_checks(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        fps.fps_value = 0.42

        result = monitor._monitor_tick(100.0)

        assert result == 100.0 + 2.0
        # First reading: no previous sample, so the delta is 0.
        monitor._check_stuck_spool.assert_called_once_with(100.0, 0, 0.42)
        monitor._check_clog.assert_called_once_with(100.0, 0, 0.42)
        assert monitor.state.last_encoder == 10

    def test_clog_check_skipped_when_disabled(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor(clog_sensitivity="off")
        monitor._monitor_tick(100.0)
        monitor._check_stuck_spool.assert_called_once()
        monitor._check_clog.assert_not_called()

    def test_encoder_delta_computed_from_last_reading(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        oams.encoder_clicks = 20
        monitor.state.last_encoder = 15
        monitor._monitor_tick(100.0)
        monitor._check_stuck_spool.assert_called_once_with(100.0, 5, 0.5)
        assert monitor.state.last_encoder == 20

    def test_encoder_delta_is_absolute(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        oams.encoder_clicks = 10
        monitor.state.last_encoder = 17
        monitor._monitor_tick(100.0)
        monitor._check_stuck_spool.assert_called_once_with(100.0, 7, 0.5)

    def test_fps_without_value_reads_default_pressure(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor(fps_obj=MagicMock(spec=[]))
        monitor._monitor_tick(100.0)
        monitor._check_stuck_spool.assert_called_once_with(100.0, 0, 0.5)

    def test_exception_during_checks_is_logged(self):
        monitor, reactor, fps, oams = _loaded_tick_monitor()
        monitor._check_stuck_spool.side_effect = Exception("boom")

        result = monitor._monitor_tick(100.0)

        assert monitor.logger.messages == [("error", "Monitor error on FPS_buffer1: boom")]
        assert result == 100.0 + 2.0
        monitor._check_clog.assert_not_called()


class TestOAMSMonitorCheckStuckSpool:
    LOW = STUCK_PRESSURE_LOW - 0.01

    def test_engagement_grace_suppresses(self):
        monitor, _, on_stuck, _ = _make_monitor()
        monitor.state.engagement_checked_at = 100.0

        monitor._check_stuck_spool(101.0, 0, self.LOW)  # within 6s grace

        assert monitor.state.stuck_start_time is None
        assert not on_stuck.called

    def test_engagement_grace_expired_runs_check(self):
        monitor, _, on_stuck, _ = _make_monitor()
        monitor.state.engagement_checked_at = 100.0

        monitor._check_stuck_spool(106.0, 0, self.LOW)  # 6s later: grace over

        assert monitor.state.stuck_start_time == 106.0

    def test_no_movement_low_pressure_starts_timer(self):
        monitor, _, on_stuck, _ = _make_monitor()
        monitor._check_stuck_spool(100.0, 0, 0.05)
        assert monitor.state.stuck_start_time == 100.0
        assert monitor.state.stuck_active is False
        assert not on_stuck.called
        assert monitor.logger.lines == _lines(debug=[
            "FPS_test: stuck spool timer started (pressure=0.05, encoder_delta=0)"])

    def test_fires_after_dwell(self):
        monitor, _, on_stuck, _ = _make_monitor()

        monitor._check_stuck_spool(100.0, 0, self.LOW)
        assert monitor.state.stuck_start_time == 100.0
        assert monitor.state.stuck_active is False
        assert not on_stuck.called

        monitor._check_stuck_spool(100.0 + STUCK_DWELL + 0.5, 2, self.LOW)

        msg = "Stuck spool on FPS_test: encoder stopped (2 clicks), FPS pressure 0.07"
        assert on_stuck.calls == [(("FPS_test", msg), {})]
        assert monitor.state.stuck_active is True
        assert monitor.logger.lines == _lines(
            debug=["FPS_test: stuck spool timer started (pressure=0.07, encoder_delta=0)"],
            info=[msg])

    def test_dwell_not_yet_exceeded_keeps_waiting(self):
        monitor, _, on_stuck, _ = _make_monitor()
        monitor.state.stuck_start_time = 99.0
        monitor.stuck_dwell = 5.0
        monitor._check_stuck_spool(100.0, 0, 0.05)
        assert monitor.state.stuck_active is False
        assert monitor.state.stuck_start_time == 99.0  # unchanged
        assert not on_stuck.called
        assert monitor.logger.lines == _lines()

    def test_already_active_skips_refiring(self):
        monitor, _, on_stuck, _ = _make_monitor()
        monitor.state.stuck_active = True
        monitor.state.stuck_start_time = 50.0
        monitor._check_stuck_spool(100.0, 0, 0.05)
        # Still stuck, already flagged active: no new callback, no new timer.
        assert not on_stuck.called
        assert monitor.state.stuck_start_time == 50.0
        assert monitor.logger.lines == _lines()

    def test_no_callback_configured_is_safe(self):
        monitor, reactor, fps = _make_mock_monitor(on_stuck_spool=None)
        monitor.state.stuck_start_time = 90.0
        monitor._check_stuck_spool(100.0, encoder_delta=0, pressure=0.05)
        assert monitor.state.stuck_active is True
        assert monitor.logger.messages == [
            ("info", "Stuck spool on FPS_buffer1: encoder stopped (0 clicks), "
                     "FPS pressure 0.05")]

    def test_no_fire_when_encoder_moving(self):
        monitor, _, on_stuck, _ = _make_monitor()

        monitor._check_stuck_spool(100.0, STUCK_MIN_ENCODER, self.LOW)
        monitor._check_stuck_spool(100.0 + STUCK_DWELL + 0.5, STUCK_MIN_ENCODER, self.LOW)

        assert not on_stuck.called
        assert monitor.state.stuck_start_time is None

    def test_no_fire_when_pressure_ok(self):
        monitor, _, on_stuck, _ = _make_monitor()
        ok = STUCK_PRESSURE_LOW + 0.01

        monitor._check_stuck_spool(100.0, 0, ok)
        monitor._check_stuck_spool(100.0 + STUCK_DWELL + 0.5, 0, ok)

        assert not on_stuck.called
        assert monitor.state.stuck_start_time is None

    def test_pressure_at_low_threshold_counts_as_low(self):
        monitor, _, _, _ = _make_monitor()
        monitor._check_stuck_spool(100.0, 0, STUCK_PRESSURE_LOW)
        assert monitor.state.stuck_start_time == 100.0

    def test_partial_recovery_keeps_latch(self):
        """Pressure between the low and clear thresholds with the encoder still:
        the stuck state persists (hysteresis), no premature clear."""
        monitor, _, on_stuck, on_cleared = _make_monitor()

        monitor._check_stuck_spool(100.0, 0, self.LOW)
        monitor._check_stuck_spool(100.0 + STUCK_DWELL + 0.5, 0, self.LOW)
        assert monitor.state.stuck_active is True

        between = (STUCK_PRESSURE_LOW + STUCK_PRESSURE_CLEAR) / 2
        monitor._check_stuck_spool(110.0, 0, between)

        assert monitor.state.stuck_active is True
        assert monitor.state.stuck_start_time == 100.0
        assert not on_cleared.called

    def test_pending_timer_between_thresholds_stays_pending(self):
        monitor, _, _, on_cleared = _make_monitor()
        monitor.state.stuck_start_time = 90.0
        monitor._check_stuck_spool(100.0, 0, 0.10)
        assert monitor.state.stuck_start_time == 90.0  # untouched
        assert not on_cleared.called

    def test_clears_on_pressure_recovery(self):
        monitor, _, on_stuck, on_cleared = _make_monitor()

        monitor._check_stuck_spool(100.0, 0, self.LOW)
        monitor._check_stuck_spool(100.0 + STUCK_DWELL + 0.5, 0, self.LOW)
        assert monitor.state.stuck_active is True

        monitor._check_stuck_spool(110.0, 0, STUCK_PRESSURE_CLEAR + 0.01)

        assert on_cleared.calls == [(("FPS_test",), {})]
        assert monitor.state.stuck_active is False
        assert monitor.state.stuck_start_time is None

    def test_clears_on_encoder_movement_alone(self):
        monitor, _, _, on_cleared = _make_monitor()
        monitor.state.stuck_active = True
        monitor.state.stuck_start_time = 90.0

        between = (STUCK_PRESSURE_LOW + STUCK_PRESSURE_CLEAR) / 2
        monitor._check_stuck_spool(100.0, STUCK_MIN_ENCODER, between)

        assert on_cleared.calls == [(("FPS_test",), {})]
        assert monitor.state.stuck_active is False
        assert monitor.state.stuck_start_time is None

    def test_active_without_start_time_still_clears(self):
        monitor, _, _, on_cleared = _make_monitor()
        monitor.state.stuck_active = True
        monitor.state.stuck_start_time = None

        monitor._check_stuck_spool(100.0, 0, STUCK_PRESSURE_CLEAR)

        assert on_cleared.calls == [(("FPS_test",), {})]
        assert monitor.state.stuck_active is False

    def test_active_without_cleared_callback_still_clears(self):
        monitor, reactor, fps = _make_mock_monitor(on_stuck_cleared=None)
        monitor.state.stuck_active = True
        monitor.state.stuck_start_time = 90.0
        monitor._check_stuck_spool(100.0, encoder_delta=0, pressure=0.5)
        assert monitor.state.stuck_active is False
        assert monitor.state.stuck_start_time is None

    def test_pending_timer_clears_before_firing(self):
        """Recovery during the dwell (before firing) resets the timer without
        notifying anyone."""
        monitor, _, on_stuck, on_cleared = _make_monitor()

        monitor._check_stuck_spool(100.0, 0, self.LOW)
        monitor._check_stuck_spool(100.5, STUCK_MIN_ENCODER, STUCK_PRESSURE_CLEAR + 0.01)

        assert monitor.state.stuck_start_time is None
        assert not on_stuck.called
        assert not on_cleared.called

    def test_nothing_pending_is_left_alone(self):
        monitor, _, _, on_cleared = _make_monitor()
        monitor._check_stuck_spool(100.0, STUCK_MIN_ENCODER, 0.5)
        assert monitor.state.stuck_start_time is None
        assert monitor.state.stuck_active is False
        assert not on_cleared.called
        assert monitor.logger.lines == _lines()


class TestOAMSMonitorCheckClog:
    def test_post_load_grace_suppresses(self):
        monitor, on_clog, _, _ = _make_monitor()
        monitor.state.last_lane_change_time = 100.0

        monitor._check_clog(100.0 + monitor.clog_post_load_grace - 1.0,
                            0, CLOG_PRESSURE_TARGET)

        assert monitor.state.clog_start_time is None
        assert not on_clog.called

    def test_post_load_grace_expired_runs_check(self):
        monitor, on_clog, _, _ = _make_monitor()
        monitor.state.last_lane_change_time = 100.0

        monitor._check_clog(112.0, 0, CLOG_PRESSURE_TARGET)  # 12s later: grace over

        assert monitor.state.clog_start_time == 112.0

    def test_requires_extruder_attribute(self):
        """fps without an extruder attribute: detection cannot run."""
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder=None))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)

        assert monitor.state.clog_start_time is None
        assert not on_clog.called

    def test_extruder_attribute_none_skips(self):
        """The attribute exists but is None, distinct from the "no attribute
        at all" case above; both must return early."""
        monitor, reactor, fps = _make_mock_monitor()
        fps.extruder = None
        monitor._check_clog(100.0, encoder_delta=0, pressure=0.5)
        assert monitor.state.clog_start_time is None

    def test_extruder_position_none_skips(self):
        monitor, reactor, fps = _make_mock_monitor()
        fps.extruder = MagicMock(last_position=None)
        monitor._check_clog(100.0, encoder_delta=0, pressure=0.5)
        assert monitor.state.clog_start_time is None

    def test_extruder_position_read_exception_treated_as_missing(self):
        monitor, reactor, fps = _make_mock_monitor()
        type(fps).extruder = property(
            lambda self: (_ for _ in ()).throw(Exception("boom")))

        monitor._check_clog(100.0, encoder_delta=0, pressure=0.50)  # must not raise

        assert monitor.state.clog_start_time is None
        assert monitor.logger.messages == []

    def test_opens_window_on_target_pressure_and_stuck_encoder(self):
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder))
        monitor.state.last_encoder = 5

        monitor._check_clog(100.0, CLOG_ENCODER_SLACK, CLOG_PRESSURE_TARGET + 0.05)

        assert monitor.state.clog_start_time == 100.0
        assert monitor.state.clog_start_extruder == 100.0
        assert monitor.state.clog_start_extruder_obj is extruder
        assert monitor.state.clog_start_encoder == 5
        assert not on_clog.called

    def test_fires_same_extruder(self):
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)  # opens window
        assert monitor.state.clog_start_time == 100.0

        extruder.last_position += CLOG_EXTRUSION_WINDOW + 1.0
        monitor._check_clog(100.0 + CLOG_DWELL + 1.0, 0, CLOG_PRESSURE_TARGET)

        msg = ("Clog detected on FPS_test: extruder advanced 25.0mm, encoder moved 0 "
               "clicks, FPS pressure 0.50 (dwell 11.0s)")
        assert on_clog.calls == [(("FPS_test", msg), {})]
        assert monitor.state.clog_active is True
        assert monitor.logger.lines == _lines(info=[msg])

    def test_confirms_with_encoder_within_slack(self):
        monitor, reactor, fps = _make_mock_monitor()
        fps.extruder = MagicMock(last_position=30.0)  # >= extrusion window (24mm)
        monitor.state.clog_start_time = 80.0
        monitor.state.clog_start_extruder = 0.0
        monitor.state.clog_start_extruder_obj = fps.extruder  # same extruder throughout
        monitor.state.clog_start_encoder = 100
        monitor.state.last_encoder = 102  # within CLOG_ENCODER_SLACK of start
        monitor.clog_dwell = 5.0

        monitor._check_clog(100.0, encoder_delta=0, pressure=0.50)

        msg = ("Clog detected on FPS_buffer1: extruder advanced 30.0mm, "
               "encoder moved 2 clicks, FPS pressure 0.50 (dwell 20.0s)")
        assert monitor.state.clog_active is True
        monitor._on_clog.assert_called_once_with("FPS_buffer1", msg)
        assert monitor.logger.messages == [("info", msg)]

    def test_missing_encoder_samples_count_as_zero(self):
        monitor, reactor, fps = _make_mock_monitor()
        fps.extruder = MagicMock(last_position=30.0)
        monitor.state.clog_start_time = 80.0
        monitor.state.clog_start_extruder = 0.0
        monitor.state.clog_start_extruder_obj = fps.extruder
        monitor.state.clog_start_encoder = None
        monitor.state.last_encoder = None

        monitor._check_clog(100.0, encoder_delta=0, pressure=0.50)

        assert monitor.logger.messages == [
            ("info", "Clog detected on FPS_buffer1: extruder advanced 30.0mm, "
                     "encoder moved 0 clicks, FPS pressure 0.50 (dwell 20.0s)")]

    def test_does_not_fire_below_extrusion_window(self):
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        extruder.last_position += CLOG_EXTRUSION_WINDOW / 2
        monitor._check_clog(100.0 + CLOG_DWELL + 1.0, 0, CLOG_PRESSURE_TARGET)

        assert not on_clog.called
        assert monitor.state.clog_active is False
        assert monitor.state.clog_start_time == 100.0  # window still open

    def test_does_not_fire_before_dwell(self):
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        extruder.last_position += CLOG_EXTRUSION_WINDOW + 1.0
        monitor._check_clog(100.0 + CLOG_DWELL - 1.0, 0, CLOG_PRESSURE_TARGET)

        assert not on_clog.called
        assert monitor.state.clog_active is False
        assert monitor.state.clog_start_time == 100.0  # left running, not reset

    def test_active_does_not_refire(self):
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        extruder.last_position += CLOG_EXTRUSION_WINDOW + 1.0
        monitor._check_clog(100.0 + CLOG_DWELL + 1.0, 0, CLOG_PRESSURE_TARGET)
        monitor._check_clog(100.0 + 2 * CLOG_DWELL, 0, CLOG_PRESSURE_TARGET)

        assert on_clog.call_count == 1  # one-shot while active
        assert len(monitor.logger.lines["info"]) == 1

    def test_no_callback_configured_is_safe(self):
        monitor, reactor, fps = _make_mock_monitor(on_clog=None)
        fps.extruder = MagicMock(last_position=30.0)
        monitor.state.clog_start_time = 80.0
        monitor.state.clog_start_extruder = 0.0
        monitor.state.clog_start_extruder_obj = fps.extruder  # same extruder throughout
        monitor.state.clog_start_encoder = 100
        monitor.state.last_encoder = 102
        monitor.clog_dwell = 5.0

        monitor._check_clog(100.0, encoder_delta=0, pressure=0.50)  # must not raise

        assert monitor.state.clog_active is True

    def test_extruder_swap_restarts_window(self):
        """A toolchange mid-window swaps fps.extruder to a different object whose
        position counter differs arbitrarily. The window must restart on the new
        extruder instead of firing off the cross-extruder position delta."""
        extruder_a = _FakeExtruder("extruder", last_position=1000.0)
        extruder_b = _FakeExtruder("extruder4", last_position=1060.9)
        fps = _FakeFps(extruder_a)
        monitor, on_clog, _, _ = _make_monitor(fps=fps)

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        assert monitor.state.clog_start_extruder_obj is extruder_a

        fps.extruder = extruder_b  # toolchange (counters differ by 60.9mm)
        monitor._check_clog(100.0 + CLOG_DWELL + 1.0, 0, CLOG_PRESSURE_TARGET)

        assert not on_clog.called
        assert monitor.state.clog_active is False
        # Window restarted on B with B's own baseline
        assert monitor.state.clog_start_extruder_obj is extruder_b
        assert monitor.state.clog_start_extruder == 1060.9
        assert monitor.state.clog_start_time == 100.0 + CLOG_DWELL + 1.0

    def test_swap_with_no_window_open_starts_fresh(self):
        """clog_start_time is already None (no window in progress): an
        extruder mismatch falls through to the normal fresh-start path."""
        monitor, reactor, fps = _make_mock_monitor()
        monitor.state.clog_start_time = None
        monitor.state.clog_start_extruder_obj = MagicMock(last_position=0.0)
        monitor.state.last_encoder = 100
        fps.extruder = MagicMock(last_position=10.0)  # different object, no window open

        monitor._check_clog(100.0, encoder_delta=0, pressure=0.50)

        assert monitor.state.clog_start_time == 100.0
        assert monitor.state.clog_start_extruder == 10.0
        assert monitor.state.clog_start_extruder_obj is fps.extruder

    def test_fires_on_new_extruder_after_swap(self):
        extruder_a = _FakeExtruder("extruder", last_position=1000.0)
        extruder_b = _FakeExtruder("extruder4", last_position=0.0)
        fps = _FakeFps(extruder_a)
        monitor, on_clog, _, _ = _make_monitor(fps=fps)

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        fps.extruder = extruder_b
        monitor._check_clog(110.0, 0, CLOG_PRESSURE_TARGET)   # restart on B
        assert not on_clog.called

        extruder_b.last_position += CLOG_EXTRUSION_WINDOW + 1.0
        monitor._check_clog(110.0 + CLOG_DWELL + 1.0, 0, CLOG_PRESSURE_TARGET)

        assert on_clog.call_count == 1
        assert monitor.state.clog_active is True

    def test_swap_back_and_forth_never_fires_without_advance(self):
        extruder_a = _FakeExtruder("extruder", last_position=500.0)
        extruder_b = _FakeExtruder("extruder4", last_position=1234.5)
        fps = _FakeFps(extruder_a)
        monitor, on_clog, _, _ = _make_monitor(fps=fps)

        eventtime = 100.0
        for _ in range(5):
            monitor._check_clog(eventtime, 0, CLOG_PRESSURE_TARGET)
            eventtime += CLOG_DWELL + 1.0
            fps.extruder = extruder_b if fps.extruder is extruder_a else extruder_a

        assert not on_clog.called
        assert monitor.state.clog_active is False

    def test_cumulative_encoder_progress_restarts_window(self):
        """Cumulative encoder movement past the slack means filament IS flowing:
        the window re-baselines (incl. the extruder object) instead of firing."""
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        monitor.state.last_encoder = CLOG_ENCODER_SLACK * 3
        extruder.last_position += CLOG_EXTRUSION_WINDOW + 1.0
        fire_time = 100.0 + CLOG_DWELL + 1.0
        monitor._check_clog(fire_time, 0, CLOG_PRESSURE_TARGET)

        assert not on_clog.called
        assert monitor.state.clog_start_time == fire_time
        assert monitor.state.clog_start_extruder == 125.0
        assert monitor.state.clog_start_extruder_obj is extruder
        assert monitor.state.clog_start_encoder == 24

    def test_pressure_out_of_band_resets_tracking(self):
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        extruder.last_position += CLOG_EXTRUSION_WINDOW + 1.0
        monitor._check_clog(100.0 + CLOG_DWELL + 1.0, 0, 0.2)  # tension, not target

        assert not on_clog.called
        assert monitor.state.clog_start_time is None
        assert monitor.state.clog_start_extruder is None
        assert monitor.state.clog_start_encoder is None

    def test_encoder_moving_resets_tracking(self):
        extruder = _FakeExtruder("extruder", last_position=100.0)
        monitor, on_clog, _, _ = _make_monitor(fps=_FakeFps(extruder))

        monitor._check_clog(100.0, 0, CLOG_PRESSURE_TARGET)
        extruder.last_position += CLOG_EXTRUSION_WINDOW + 1.0
        monitor._check_clog(100.0 + CLOG_DWELL + 1.0,
                            CLOG_ENCODER_SLACK + 1, CLOG_PRESSURE_TARGET)

        assert not on_clog.called
        assert monitor.state.clog_start_time is None

    def test_reset_clears_active_flag(self):
        monitor, reactor, fps = _make_mock_monitor()
        monitor.state.clog_start_time = 80.0
        monitor.state.clog_active = True
        fps.extruder = MagicMock(last_position=30.0)

        monitor._check_clog(100.0, encoder_delta=0, pressure=0.9)  # far from target

        assert monitor.state.clog_start_time is None
        assert monitor.state.clog_active is False

    def test_reset_when_already_inactive_keeps_inactive(self):
        monitor, reactor, fps = _make_mock_monitor()
        monitor.state.clog_active = False
        monitor.state.clog_start_time = 80.0
        fps.extruder = MagicMock(last_position=30.0)

        monitor._check_clog(100.0, encoder_delta=0, pressure=0.9)  # far from target

        assert monitor.state.clog_active is False
        assert monitor.state.clog_start_time is None

