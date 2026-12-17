"""
Unit tests for afcAMS runout handling in extras/AFC_OpenAMS.py

Style: typed fakes (tests/openams_helpers.py) instead of MagicMock, full
state verification after every call, and branch-complete coverage:

  handle_runout       , all 4 branches (no runout lane / unresolvable target
                         / same-extruder seamless / cross-extruder defer)
  _is_same_extruder   , all miss branches + case/whitespace matching
  _resolve_lane_reference, empty / exact / case-insensitive / miss
  _should_block_sensor_for_runout, every combination of the active-runout
                         condition plus the exception path
"""

from __future__ import annotations

from unittest.mock import MagicMock

from extras.AFC_lane import AFCLaneState

from tests.openams_helpers import (
    FakeExtruderObj,
    FakeLane,
    make_ams_unit,
    Recorder,
)


# Helpers

def _make_unit(lanes=()):
    unit = make_ams_unit()
    for lane in lanes:
        unit.afc.lanes[lane.name] = lane
    unit.lane_not_ready = Recorder()
    # The runout paths moved onto lane_unloaded upstream: the spool is still
    # in the lane, so its illumination stays on. Stub it too, or the real one
    # runs against a FakeLane with no led attributes.
    unit.lane_unloaded = Recorder()
    unit.handle_same_fps_reload = Recorder()
    return unit


def _lane(name, extruder="extruder", runout_lane=None, **kw):
    return FakeLane(name, extruder_obj=FakeExtruderObj(extruder),
                    runout_lane=runout_lane, **kw)


class TestAfcAMSHandleRunout:
    # Handle_runout: branch 1, no runout lane configured
    def test_runout_without_runout_lane_pauses_and_handles(self):
        lane = _lane("lane0", runout_lane=None)
        unit = _make_unit([lane])

        gcmd = MagicMock()
        handled = unit.handle_runout(lane, gcmd)

        # Return + every state mutation
        assert handled is True
        assert lane.status == AFCLaneState.NONE
        assert unit.lane_unloaded.calls == [((lane,), {"gcmd": gcmd})]
        assert unit.afc.error.AFC_error.call_count == 1
        msg = unit.afc.error.AFC_error.last_args[0]
        assert "Runout detected on OAMS lane0" in msg
        assert "No runout lane configured" in msg
        assert unit.afc.error.AFC_error.last_kwargs == {"pause": True, "gcmd": gcmd}
        # Nothing else fired, no flags set
        assert not unit.handle_same_fps_reload.called
        assert lane._oams_runout_detected is False
        assert lane._oams_runout_empty is False

    # Handle_runout: branch 2, runout lane doesn't resolve
    def test_runout_with_unresolvable_target_pauses_and_handles(self):
        lane = _lane("lane0", runout_lane="lane_missing")
        unit = _make_unit([lane])

        gcmd = MagicMock()
        handled = unit.handle_runout(lane, gcmd)

        assert handled is True
        assert lane.status == AFCLaneState.NONE
        assert unit.lane_unloaded.calls == [((lane,), {"gcmd": gcmd})]
        assert unit.afc.error.AFC_error.call_count == 1
        assert unit.afc.error.AFC_error.last_args == (
            "Runout on OAMS lane0: runout lane 'lane_missing' not found",)
        assert unit.afc.error.AFC_error.last_kwargs == {"pause": True, "gcmd": gcmd}
        assert not unit.handle_same_fps_reload.called
        assert lane._oams_runout_empty is False

    # Handle_runout: branch 3, same extruder, seamless reload
    def test_same_extruder_runout_does_seamless_reload(self):
        lane = _lane("lane0", extruder="extruder", runout_lane="lane1")
        target = _lane("lane1", extruder="extruder")
        unit = _make_unit([lane, target])

        gcmd = MagicMock()
        handled = unit.handle_runout(lane, gcmd)

        assert handled is True
        assert lane._oams_runout_detected is True   # blocks sensor noise
        assert lane._oams_runout_empty is False     # hardware unload NOT skipped
        assert unit.handle_same_fps_reload.calls == [((lane, target), {"gcmd": gcmd})]
        # No pause path artifacts
        assert not unit.afc.error.AFC_error.called
        assert not unit.lane_not_ready.called
        assert lane.status is None                  # untouched on this branch

    # Handle_runout: branch 4, cross extruder, defer to generic
    def test_cross_extruder_runout_defers_to_generic_infinite_spool(self):
        lane = _lane("lane0", extruder="extruder", runout_lane="lane4")
        target = _lane("lane4", extruder="extruder4")
        unit = _make_unit([lane, target])

        gcmd = MagicMock()
        handled = unit.handle_runout(lane, gcmd)

        assert handled is False                     # generic path takes over
        assert lane._oams_runout_empty is True      # hardware unload will be skipped
        assert lane._oams_runout_detected is False
        assert not unit.handle_same_fps_reload.called
        assert not unit.afc.error.AFC_error.called
        assert not unit.lane_not_ready.called


class TestAfcAMSIsSameExtruder:
    def test_is_same_extruder_matches_case_and_whitespace(self):
        unit = _make_unit()
        a = _lane("a", extruder=" Extruder ")
        b = _lane("b", extruder="extruder")
        assert unit._is_same_extruder(a, b) is True

    def test_is_same_extruder_differs(self):
        unit = _make_unit()
        assert unit._is_same_extruder(_lane("a", extruder="extruder"),
                                      _lane("b", extruder="extruder4")) is False

    def test_is_same_extruder_missing_extruder_obj(self):
        unit = _make_unit()
        a = _lane("a")
        a.extruder_obj = None
        assert unit._is_same_extruder(a, _lane("b")) is False
        b = _lane("b")
        b.extruder_obj = None
        assert unit._is_same_extruder(_lane("a"), b) is False

    def test_is_same_extruder_missing_names(self):
        unit = _make_unit()
        a = _lane("a")
        a.extruder_obj = FakeExtruderObj(name=None)
        assert unit._is_same_extruder(a, _lane("b")) is False
        c = _lane("c")
        c.extruder_obj = FakeExtruderObj(name="")
        assert unit._is_same_extruder(_lane("a"), c) is False


class TestAfcAMSResolveLaneReference:
    def test_resolve_lane_exact_match(self):
        lane = _lane("lane0")
        unit = _make_unit([lane])
        assert unit._resolve_lane_reference("lane0") is lane

    def test_resolve_lane_case_insensitive_fallback(self):
        lane = _lane("Lane0")
        unit = _make_unit([lane])
        assert unit._resolve_lane_reference("lane0") is lane

    def test_resolve_lane_missing_and_empty(self):
        unit = _make_unit()
        assert unit._resolve_lane_reference("nope") is None
        assert unit._resolve_lane_reference(None) is None
        assert unit._resolve_lane_reference("") is None


# _should_block_sensor_for_runout: full condition matrix

def _runout_lane(printing=True, tool_loaded=True,
                 status=AFCLaneState.INFINITE_RUNOUT, detected=True):
    lane = _lane("lane0", tool_loaded=tool_loaded, status=status)
    lane._oams_runout_detected = detected
    return lane, printing


class TestAfcAMSShouldBlockSensorForRunout:
    def test_sensor_block_noop_without_flag(self):
        unit = _make_unit()
        lane, _ = _runout_lane(detected=False)
        assert unit._should_block_sensor_for_runout(lane, True) is False
        assert lane._oams_runout_detected is False

    def test_sensor_block_active_runout_blocks_true_updates(self):
        unit = _make_unit()
        unit.afc.function.printing = True
        lane, _ = _runout_lane()

        assert unit._should_block_sensor_for_runout(lane, True) is True
        assert lane._oams_runout_detected is True  # flag survives while blocking

    def test_sensor_block_tool_unloading_status_also_blocks(self):
        unit = _make_unit()
        unit.afc.function.printing = True
        lane, _ = _runout_lane(status=AFCLaneState.TOOL_UNLOADING)
        assert unit._should_block_sensor_for_runout(lane, True) is True

    def test_sensor_block_false_update_clears_flag(self):
        unit = _make_unit()
        unit.afc.function.printing = True
        lane, _ = _runout_lane()

        assert unit._should_block_sensor_for_runout(lane, False) is False
        assert lane._oams_runout_detected is False

    def test_sensor_block_not_printing_clears_flag(self):
        unit = _make_unit()
        unit.afc.function.printing = False
        lane, _ = _runout_lane()

        assert unit._should_block_sensor_for_runout(lane, True) is False
        assert lane._oams_runout_detected is False

    def test_sensor_block_not_tool_loaded_clears_flag(self):
        unit = _make_unit()
        unit.afc.function.printing = True
        lane, _ = _runout_lane(tool_loaded=False)

        assert unit._should_block_sensor_for_runout(lane, True) is False
        assert lane._oams_runout_detected is False

    def test_sensor_block_wrong_status_clears_flag(self):
        unit = _make_unit()
        unit.afc.function.printing = True
        lane, _ = _runout_lane(status=AFCLaneState.NONE)

        assert unit._should_block_sensor_for_runout(lane, True) is False
        assert lane._oams_runout_detected is False

    def test_sensor_block_exception_treated_as_inactive(self):
        """If the printing check raises, active_runout falls to False and the
        flag clears rather than blocking forever."""
        unit = _make_unit()
        unit.afc.function.raise_on_is_printing = RuntimeError("boom")
        lane, _ = _runout_lane()

        assert unit._should_block_sensor_for_runout(lane, True) is False
        assert lane._oams_runout_detected is False
