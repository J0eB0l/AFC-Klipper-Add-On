"""Unit tests for extras/AFC_ACE2_buffer.py."""

from __future__ import annotations

import importlib.util
import sys
from typing import Any, Dict, List, Optional, Tuple

import pytest

import extras.AFC_ACE2_buffer as ace2_buffer_mod
from extras.AFC_ACE2_buffer import (AFCACEBuffer, SlipWatch, decoder_step, read_slot,
                                    signed_decoder, slot_full)
from extras.AFC_buffer import load_config_prefix
from tests.conftest import MockAFC, MockConfig, MockLogger, MockPrinter


def make_buffer(**values: Any) -> AFCACEBuffer:
    """
    :param values: [AFC_buffer] options beyond type: ace
    :return AFCACEBuffer: a buffer built through its real __init__
    """
    printer = MockPrinter(afc=MockAFC())
    config = MockConfig(name="AFC_buffer Ace_Buffer", printer=printer,
                        values={"type": "ace", **values})
    return AFCACEBuffer(config)


class SensorLink:
    """An ACE connection answering the two reads the buffer makes."""

    def __init__(self, sensors: Any, feed: Any, connected: bool = True) -> None:
        self.sensors = sensors
        self.feed = feed
        self.connected = connected
        self.calls: List[Tuple[str, Optional[float]]] = []

    def get_sensor_state(self, timeout: float = 3.0) -> Any:
        self.calls.append(("get_sensor_state", timeout))
        if isinstance(self.sensors, Exception):
            raise self.sensors
        return self.sensors

    def send_command(self, method: str, timeout: float = 3.0) -> Any:
        self.calls.append((method, timeout))
        return self.feed


class SlotUnit:
    """An ACE unit with a slot per lane name and a cached sensor read."""

    def __init__(self, slots: Dict[str, int], cached: Optional[Dict[str, Any]] = None,
                 ace: Any = None) -> None:
        self.slots = slots
        self._cached_sensor_state = cached or {}
        self._ace = ace

    def _get_slot(self, name: str) -> int:
        return self.slots[name]


class BufExtruder:
    """An extruder as the buffer reads it."""

    def __init__(self) -> None:
        self.lane_loaded: Optional[str] = None


class BufLane:
    """A lane as the buffer reads it."""

    def __init__(self, name: str, unit: Any) -> None:
        self.name = name
        self.unit_obj = unit
        self.extruder_stepper = None
        self.extruder_obj = BufExtruder()
        self.tool_loaded = False


# slot 0 at rest, slot 1 pulled back, slot 2 pressed forward onto the shared full switch
SENSORS = {"slot_sensors": [{"buf_rst": True, "buf_back": False},
                            {"buf_rst": False, "buf_back": True},
                            {"buf_rst": False, "buf_back": False},
                            {"buf_rst": True, "buf_back": False}],
           "buf_feed": True}


class TestModuleImport:
    def test_a_missing_afc_buffer_is_a_config_error(self, monkeypatch):
        # Load a second copy of the module with AFC_buffer unimportable.
        monkeypatch.setitem(sys.modules, "extras.AFC_buffer", None)
        spec = importlib.util.spec_from_file_location("ace2_buffer_copy",
                                                      ace2_buffer_mod.__file__)
        module = importlib.util.module_from_spec(spec)
        with pytest.raises(Exception) as raised:
            spec.loader.exec_module(module)
        assert type(raised.value).__name__ == "Error"
        assert str(raised.value).startswith(
            "Error when trying to import AFC_buffer.AFCBuffer\nTraceback")


class TestSignedDecoder:
    def test_unwraps_a_backwards_count(self):
        assert signed_decoder(18446744073709549711) == -1905

    def test_a_forward_count_is_kept(self):
        assert signed_decoder(1843) == 1843

    def test_the_sign_bit_alone_is_the_most_negative_count(self):
        assert signed_decoder("9223372036854775808") == -9223372036854775808


class TestDecoderStep:
    def test_decoder_step(self):
        assert decoder_step(None, 40) == 0.0
        assert decoder_step(20, 45) == 25.0
        # a new push counts from zero again
        assert decoder_step(25, 6) == 6.0

    def test_a_new_push_counting_backwards_is_no_step(self):
        assert decoder_step(25, -3) == 0.0


class TestSlotFull:
    def test_slot_full_needs_the_slots_own_buffer_pressed_forward(self):
        assert slot_full(SENSORS, 2) is True
        # at rest or pulled back: another slot holds the shared switch
        assert slot_full(SENSORS, 0) is False
        assert slot_full(SENSORS, 1) is False
        assert slot_full(dict(SENSORS, buf_feed=False), 2) is False
        assert slot_full(SENSORS, 4) is False
        assert slot_full({"buf_feed": True}, 0) is False


class TestReadSlot:
    def test_read_slot(self):
        link = SensorLink(SENSORS, {"feed_info": [{}, {"decoder": 18446744073709551613,
                                                       "length": 5}]})
        unit = SlotUnit({}, ace=link)

        assert read_slot(unit, 1) == {"full": False, "rest": False, "back": True,
                                      "decoder": -3, "length": 5.0}
        assert link.calls == [("get_sensor_state", 0.5), ("get_feed_info", 0.5)]

    def test_read_slot_reads_full_only_for_the_slot_pressed_forward(self):
        link = SensorLink(SENSORS, {"feed_info": [{"decoder": 4}, {}, {"decoder": 7}]})
        unit = SlotUnit({}, ace=link)

        # A slot the unit gives no length for reads 0.
        assert read_slot(unit, 2) == {"full": True, "rest": False, "back": False,
                                      "decoder": 7, "length": 0.0}
        assert read_slot(unit, 0) == {"full": False, "rest": True, "back": False,
                                      "decoder": 4, "length": 0.0}

    def test_read_slot_ignores_an_encoder_count_past_the_motor(self):
        # The first read of a feed assist once came back with the motor at 0
        # and the encoder at 80883mm.
        link = SensorLink(SENSORS, {"feed_info": [{"steps": 6, "decoder": 80883}]})
        unit = SlotUnit({}, ace=link)
        unit.name = "Ace2_1"
        unit.logger = MockLogger()

        assert read_slot(unit, 0) is None
        assert unit.logger.messages == [
            ("debug", "ACE Ace2_1: slot 0 encoder read 80883mm with the motor at 0mm, ignored")]

    def test_read_slot_keeps_a_count_within_the_lead_of_the_motor(self):
        link = SensorLink(SENSORS, {"feed_info": [{"length": 30, "decoder": 50},
                                                  {"length": 1000, "decoder": -1020}]})
        unit = SlotUnit({}, ace=link)

        assert read_slot(unit, 0)["decoder"] == 50
        assert read_slot(unit, 1)["decoder"] == -1020

    def test_read_slot_failures_read_none(self):
        assert read_slot(SlotUnit({}), 0) is None
        assert read_slot(SlotUnit({}, ace=SensorLink(SENSORS, {}, connected=False)), 0) is None
        assert read_slot(SlotUnit({}, ace=SensorLink(RuntimeError("x"), {})), 0) is None


class TestSlipWatchInit:
    def test_starts_with_no_reads(self):
        assert SlipWatch()._reads == []


class TestSlipWatchUpdate:
    @staticmethod
    def run(*reads: Tuple[float, float]) -> Tuple[SlipWatch, List[bool]]:
        """
        :param reads: (motor count, encoder count) per read
        :return tuple: the watch and what it said for each read
        """
        watch = SlipWatch()
        return watch, [watch.update(length, decoder) for length, decoder in reads]

    def test_first_read_has_nothing_to_compare(self):
        watch, said = self.run((40.0, 0.0))

        assert said == [False]
        assert watch._reads == [(40.0, 0.0)]

    def test_encoder_following_the_motor_is_not_slipping(self):
        watch, said = self.run((0.0, 0.0), (8.0, 8.0), (16.0, 15.0), (24.0, 23.0))

        assert said == [False, False, False, False]
        # Only the read it compares the next one against is kept.
        assert watch._reads == [(16.0, 15.0), (24.0, 23.0)]

    def test_encoder_counting_under_half_of_the_feed_is_slipping(self):
        watch, said = self.run((100.0, 96.0), (108.0, 104.0), (116.0, 107.0))

        assert said == [False, False, True]

    def test_encoder_counting_half_of_the_feed_is_not_slipping(self):
        watch, said = self.run((100.0, 96.0), (108.0, 100.0))

        assert said == [False, False]

    def test_too_little_motor_travel_says_nothing(self):
        # 5mm of motor with the encoder stopped, then the sixth.
        watch, said = self.run((0.0, 0.0), (5.0, 0.0), (6.0, 0.0))

        assert said == [False, False, True]
        assert watch._reads == [(0.0, 0.0), (5.0, 0.0), (6.0, 0.0)]

    def test_slow_motor_is_judged_over_several_reads(self):
        watch, said = self.run((0.0, 0.0), (2.0, 2.0), (4.0, 4.0), (6.0, 6.0), (8.0, 8.0),
                               (10.0, 8.0), (12.0, 8.0), (14.0, 8.0))

        # At 10mm the read 6mm back is the one at 4mm, with 4mm counted since:
        # at 12mm it is the one at 6mm, with 2mm counted.
        assert said == [False, False, False, False, False, False, True, True]
        assert watch._reads == [(8.0, 8.0), (10.0, 8.0), (12.0, 8.0), (14.0, 8.0)]

    def test_motor_standing_still_is_not_slipping(self):
        watch, said = self.run((100.0, 96.0), (108.0, 96.0), (108.0, 96.0))

        assert said == [False, True, False]
        assert watch._reads == [(100.0, 96.0), (108.0, 96.0)]

    def test_count_starting_over_drops_the_earlier_reads(self):
        watch, said = self.run((60.0, 58.0), (68.0, 66.0), (2.0, 2.0), (10.0, 2.0))

        assert said == [False, False, False, True]
        assert watch._reads == [(2.0, 2.0), (10.0, 2.0)]


class TestAFCACEBufferInit:
    def test_load_config_prefix_builds_it(self):
        printer = MockPrinter(afc=MockAFC())
        config = MockConfig(name="AFC_buffer Ace_Buffer", printer=printer,
                            values={"type": "ace"})

        buf = load_config_prefix(config)

        assert isinstance(buf, AFCACEBuffer)
        assert buf.type == "ace"
        assert printer.lookup_object("AFC").buffers["Ace_Buffer"] is buf

    def test_defaults(self):
        buf = make_buffer()

        assert (buf.approach_length, buf.poll_interval, buf.still_seconds, buf.still_eps_mm,
                buf.stall_seconds, buf.max_extra_length, buf.arrival_timeout,
                buf.engage_extra_seconds, buf.engage_push_length, buf.engage_retries) == (
            100.0, 0.1, 0.3, 1.0, 3.0, 150.0, 30.0, 2.0, 50.0, 3)
        assert buf.advance_state is False
        assert buf.arrival_mm is None

    def test_options_from_the_config(self):
        buf = make_buffer(approach_length=60.0, poll_interval=0.2, still_seconds=0.5,
                          still_eps_mm=2.0, stall_seconds=4.0, max_extra_length=80.0,
                          arrival_timeout=20.0, engage_extra_seconds=1.0,
                          engage_push_length=30.0, engage_retries=1)

        assert (buf.approach_length, buf.poll_interval, buf.still_seconds, buf.still_eps_mm,
                buf.stall_seconds, buf.max_extra_length, buf.arrival_timeout,
                buf.engage_extra_seconds, buf.engage_push_length, buf.engage_retries) == (
            60.0, 0.2, 0.5, 2.0, 4.0, 80.0, 20.0, 1.0, 30.0, 1)


class TestAFCACEBufferAdvanceState:
    def test_a_lane_recorded_in_its_toolhead_reads_arrived(self):
        buf = make_buffer()
        lane = BufLane("lane0", SlotUnit({"lane0": 0}))
        other = BufLane("lane1", SlotUnit({"lane1": 1}))
        buf.lanes = {"lane0": lane}
        other.tool_loaded = True
        other.extruder_obj.lane_loaded = "lane1"
        assert buf.advance_state is False

        lane.tool_loaded = True
        assert buf.advance_state is False

        lane.extruder_obj.lane_loaded = "lane0"
        assert buf.advance_state is True

    def test_its_toolhead_naming_it_without_tool_loaded_is_not_arrived(self):
        buf = make_buffer()
        lane = BufLane("lane0", SlotUnit({"lane0": 0}))
        lane.extruder_obj.lane_loaded = "lane0"
        buf.lanes = {"lane0": lane}

        assert buf.advance_state is False

    def test_a_confirmed_arrival_reads_arrived(self):
        buf = make_buffer()
        buf._arrived = True

        assert buf.advance_state is True

    def test_the_setter_stores_a_bool(self):
        buf = make_buffer()

        buf.advance_state = 1
        assert buf._arrived is True

        buf.advance_state = 0
        assert buf._arrived is False

    def test_enable_buffer_keeps_the_latch(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0})
        lane = BufLane("lane0", unit)

        buf.mark_arrival(lane, unit, 0, 45.0)
        buf.enable_buffer(lane)
        assert buf.advance_state is True


class TestAFCACEBufferTrailingState:
    def test_trailing_until_the_buffer_reads_full(self):
        buf = make_buffer()
        unit = SlotUnit({"lane2": 2}, cached=SENSORS)
        buf.lanes = {"lane2": BufLane("lane2", unit)}
        assert buf.trailing_state is False

        unit._cached_sensor_state = dict(SENSORS, buf_feed=False)
        assert buf.trailing_state is True

    def test_trailing_while_another_slot_holds_the_full_switch(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0}, cached=SENSORS)
        buf.lanes = {"lane0": BufLane("lane0", unit)}

        assert buf.trailing_state is True

    def test_trailing_with_no_sensor_read(self):
        buf = make_buffer()
        buf.lanes = {"lane0": BufLane("lane0", SlotUnit({"lane0": 0}))}

        assert buf.trailing_state is True

    def test_the_setter_is_ignored(self):
        buf = make_buffer()
        unit = SlotUnit({"lane2": 2}, cached=SENSORS)
        buf.lanes = {"lane2": BufLane("lane2", unit)}

        buf.trailing_state = True
        assert buf.trailing_state is False


class TestAFCACEBufferLastState:
    def test_state_name_for_the_gui(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0, "lane1": 1, "lane2": 2})
        buf.lanes = {"lane0": BufLane("lane0", unit)}
        assert buf.last_state == "Unknown"
        assert buf.get_status()["state"] == "Unknown"

        unit._cached_sensor_state = SENSORS
        # at rest: the shared full switch belongs to another slot
        assert buf.last_state == "Neutral"
        assert buf.get_status()["state"] == "Neutral"

        buf.lanes = {"lane2": BufLane("lane2", unit)}
        assert buf.last_state == "Trailing"

        unit._cached_sensor_state = dict(SENSORS, buf_feed=False)
        assert buf.last_state == "Neutral"

        buf.lanes = {"lane1": BufLane("lane1", unit)}
        assert buf.last_state == "Advancing"

    def test_a_slot_the_read_has_no_entry_for_is_skipped(self):
        buf = make_buffer()
        unit = SlotUnit({"lane9": 9, "lane2": 2}, cached=SENSORS)
        buf.lanes = {"lane9": BufLane("lane9", unit), "lane2": BufLane("lane2", unit)}

        assert buf.last_state == "Trailing"

    def test_the_setter_is_ignored(self):
        buf = make_buffer()
        unit = SlotUnit({"lane1": 1}, cached=SENSORS)
        buf.lanes = {"lane1": BufLane("lane1", unit)}

        buf.last_state = "Trailing"
        assert buf.last_state == "Advancing"


class TestAFCACEBufferLaneSlots:
    def test_lanes_off_an_ace_or_without_a_slot_are_left_out(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0})
        buf.lanes = {"lane0": BufLane("lane0", unit),
                     "lane1": BufLane("lane1", object()),
                     "lane2": BufLane("lane2", unit)}

        assert buf._lane_slots() == [(unit, 0)]


class TestAFCACEBufferEnableAdvanceLatch:
    def test_arrival_latches_until_the_next_load(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0})
        lane = BufLane("lane0", unit)

        buf.mark_arrival(lane, unit, 0, 45.0)
        assert buf.advance_state is True
        assert buf.arrival_mm == 45.0

        buf.enable_advance_latch()
        assert buf.advance_state is False
        assert buf.arrival_mm is None


class TestAFCACEBufferClearAdvanceLatch:
    def test_drops_the_latch_and_keeps_the_arrival_length(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0})

        buf.mark_arrival(BufLane("lane0", unit), unit, 0, 45.0)
        buf.clear_advance_latch()
        assert buf.advance_state is False
        assert buf.arrival_mm == 45.0


class TestAFCACEBufferMarkArrival:
    def test_records_the_arrival_and_its_length(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0})

        buf.mark_arrival(BufLane("lane0", unit), unit, 0, 38.5)
        assert buf._arrived is True
        assert buf.arrival_mm == 38.5


class TestAFCACEBufferDisableBuffer:
    def test_drops_the_latch(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0})
        lane = BufLane("lane0", unit)
        buf.enable_buffer(lane)
        buf.logger.messages.clear()

        buf.mark_arrival(lane, unit, 0, 45.0)
        buf.disable_buffer()
        assert buf.advance_state is False
        assert buf.enable is False
        assert buf.current_lane is None
        assert buf.logger.messages == [("debug", "Ace_Buffer buffer disabled for lane0"),
                                       ("debug", "Buffer multiplier reset")]


class TestAFCACEBufferGetStatus:
    def test_status_carries_the_arrival(self):
        buf = make_buffer()
        unit = SlotUnit({"lane0": 0})

        buf.mark_arrival(BufLane("lane0", unit), unit, 0, 45.0)
        status = buf.get_status()

        assert (status["arrived"], status["arrival_mm"]) == (True, 45.0)

    def test_status_before_an_arrival(self):
        status = make_buffer().get_status()

        assert (status["arrived"], status["arrival_mm"]) == (False, None)
