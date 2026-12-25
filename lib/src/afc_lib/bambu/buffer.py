# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The Bambu AMS buffer.

from __future__ import annotations

import traceback

from configparser import Error as error

from typing import TYPE_CHECKING, Any, Dict, List, Optional, Union

if TYPE_CHECKING:
    from configfile import ConfigWrapper

try: from extras.AFC_buffer import AFCFPSBuffer
except:
    error_str = f"Error when trying to import AFC_buffer.AFCFPSBuffer\n{traceback.format_exc()}"
    raise error(error_str)
try: from extras.AFC_lane import AFCLaneState
except:
    error_str = f"Error when trying to import AFC_lane.AFCLaneState\n{traceback.format_exc()}"
    raise error(error_str)


class AFCBambuBuffer(AFCFPSBuffer):
    """
    Bambu AMS buffer used as a toolhead load sensor: filament has arrived when the buffer is
    compressed and the AMS odometer moved and then stopped.
    """

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Initialize the Bambu buffer from its config section.

        :param config: the section: everything AFCFPSBuffer takes, plus the gate's own options
        """
        super().__init__(config)
        # A sample moving less than this is "still".
        self.odom_eps_mm: float = config.getfloat("odom_eps_mm", 3.0, minval=0.1)
        # 0.5 s is two 250 ms odometer frames.
        self.odom_still_seconds: float = config.getfloat("odom_still_seconds", 0.5, minval=0.0)
        # Refuse a load while no Bambu unit is on this buffer, not judge it on pressure alone.
        self.odom_required: bool = config.getboolean("odom_required", False)
        # Seconds at or below low_point before a latched load counts as run out.
        self.unload_confirm_seconds: float = config.getfloat("unload_confirm_seconds",
                                                             2.0, minval=0.0)
        # A movement older than this no longer counts toward an arrival.
        self.odom_move_ttl_seconds: float = config.getfloat("odom_move_ttl_seconds",
                                                            5.0, minval=0.0)

        # How long after PREP a buffer without a unit refuses, while the chain claims its units.
        self.odom_bind_grace_seconds: float = config.getfloat("odom_bind_grace_seconds",
                                                              10.0, minval=0.0)
        # Covers a restart with filament loaded, which the arrival detector cannot see.
        self.resting_load_seconds: float = config.getfloat("resting_load_seconds", 3.0, minval=0.0)
        self.record_check_seconds: float = config.getfloat("record_check_seconds", 60.0, minval=0.0)

        self._odom_prev: Dict[str, float] = {}
        self._first_sample_t: Optional[float] = None
        self._prep_seen_t: Optional[float] = None
        self._last_move_t: Optional[float] = None
        self._now_t: float = 0.0
        self._tension_since: Optional[float] = None
        self._compressed_since: Optional[float] = None
        self._record_checked: bool = False
        self._odom_moved: bool = False
        self._gate_latched: bool = False
        self._odom_warned: bool = False

    def _bound_units(self) -> List[Any]:
        """
        The Bambu units with a lane on this buffer. A toolhead that reads this buffer brings the
        lanes of its other unit types along, which have no odometer.

        :return list: the units, possibly empty
        """
        units: List[Any] = []
        for lane in self.lanes.values():
            if (lane.unit_obj not in units
                and hasattr(lane.unit_obj, "_odom_now_mm")):
                units.append(lane.unit_obj)
        return units

    def rebind(self) -> None:
        """
        Start the odometer history over after a unit took or left this buffer, so a unit that left
        decides nothing here.
        """
        self._odom_prev = {}
        self._last_move_t = None
        self._odom_moved = False

    def _update_odom(self) -> None:
        """
        Fold this sample's odometer readings into the stillness run.
        """
        moved = False
        read = False
        for unit in self._bound_units():
            now_mm = unit._odom_now_mm()
            if now_mm is None:
                continue
            read = True
            prev = self._odom_prev.get(unit.name)
            self._odom_prev[unit.name] = now_mm
            if (prev is not None
                and abs(now_mm - prev) >= self.odom_eps_mm):
                moved = True
        if moved:
            self._odom_moved = True
            self._last_move_t = self._now_t
        elif (read
              and self._last_move_t is not None
              and self._now_t - self._last_move_t > self.odom_move_ttl_seconds):
            self._odom_moved = False

    def _sample_time(self, read_time: Union[float, list], read_value: Optional[float]) -> float:
        """
        The time a sample belongs to, however it was delivered.

        :param read_time: a time, a list of (time, value) samples, or the reading itself
        :param read_value: the reading when ``read_time`` really is a time
        :return float: the sample's time
        """
        if isinstance(read_time, list):
            if read_time:
                return read_time[-1][0]
        elif read_value is not None:
            return read_time
        return self.reactor.monotonic()

    def _odom_still_for(self) -> float:
        """
        Seconds since any bound unit's odometer last moved.

        :return float: the gap, or 0.0 before any movement has been seen
        """
        if self._last_move_t is None:
            return 0.0
        return max(0.0, self._now_t - self._last_move_t)

    def _odom_confirms(self) -> bool:
        """
        Whether the odometer agrees the filament has stopped at the gears.

        :return bool: True when it has moved and then gone still. With no Bambu unit on this buffer
        there is none to ask: True then too, unless ``odom_required`` is set or the chain may still
        be claiming its units
        """
        if self._bound_units():
            return (self._odom_moved
                    and self._odom_still_for() >= self.odom_still_seconds)
        return (not self.odom_required
                and self._prep_seen_t is not None
                and self._now_t - self._prep_seen_t >= self.odom_bind_grace_seconds)

    def _reset_gate(self) -> None:
        """
        Forget the odometer history and the latch so the next load starts clean.
        """
        self.rebind()
        self._gate_latched = False
        self._tension_since = None
        self._compressed_since = None

    def _adc_callback(self, read_time: Union[float, list],
                      read_value: Optional[float] = None) -> None:
        """
        Update pressure as an FPS buffer does, then apply the odometer gate.

        :param read_time: a time, a list of (time, value) samples, or the reading itself
        :param read_value: the 0..1 reading when ``read_time`` is a time
        """
        self._now_t = self._sample_time(read_time, read_value)
        if self._first_sample_t is None:
            self._first_sample_t = self._now_t
        if (self._prep_seen_t is None
            and self.afc.prep_done):
            self._prep_seen_t = self._now_t
        super()._adc_callback(read_time, read_value)
        self._update_odom()
        self._adopt_recorded_load()
        # Track compression from the pressure itself, not from advance_state, which the gate clears
        # further down.
        if self.smoothed_fps > self.set_point + self.deadband / 2.0:
            if self._compressed_since is None:
                self._compressed_since = self._now_t
        else:
            self._compressed_since = None
        if self._gate_latched:
            self._hold_latched()
        elif self.advance_state:
            self._judge_load()

    def _judge_load(self) -> None:
        """
        Take a compressed buffer for a load, or clear it when the filament has not arrived.
        """
        arrived = self._odom_confirms()
        if (not arrived
            and not self._resting_load()):
            # Clear the FPS latch too, or the next tick latches again off the pressure alone.
            self.advance_state = False
            self._advance_latched = False
            return
        # Latch: the odometer is frozen for the whole print, so testing it again would drop the
        # sensor mid-print.
        self._gate_latched = True
        self._log_detection(resting=not arrived)
        if (not self._odom_warned
            and not self._bound_units()):
            self._odom_warned = True
            self.logger.warning(f"{self.name}: no Bambu unit on this buffer reports an "
                                f"odometer, so this load was judged on buffer pressure "
                                f"alone. Bowden friction can read as filament that way. "
                                f"Set odom_required: True to refuse instead.")

    def _adopt_recorded_load(self) -> None:
        """
        Believe AFC's own record that a lane on this buffer is tool-loaded.
        """
        if (self._record_checked
            or self._gate_latched):
            return
        names = ", ".join(lane.name for lane in self.lanes.values() if lane.tool_loaded)
        if not names:
            # The record is restored seconds after the lanes bind, so keep asking until
            # record_check_seconds has passed.
            self._record_checked = (self._now_t - self._first_sample_t
                                    >= self.record_check_seconds)
            return
        self._record_checked = True
        # The smoothed value may still be converging, so the raw reading counts too.
        reading = min(self.fps_value, self.smoothed_fps)
        if reading <= self.low_point:
            self.logger.warning(f"{self.name}: AFC records {names} loaded to the toolhead, "
                                f"but the buffer is at max tension ({reading:.2f}), which is "
                                f"what an empty path reads like. Not adopting it -- the next "
                                f"load will settle this.")
            return
        self._gate_latched = True
        self.logger.debug(f"{self.name}: adopting {names} as loaded at the toolhead from "
                          f"AFC's own record, buffer agreeing at {reading:.2f}")

    def _resting_load(self) -> bool:
        """
        Whether a still, steadily compressed buffer means filament is held at the gears that this
        gate never saw arrive.

        :return bool: True when the resting state should be adopted
        """
        if (self._compressed_since is None
            or self._now_t - self._compressed_since < self.resting_load_seconds
            or self._unloading()):
            return False
        return (self._last_move_t is None
                or self._now_t - self._last_move_t >= self.resting_load_seconds)

    def _unloading(self) -> bool:
        """
        Whether a lane on this buffer is in the middle of a tool unload.

        :return bool: True while any lane reports Tool Unloading
        """
        return any(lane.status == AFCLaneState.TOOL_UNLOADING for lane in self.lanes.values())

    def _log_detection(self, resting: bool) -> None:
        """
        Record the instant the gate called a load, with what decided it.

        :param resting: True when a resting compressed buffer decided it, not the odometer
        """
        odoms = ", ".join(f"{unit.name}={self._odom_prev.get(unit.name, float('nan')):.1f}mm"
                          for unit in self._bound_units())
        how = f"odometer still for {self._odom_still_for():.2f}s"
        if resting:
            how = (f"filament already at the gears (resting, compressed for "
                   f"{self._now_t - self._compressed_since:.1f}s)")
        self.logger.debug(f"{self.name}: load detected at {self._now_t:.2f} -- "
                          f"fps {self.fps_value:.2f} (smoothed {self.smoothed_fps:.2f}), "
                          f"{how} [{odoms}]")

    def _hold_latched(self) -> None:
        """
        Keep a confirmed load reported while the buffer swings under a print.
        """
        if self.smoothed_fps <= self.low_point:
            if self._tension_since is None:
                self._tension_since = self._now_t
        else:
            self._tension_since = None
        if (self._tension_since is not None
            and self._now_t - self._tension_since >= self.unload_confirm_seconds):
            held = self._now_t - self._tension_since
            self.logger.debug(f"{self.name}: buffer has been at max tension for "
                              f"{held:.1f}s, releasing the load latch")
            self._reset_gate()
            return
        self.advance_state = True

    @property
    def buffer_triggered(self) -> bool:
        """
        True when the buffer is compressed AND the odometer confirms arrival.

        :return bool: whether filament is at the toolhead
        """
        return (super().buffer_triggered
                and (self._gate_latched
                     or self._odom_confirms()))

    def disable_buffer(self) -> None:
        """
        Disable the buffer and reset the odometer gate, for the next load. The inherited
        enable_buffer runs right after an arrival, so it is no place to reset it.
        """
        self._reset_gate()
        super().disable_buffer()

    def get_status(self, eventtime: Optional[float] = None) -> dict:
        """
        Publish the gate alongside the usual FPS fields.

        :param eventtime: reactor time (unused)
        :return dict: status for Moonraker/Mainsail
        """
        response = super().get_status(eventtime)
        response["odom_still_s"] = round(self._odom_still_for(), 2)
        response["odom_moved"] = self._odom_moved
        response["odom_confirms"] = self._odom_confirms()
        response["load_latched"] = self._gate_latched
        response["tension_s"] = (0.0 if self._tension_since is None
                                 else round(self._now_t - self._tension_since, 2))
        response["load_detected"] = self.buffer_triggered
        response["advance_state"] = self.advance_state
        return response
