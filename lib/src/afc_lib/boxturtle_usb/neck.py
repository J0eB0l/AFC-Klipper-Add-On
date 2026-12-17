# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

"""
The board's TurtleNeck, standing in for an AFC_buffer.
"""

from __future__ import annotations

from typing import Any, Dict, Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from extras.AFC_BoxTurtleUSB import afcBoxTurtleUSB
    from extras.AFC_lane import AFCLane


class TurtleNeck:
    """
    Stands in for an AFC_buffer: the TurtleNeck switches are read by the board, and the board runs
    the feed assist and its clog checks.
    """

    def __init__(self, unit: "afcBoxTurtleUSB") -> None:
        """
        :param unit: The unit whose board reads the TurtleNeck
        """
        self.unit = unit
        self.name = f"{unit.name}_TurtleNeck"
        self.type = "TurtleNeck"
        self.lanes: Dict[str, Any] = {}
        self.advance_pin = None
        self.advance_state = False
        self.trailing_state = False
        self.last_state = "Unknown"
        self.enable = False
        self.current_lane: Optional[AFCLane] = None
        self.fault_detection = True

    def enable_buffer(self, lane: Optional[AFCLane] = None) -> None:
        """
        Turns the assist on for a lane loaded to the toolhead.

        :param lane: Lane now feeding the toolhead, or None for the current lane
        """
        if lane is None:
            lane = self.current_lane
        self.enable = True
        self.current_lane = lane
        if lane is not None:
            self.unit.buffer_changed(lane, True)

    def disable_buffer(self) -> None:
        """
        Called by the lane before an unload.
        """
        lane = self.current_lane
        self.enable = False
        if lane is not None:
            self.unit.buffer_changed(lane, False)

    def set_switch(self, name: str, value: bool) -> None:
        """
        Copies one board switch event.

        :param name: "tn_adv" or "tn_trl"
        :param value: True while the switch is pressed
        """
        if name == "tn_adv":
            self.advance_state = bool(value)
            self.last_state = "Trailing"
        else:
            self.trailing_state = bool(value)
            self.last_state = "Advancing"

    def sync_switches(self, advance: bool, trailing: bool) -> None:
        """
        Copies both switches from a board status (connect, end of a move).

        :param advance: True while the advance switch is pressed
        :param trailing: True while the trailing switch is pressed
        """
        self.advance_state = bool(advance)
        self.trailing_state = bool(trailing)
        if self.advance_state:
            self.last_state = "Trailing"
        elif self.trailing_state:
            self.last_state = "Advancing"

    def buffer_status(self) -> str:
        """
        :return str: The TurtleNeck state like AFC_buffer reports it
        """
        return self.last_state

    def disable_fault_sensitivity(self) -> None:
        """
        Turns the board's clog check off (first layers after a load).
        """
        self.fault_detection = False
        self.unit.send_fault_mm(0.0)

    def restore_fault_sensitivity(self) -> None:
        """
        Turns the board's clog check back on.
        """
        self.fault_detection = True
        self.unit.send_fault_mm(self.unit.assist_fault_mm)

    def update_filament_error_pos(self, *args: Any, **kwargs: Any) -> None:
        """
        The board measures the clog distance itself.

        :param args: Unused
        :param kwargs: Unused
        """
        return

    def enable_advance_latch(self) -> None:
        """
        Not used: the board reads the switch directly.
        """
        return

    def clear_advance_latch(self) -> None:
        """
        Not used: the board reads the switch directly.
        """
        return

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        TurtleNeck state.

        :param eventtime: Klipper event time, unused
        :return dict: TurtleNeck state for the unit's status
        """
        return {"state": self.buffer_status(),
                "advance": self.advance_state,
                "trailing": self.trailing_state,
                "enabled": self.enable,
                "lane": self.current_lane.name if self.current_lane else None,
                "fault_detection": self.fault_detection}
