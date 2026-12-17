# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

"""
A lane's drive on the board, where a Klipper stepper would be.
"""

from __future__ import annotations

from typing import Any, Callable, Dict, Optional, TYPE_CHECKING


if TYPE_CHECKING:
    from extras.AFC_BoxTurtleUSB import afcBoxTurtleUSB
    from afc_lib.utils import AFCGcmd
    from extras.AFC_lane import AFCLane


class TurtleRotation:
    """
    What an AFC_buffer reads from a lane's extruder_stepper: the rotation distance with its
    multiplier applied.
    """

    def __init__(self, drive: "TurtleDrive") -> None:
        """
        :param drive: The lane's TurtleDrive
        """
        self.drive = drive
        self.stepper = self

    def get_rotation_distance(self) -> tuple:
        """
        :return tuple: (rotation distance / multiplier, steps per rotation)
        """
        unit = self.drive.unit
        s = unit.lane_settings.get(self.drive.name, {})
        base = s.get('rotation_distance', unit.rotation_distance)
        steps = s.get('microsteps', unit.microsteps) * unit.full_steps
        multiplier = self.drive.multiplier or 1.0
        return base / multiplier, steps


class TurtleDrive:
    """
    Stands in for a lane's Klipper drive stepper.
    """

    def __init__(self, unit: "afcBoxTurtleUSB", lane: AFCLane) -> None:
        """
        :param unit: The unit whose board drives this lane
        :param lane: The lane
        """
        self.unit = unit
        self.lane = lane
        self.name = lane.name
        self.extruder_stepper = None
        # AFC's software tool_start endstop has no stepper to attach to.
        self._endstops: Dict[str, Any] = {"tool_start": None}
        # The checks a move can home to, by endstop key (see add_polled_endstop).
        self.polled: Dict[str, Callable[[], bool]] = {}
        self.assist_move = lane.assist_move
        self.multiplier = 1.0
        self.rotation = TurtleRotation(self)

    def move(self, distance: float, speed: float, accel: float,
             assist_active: bool = False, *, gcmd: AFCGcmd) -> None:
        """
        A plain lane move.

        :param distance: mm, + toward the toolhead
        :param speed: mm/s
        :param accel: mm/s^2
        :param assist_active: Run the espooler like AFC does on long moves
        :param gcmd: Command context errors are reported through
        """
        self.unit.fw_move(self.lane, distance, speed, accel, assist_active, gcmd=gcmd)

    def home_to(self, endstop_spec: Optional[str], distance: float, speed: float, accel: float,
                triggered: bool = True, check_trigger: bool = True,
                assist_active: bool = True, *, gcmd: AFCGcmd) -> tuple:
        """
        Moves until a switch reaches a state, like AFC_stepper.home_to.

        :param endstop_spec: AFC endstop name (load, hub, buffer, tool...)
        :param distance: Most to move, mm
        :param speed: mm/s
        :param accel: mm/s^2
        :param triggered: Stop when the switch triggers (False: when it clears)
        :param check_trigger: A move that never reaches the state fails
        :param assist_active: Run the espooler
        :param gcmd: Command context errors are reported through
        :return tuple: (homed, distance moved, error)
        """
        return self.unit.fw_home(self.lane, endstop_spec, distance, speed, accel,
                                 triggered, check_trigger, assist_active, gcmd=gcmd)

    def add_polled_endstop(self, key: str, trigger_func: Callable[[], bool]) -> None:
        """
        Like AFC_stepper.add_polled_endstop: a move homed to `key` ends once `trigger_func`
        returns True.

        :param key: Endstop key to pass to `home_to`
        :param trigger_func: Callable returning True when the move should end
        """
        self.polled[key] = trigger_func

    def do_enable(self, enable: bool) -> None:
        """
        :param enable: Driver on or off (off is ignored while the lane runs)
        """
        self.unit.link.send("enable", lane=self.lane.index, on=bool(enable))

    def sync_to_extruder(self, update_current: bool = True, *,
                         th_extruder_name: Optional[str] = None,
                         gcmd: AFCGcmd) -> None:
        """
        The lane follows the extruder: TurtleNeck assist when the buffer is on, plain position
        following otherwise.

        :param update_current: Switch to print current
        :param th_extruder_name: Unused, the lane's extruder is used
        :param gcmd: Command context
        """
        if update_current:
            self.set_print_current(gcmd)
        self.unit.set_sync(self.lane, True)

    def unsync_to_extruder(self, update_current: bool = True, *,
                           gcmd: AFCGcmd) -> None:
        """
        :param update_current: Switch back to load current
        :param gcmd: Command context
        """
        self.unit.set_sync(self.lane, False)
        if update_current:
            self.set_load_current(gcmd)

    def set_load_current(self, gcmd: AFCGcmd) -> None:
        """
        Load current is run_current.

        :param gcmd: Unused, the board sets the current
        """
        self.unit.set_current(self.lane, False)

    def set_print_current(self, gcmd: AFCGcmd) -> None:
        """
        Print current is print_current, when set.

        :param gcmd: Unused, the board sets the current
        """
        self.unit.set_current(self.lane, True)

    def update_rotation_distance(self, multiplier: float) -> None:
        """
        An external buffer's multiplier (>1 feeds more).

        :param multiplier: Rotation distance multiplier
        """
        self.multiplier = float(multiplier) if multiplier else 1.0

    def get_current_rotation_distance(self) -> float:
        """
        The rotation distance in use, with an external buffer's multiplier applied.

        :return float: rotation distance / multiplier
        """
        return self.rotation.get_rotation_distance()[0]

    def set_current_rotation_distance(self, rotation_distance: float) -> None:
        """
        Put back a rotation distance `get_current_rotation_distance` returned, as the
        multiplier that gives it.

        :param rotation_distance: the rotation distance to restore
        """
        base = self.get_current_rotation_distance() * (self.multiplier or 1.0)
        self.multiplier = base / rotation_distance if rotation_distance else 1.0
