# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""
Every unit of one type with ``rfid: True`` has a reader coordinator of its own. The hub is what
they share: the printer object named for the type (``AFC_BoxTurtle_rfid``...), which the web UIs
and the display read, and the g-code commands, which Klipper takes once and the hub passes to the
unit a command names.
"""
from __future__ import annotations

from typing import Any, Callable, Dict, List, Optional, Tuple

#: Commands that run on every unit when none is named.
EVERY_UNIT = frozenset({"AFC_BT_RFID_STATUS"})


class RfidHub:
    """
    The printer object for one unit type's readers, and the router of their commands.

    :param printer: the Klipper printer
    :param name: the object name, such as ``AFC_BoxTurtle_rfid``
    :param kind: the unit type as a person reads it, such as ``BoxTurtle``
    """

    def __init__(self, printer: Any, name: str, kind: str) -> None:
        """
        Start with no members and no commands taken.

        :param printer: the Klipper printer
        :param name: the object name, such as ``AFC_BoxTurtle_rfid``
        :param kind: the unit type as a person reads it, such as ``BoxTurtle``
        """
        self.printer = printer
        self.name = name
        self.kind = kind
        #: (coordinator, unit) for each unit with RFID on, in config order.
        self.members: List[Tuple[Any, Any]] = []
        self._commands: Dict[str, List[Callable[[Any], None]]] = {}
        self._gcode: Any = None

    def add(self, coordinator: Any, unit: Any) -> None:
        """
        :param coordinator: a unit's reader coordinator
        :param unit: the unit it reads for
        """
        self.members.append((coordinator, unit))

    def register_command(self, command: str, func: Callable[[Any], None],
                         desc: Optional[str] = None) -> None:
        """
        Take a coordinator's command, as gcode.register_command does: the first unit's registers it
        with Klipper, and later units' join it.

        :param command: the command name
        :param func: the coordinator's bound handler
        :param desc: the command's help text
        """
        handlers = self._commands.setdefault(command, [])
        handlers.append(func)
        if len(handlers) > 1:
            return
        if self._gcode is None:
            self._gcode = self.printer.lookup_object("gcode")
        self._gcode.register_command(command, lambda gcmd, c=command: self._run(c, gcmd),
                                     desc=desc)

    def _unit_name(self, func: Callable[[Any], None]) -> str:
        """
        :param func: a coordinator's bound handler
        :return str: the name of the unit that coordinator reads for
        """
        owner = getattr(func, "__self__", None)
        for coordinator, unit in self.members:
            if coordinator is owner:
                return str(getattr(unit, "name", ""))
        return ""

    def _serves(self, func: Callable[[Any], None], lane: str) -> bool:
        """
        :param func: a coordinator's bound handler
        :param lane: a lane name
        :return bool: whether that coordinator's unit has the lane
        """
        owner = getattr(func, "__self__", None)
        for coordinator, unit in self.members:
            if coordinator is owner:
                return lane in (getattr(unit, "lanes", None) or {})
        return False

    def _run(self, command: str, gcmd: Any) -> None:
        """
        Pass a command to the unit it names: by LANE=, else by UNIT=, else the only unit.

        :param command: the command name
        :param gcmd: the command
        """
        handlers = self._commands[command]
        lane = gcmd.get("LANE", None)
        unit = gcmd.get("UNIT", None)
        if lane:
            chosen = [h for h in handlers if self._serves(h, lane)]
            if not chosen:
                error_str = f"{command}: {lane} is not a lane of a {self.kind} with rfid: True"
                raise gcmd.error(error_str)
        elif unit:
            chosen = [h for h in handlers if self._unit_name(h) == unit]
            if not chosen:
                error_str = f"{command}: {unit} is not a {self.kind} with rfid: True"
                raise gcmd.error(error_str)
        elif (len(handlers) == 1
              or command in EVERY_UNIT):
            chosen = list(handlers)
        else:
            names = ", ".join(self._unit_name(h) for h in handlers)
            error_str = (f"{command}: more than one {self.kind} has RFID ({names}); "
                         f"name one with LANE= or UNIT=")
            raise gcmd.error(error_str)
        for handler in chosen:
            handler(gcmd)

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        Every unit's reader status as one: maps are merged and lists joined, so a reader of the
        old single-unit status reads every unit's lanes.

        :param eventtime: reactor time
        :return dict: the merged status
        """
        merged: Dict[str, Any] = {}
        for coordinator, _unit in self.members:
            status = coordinator.get_status(eventtime)
            for key, value in status.items():
                if key not in merged:
                    merged[key] = dict(value) if isinstance(value, dict) else (
                        list(value) if isinstance(value, list) else value)
                elif (isinstance(value, dict)
                      and isinstance(merged[key], dict)):
                    merged[key].update(value)
                elif (isinstance(value, list)
                      and isinstance(merged[key], list)):
                    merged[key].extend(value)
        merged["units"] = [str(getattr(unit, "name", "")) for _c, unit in self.members]
        return merged


def hub_for(printer: Any, name: str, kind: str) -> RfidHub:
    """
    The type's hub, made and added as a printer object by its first unit.

    :param printer: the Klipper printer
    :param name: the object name, such as ``AFC_BoxTurtle_rfid``
    :param kind: the unit type as a person reads it
    :return RfidHub: the hub
    """
    hub = printer.lookup_object(name, None)
    if hub is None:
        hub = RfidHub(printer, name, kind)
        printer.add_object(name, hub)
    return hub
