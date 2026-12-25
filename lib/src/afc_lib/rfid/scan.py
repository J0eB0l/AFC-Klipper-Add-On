# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""
One tag scan for any lane with a reader: ``AFC_RFID_SCAN LANE=<lane>``.

The lane's reader says how it reads that lane: the unit's RFID coordinator (``rfid: True``) with
``scan_command``, else the unit itself with ``rfid_scan_command`` when the reader is its own (a
Bambu AMS bay, a V1 ACE's firmware), else a reader added with ``RfidScan.add_reader`` that covers
lanes of any unit (the U1's toolhead readers). Each gives the read (a g-code command, or a
function given the command) and whether it can run now: a read that pulls the spool past the
reader can't run on the lane in the toolhead. The ``AFC_RFID_scan`` printer object reports that
for every lane with a reader, so a client such as the BridgeBox display offers a scan on exactly
those lanes, whatever their unit.
"""
from __future__ import annotations

from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple, Union

if TYPE_CHECKING:
    from gcode import GCodeCommand

#: The printer object clients read: ``{"lanes": {lane: can scan now}}``.
OBJECT_NAME = "AFC_RFID_scan"

#: A lane's scan: the read (a g-code command run through AFC, or a function given the command),
#: and whether it can run now.
ScanPlan = Tuple[Union[str, Callable[[Any], None]], bool]


def scan_plan(lane: Any) -> Optional[ScanPlan]:
    """
    How a lane's tag is read, from its unit's reader: the coordinator first, then the unit.

    :param lane: an AFC lane
    :return Optional[ScanPlan]: the command and whether it can run now, None when no reader
        covers the lane
    """
    unit = getattr(lane, "unit_obj", None)
    if unit is None:
        return None
    for owner, method in ((getattr(unit, "rfid", None), "scan_command"),
                          (unit, "rfid_scan_command")):
        plan_for = getattr(owner, method, None) if owner is not None else None
        if plan_for is None:
            continue
        plan = plan_for(lane)
        if plan is not None:
            return plan
    return None


class RfidScan:
    """
    The ``AFC_RFID_scan`` object and its ``AFC_RFID_SCAN`` command.

    :param printer: the Klipper printer
    """

    def __init__(self, printer: Any) -> None:
        """
        Register AFC_RFID_SCAN with gcode.

        :param printer: the Klipper printer object
        """
        self.printer = printer
        self._readers: List[Any] = []
        self.gcode = printer.lookup_object("gcode")
        self.gcode.register_command("AFC_RFID_SCAN", self.cmd_AFC_RFID_SCAN,
                                    desc=self.cmd_AFC_RFID_SCAN_help)

    def add_reader(self, reader: Any) -> None:
        """
        Add a reader that is not one unit's: its ``scan_command(lane)`` is asked after the
        lane's unit, and gives a ScanPlan or None.

        :param reader: the reader
        """
        if reader not in self._readers:
            self._readers.append(reader)

    def plan(self, lane: Any) -> Optional[ScanPlan]:
        """
        How a lane's tag is read: its unit's reader, else an added reader.

        :param lane: an AFC lane
        :return Optional[ScanPlan]: the read and whether it can run now, None when no reader
            covers the lane
        """
        plan = scan_plan(lane)
        if plan is not None:
            return plan
        for reader in self._readers:
            plan = reader.scan_command(lane)
            if plan is not None:
                return plan
        return None

    def _lanes(self) -> Dict[str, Any]:
        """
        :return dict: every AFC lane by name
        """
        afc = self.printer.lookup_object("AFC", None)
        return getattr(afc, "lanes", None) or {}

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        Every lane with a reader, and whether its scan can run now.

        :param eventtime: reactor time (unused)
        :return dict: ``lanes``: lane name -> True when AFC_RFID_SCAN can run on it now
        """
        lanes: Dict[str, bool] = {}
        for name, lane in self._lanes().items():
            plan = self.plan(lane)
            if plan is not None:
                lanes[name] = plan[1]
        return {"lanes": lanes}

    cmd_AFC_RFID_SCAN_help = ("Read the tag of any lane with an RFID reader and apply it, with "
                              "that reader's own scan. AFC_RFID_SCAN LANE=<lane>")
    def cmd_AFC_RFID_SCAN(self, gcmd: "GCodeCommand") -> None:
        """
        Read a lane's tag with the reader that covers it, and apply it to the lane.

        Usage
        -----
        `AFC_RFID_SCAN LANE=<lane>`

        Example
        -----
        ```
        AFC_RFID_SCAN LANE=lane4
        ```
        """
        lane_name = gcmd.get("LANE")
        lane = self._lanes().get(lane_name)
        if lane is None:
            error_str = f"AFC_RFID_SCAN: {lane_name} is not an AFC lane"
            raise gcmd.error(error_str)
        plan = self.plan(lane)
        if plan is None:
            error_str = f"AFC_RFID_SCAN: no RFID reader covers {lane_name}"
            raise gcmd.error(error_str)
        read, ready = plan
        if not ready:
            error_str = (f"AFC_RFID_SCAN: {lane_name} can't be scanned now: its reader moves "
                         f"the spool, and {lane_name} or a lane sharing its path is in a "
                         f"toolhead. Unload that lane first.")
            raise gcmd.error(error_str)
        if callable(read):
            read(gcmd)
            return
        afc = self.printer.lookup_object("AFC")
        afc.run_script(read, gcmd)


def register(printer: Any) -> RfidScan:
    """
    The printer's ``AFC_RFID_scan`` object, made and added by the first caller (each unit, and
    [AFC_RFID] for the U1's readers).

    :param printer: the Klipper printer
    :return RfidScan: the object
    """
    scan = printer.lookup_object(OBJECT_NAME, None)
    if scan is None:
        scan = RfidScan(printer)
        printer.add_object(OBJECT_NAME, scan)
    return scan
