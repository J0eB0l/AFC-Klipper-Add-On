"""Unit tests for afc_lib/rfid/hub.py: one unit type's readers, shared by each unit's
coordinator."""

from __future__ import annotations

from types import SimpleNamespace
from typing import Any, Dict, List, Optional

import pytest

from afc_lib.rfid.hub import RfidHub, hub_for


class HubCmdError(Exception):
    """A command's error, as gcmd.error builds it."""


class HubCmd:
    """A g-code command with its parameters."""

    error = HubCmdError

    def __init__(self, **params: str) -> None:
        """:param params: the command's parameters"""
        self.params = params

    def get(self, name: str, default: Any = None) -> Any:
        """:return Any: the parameter, or the default"""
        return self.params.get(name, default)


class HubGcode:
    """Klipper's gcode, recording what registers and refusing a name twice."""

    def __init__(self) -> None:
        self.commands: Dict[str, Any] = {}

    def register_command(self, name: str, func: Any, desc: Optional[str] = None) -> None:
        """Record the command; a second registration is Klipper's error."""
        if name in self.commands:
            error_str = f"gcode command {name} already registered"
            raise RuntimeError(error_str)
        self.commands[name] = func


class HubPrinter:
    """A printer with objects and a gcode."""

    def __init__(self) -> None:
        self.objects: Dict[str, Any] = {"gcode": HubGcode()}

    def lookup_object(self, name: str, default: Any = None) -> Any:
        """:return Any: the object, or the default"""
        return self.objects.get(name, default)

    def add_object(self, name: str, obj: Any) -> None:
        """Add an object."""
        self.objects[name] = obj


class HubCoordinator:
    """A unit's coordinator: its command records each call, its status is given."""

    def __init__(self, status: Dict[str, Any]) -> None:
        self.status = status
        self.calls: List[HubCmd] = []

    def cmd_READ(self, gcmd: HubCmd) -> None:
        """Record the call."""
        self.calls.append(gcmd)

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """:return dict: the given status"""
        return self.status


def _hub(*units: Any, command: str = "BT_READ") -> RfidHub:
    """A BoxTurtle hub with a coordinator per unit, each registering ``command``."""
    printer = HubPrinter()
    hub = hub_for(printer, "AFC_BoxTurtle_rfid", "BoxTurtle")
    for unit in units:
        coordinator = HubCoordinator({"lane_slot_map": {ln: unit.name for ln in unit.lanes},
                                      "readers": [unit.name], "online": True})
        hub.add(coordinator, unit)
        hub.register_command(command, coordinator.cmd_READ, desc="read")
    return hub


T1 = SimpleNamespace(name="Turtle_1", lanes={"lane1": None, "lane2": None})
T2 = SimpleNamespace(name="Turtle_2", lanes={"lane5": None})


class TestHub:
    def test_the_hub_is_the_type_object_and_made_once(self):
        printer = HubPrinter()
        hub = hub_for(printer, "AFC_BoxTurtle_rfid", "BoxTurtle")
        assert printer.lookup_object("AFC_BoxTurtle_rfid") is hub
        assert hub_for(printer, "AFC_BoxTurtle_rfid", "BoxTurtle") is hub

    def test_a_command_registers_with_klipper_once(self):
        hub = _hub(T1, T2)
        assert list(hub.printer.lookup_object("gcode").commands) == ["BT_READ"]

    def test_lane_picks_the_unit_with_that_lane(self):
        hub = _hub(T1, T2)
        gcmd = HubCmd(LANE="lane5")
        hub._run("BT_READ", gcmd)
        assert [c.calls for c, _u in hub.members] == [[], [gcmd]]

    def test_unit_picks_that_unit(self):
        hub = _hub(T1, T2)
        gcmd = HubCmd(UNIT="Turtle_1")
        hub._run("BT_READ", gcmd)
        assert [c.calls for c, _u in hub.members] == [[gcmd], []]

    def test_one_unit_needs_no_name(self):
        hub = _hub(T1)
        gcmd = HubCmd()
        hub._run("BT_READ", gcmd)
        assert hub.members[0][0].calls == [gcmd]

    def test_two_units_and_no_name_is_refused(self):
        hub = _hub(T1, T2)
        with pytest.raises(HubCmdError) as raised:
            hub._run("BT_READ", HubCmd())
        assert str(raised.value) == ("BT_READ: more than one BoxTurtle has RFID (Turtle_1, "
                                     "Turtle_2); name one with LANE= or UNIT=")

    def test_a_lane_no_unit_has_is_refused(self):
        hub = _hub(T1, T2)
        with pytest.raises(HubCmdError) as raised:
            hub._run("BT_READ", HubCmd(LANE="lane9"))
        assert str(raised.value) == "BT_READ: lane9 is not a lane of a BoxTurtle with rfid: True"

    def test_a_unit_without_rfid_is_refused(self):
        hub = _hub(T1, T2)
        with pytest.raises(HubCmdError) as raised:
            hub._run("BT_READ", HubCmd(UNIT="Turtle_3"))
        assert str(raised.value) == "BT_READ: Turtle_3 is not a BoxTurtle with rfid: True"

    def test_status_runs_on_every_unit(self):
        hub = _hub(T1, T2, command="AFC_BT_RFID_STATUS")
        gcmd = HubCmd()
        hub._run("AFC_BT_RFID_STATUS", gcmd)
        assert [c.calls for c, _u in hub.members] == [[gcmd], [gcmd]]

    def test_status_merges_every_unit(self):
        hub = _hub(T1, T2)
        assert hub.get_status() == {
            "lane_slot_map": {"lane1": "Turtle_1", "lane2": "Turtle_1", "lane5": "Turtle_2"},
            "readers": ["Turtle_1", "Turtle_2"],
            "online": True,
            "units": ["Turtle_1", "Turtle_2"]}
