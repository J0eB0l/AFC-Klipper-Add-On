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


class TestRfidHubInit:
    def test_starts_with_no_members_and_no_commands(self):
        printer = HubPrinter()
        hub = RfidHub(printer, "AFC_BoxTurtle_rfid", "BoxTurtle")
        assert hub.printer is printer
        assert hub.name == "AFC_BoxTurtle_rfid"
        assert hub.kind == "BoxTurtle"
        assert hub.members == []
        assert hub._commands == {}
        assert hub._gcode is None


class TestRfidHubAdd:
    def test_members_keep_config_order(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        first, second = HubCoordinator({}), HubCoordinator({})
        hub.add(first, T1)
        hub.add(second, T2)
        assert hub.members == [(first, T1), (second, T2)]


class TestRfidHubRegisterCommand:
    def test_a_command_registers_with_klipper_once(self):
        hub = _hub(T1, T2)
        gcode = hub.printer.lookup_object("gcode")
        assert list(gcode.commands) == ["BT_READ"]
        assert hub._gcode is gcode
        assert hub._commands["BT_READ"] == [hub.members[0][0].cmd_READ,
                                            hub.members[1][0].cmd_READ]

    def test_a_second_command_reuses_the_looked_up_gcode(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        coordinator = HubCoordinator({})
        hub.add(coordinator, T1)
        hub.register_command("BT_READ", coordinator.cmd_READ)
        gcode = hub._gcode
        hub.printer.objects["gcode"] = None
        hub.register_command("BT_STATUS", coordinator.cmd_READ)
        assert hub._gcode is gcode
        assert list(gcode.commands) == ["BT_READ", "BT_STATUS"]

    def test_the_registered_handler_routes_through_the_hub(self):
        hub = _hub(T1, T2)
        gcmd = HubCmd(UNIT="Turtle_2")
        hub.printer.lookup_object("gcode").commands["BT_READ"](gcmd)
        assert [c.calls for c, _u in hub.members] == [[], [gcmd]]


class TestRfidHubUnitName:
    def test_names_the_unit_of_the_handlers_coordinator(self):
        hub = _hub(T1, T2)
        assert hub._unit_name(hub.members[1][0].cmd_READ) == "Turtle_2"

    def test_a_handler_of_no_member_has_no_name(self):
        hub = _hub(T1)
        assert hub._unit_name(HubCoordinator({}).cmd_READ) == ""

    def test_a_unit_without_a_name_is_blank(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        coordinator = HubCoordinator({})
        hub.add(coordinator, SimpleNamespace(lanes={}))
        assert hub._unit_name(coordinator.cmd_READ) == ""


class TestRfidHubServes:
    def test_the_coordinators_unit_has_the_lane(self):
        hub = _hub(T1, T2)
        assert hub._serves(hub.members[0][0].cmd_READ, "lane2") is True

    def test_the_coordinators_unit_lacks_the_lane(self):
        hub = _hub(T1, T2)
        assert hub._serves(hub.members[0][0].cmd_READ, "lane5") is False

    def test_a_unit_without_lanes_serves_none(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        coordinator = HubCoordinator({})
        hub.add(coordinator, SimpleNamespace(name="Turtle_9", lanes=None))
        assert hub._serves(coordinator.cmd_READ, "lane1") is False

    def test_a_handler_of_no_member_serves_nothing(self):
        hub = _hub(T1)
        assert hub._serves(HubCoordinator({}).cmd_READ, "lane1") is False


class TestRfidHubRun:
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
        assert [c.calls for c, _u in hub.members] == [[], []]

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


class TestRfidHubGetStatus:
    def test_status_merges_every_unit(self):
        hub = _hub(T1, T2)
        assert hub.get_status() == {
            "lane_slot_map": {"lane1": "Turtle_1", "lane2": "Turtle_1", "lane5": "Turtle_2"},
            "readers": ["Turtle_1", "Turtle_2"],
            "online": True,
            "units": ["Turtle_1", "Turtle_2"]}

    def test_the_first_units_maps_and_lists_are_copied(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        status = {"map": {"lane1": 1}, "list": ["r0"]}
        hub.add(HubCoordinator(status), T1)
        merged = hub.get_status()
        merged["map"]["lane9"] = 9
        merged["list"].append("r9")
        assert status == {"map": {"lane1": 1}, "list": ["r0"]}

    def test_a_scalar_keeps_the_first_units_value(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        hub.add(HubCoordinator({"online": True}), T1)
        hub.add(HubCoordinator({"online": False}), T2)
        assert hub.get_status() == {"online": True, "units": ["Turtle_1", "Turtle_2"]}

    def test_a_map_onto_a_list_is_not_merged(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        hub.add(HubCoordinator({"readers": ["r0"]}), T1)
        hub.add(HubCoordinator({"readers": {"r1": 1}}), T2)
        assert hub.get_status()["readers"] == ["r0"]

    def test_a_list_onto_a_map_is_not_merged(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        hub.add(HubCoordinator({"readers": {"r0": 0}}), T1)
        hub.add(HubCoordinator({"readers": ["r1"]}), T2)
        assert hub.get_status()["readers"] == {"r0": 0}

    def test_a_list_onto_a_scalar_is_not_merged(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        hub.add(HubCoordinator({"readers": "r0"}), T1)
        hub.add(HubCoordinator({"readers": ["r1"]}), T2)
        assert hub.get_status()["readers"] == "r0"

    def test_no_members_lists_no_units(self):
        hub = RfidHub(HubPrinter(), "AFC_BoxTurtle_rfid", "BoxTurtle")
        assert hub.get_status(5.0) == {"units": []}


class TestHubFor:
    def test_the_hub_is_the_type_object_and_made_once(self):
        printer = HubPrinter()
        hub = hub_for(printer, "AFC_BoxTurtle_rfid", "BoxTurtle")
        assert type(hub) is RfidHub
        assert (hub.name, hub.kind) == ("AFC_BoxTurtle_rfid", "BoxTurtle")
        assert printer.lookup_object("AFC_BoxTurtle_rfid") is hub
        assert hub_for(printer, "AFC_BoxTurtle_rfid", "BoxTurtle") is hub
