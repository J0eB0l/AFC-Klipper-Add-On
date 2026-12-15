"""Unit tests for afc_lib/rfid/scan.py: AFC_RFID_SCAN, one tag scan for any lane with a reader."""

from __future__ import annotations

from types import SimpleNamespace
from typing import Any, Dict, List, Optional, Tuple

import pytest

from afc_lib.bambu.ams import afcBambuAMS
from afc_lib.rfid.ace2 import AFC_ACE2_RFID
from afc_lib.rfid.boxturtle import AFC_BoxTurtle_rfid
from afc_lib.rfid.core import AFCUnitRFID
from afc_lib.rfid.openams import AFC_OpenAMS_rfid
from afc_lib.rfid.scan import OBJECT_NAME, RfidScan, register, scan_plan
from afc_lib.rfid.u1 import AFC_U1_RFID
from afc_lib.rfid.vivid import AFC_Vivid_rfid
from extras.AFC_ACE import afcACE


class ScanCmdError(Exception):
    """A command's error, as gcmd.error builds it."""


class ScanCmd:
    """A g-code command with its parameters."""

    error = ScanCmdError

    def __init__(self, **params: str) -> None:
        """:param params: the command's parameters"""
        self.params = params

    def get(self, name: str, default: Any = None) -> Any:
        """:return Any: the parameter, or the default"""
        return self.params.get(name, default)


class ScanGcode:
    """Klipper's gcode, recording what registers and refusing a name twice."""

    def __init__(self) -> None:
        self.commands: Dict[str, Any] = {}

    def register_command(self, name: str, func: Any, desc: Optional[str] = None) -> None:
        """Record the command; a second registration is Klipper's error."""
        if name in self.commands:
            raise RuntimeError(f"gcode command {name} already registered")
        self.commands[name] = func


class ScanAFC:
    """AFC's lanes, and the scripts it was asked to run with their command."""

    def __init__(self, lanes: Dict[str, Any]) -> None:
        self.lanes = lanes
        self.scripts: List[Tuple[str, Any]] = []

    def run_script(self, script: str, gcmd: Any) -> None:
        """Record the script and the command it runs through."""
        self.scripts.append((script, gcmd))


class ScanPrinter:
    """A printer with objects and a gcode."""

    def __init__(self, lanes: Optional[Dict[str, Any]] = None) -> None:
        self.afc = ScanAFC(lanes or {})
        self.objects: Dict[str, Any] = {"gcode": ScanGcode(), "AFC": self.afc}

    def lookup_object(self, name: str, default: Any = None) -> Any:
        """:return Any: the object, or the default"""
        return self.objects.get(name, default)

    def add_object(self, name: str, obj: Any) -> None:
        """Add an object; a second one by the name is Klipper's error."""
        if name in self.objects:
            raise RuntimeError(f"object {name} already added")
        self.objects[name] = obj


class PlanReader:
    """A reader that gives the same plan for the lanes it covers."""

    def __init__(self, lanes: List[str], read: Any = "READ", ready: bool = True) -> None:
        self.lanes = lanes
        self.read = read
        self.ready = ready

    def scan_command(self, lane: Any) -> Optional[Tuple[Any, bool]]:
        """:return tuple: the plan on a covered lane, else None"""
        if lane.name not in self.lanes:
            return None
        return self.read, self.ready


def _lane(name: str, unit: Any = None, tool_loaded: bool = False) -> SimpleNamespace:
    """An AFC lane of ``unit``."""
    return SimpleNamespace(name=name, unit_obj=unit, tool_loaded=tool_loaded)


def _unit(name: str = "Turtle_1", rfid: Any = None, unit_read: Any = None) -> SimpleNamespace:
    """A unit with an optional coordinator and an optional reader of its own."""
    unit = SimpleNamespace(name=name, rfid=rfid)
    if unit_read is not None:
        unit.rfid_scan_command = unit_read.scan_command
    return unit


def _scan(*lanes: Any) -> Tuple[RfidScan, ScanPrinter]:
    """The scan object on a printer with these lanes."""
    printer = ScanPrinter({lane.name: lane for lane in lanes})
    return register(printer), printer


class TestScanPlan:
    """scan_plan asks the lane's coordinator, then its unit."""

    def test_coordinator_gives_the_read(self) -> None:
        unit = _unit(rfid=PlanReader(["lane1"], "BT_READ"), unit_read=PlanReader(["lane1"], "UNIT"))
        assert scan_plan(_lane("lane1", unit)) == ("BT_READ", True)

    def test_unit_reads_when_the_coordinator_does_not_cover_the_lane(self) -> None:
        unit = _unit(rfid=PlanReader([]), unit_read=PlanReader(["lane1"], "UNIT", ready=False))
        assert scan_plan(_lane("lane1", unit)) == ("UNIT", False)

    def test_unit_reads_without_a_coordinator(self) -> None:
        unit = _unit(unit_read=PlanReader(["lane1"], "UNIT"))
        assert scan_plan(_lane("lane1", unit)) == ("UNIT", True)

    def test_no_reader(self) -> None:
        assert scan_plan(_lane("lane1", _unit())) is None
        assert scan_plan(_lane("lane1", None)) is None

    def test_base_coordinator_covers_nothing(self) -> None:
        assert AFCUnitRFID().scan_command(_lane("lane1")) is None


class TestRfidScanObject:
    """The AFC_RFID_scan object: its status and the added readers."""

    def test_register_makes_one_object_and_one_command(self) -> None:
        printer = ScanPrinter()
        scan = register(printer)
        assert register(printer) is scan
        assert printer.objects[OBJECT_NAME] is scan
        assert list(printer.objects["gcode"].commands) == ["AFC_RFID_SCAN"]

    def test_status_lists_each_lane_with_a_reader(self) -> None:
        unit = _unit(rfid=PlanReader(["lane1", "lane2"]))
        loaded = _lane("lane2", unit)
        scan, _ = _scan(_lane("lane1", unit), loaded, _lane("lane3", _unit()))
        unit.rfid.ready = False
        assert scan.get_status() == {"lanes": {"lane1": False, "lane2": False}}

    def test_status_without_afc(self) -> None:
        printer = ScanPrinter()
        del printer.objects["AFC"]
        assert register(printer).get_status() == {"lanes": {}}

    def test_added_reader_covers_lanes_of_any_unit(self) -> None:
        scan, _ = _scan(_lane("lane1", _unit()), _lane("lane2", None))
        scan.add_reader(PlanReader(["lane1", "lane2"], "U1"))
        assert scan.get_status() == {"lanes": {"lane1": True, "lane2": True}}

    def test_unit_reader_wins_over_an_added_reader(self) -> None:
        lane = _lane("lane1", _unit(rfid=PlanReader(["lane1"], "BT_READ")))
        scan, _ = _scan(lane)
        scan.add_reader(PlanReader(["lane1"], "U1"))
        assert scan.plan(lane) == ("BT_READ", True)

    def test_a_reader_is_added_once(self) -> None:
        scan, _ = _scan()
        reader = PlanReader(["lane1"])
        scan.add_reader(reader)
        scan.add_reader(reader)
        assert scan._readers == [reader]


class TestAfcRfidScanCommand:
    """AFC_RFID_SCAN runs the lane's read, or says why it can't."""

    def test_runs_the_read_through_afc_with_the_command(self) -> None:
        scan, printer = _scan(_lane("lane1", _unit(rfid=PlanReader(["lane1"], "BT_READ LANE=lane1"))))
        gcmd = ScanCmd(LANE="lane1")
        scan.cmd_AFC_RFID_SCAN(gcmd)
        assert printer.afc.scripts == [("BT_READ LANE=lane1", gcmd)]

    def test_calls_a_read_function_with_the_command(self) -> None:
        calls: List[Any] = []
        scan, printer = _scan(_lane("lane1", _unit()))
        scan.add_reader(PlanReader(["lane1"], calls.append))
        gcmd = ScanCmd(LANE="lane1")
        scan.cmd_AFC_RFID_SCAN(gcmd)
        assert calls == [gcmd]
        assert printer.afc.scripts == []

    def test_refuses_a_lane_afc_does_not_have(self) -> None:
        scan, _ = _scan()
        with pytest.raises(ScanCmdError, match="lane9 is not an AFC lane"):
            scan.cmd_AFC_RFID_SCAN(ScanCmd(LANE="lane9"))

    def test_refuses_a_lane_no_reader_covers(self) -> None:
        scan, printer = _scan(_lane("lane1", _unit()))
        with pytest.raises(ScanCmdError, match="no RFID reader covers lane1"):
            scan.cmd_AFC_RFID_SCAN(ScanCmd(LANE="lane1"))
        assert printer.afc.scripts == []

    def test_refuses_a_read_that_cannot_run_now(self) -> None:
        scan, printer = _scan(_lane("lane1", _unit(rfid=PlanReader(["lane1"], ready=False))))
        with pytest.raises(ScanCmdError, match="Unload that lane first"):
            scan.cmd_AFC_RFID_SCAN(ScanCmd(LANE="lane1"))
        assert printer.afc.scripts == []


class TestReaderReads:
    """Each reader's read of the lanes it covers."""

    def test_box_turtle_stages_and_not_in_the_toolhead(self) -> None:
        bt = AFC_BoxTurtle_rfid.__new__(AFC_BoxTurtle_rfid)
        bt._reader_by_lane = {"lane1": object()}
        assert bt.scan_command(_lane("lane1")) == ("AFC_BT_RFID_STAGE LANE=lane1", True)
        assert bt.scan_command(_lane("lane1", tool_loaded=True))[1] is False
        assert bt.scan_command(_lane("lane2")) is None

    def test_openams_scans_on_its_unit_and_not_in_the_toolhead(self) -> None:
        oams = AFC_OpenAMS_rfid.__new__(AFC_OpenAMS_rfid)
        oams._lane_slot = {"lane4": 0}
        unit = _unit("OpenAMS_1")
        assert oams.scan_command(_lane("lane4", unit)) == (
            "AFC_OAMS_RFID_SCAN UNIT=OpenAMS_1 LANE=lane4", True)
        assert oams.scan_command(_lane("lane4", unit, tool_loaded=True))[1] is False
        assert oams.scan_command(_lane("lane5", unit)) is None

    def test_vivid_reads_in_place(self) -> None:
        vivid = AFC_Vivid_rfid.__new__(AFC_Vivid_rfid)
        vivid._lane_slot = {"lane0": 0}
        assert vivid.scan_command(_lane("lane0", tool_loaded=True)) == (
            "VIVID_RFID_READ LANE=lane0", True)
        assert vivid.scan_command(_lane("lane1")) is None

    def test_ace2_rescans_mapped_lanes_and_not_in_the_toolhead(self) -> None:
        ace2 = AFC_ACE2_RFID.__new__(AFC_ACE2_RFID)
        ace2.ace2 = SimpleNamespace(_slot_map={"lane1": 0, "lane2": 1})
        ace2._lane_slot = {}
        ace2.disable_rfid = False
        unit = _unit("Ace2_1")
        assert ace2.scan_command(_lane("lane1", unit)) == (
            "AFC_ACE_RFID_RESCAN UNIT=Ace2_1 LANE=lane1", True)
        assert ace2.scan_command(_lane("lane2", unit, tool_loaded=True))[1] is False
        assert ace2.scan_command(_lane("lane3", unit)) is None

    def test_ace2_lane_slot_map_is_the_allow_list(self) -> None:
        ace2 = AFC_ACE2_RFID.__new__(AFC_ACE2_RFID)
        ace2.ace2 = SimpleNamespace(_slot_map={"lane1": 0, "lane2": 1})
        ace2._lane_slot = {"lane1": 0}
        ace2.disable_rfid = False
        assert ace2.scan_command(_lane("lane1", _unit("Ace2_1"))) is not None
        assert ace2.scan_command(_lane("lane2", _unit("Ace2_1"))) is None

    def test_ace2_with_rfid_off_covers_nothing(self) -> None:
        ace2 = AFC_ACE2_RFID.__new__(AFC_ACE2_RFID)
        ace2.ace2 = SimpleNamespace(_slot_map={"lane1": 0})
        ace2._lane_slot = {}
        ace2.disable_rfid = True
        assert ace2.scan_command(_lane("lane1", _unit("Ace2_1"))) is None

    def test_u1_force_reads_its_channels(self) -> None:
        u1 = AFC_U1_RFID.__new__(AFC_U1_RFID)
        u1._lane_channel_map = {"lane1": 2}
        reads: List[Tuple[str, Any]] = []
        u1.force_read = lambda name, gcmd: reads.append((name, gcmd))
        read, ready = u1.scan_command(_lane("lane1", tool_loaded=True))
        assert ready is True
        gcmd = ScanCmd(LANE="lane1")
        read(gcmd)
        assert reads == [("lane1", gcmd)]
        assert u1.scan_command(_lane("lane2")) is None

    def test_bambu_scans_every_bay_and_not_in_the_toolhead(self) -> None:
        ams = afcBambuAMS.__new__(afcBambuAMS)
        ams.name = "AMS_1"
        assert ams.rfid_scan_command(_lane("lane3")) == (
            "AFC_BAMBU_SCAN UNIT=AMS_1 LANE=lane3", True)
        assert ams.rfid_scan_command(_lane("lane3", tool_loaded=True))[1] is False

    def test_v1_ace_asks_its_firmware_in_place(self) -> None:
        ace = afcACE.__new__(afcACE)
        ace.name = "Ace_1"
        assert ace.rfid_scan_command(_lane("lane1", tool_loaded=True)) == (
            "AFC_ACE_RFID_RESCAN UNIT=Ace_1 LANE=lane1", True)

    def test_ace2_unit_reads_through_its_coordinator(self) -> None:
        ace = afcACE.__new__(afcACE)
        ace.name = "Ace2_1"
        ace._uses_firmware_rfid = False
        assert ace.rfid_scan_command(_lane("lane1")) is None
