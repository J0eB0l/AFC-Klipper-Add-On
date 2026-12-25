"""Unit tests for afc_lib/rfid/scan.py: AFC_RFID_SCAN, one tag scan for any lane with a reader."""

from __future__ import annotations

from types import SimpleNamespace
from typing import Any, Dict, List, Optional, Tuple

import pytest

from afc_lib.rfid.core import AFCUnitRFID
from afc_lib.rfid.openams import AFC_OpenAMS_rfid
from afc_lib.rfid.scan import OBJECT_NAME, RfidScan, register, scan_plan
from tests.ace2_rfid_helpers import make_ace2_rfid
from tests.ace_helpers import make_ace2_unit, make_ace_unit
from tests.bambu_helpers import make_bambu_unit
from tests.conftest import MockConfig, MockPrinter
from tests.test_AFC_BoxTurtle_rfid import build_bt_rfid
from tests.test_AFC_U1_rfid import make_u1_reader
from tests.test_AFC_Vivid_rfid import build_vivid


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
            error_str = f"gcode command {name} already registered"
            raise RuntimeError(error_str)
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
            error_str = f"object {name} already added"
            raise RuntimeError(error_str)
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
    return SimpleNamespace(name=name, unit_obj=unit, tool_loaded=tool_loaded, status=None)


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

    def test_neither_covering_the_lane_is_none(self) -> None:
        unit = _unit(rfid=PlanReader([]), unit_read=PlanReader([]))
        assert scan_plan(_lane("lane1", unit)) is None

    def test_no_reader(self) -> None:
        assert scan_plan(_lane("lane1", _unit())) is None
        assert scan_plan(_lane("lane1", None)) is None

    def test_a_lane_without_a_unit_attribute_is_none(self) -> None:
        assert scan_plan(SimpleNamespace(name="lane1")) is None


class TestAFCUnitRFIDScanCommand:
    def test_base_coordinator_covers_nothing(self) -> None:
        assert AFCUnitRFID().scan_command(_lane("lane1")) is None


class TestRfidScanInit:
    def test_registers_the_scan_command(self) -> None:
        printer = ScanPrinter()
        scan = RfidScan(printer)
        assert scan.printer is printer
        assert scan._readers == []
        assert scan.gcode is printer.objects["gcode"]
        assert printer.objects["gcode"].commands == {"AFC_RFID_SCAN": scan.cmd_AFC_RFID_SCAN}


class TestRfidScanAddReader:
    def test_a_reader_is_added_once(self) -> None:
        scan, _ = _scan()
        reader = PlanReader(["lane1"])
        scan.add_reader(reader)
        scan.add_reader(reader)
        assert scan._readers == [reader]

    def test_readers_keep_the_order_they_were_added(self) -> None:
        scan, _ = _scan()
        first, second = PlanReader(["lane1"]), PlanReader(["lane2"])
        scan.add_reader(first)
        scan.add_reader(second)
        assert scan._readers == [first, second]


class TestRfidScanPlan:
    def test_unit_reader_wins_over_an_added_reader(self) -> None:
        lane = _lane("lane1", _unit(rfid=PlanReader(["lane1"], "BT_READ")))
        scan, _ = _scan(lane)
        scan.add_reader(PlanReader(["lane1"], "U1"))
        assert scan.plan(lane) == ("BT_READ", True)

    def test_the_first_added_reader_covering_the_lane_reads(self) -> None:
        lane = _lane("lane1", _unit())
        scan, _ = _scan(lane)
        scan.add_reader(PlanReader(["lane2"], "OTHER"))
        scan.add_reader(PlanReader(["lane1"], "U1", ready=False))
        scan.add_reader(PlanReader(["lane1"], "LATER"))
        assert scan.plan(lane) == ("U1", False)

    def test_no_reader_covering_the_lane_is_none(self) -> None:
        lane = _lane("lane1", _unit())
        scan, _ = _scan(lane)
        scan.add_reader(PlanReader(["lane2"], "OTHER"))
        assert scan.plan(lane) is None


class TestRfidScanLanes:
    def test_afcs_lanes_by_name(self) -> None:
        lane = _lane("lane1")
        scan, _ = _scan(lane)
        assert scan._lanes() == {"lane1": lane}

    def test_without_afc_is_empty(self) -> None:
        printer = ScanPrinter()
        del printer.objects["AFC"]
        assert register(printer)._lanes() == {}

    def test_afc_without_lanes_is_empty(self) -> None:
        scan, printer = _scan()
        printer.afc.lanes = None
        assert scan._lanes() == {}


class TestRfidScanGetStatus:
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


class TestRfidScanCmdAFCRFIDSCAN:
    """AFC_RFID_SCAN runs the lane's read, or says why it can't."""

    def test_runs_the_read_through_afc_with_the_command(self) -> None:
        scan, printer = _scan(_lane("lane1", _unit(rfid=PlanReader(["lane1"],
                                                                   "BT_READ LANE=lane1"))))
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
        with pytest.raises(ScanCmdError) as raised:
            scan.cmd_AFC_RFID_SCAN(ScanCmd(LANE="lane9"))
        assert str(raised.value) == "AFC_RFID_SCAN: lane9 is not an AFC lane"

    def test_refuses_a_lane_no_reader_covers(self) -> None:
        scan, printer = _scan(_lane("lane1", _unit()))
        with pytest.raises(ScanCmdError) as raised:
            scan.cmd_AFC_RFID_SCAN(ScanCmd(LANE="lane1"))
        assert str(raised.value) == "AFC_RFID_SCAN: no RFID reader covers lane1"
        assert printer.afc.scripts == []

    def test_refuses_a_read_that_cannot_run_now(self) -> None:
        scan, printer = _scan(_lane("lane1", _unit(rfid=PlanReader(["lane1"], ready=False))))
        with pytest.raises(ScanCmdError) as raised:
            scan.cmd_AFC_RFID_SCAN(ScanCmd(LANE="lane1"))
        assert str(raised.value) == (
            "AFC_RFID_SCAN: lane1 can't be scanned now: its reader moves the spool, and lane1 "
            "or a lane sharing its path is in a toolhead. Unload that lane first.")
        assert printer.afc.scripts == []


class TestRegister:
    def test_register_makes_one_object_and_one_command(self) -> None:
        printer = ScanPrinter()
        scan = register(printer)
        assert type(scan) is RfidScan
        assert register(printer) is scan
        assert printer.objects[OBJECT_NAME] is scan
        assert list(printer.objects["gcode"].commands) == ["AFC_RFID_SCAN"]


class TestAFCBoxTurtlerfidScanCommand:
    def test_box_turtle_stages_and_not_in_the_toolhead(
            self, monkeypatch: pytest.MonkeyPatch) -> None:
        bt = build_bt_rfid(monkeypatch, readers=(("reader0", 0, ("lane1",)),)).unit
        assert bt.scan_command(_lane("lane1")) == ("AFC_BT_RFID_STAGE LANE=lane1", True)
        assert bt.scan_command(_lane("lane1", tool_loaded=True)) == (
            "AFC_BT_RFID_STAGE LANE=lane1", False)
        assert bt.scan_command(_lane("lane2")) is None


class TestAFCOpenAMSRfidScanCommand:
    def test_openams_scans_on_its_unit_and_not_in_the_toolhead(self) -> None:
        printer = MockPrinter()
        unit = _unit("OpenAMS_1")
        oams = AFC_OpenAMS_rfid(MockConfig(name="AFC_OpenAMS_rfid", printer=printer,
                                           values={"lane_slot_map": "lane4:0"}),
                                unit, [], printer._gcode)
        assert oams.scan_command(_lane("lane4", unit)) == (
            "AFC_OAMS_RFID_SCAN UNIT=OpenAMS_1 LANE=lane4", True)
        assert oams.scan_command(_lane("lane4", unit, tool_loaded=True)) == (
            "AFC_OAMS_RFID_SCAN UNIT=OpenAMS_1 LANE=lane4", False)
        assert oams.scan_command(_lane("lane5", unit)) is None


class TestAFCVividrfidScanCommand:
    def test_vivid_reads_in_place(self, monkeypatch: pytest.MonkeyPatch) -> None:
        vivid = build_vivid(monkeypatch, options={"lane_slot_map": "lane0:0"}).unit
        assert vivid.scan_command(_lane("lane0", tool_loaded=True)) == (
            "VIVID_RFID_READ LANE=lane0", True)
        assert vivid.scan_command(_lane("lane1")) is None


class TestAFCACE2RFIDScanCommand:
    def test_ace2_rescans_mapped_lanes_and_not_in_the_toolhead(self) -> None:
        ace2 = make_ace2_rfid(ace2=make_ace2_unit(lanes=["lane1", "lane2"]))
        unit = _unit("Ace2_1")
        assert ace2.scan_command(_lane("lane1", unit)) == (
            "AFC_ACE_RFID_RESCAN UNIT=Ace2_1 LANE=lane1", True)
        assert ace2.scan_command(_lane("lane2", unit, tool_loaded=True)) == (
            "AFC_ACE_RFID_RESCAN UNIT=Ace2_1 LANE=lane2", False)
        assert ace2.scan_command(_lane("lane3", unit)) is None

    def test_ace2_lane_slot_map_is_the_allow_list(self) -> None:
        ace2 = make_ace2_rfid({"lane_slot_map": "lane1:0"},
                              ace2=make_ace2_unit(lanes=["lane1", "lane2"]))
        assert ace2.scan_command(_lane("lane1", _unit("Ace2_1"))) == (
            "AFC_ACE_RFID_RESCAN UNIT=Ace2_1 LANE=lane1", True)
        assert ace2.scan_command(_lane("lane2", _unit("Ace2_1"))) is None

    def test_ace2_with_rfid_off_covers_nothing(self) -> None:
        ace2 = make_ace2_rfid({"disable_rfid": True}, ace2=make_ace2_unit(lanes=["lane1"]))
        assert ace2.scan_command(_lane("lane1", _unit("Ace2_1"))) is None


class TestAFCU1RFIDScanCommand:
    def test_u1_force_reads_its_channels(self, monkeypatch: pytest.MonkeyPatch) -> None:
        u1 = make_u1_reader()
        u1.register_lane(_lane("lane1"), 2)
        reads: List[Tuple[str, Any]] = []
        monkeypatch.setattr(u1, "force_read", lambda name, gcmd: reads.append((name, gcmd)))
        read, ready = u1.scan_command(_lane("lane1", tool_loaded=True))
        assert ready is True
        gcmd = ScanCmd(LANE="lane1")
        read(gcmd)
        assert reads == [("lane1", gcmd)]
        assert u1.scan_command(_lane("lane2")) is None


class TestAfcBambuAMSRfidScanCommand:
    """afcBambuAMS.rfid_scan_command (afc_lib/bambu/ams.py), as AFC_RFID_SCAN asks it."""

    def test_bambu_scans_every_bay_and_not_in_the_toolhead(self) -> None:
        ams = make_bambu_unit("AMS_1")
        assert ams.rfid_scan_command(_lane("lane3")) == (
            "AFC_BAMBU_SCAN UNIT=AMS_1 LANE=lane3", True)
        assert ams.rfid_scan_command(_lane("lane3", tool_loaded=True)) == (
            "AFC_BAMBU_SCAN UNIT=AMS_1 LANE=lane3", False)


class TestAfcACERfidScanCommand:
    """afcACE.rfid_scan_command (extras/AFC_ACE.py), as AFC_RFID_SCAN asks it."""

    def test_v1_ace_asks_its_firmware_in_place(self) -> None:
        ace = make_ace_unit("Ace_1")
        assert ace.rfid_scan_command(_lane("lane1", tool_loaded=True)) == (
            "AFC_ACE_RFID_RESCAN UNIT=Ace_1 LANE=lane1", True)

    def test_ace2_unit_reads_through_its_coordinator(self) -> None:
        ace = make_ace2_unit("Ace2_1")
        assert ace.rfid_scan_command(_lane("lane1")) is None
