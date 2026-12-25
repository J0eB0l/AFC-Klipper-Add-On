"""Unit tests for extras/AFC_ACE2_rfid.py."""

from __future__ import annotations

import configparser
import importlib.util
import pathlib
import re
import sys
import types
from typing import Any, Callable, Dict, Iterable, List, Optional, Set, Tuple, Union

import pytest

from extras.AFC_ACE import ACETimeoutError
from extras.AFC_ACE2 import afcACE2
from extras.AFC_ACE2_rfid import AFC_ACE2_RFID, load_config
from extras import AFC_ACE2_rfid as ace2_rfid_module
from extras import AFC_rfid_write as rfid_write_mod
from extras.AFC_rfid_keys import AFC_rfid_keys
from extras.AFC_rfid_write import StageError
from tests.ace_helpers import (
    ace_status,
    AceConfig,
    AcePrinter,
    DEFAULT,
    FakeAce2Connection,
    Hook,
    LaneSpec,
    make_ace2_unit,
    make_fake_ace_connection,
    make_gcmd,
    Recorder,
    TIMEOUT,
)
from tests.ace2_rfid_helpers import (
    make_ace2_reg_link,
    make_ace2_rfid,
)
from tests.bambu_helpers import fault_lines
from tests.rfid_helpers import RfidSpoolmanMoonraker


CommandError = AcePrinter.command_error


class Ace2RfidConnection(FakeAce2Connection):
    """FakeAce2Connection whose fire-and-forget sends can be watched or made
    to fail: async_hook(method, params) runs after each recorded async send
    and an exception it returns is raised, as a wedged serial write would."""
    async_hook: Optional[Callable[[str, Dict[str, Any]], Optional[BaseException]]] = None

    def send_command_async(self, method: str, params: Optional[Dict[str, Any]] = None) -> None:
        """
        Record the send as the scripted transport does, then run async_hook.

        :param method: method name
        :param params: params dict
        """
        super().send_command_async(method, params)
        hook = self.async_hook
        if hook is not None:
            error = hook(method, dict(params or {}))
            if error is not None:
                raise error


#: Staging options of [AFC_ACE2 <name>] that tests still write with the reader's.
UNIT_STAGING = ("skip_factory_autostage", "stage_initial_dist")


def ace2_rfid_rig(values: Optional[Dict[str, Any]] = None, *,
                  lanes: Iterable[Union[str, LaneSpec]] = (),
                  link: bool = True, bind: bool = True,
                  **unit_options: Any) -> Tuple[AFC_ACE2_RFID, afcACE2]:
    """
    Build an afcACE2 with real lanes on an Ace2RfidConnection, and an
    AFC_ACE2_RFID bound to it, both through their real __init__.

    :param values: [AFC_ACE2_rfid] options, except that UNIT_STAGING ones go
        to the unit, whose options they are
    :param lanes: the unit's lanes (names or LaneSpecs); prepped slots read "ready"
    :param link: give the unit a link; False leaves unit._ace None
    :param bind: run the reader's klippy:ready handler
    :param unit_options: other make_ace2_unit keywords
    :return tuple: (reader, unit)
    """
    values = dict(values or {})
    staging = {k: values.pop(k) for k in UNIT_STAGING if k in values}
    if staging:
        unit_options["values"] = {**(unit_options.get("values") or {}), **staging}
    printer = AcePrinter()
    lanes = list(lanes)
    states = ["empty"] * 4
    for index, spec in enumerate(lanes):
        if (isinstance(spec, LaneSpec)
            and spec.prep):
            states[index if spec.slot is None else spec.slot] = "ready"
    conn = None
    if link:
        conn = make_fake_ace_connection(ace2=True, printer=printer, info=DEFAULT,
                                        status=ace_status(*states), cls=Ace2RfidConnection)
    unit = make_ace2_unit(lanes=lanes, printer=printer, connection=conn, **unit_options)
    reader = make_ace2_rfid(values, ace2=unit, bind=bind)
    return reader, unit


class Ace2RfidMotion:
    """
    Moves filament on a unit's scripted link by the reactor clock, as an ACE
    does: a feed or unwind starts start_delay seconds after it is sent, runs
    at min(speed, 90) mm/s and reads "busy" in get_status while it runs; a
    stop_feed_filament ends it where it is. pos(slot) is the filament's
    position in mm from where the test started it (feeds positive). blips are
    busy/idle answers given to the next status reads before the clock model;
    start_blips are put there as each move is sent (a unit still finishing
    its last command). A slot in empty_slots reads "empty" with the unit idle
    (spool pulled). get_feed_info counts each slot's last move from zero, as
    the unit does; until a slot moves, its counts are those of its staging.
    """

    def __init__(self, unit: afcACE2, start_delay: float = 0.1) -> None:
        """
        :param unit: the unit whose Ace2RfidConnection is driven
        :param start_delay: seconds a move takes to start
        """
        self.reactor = unit.printer.reactor
        self.start_delay = start_delay
        self.base: Dict[int, float] = {}
        self.move: Optional[Tuple[int, int, float, float, float]] = None
        self.blips: List[bool] = []
        self.start_blips: List[bool] = []
        self.empty_slots: Set[int] = set()
        #: The motor's and the encoder's count of each slot's last move.
        self.counts: Dict[int, Tuple[float, float]] = {s: (500.0, 480.0) for s in range(4)}
        conn = unit._ace
        conn.set_reply("feed_filament", lambda params: self._start(params, 1))
        conn.set_reply("unwind_filament", lambda params: self._start(params, -1))
        conn.set_reply("get_status", self._status)
        conn.set_reply("get_sensor_state", {
            "full": False, "slot_sensors": [{"buf_rst": True, "buf_back": False}] * 4})
        conn.set_reply("get_feed_info", self._feed_info)
        conn.async_hook = self._on_async

    def _travel(self, now: float) -> Tuple[Optional[int], float, bool]:
        """
        :param now: reactor time
        :return tuple: (slot moving or None, signed mm done so far, still running)
        """
        if self.move is None:
            return None, 0.0, False
        slot, sign, length, speed, t_start = self.move
        run = length / speed
        if now >= t_start + run:
            return slot, sign * length, False
        return slot, sign * max(0.0, now - t_start) * speed, now >= t_start

    def pos(self, slot: int) -> float:
        """
        :param slot: physical slot
        :return float: the slot's filament position now, mm
        """
        moving, done, _ = self._travel(self.reactor.monotonic())
        return self.base.get(slot, 0.0) + (done if moving == slot else 0.0)

    def _settle(self) -> None:
        """Fold the current move into its slot's base position and end it."""
        slot, done, _ = self._travel(self.reactor.monotonic())
        if slot is not None:
            self.base[slot] = self.base.get(slot, 0.0) + done
            self.counts[slot] = (abs(done), done)
        self.move = None

    def _feed_info(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_feed_info params, unused
        :return dict: each slot's counts of its last move, as the unit reports
            them: whole mm, a count backwards as an unsigned 64-bit number
        """
        slot, done, _ = self._travel(self.reactor.monotonic())
        counts = dict(self.counts)
        if slot is not None:
            counts[slot] = (abs(done), done)
        return {"feed_info": [{"length": int(counts[s][0]),
                               "decoder": int(counts[s][1]) % (1 << 64)} for s in range(4)]}

    def _start(self, params: Dict[str, Any], sign: int) -> Dict[str, Any]:
        """
        :param params: the feed/unwind params the link sent
        :param sign: 1 feeds, -1 unwinds
        :return dict: the empty reply the ACE gives
        """
        self._settle()
        speed = min(float(params["speed"]), 90.0)
        self.move = (int(params["index"]), sign, float(params["length"]), speed,
                     self.reactor.monotonic() + self.start_delay)
        self.blips = list(self.start_blips)
        return {}

    def _on_async(self, method: str, params: Dict[str, Any]) -> Optional[BaseException]:
        """
        :param method: async method sent
        :param params: its params
        :return Optional[BaseException]: never fails the send
        """
        if method == "stop_feed_filament":
            self._settle()
        return None

    def _status(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_status params (none)
        :return dict: the unit status now
        """
        slots = ["empty" if s in self.empty_slots else "ready" for s in range(4)]
        if self.empty_slots:
            return ace_status(*slots)
        if self.blips:
            return ace_status(*slots, status="busy" if self.blips.pop(0) else "ready")
        _, _, running = self._travel(self.reactor.monotonic())
        return ace_status(*slots, status="busy" if running else "ready")


class Ace2RfidTagScript:
    """
    Stands in for read_tag in AFC_ACE2_rfid: each call answers with the
    next result (the last repeats). An exception instance is raised; a
    callable is called with the call's keywords and its result used. Records
    each link's reg index in .slots and each call's keywords in .calls.
    """

    def __init__(self, monkeypatch: pytest.MonkeyPatch, *results: Any) -> None:
        """
        :param monkeypatch: the test's monkeypatch
        :param results: answers in order
        """
        self.results = list(results)
        self.slots: List[int] = []
        self.calls: List[Dict[str, Any]] = []
        monkeypatch.setattr(ace2_rfid_module, "read_tag", self)

    def __call__(self, link: Any, **kwargs: Any) -> Any:
        """
        :param link: the register link read through
        :return Any: the scripted answer
        """
        self.slots.append(link.slot)
        self.calls.append(kwargs)
        result = self.results.pop(0) if len(self.results) > 1 else self.results[0]
        if callable(result):
            result = result(**kwargs)
        if isinstance(result, BaseException):
            raise result
        return result


#: Options for a host-decode reader that hands identify back after a read.
ACE2_RFID_RESTORING = {"stage_read": False, "skip_factory_autostage": False}


#: A fully decoded tag, as read_tag returns one.
ACE2_RFID_PLA = {"uid": "aa", "tag_type": "MifareClassic1k", "filament": {"type": "PLA"}}


def ace2_rfid_hold_prompt(where: str) -> List[Tuple[str, str]]:
    """
    The "hold the spool" dialog a scan pops on first sight of a tag.

    :param where: the lane or slot label
    :return list: its console lines
    """
    return [("raw", "// action:prompt_begin RFID Scan"),
            ("raw", f"// action:prompt_text Tag detected on {where}, hold the spool at the "
                    f"reader until the read completes…"),
            ("raw", "// action:prompt_show")]


#: The popup title of a scan on the scanner lane scan_lane.
ACE2_RFID_SCAN_TITLE = "Spool Scanned on scan_lane"


def ace2_rfid_scan_popup(title: str, lines: List[str]) -> List[Tuple[str, str]]:
    """
    The console summary and dialog _notify_scan shows for a scanned spool,
    for a scan on a lane (TestAFCACE2RFIDNotifyScan writes them out in full).

    :param title: the popup title, e.g. "Spool Scanned on lane1"
    :param lines: the summary lines
    :return list: its console lines
    """
    body = "".join(f"\n  {line}" for line in lines)
    return ([("info", f"{title}:{body}"), ("raw", f"// action:prompt_begin {title}")]
            + [("raw", f"// action:prompt_text {line}") for line in lines]
            + [("raw", "// action:prompt_footer_button OK|RESPOND TYPE=command "
                       "MSG=action:prompt_end|info"),
               ("raw", "// action:prompt_show")])


#: A decoded tag's slot_info, the fields _spool_details and _notify_scan read.
ACE2_RFID_SLOT_INFO = {"brand": "Bambu", "material": "PLA", "color_hex": "#112233",
                       "diameter": 1.75, "extruder_temp": 220, "bed_temp": 60,
                       "weight_g": 1000, "uid": "aa"}


def ace2_rfid_sent(unit: afcACE2) -> List[Tuple[str, Dict[str, Any]]]:
    """
    :param unit: the unit
    :return list: what its link sent, status polls left out
    """
    return [c for c in unit._ace.commands if c[0] != "get_status"]


def ace2_rfid_read_out(lane: str, uid: str) -> Tuple[str, str]:
    """
    :param lane: lane name
    :param uid: tag UID
    :return tuple: the console read-out applying a decoded PLA tag prints
    """
    return ("info", f"ACE2 RFID: read spool on {lane}\n  Name: PLA\n  Material: PLA\n"
                    f"  Diameter: 1.75mm\n  Tag UID: {uid}")


def ace2_rfid_assist_off(*slots: int) -> List[Tuple[str, str]]:
    """
    :param slots: the slots whose feed assist a stage read stops
    :return list: the log lines it writes
    """
    return [("debug", f"ACE2 RFID: feed assist stopped on slot {s}") for s in slots]


def ace2_rfid_traced(unit: afcACE2) -> List[str]:
    """
    :param unit: the unit under test
    :return list: the lines logged with a traceback
    """
    return [message for _level, message, options in unit.printer.logger.calls
            if (options.get("traceback") or "").startswith("Traceback")]


def ace2_rfid_moves(unit: afcACE2) -> List[Tuple[str, Dict[str, Any]]]:
    """
    :param unit: the unit
    :return list: the feed and unwind commands its link sent
    """
    return [c for c in unit._ace.commands if c[0] in ("unwind_filament", "feed_filament")]


#: Options for a rescan rig: lane1 and lane2 share reader 0, identify handed back.
ACE2_RFID_RESCAN_VALUES = {"lane_slot_map": "lane1:0, lane2:1", "skip_factory_autostage": False,
                           "stage_scan_speed": 25.0, "stage_read_hold_attempts": 1}


def ace2_rfid_rescan_rig(lane1: Optional[Dict[str, Any]] = None,
                         values: Optional[Dict[str, Any]] = None, **unit_options: Any
                         ) -> Tuple[AFC_ACE2_RFID, afcACE2, Ace2RfidMotion]:
    """
    lane1 (slot 0, 1250mm staged) and lane2 (slot 1) share reader 0; both are
    prepped and staged at the hub.

    :param lane1: LaneSpec fields for lane1 over that default
    :param values: options over ACE2_RFID_RESCAN_VALUES
    :param unit_options: other make_ace2_unit keywords
    :return tuple: reader, unit and its motion
    """
    spec = dict({"prep": True, "load": True, "values": {"dist_hub": 1250}}, **(lane1 or {}))
    reader, unit = ace2_rfid_rig(dict(ACE2_RFID_RESCAN_VALUES, **(values or {})),
                                 lanes=[LaneSpec("lane1", slot=0, **spec),
                                        LaneSpec("lane2", slot=1, prep=True, load=True)],
                                 **unit_options)
    return reader, unit, Ace2RfidMotion(unit)


def ace2_rfid_field(monkeypatch: pytest.MonkeyPatch, motion: Ace2RfidMotion,
                          spots: Dict[str, Optional[float]],
                          filament: Optional[Dict[str, Any]] = DEFAULT) -> Ace2RfidTagScript:
    """
    Put tags at lane1's reader. A tag on lane1's spool is in the middle of the
    field once the lane is its spot's mm past where it stood: it answers within
    18mm of that, and a read at rest within 6mm. A tag with no spot stays at
    the reader, as one on lane2's spool does. As with the real reader, naming
    a tag takes time, in which the lane runs on, and a tag that was halted
    keeps silent until it leaves the field.

    :param monkeypatch: the test's monkeypatch
    :param motion: the unit's motion
    :param spots: the spot of each tag, by its UID
    :param filament: what a read at rest decodes; DEFAULT is PLA, None a blank tag
    :return Ace2RfidTagScript: the reads at rest
    """
    halted: Set[str] = set()

    def answering(span: float) -> List[str]:
        """
        :param span: how far from its spot a tag answers, mm
        :return list: the UIDs of the tags that would answer now
        """
        return [uid for uid, spot in spots.items()
                if spot is None or abs(motion.pos(0) - spot) <= span]

    class FieldScript:
        def __init__(self, mfrc: Any) -> None:
            """
            :param mfrc: the reader's driver, unused
            """

        def list_tags(self) -> List[str]:
            """
            :return list: the UID of every tag in the field, which are halted then
            """
            halted.clear()
            uids = [uid for uid in iter(self.next_tag, None)]
            motion.reactor.pause(motion.reactor.monotonic() + 0.6)
            return uids

        def next_tag(self, wake: bool = False) -> Optional[str]:
            """
            :param wake: True to ask the halted ones too
            :return Optional[str]: the UID of a tag that was not halted, and is then
            """
            def pause(seconds: float) -> None:
                """
                :param seconds: how long the reader's commands take
                """
                motion.reactor.pause(motion.reactor.monotonic() + seconds)
                halted.intersection_update(answering(18.0))
            if wake:
                halted.clear()
            pause(0.2)
            uid = next((uid for uid in answering(18.0) if uid not in halted), None)
            if uid is None:
                return None
            pause(0.6)
            if uid not in answering(18.0):
                return None              # it went by before it was named
            pause(0.3)
            halted.add(uid)
            return uid

    def read(is_excluded: Optional[Callable[[str], bool]] = None,
             **kwargs: Any) -> Optional[Dict[str, Any]]:
        """
        :param is_excluded: predicate for tags to halt, so one behind them answers
        :param kwargs: read_tag's other keywords, unused
        :return Optional[dict]: the tag that reads at rest
        """
        halted.clear()
        uid = next((uid for uid in answering(6.0) if not is_excluded(uid)), None)
        return None if uid is None else {
            "uid": uid, "tag_type": "MifareClassic1k",
            "filament": {"type": "PLA"} if filament is DEFAULT else filament}

    monkeypatch.setattr(ace2_rfid_module, "MifareClassic", FieldScript)
    return Ace2RfidTagScript(monkeypatch, read)


def ace2_rfid_rescan_logs(*steps: str, failed: str = "") -> List[Tuple[str, str]]:
    """
    :param steps: the rescan's own step lines
    :param failed: what ended it early
    :return list: the log of a lane1 rescan with them, the unit's own lines
        about its moves left out
    """
    return (ace2_rfid_assist_off(0, 1, 2, 3)
            + [("info", f"ACE2 RFID lane1: {step}") for step in steps]
            + ([("debug", f"ACE2 RFID: the scan of lane1 failed: {failed}")] if failed else [])
            + [("debug", f"ACE2 RFID: feed assist restored on slot {s}") for s in range(4)])


def ace2_rfid_rescan_log(unit: afcACE2) -> List[Tuple[str, str]]:
    """
    :param unit: the unit
    :return list: what a rescan logged, the unit's lines about its moves left out
    """
    return [m for m in unit.printer.logger.messages if not m[1].startswith("ACE Ace2_1: ")]


def ace2_rfid_gcmd_spy(monkeypatch: pytest.MonkeyPatch, reader: AFC_ACE2_RFID,
                       name: str) -> List[Any]:
    """
    Record the gcmd each call of one of the reader's methods is given, then run it.

    :param monkeypatch: the test's monkeypatch
    :param reader: the reader whose method is watched
    :param name: the method's name
    :return list: the gcmd of each call, in order
    """
    seen: List[Any] = []
    real = getattr(reader, name)

    def _spy(*args: Any, gcmd: Any, **kwargs: Any) -> Any:
        seen.append(gcmd)
        return real(*args, gcmd=gcmd, **kwargs)
    monkeypatch.setattr(reader, name, _spy)
    return seen


class TestAce2RegLinkInit:
    def test_power_index_defaults_to_the_slot(self):
        unit = make_ace2_unit()
        link = make_ace2_reg_link(0x105, ace2=unit)
        assert link._ace2 is unit
        assert link.slot == 0x05
        assert link.power_index == 0x05
        assert link._reg_timeout == 2.0
        assert unit._ace.commands == []

    def test_a_given_power_index_and_timeout_are_kept(self):
        link = make_ace2_reg_link(2, power_index=0x103, reg_timeout=0.5)
        assert link.slot == 2
        assert link.power_index == 0x03
        assert link._reg_timeout == 0.5


class TestAce2RegLinkConn:
    def test_returns_the_units_connection(self):
        unit = make_ace2_unit()
        assert make_ace2_reg_link(0, ace2=unit)._conn() is unit._ace

    def test_no_connection_raises(self):
        unit = make_ace2_unit(connection=None)
        with pytest.raises(IOError, match="^ACE2 serial not connected$"):
            make_ace2_reg_link(0, ace2=unit)._conn()


class TestAce2RegLinkRegRead:
    def test_masks_value_and_encodes_arg(self):
        unit = make_ace2_unit()
        unit._ace.set_reply("mfrc522_reg_read", {"val": 0x1FF})
        link = make_ace2_reg_link(1, ace2=unit)
        assert link.reg_read(0x0A) == 0xFF
        assert unit._ace.commands == [("mfrc522_reg_read", {"arg": 0x1000A})]
        assert unit._ace.requests[-1][3] == 2.0          # the per-register timeout

    def test_none_response_reads_zero(self):
        unit = make_ace2_unit()
        unit._ace.set_reply("mfrc522_reg_read", None)
        assert make_ace2_reg_link(0, ace2=unit).reg_read(0x05) == 0
        assert unit._ace.commands == [("mfrc522_reg_read", {"arg": 0x05})]

    def test_missing_serial_raises_ioerror(self):
        unit = make_ace2_unit(connection=None)
        with pytest.raises(IOError, match="^ACE2 serial not connected$"):
            make_ace2_reg_link(0, ace2=unit).reg_read(0x01)


class TestAce2RegLinkSend:
    def test_a_lost_reply_raises_and_is_asked_once(self):
        unit = make_ace2_unit()
        unit._ace.set_reply("mfrc522_reg_read", TIMEOUT)
        with pytest.raises(ACETimeoutError):
            make_ace2_reg_link(0, ace2=unit).reg_read(0x01)
        assert unit._ace.commands == [("mfrc522_reg_read", {"arg": 0x01})]

    def test_sends_the_arg_with_the_register_timeout(self):
        unit = make_ace2_unit()
        unit._ace.set_reply("mfrc522_reg_read", {"val": 3})
        link = make_ace2_reg_link(0, ace2=unit, reg_timeout=0.5)
        assert link._send("mfrc522_reg_read", 0x20) == {"val": 3}
        assert unit._ace.commands == [("mfrc522_reg_read", {"arg": 0x20})]
        assert unit._ace.requests[-1][3] == 0.5


class TestAce2RegLinkRegWrite:
    def test_encodes_arg(self):
        unit = make_ace2_unit()
        make_ace2_reg_link(2, ace2=unit).reg_write(0x0A, 0x99)
        assert unit._ace.commands == [("mfrc522_reg_write", {"arg": 0x20A99})]


class TestAce2RegLinkReaderPower:
    def test_reader_power_arg_encoding(self):
        unit = make_ace2_unit()
        link = make_ace2_reg_link(1, ace2=unit)          # reader index 1
        link.reader_power(True)
        link.reader_power(False)
        assert unit._ace.commands == [("mfrc522_reader_power", {"arg": 0x10001}),
                                      ("mfrc522_reader_power", {"arg": 0x10000})]


class TestAce2RegLinkSetRfidEnable:
    def test_set_rfid_enable_uses_physical_slot(self):
        unit = make_ace2_unit()
        make_ace2_reg_link(0, ace2=unit).set_rfid_enable(2, False)
        assert unit._ace.async_commands == [("set_rfid_enable", {"index": 2, "enable": False})]


class TestSpoolTurn:
    @staticmethod
    def _turn(monkeypatch: pytest.MonkeyPatch, *results: Tuple[Optional[float], str]
              ) -> Tuple[Any, List[Tuple[int, float, float]]]:
        """
        A turn of slot 2 on a unit that answers its moves with set results.

        :param monkeypatch: the test's monkeypatch
        :param results: what the unit returns for each move
        :return tuple: (the turn, (slot, mm, speed) of each move asked for)
        """
        unit = make_ace2_unit()
        unit.feed_speed, unit.retract_speed = 80.0, 60.0
        moves: List[Tuple[int, float, float]] = []
        left = list(results)

        def run_until(slot: int, distance: float, speed: float,
                      stop: Callable[[], bool]) -> Tuple[Optional[float], str]:
            """
            :param slot: the slot
            :param distance: the move, mm
            :param speed: mm/s
            :param stop: the check that ends the move
            :return tuple: the next result
            """
            moves.append((slot, distance, speed))
            stop()
            return left.pop(0)
        monkeypatch.setattr(unit, "_run_until", run_until)
        return ace2_rfid_module._SpoolTurn(unit, 2), moves

    def test_moves_add_up_by_what_the_encoder_saw(self, monkeypatch):
        turn, moves = self._turn(monkeypatch, (96.0, ""), (-29.0, ""))
        looks: List[int] = []
        turn.move(100.0, 25.0, lambda: bool(looks.append(1)))
        assert turn.pos == 96.0
        turn.move(-30.0, 50.0)
        assert turn.pos == 67.0
        assert moves == [(2, 100.0, 25.0), (2, -30.0, 50.0)]
        assert looks == [1]                              # the check goes along with the move

    @pytest.mark.parametrize("mm, moved, what, pos", [
        (30.0, 12.0, "30mm feed", 12.0), (-30.0, -4.0, "30mm wind back", -4.0),
        (30.0, None, "30mm feed", None)])
    def test_a_move_that_went_wrong_counts_and_raises(self, monkeypatch, mm, moved, what, pos):
        turn, _ = self._turn(monkeypatch, (moved, "jammed"))
        with pytest.raises(StageError) as err:
            turn.move(mm, 25.0)
        assert str(err.value) == f"the {what} on slot 2 failed: jammed"
        assert turn.pos == pos

    def test_a_place_that_close_is_there(self, monkeypatch):
        turn, moves = self._turn(monkeypatch)
        turn.go_to(3.0)
        turn.go_to(-3.0)
        assert (turn.pos, moves) == (0.0, [])

    def test_a_short_move_is_made_up_for_once(self, monkeypatch):
        turn, moves = self._turn(monkeypatch, (90.0, ""), (6.0, ""), (-80.0, ""), (-10.0, ""))
        turn.go_to(100.0)                                # 4mm short is left at that
        assert turn.pos == 96.0
        turn.go_to(0.0, 25.0)                            # each way at its own speed, or the asked
        assert turn.pos == 6.0
        assert moves == [(2, 100.0, 80.0), (2, 10.0, 80.0), (2, -96.0, 25.0), (2, -16.0, 25.0)]

    def test_a_wind_back_runs_at_the_retract_speed(self, monkeypatch):
        turn, moves = self._turn(monkeypatch, (-50.0, ""))
        turn.go_to(-50.0)
        assert moves == [(2, -50.0, 60.0)]

    @pytest.mark.parametrize("pos, told", [
        (None, "how far the lane stands from where it was is unknown, check it before loading"),
        (0.0, "the lane is back where it was"),
        (-3.0, "the lane is back where it was"),
        (41.0, "the lane stands 41mm past where it was, check it before loading"),
        (-41.0, "the lane stands 41mm short of where it was, check it before loading")])
    def test_where_it_stands_is_told(self, monkeypatch, pos, told):
        turn, _ = self._turn(monkeypatch)
        turn.pos = pos
        assert turn.where() == told


class TestAFCACE2RFIDInit:
    def test_scanner_lanes_config_parsed(self):
        reader = make_ace2_rfid({"scanner_lanes": "lane1, , lane2", "scan_seconds": 45,
                                 "scan_interval": 0.5}, bind=False)
        assert reader._scanner_lanes == {"lane1", "lane2"}
        assert reader.scan_seconds == 45.0
        assert reader.scan_interval == 0.5

    def test_scan_seconds_defaults_to_30(self):
        reader = make_ace2_rfid({}, bind=False)
        assert reader.scan_seconds == 30.0

    @pytest.mark.parametrize("option", ["bambu_master_key", "creality_key",
                                        "creality_encryption_key"])
    def test_a_bad_key_is_a_config_error_naming_the_option(self, option):
        with pytest.raises(configparser.Error) as raised:
            make_ace2_rfid({option: "0102"}, bind=False)
        assert str(raised.value) == (
            f"[AFC_ACE2_rfid] {option} must be 32 hex characters, but has 4")

    def test_a_lane_without_its_slot_is_a_config_error(self):
        with pytest.raises(configparser.Error) as raised:
            make_ace2_rfid({"lane_slot_map": "lane1"}, bind=False)
        assert str(raised.value) == ("[AFC_ACE2_rfid] lane_slot_map: 'lane1' is not a lane and "
                                     "its slot number, such as lane1:0")


class TestAFCACE2RFIDRegisterWriters:
    @staticmethod
    def _targets(reader: AFC_ACE2_RFID) -> Dict[str, Any]:
        """
        Re-register the reader's writers into an emptied registry.

        :param reader: the coordinator
        :return dict: the registry, name -> target
        """
        registry = rfid_write_mod._registry(reader.printer)
        registry.clear()
        reader._register_writers()
        return registry

    def test_one_target_per_slot(self):
        reader, _ = ace2_rfid_rig(ACE2_RFID_RESTORING)
        targets = self._targets(reader)
        assert list(targets) == ["ace2:slot0", "ace2:slot1", "ace2:slot2", "ace2:slot3"]
        assert [t.label for t in targets.values()] == [
            "ACE2 Pro slot 0", "ACE2 Pro slot 1", "ACE2 Pro slot 2", "ACE2 Pro slot 3"]
        assert all(t.unit is reader for t in targets.values())
        assert all(t.threaded is False for t in targets.values())

    @pytest.mark.parametrize("per_slot,reg", [(False, 1), (True, 3)])
    def test_the_link_reaches_the_slots_reader(self, per_slot, reg):
        reader, unit = ace2_rfid_rig(dict(ACE2_RFID_RESTORING, reader_reg_per_slot=per_slot))
        link = rfid_write_mod._registry(reader.printer)["ace2:slot3"].open_link()
        assert link._ace2 is unit
        assert link.slot == reg
        assert link.power_index == 1
        assert link._reg_timeout == 0.8

    def test_prepare_takes_the_pair_off_identify_and_powers_the_reader(self):
        reader, unit = ace2_rfid_rig(ACE2_RFID_RESTORING)
        target = rfid_write_mod._registry(reader.printer)["ace2:slot3"]
        start = reader.reactor.now
        target.prepare(target.open_link())
        assert unit._ace.commands == [
            ("set_rfid_enable", {"index": 2, "enable": False}),
            ("set_rfid_enable", {"index": 3, "enable": False}),
            ("mfrc522_reader_power", {"arg": 0x10001})]
        assert reader.reactor.now == pytest.approx(start + 0.2)
        assert unit.printer.logger.messages == []

    def test_release_powers_off_and_restores_identify(self):
        reader, unit = ace2_rfid_rig(ACE2_RFID_RESTORING)
        target = rfid_write_mod._registry(reader.printer)["ace2:slot1"]
        target.release(target.open_link())
        assert unit._ace.commands == [
            ("mfrc522_reader_power", {"arg": 0x00000}),
            ("set_rfid_enable", {"index": 0, "enable": True}),
            ("set_rfid_enable", {"index": 1, "enable": True})]
        assert unit.printer.logger.messages == []

    def test_release_leaves_identify_off_when_the_unit_stages(self):
        reader, unit = ace2_rfid_rig({"skip_factory_autostage": True})
        target = rfid_write_mod._registry(reader.printer)["ace2:slot2"]
        target.release(target.open_link())
        assert unit._ace.commands == [("mfrc522_reader_power", {"arg": 0x10000})]
        assert unit.printer.logger.messages == []

    def test_release_failures_are_logged_and_swallowed(self):
        reader, unit = ace2_rfid_rig(ACE2_RFID_RESTORING)
        unit._ace.set_reply("mfrc522_reader_power", RuntimeError("power off wedged"))
        unit._ace.async_hook = lambda method, params: RuntimeError("enable wedged")
        target = rfid_write_mod._registry(reader.printer)["ace2:slot0"]
        target.release(target.open_link())
        logger = unit.printer.logger
        assert logger.messages == [
            ("error", "ACE2 RFID: reader power-off failed"),
            ("error", "ACE2 RFID: re-enable identify failed"),
            ("error", "ACE2 RFID: re-enable identify failed")]
        assert [c[2]["traceback"].splitlines()[-1] for c in logger.calls] == [
            "RuntimeError: power off wedged", "RuntimeError: enable wedged",
            "RuntimeError: enable wedged"]

    def test_stage_around_runs_the_write_around_its_slot(self, monkeypatch):
        reader, _ = ace2_rfid_rig(ACE2_RFID_RESTORING)
        calls: List[Tuple[Any, ...]] = []
        monkeypatch.setattr(reader, "_stage_write_around",
                            lambda ln, slot, body: calls.append((ln, slot, body)) or "done")
        target = rfid_write_mod._registry(reader.printer)["ace2:slot2"]
        assert target.stage_around("lane3", "the_body", "the_gcmd") == "done"
        assert calls == [("lane3", 2, "the_body")]

    def test_serves_the_lanes_on_its_slot(self):
        reader, _ = ace2_rfid_rig(ACE2_RFID_RESTORING, lanes=["lane1", "lane2"])
        target = rfid_write_mod._registry(reader.printer)["ace2:slot1"]
        assert (target.serves("lane2"), target.serves("lane1"),
                target.serves("ghost")) == (True, False, False)


class TestAFCACE2RFIDOnReady:
    def test_binds_the_ace2_that_ace2_object_names(self):
        printer = AcePrinter()
        make_ace2_unit(name="Ace2_1", printer=printer)
        unit = make_ace2_unit(name="Ace2_9", printer=printer)
        reader = make_ace2_rfid({"ace2_object": "AFC_ACE2 Ace2_9"}, ace2=unit, bind=False)
        assert (reader.afc, reader.ace2) == (None, None)
        reader._on_ready()
        assert reader.afc is printer.afc
        assert reader.ace2 is unit
        assert list(rfid_write_mod._registry(printer)) == [
            "ace2:slot0", "ace2:slot1", "ace2:slot2", "ace2:slot3"]
        assert printer.logger.messages == [("info", "ACE2 RFID bound to Ace2_9")]
        assert printer.reactor.pending == []             # identify is the unit's

    def test_without_ace2_object_it_is_the_first_ace2(self):
        printer = AcePrinter()
        unit = make_ace2_unit(name="Ace2_9", printer=printer)
        make_ace2_unit(name="Ace2_1", printer=printer)
        assert make_ace2_rfid({}, ace2=unit).ace2 is unit

    def test_a_key_it_does_not_set_is_the_shared_one(self):
        unit = make_ace2_unit()
        values = {"bambu_master_key": "aa" * 16, "creality_key": "bb" * 16}
        # The section may come after the reader's in the config.
        reader = make_ace2_rfid({"creality_key": "11" * 16}, ace2=unit, bind=False)
        unit.printer.add_section("AFC_rfid_keys", AFC_rfid_keys(
            AceConfig("AFC_rfid_keys", unit.printer, values)), values)
        reader._on_ready()
        assert (reader.bambu_master_key, reader.creality_key, reader.creality_encryption_key) == (
            b"\xaa" * 16, b"\x11" * 16, None)

    def test_without_an_ace2_it_offers_no_readers(self):
        reader = make_ace2_rfid({}, ace2=None, bind=False)
        reader._on_ready()
        assert reader.ace2 is None
        assert rfid_write_mod._registry(reader.printer) == {}
        assert reader.printer.logger.messages == [
            ("warning", "ACE2 object not found; RFID disabled")]

    def test_without_an_ace2_a_read_says_why(self):
        reader = make_ace2_rfid({"lane_slot_map": "lane1:0"}, ace2=None)
        gcmd = make_gcmd(LANE="lane1")
        reader.cmd_ACE_RFID_READ(gcmd)
        assert gcmd.messages == [("info", "ACE2 RFID: read error: ACE2 serial not connected")]

    def test_no_afc_leaves_it_unresolved(self):
        reader = make_ace2_rfid({}, bind=False)
        del reader.printer.objects["AFC"]
        reader._on_ready()
        assert reader.afc is None


class TestAFCACE2RFIDSkipFactoryAutostage:
    @pytest.mark.parametrize("skip", [True, False])
    def test_follows_the_unit(self, skip):
        reader, unit = ace2_rfid_rig({"skip_factory_autostage": skip})
        assert unit.skip_factory_autostage is skip
        assert reader.skip_factory_autostage is skip


class TestAFCACE2RFIDProbeRestoreIdentify:
    @pytest.mark.parametrize("skip", [True, False])
    def test_unset_follows_the_opposite_of_the_units_staging(self, skip):
        reader, _ = ace2_rfid_rig({"skip_factory_autostage": skip})
        assert reader._restore_identify is None
        assert reader.probe_restore_identify is (not skip)

    @pytest.mark.parametrize("skip,restore", [(True, True), (False, False)])
    def test_restore_identify_overrides(self, skip, restore):
        reader, _ = ace2_rfid_rig({"skip_factory_autostage": skip,
                                   "restore_identify": restore})
        assert reader.probe_restore_identify is restore


class TestAFCACE2RFIDDwell:
    def test_pauses_the_reactor_for_the_settle(self):
        reader, _ = ace2_rfid_rig()
        start = reader.reactor.now
        reader._dwell(0.25)
        assert reader.reactor.now == pytest.approx(start + 0.25)


class TestAFCACE2RFIDPhysicalSlot:
    def test_the_ace_map_wins_over_the_config(self):
        reader, _ = ace2_rfid_rig({"lane_slot_map": "lane2:3, ghost:1"},
                                  lanes=["lane1", "lane2"])
        assert reader._physical_slot("lane2") == 1
        assert reader._physical_slot("ghost") == 1
        assert reader._physical_slot("nowhere") is None

    def test_without_an_ace_map_the_config_answers(self):
        reader, _ = ace2_rfid_rig({"lane_slot_map": "lane2:3"}, lanes=["lane1", "lane2"])
        reader.ace2 = types.SimpleNamespace()
        assert reader._physical_slot("lane2") == 3
        assert reader._physical_slot("lane1") is None


class TestAFCACE2RFIDRegIndex:
    def test_the_pair_by_default(self):
        reader, _ = ace2_rfid_rig()
        assert [reader._reg_index(s) for s in range(4)] == [0, 0, 1, 1]

    def test_the_slot_itself_when_per_slot(self):
        reader, _ = ace2_rfid_rig({"reader_reg_per_slot": True})
        assert [reader._reg_index(s) for s in range(4)] == [0, 1, 2, 3]


def ace2_rfid_untagged_rig() -> Tuple[AFC_ACE2_RFID, afcACE2, Any]:
    """
    A unit with one lane, lane0, that has no material, a white color, and
    PLA as the AFC default material.

    :return tuple: (reader, unit, lane)
    """
    reader, unit = ace2_rfid_rig(lanes=["lane0"])
    reader.afc.default_material_type = "PLA"
    lane = reader.afc.lanes["lane0"]
    lane.material = ""
    lane.color = "#ffffff"
    return reader, unit, lane


class TestAFCACE2RFIDSlotForLane:
    def test_slot_for_lane_prefers_ace_map_over_stale_config(self):
        reader, unit = ace2_rfid_rig({"lane_slot_map": "lane3:1, ghost:3"},
                                     lanes=["lane1", "lane2", "lane3"])
        assert reader._slot_for_lane("lane3") == 2       # the ACE's own map wins
        assert reader._slot_for_lane("ghost") == 3       # config fills the rest
        assert reader._slot_for_lane("nowhere") is None


class TestAFCACE2RFIDGetStatus:
    def test_shape_when_empty(self):
        reader = make_ace2_rfid({"lane_slot_map": "lane1:0"}, bind=False)
        assert reader.get_status() == {"lane_slot_map": {"lane1": 0}, "last_reads": {}}

    def test_last_reads_after_record(self):
        reader = make_ace2_rfid({"lane_slot_map": "lane1:0"}, bind=False)
        reader.record_tag_read("lane1", {"material": "PLA", "uid": "AABB"})
        status = reader.get_status()
        assert status["lane_slot_map"] == {"lane1": 0}
        assert list(status["last_reads"]) == ["lane1"]
        record = status["last_reads"]["lane1"]
        assert record["material"] == "PLA"
        assert record["uid"] == "AABB"
        assert record["decoded"] is True


class TestAFCACE2RFIDNewLink:
    def test_link_reaches_the_slots_reader(self):
        reader, unit = ace2_rfid_rig({"read_reg_timeout": 0.5})
        link = reader._new_link(1, power_index=0)
        assert (link.slot, link.power_index, link._reg_timeout) == (1, 0, 0.5)
        assert link._ace2 is unit
        link.reg_read(0x37)
        assert unit._ace.commands == [("mfrc522_reg_read", {"arg": 0x10037})]
        assert unit.printer.logger.messages == []

    def test_power_index_defaults_to_the_reader(self):
        reader, unit = ace2_rfid_rig()
        assert reader._new_link(3).power_index == 3


class TestAFCACE2RFIDPollTag:
    @pytest.mark.parametrize("answer, uid", [
        ("beef", "beef"), ("cafe", None), (None, None), (IOError("serial wedged"), None)])
    def test_only_another_tag_counts(self, answer, uid):
        next_tag = Recorder(raises=answer) if isinstance(answer, IOError) else (
            Recorder(result=answer))
        tags = types.SimpleNamespace(next_tag=next_tag)
        assert AFC_ACE2_RFID._poll_tag(tags, lambda seen: seen == "cafe") == uid
        assert next_tag.calls == [((False,), {})]

    def test_it_can_ask_the_tags_that_were_there_too(self):
        next_tag = Recorder(result="beef")
        tags = types.SimpleNamespace(next_tag=next_tag)
        assert AFC_ACE2_RFID._poll_tag(tags, lambda seen: False, wake=True) == "beef"
        assert next_tag.calls == [((True,), {})]


class TestAFCACE2RFIDReadTag:
    def test_passes_the_keys_and_options_through(self, monkeypatch):
        reader, _ = ace2_rfid_rig({"bambu_master_key": "aa" * 16, "creality_key": "bb" * 16,
                                   "creality_encryption_key": "cc" * 16})
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        link = reader._new_link(1)
        seen: List[Any] = []

        def excl(uid: str) -> bool:
            return False

        assert reader._read_tag(link, is_excluded=excl, seen=seen,
                                dump_blocks=(5,)) is ACE2_RFID_PLA
        assert tags.slots == [1]
        assert tags.calls == [{"bambu_master_key": b"\xaa" * 16, "creality_key": b"\xbb" * 16,
                               "creality_encryption_key": b"\xcc" * 16, "is_excluded": excl,
                               "seen": seen, "dump_blocks": (5,)}]

    def test_defaults_pass_no_keys_or_options(self, monkeypatch):
        reader, _ = ace2_rfid_rig()
        reader.bambu_master_key = reader.creality_key = None
        reader.creality_encryption_key = None
        tags = Ace2RfidTagScript(monkeypatch, None)
        assert reader._read_tag(reader._new_link(0)) is None
        assert tags.calls == [{"bambu_master_key": None, "creality_key": None,
                               "creality_encryption_key": None, "is_excluded": None,
                               "seen": None, "dump_blocks": None}]


class TestAFCACE2RFIDReadSlot:
    @staticmethod
    def _sequence(pair: int, on_arg: int, off_arg: int,
                  restore: bool = True) -> List[Tuple[str, Any]]:
        """
        The commands a managed read sends: identify off on the pair, reader on,
        reader off, then identify back on when restore.

        :param pair: the reader pair's first slot
        :param on_arg: the reader-power arg that turns the reader on
        :param off_arg: the reader-power arg that turns it off
        :param restore: identify handed back afterwards
        :return list: (method, params) in wire order
        """
        sent = [("set_rfid_enable", {"index": pair, "enable": False}),
                ("set_rfid_enable", {"index": pair + 1, "enable": False}),
                ("mfrc522_reader_power", {"arg": on_arg}),
                ("mfrc522_reader_power", {"arg": off_arg})]
        if restore:
            sent += [("set_rfid_enable", {"index": pair, "enable": True}),
                     ("set_rfid_enable", {"index": pair + 1, "enable": True})]
        return sent

    def test_read_slot_power_sequence_order(self, monkeypatch):
        reader, unit = ace2_rfid_rig(ACE2_RFID_RESTORING)
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        assert reader.read_slot(0) is ACE2_RFID_PLA
        assert unit._ace.commands == [
            ("set_rfid_enable", {"index": 0, "enable": False}),
            ("set_rfid_enable", {"index": 1, "enable": False}),
            ("mfrc522_reader_power", {"arg": 1}),
            ("mfrc522_reader_power", {"arg": 0}),
            ("set_rfid_enable", {"index": 0, "enable": True}),
            ("set_rfid_enable", {"index": 1, "enable": True})]
        assert tags.slots == [0]
        assert unit.printer.logger.messages == []

    @pytest.mark.parametrize("phys_slot,reader_idx,on_arg,off_arg", [
        (0, 0, 0x00001, 0x00000), (1, 0, 0x00001, 0x00000),
        (2, 1, 0x10001, 0x10000), (3, 1, 0x10001, 0x10000)])
    def test_read_slot_reader_index_mapping(self, monkeypatch, phys_slot, reader_idx,
                                            on_arg, off_arg):
        reader, unit = ace2_rfid_rig(ACE2_RFID_RESTORING)
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        reader.read_slot(phys_slot)
        # two readers cover four slots: reg r/w and power both use the pair index
        assert unit._ace.commands == self._sequence(reader_idx * 2, on_arg, off_arg)
        assert tags.slots == [reader_idx]
        assert unit.printer.logger.messages == []

    def test_read_slot_per_slot_reg_index_optin(self, monkeypatch):
        reader, unit = ace2_rfid_rig(dict(ACE2_RFID_RESTORING, reader_reg_per_slot=True))
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        reader.read_slot(3)
        assert tags.slots == [3]                         # reg index is the slot itself
        assert unit._ace.commands == self._sequence(2, 0x10001, 0x10000)   # power per pair
        assert unit.printer.logger.messages == []

    def test_read_slot_reg_override_sets_chip_and_power(self, monkeypatch):
        reader, unit = ace2_rfid_rig(ACE2_RFID_RESTORING)
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        reader.read_slot(2, reg_slot=3)                  # probe reader index 3 explicitly
        assert tags.slots == [3]
        assert unit._ace.commands == self._sequence(2, 0x30001, 0x30000)   # same reader
        assert unit.printer.logger.messages == []

    def test_read_slot_disables_identify_but_skips_restore_when_autostage_skipped(
            self, monkeypatch):
        reader, unit = ace2_rfid_rig({"skip_factory_autostage": True})
        assert reader.probe_restore_identify is False    # keep identify off after the read
        Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        reader.read_slot(2)
        assert unit._ace.commands == self._sequence(2, 0x10001, 0x10000, restore=False)
        assert unit.printer.logger.messages == []

    def test_read_slot_restores_power_on_read_failure(self, monkeypatch):
        reader, unit = ace2_rfid_rig(ACE2_RFID_RESTORING)
        Ace2RfidTagScript(monkeypatch, RuntimeError("read blew up"))
        with pytest.raises(RuntimeError, match="^read blew up$"):
            reader.read_slot(0)
        # reader still powered off and identify restored on both slots
        assert unit._ace.commands == self._sequence(0, 0x1, 0x0)
        assert reader._slot_uid == {}
        assert unit.printer.logger.messages == []

    @pytest.mark.parametrize("lane_b, known, noted", [
        (True, {}, {}),                                  # the tag may be laneB's
        (False, {}, {0: "aa"}),
        (True, {1: "beef"}, {0: "aa", 1: "beef"})])
    def test_a_uid_is_noted_once_it_cant_be_the_other_slots(self, monkeypatch, lane_b, known,
                                                            noted):
        reader, _ = ace2_rfid_rig({"lane_slot_map": "laneA:0, laneB:1"},
                                  lanes=[LaneSpec("laneA", prep=True),
                                         LaneSpec("laneB", prep=lane_b)])
        reader._slot_uid.update(known)
        Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        assert reader.read_slot(0) is ACE2_RFID_PLA
        assert reader._slot_uid == noted

    def test_the_siblings_known_tag_is_halted(self, monkeypatch):
        reader, _ = ace2_rfid_rig({"lane_slot_map": "laneA:0, laneB:1"},
                                  lanes=[LaneSpec("laneA", prep=True),
                                         LaneSpec("laneB", prep=True)])
        reader._slot_uid[1] = "beef"
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        reader.read_slot(0)
        excluded = tags.calls[0]["is_excluded"]
        assert (excluded("beef"), excluded("aa")) == (True, False)

    def test_power_off_exception_logged(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        unit._ace.set_reply("mfrc522_reader_power", lambda params: (
            {} if params["arg"] & 1 else RuntimeError("power off wedged")))
        Ace2RfidTagScript(monkeypatch, {"uid": "aa", "tag_type": "MifareClassic1k",
                                        "filament": None})
        assert reader.read_slot(0)["uid"] == "aa"
        logger = unit.printer.logger
        assert logger.messages == [("error", "ACE2 RFID: reader power-off failed")]
        assert logger.calls[0][2]["traceback"].splitlines()[-1] == (
            "RuntimeError: power off wedged")

    def test_a_reader_that_will_not_power_on_gets_identify_back(self):
        reader, unit = ace2_rfid_rig(ACE2_RFID_RESTORING)
        unit._ace.set_reply("mfrc522_reader_power", lambda params: (
            RuntimeError("power on wedged") if params["arg"] & 1 else {}))
        with pytest.raises(RuntimeError, match="^power on wedged$"):
            reader.read_slot(0)
        assert unit._ace.commands == self._sequence(0, 0x1, 0x0)
        assert unit.printer.logger.messages == []

    def test_reenable_exception_logged(self, monkeypatch):
        reader, unit = ace2_rfid_rig({"restore_identify": True,
                                      "skip_factory_autostage": False})
        unit._ace.async_hook = lambda method, params: (
            RuntimeError("enable wedged") if params.get("enable") else None)
        Ace2RfidTagScript(monkeypatch, {"uid": "aa", "tag_type": "MifareClassic1k",
                                        "filament": None})
        reader.read_slot(0)
        assert unit.printer.logger.messages == [
            ("error", "ACE2 RFID: re-enable identify failed"),
            ("error", "ACE2 RFID: re-enable identify failed")]
        assert unit._ace.commands == self._sequence(0, 0x1, 0x0)


class TestAFCACE2RFIDReadLane:
    def test_missing_slot_raises(self):
        reader, unit = ace2_rfid_rig()
        with pytest.raises(CommandError) as err:
            reader.read_lane("ghost", gcmd="callback")
        assert str(err.value) == "lane 'ghost' has no ACE2 reader slot (set lane_slot_map)"
        assert unit._ace.commands == []
        assert unit.printer.logger.messages == []

    def test_no_tag_logs(self, monkeypatch):
        reader, unit = ace2_rfid_rig({"lane_slot_map": "laneA:0"})
        Ace2RfidTagScript(monkeypatch, None)
        assert reader.read_lane("laneA", gcmd="callback") is None
        assert unit.printer.logger.messages == [("info", "ACE2 RFID: no tag read on slot 0")]

    def test_applies_to_lane(self, monkeypatch):
        reader, unit = ace2_rfid_rig(lanes=[LaneSpec("laneA", prep=True)])
        tag = {"uid": "aa", "tag_type": "MifareClassic1k",
               "filament": {"type": "PLA", "manufacturer": "Bambu", "color_argb": 0xFF112233}}
        Ace2RfidTagScript(monkeypatch, tag)
        lane = unit.printer.afc.lanes["laneA"]
        applied = ace2_rfid_gcmd_spy(monkeypatch, reader, "apply_to_lane")
        gcmd = make_gcmd()
        assert reader.read_lane("laneA", gcmd=gcmd) is tag
        assert applied == [gcmd]
        assert lane.material == "PLA"
        assert lane.color == "#112233"
        assert reader.last_reads_status()["laneA"]["uid"] == "aa"
        assert unit.printer.logger.messages == []
        assert unit.printer.gcode.messages == [
            ("info", "ACE2 RFID: read spool on laneA\n  Name: Bambu PLA\n  Brand: Bambu\n"
                     "  Material: PLA\n  Color: #112233\n  Diameter: 1.75mm\n  Tag UID: aa")]

    @pytest.mark.parametrize("next_spool,keep,said", [
        (7, True, [("info", "ACE2 RFID: laneA keeps spool #7, which was set for this load")]),
        (None, False, [])])
    def test_a_spool_set_for_the_insert_stays_on_the_lane(self, monkeypatch, next_spool, keep,
                                                          said):
        reader, unit = ace2_rfid_rig(lanes=[LaneSpec("laneA", prep=True)])
        unit.printer.afc.spoolman = "http://spoolman:7912"
        Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        applied = Recorder()
        monkeypatch.setattr(reader, "apply_to_lane", applied)
        reader.read_lane("laneA", gcmd="callback", next_spool=next_spool)
        assert applied.calls == [((unit.printer.afc.lanes["laneA"], ACE2_RFID_PLA),
                                  {"gcmd": "callback", "keep": keep})]
        assert unit.printer.logger.messages == said

    def test_without_afc_the_tag_is_returned_unapplied(self, monkeypatch):
        reader, unit = ace2_rfid_rig(lanes=[LaneSpec("laneA", prep=True)])
        Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        reader.afc = None
        assert reader.read_lane("laneA", gcmd="callback") is ACE2_RFID_PLA
        assert unit.printer.afc.lanes["laneA"].material is None
        assert reader.last_reads_status() == {}
        assert unit.printer.gcode.messages == []
        assert unit.printer.logger.messages == []


class TestAFCACE2RFIDScanSlot:
    SCAN = {"lane_slot_map": "scan_lane:0", "scan_interval": 0.05, "scanner_confirm_reads": 1}

    @staticmethod
    def _at_reader(monkeypatch: pytest.MonkeyPatch, *uids: str) -> None:
        """
        Put tags at the reader as the scan starts.

        :param monkeypatch: the test's monkeypatch
        :param uids: their UIDs
        """
        monkeypatch.setattr(ace2_rfid_module, "MifareClassic", lambda mfrc: types.SimpleNamespace(
            list_tags=lambda: list(uids)))

    def test_scan_slot_reads_until_tag_then_powers_off(self, monkeypatch):
        reader, unit = ace2_rfid_rig(self.SCAN)
        self._at_reader(monkeypatch)
        found = {"uid": "beef", "filament": {"type": "PLA"}}
        tags = Ace2RfidTagScript(monkeypatch, None, None, found)
        assert reader._scan_slot(0, duration=5.0) is found
        assert tags.slots == [0, 0, 0]                   # two misses, then the decode
        assert unit._ace.commands == [
            ("set_rfid_enable", {"index": 0, "enable": False}),
            ("set_rfid_enable", {"index": 1, "enable": False}),
            ("mfrc522_reader_power", {"arg": 1}),        # powered on to read
            ("mfrc522_reader_power", {"arg": 0})]        # and off when done
        assert unit.printer.gcode.messages == ace2_rfid_hold_prompt("slot 0")
        assert unit.printer.logger.messages == []

    def test_scan_prefers_full_decode_over_uid_only(self, monkeypatch):
        reader, unit = ace2_rfid_rig(self.SCAN)
        full = {"uid": "beef", "filament": {"type": "PLA", "manufacturer": "Snapmaker"}}
        tags = Ace2RfidTagScript(monkeypatch, {"uid": "beef", "filament": None}, full)
        assert reader._scan_slot(0, duration=5.0) is full   # not the UID-only read
        assert len(tags.slots) == 2
        assert unit.printer.gcode.messages == ace2_rfid_hold_prompt("slot 0")   # shown once
        assert unit.printer.logger.messages == []

    def test_scan_confirms_same_uid_over_consecutive_reads(self, monkeypatch):
        # With confirm=2 only the same UID decoded twice in a row wins; a
        # different UID in between resets the streak.
        reader, unit = ace2_rfid_rig(dict(self.SCAN, scanner_confirm_reads=2))
        good = {"uid": "beef", "filament": {"type": "PLA"}}
        stray = {"uid": "cafe", "filament": {"type": "ABS"}}
        tags = Ace2RfidTagScript(monkeypatch, stray, good, stray, good, good)
        assert reader._scan_slot(0, duration=10.0) is good
        assert len(tags.slots) == 5
        assert unit.printer.gcode.messages == ace2_rfid_hold_prompt("slot 0")
        assert unit.printer.logger.messages == []

    def test_scan_returns_none_without_full_decode(self, monkeypatch):
        # Only ever a UID (the decode never completes): not trusted.
        reader, unit = ace2_rfid_rig(self.SCAN)
        Ace2RfidTagScript(monkeypatch, {"uid": "beef", "filament": None})
        assert reader._scan_slot(0, duration=2.0) is None
        assert unit.printer.logger.messages == [
            ("info", "ACE2 RFID scan: no full decode; saw UID(s) beef (uid-only, no decode)"),
            ("info", "ACE2 RFID scan: no tag on slot 0 in 2s")]
        assert unit.printer.gcode.messages == ace2_rfid_hold_prompt("slot 0") + [
            ("raw", "// action:prompt_end")]             # the dialog is closed again

    def test_a_tag_that_answers_but_does_not_read_is_logged(self, monkeypatch):
        reader, unit = ace2_rfid_rig(self.SCAN)
        Ace2RfidTagScript(monkeypatch, lambda **how: how["seen"].append(("beef", 0x08, False)))
        assert reader._scan_slot(0, duration=2.0) is None
        assert unit.printer.gcode.messages == ace2_rfid_hold_prompt("slot 0") + [
            ("raw", "// action:prompt_end")]
        assert unit.printer.logger.messages == [
            ("info", "ACE2 RFID scan: no full decode; saw UID(s) beef"),
            ("info", "ACE2 RFID scan: no tag on slot 0 in 2s")]

    def test_the_presented_tag_is_not_noted_as_the_slots(self, monkeypatch):
        # It is on a spool in the user's hand. The slot can hold another one.
        reader, unit = ace2_rfid_rig(self.SCAN)
        Ace2RfidTagScript(monkeypatch, {"uid": "new", "filament": {"type": "PLA"}})
        assert reader._scan_slot(0, duration=5.0)["uid"] == "new"
        assert reader._slot_uid == {}
        assert unit.printer.gcode.messages == ace2_rfid_hold_prompt("slot 0")
        assert unit.printer.logger.messages == []

    @pytest.mark.parametrize("name, label", [("scan_lane", "lane1"), ("", "slot 1")])
    def test_a_second_unknown_tag_at_the_reader_is_told(self, monkeypatch, name, label):
        # Either one could be on the other slot's spool.
        lanes = [LaneSpec("scan_lane", slot=0)] + (
            [LaneSpec("lane1", slot=1, prep=True)] if name else [])
        reader, unit = ace2_rfid_rig(self.SCAN, lanes=lanes)
        self._at_reader(monkeypatch, "beef", "cafe")
        tags = Ace2RfidTagScript(monkeypatch, {"uid": "cafe", "filament": {"type": "PLA"}})
        assert reader._scan_slot(0, duration=5.0, lane_name=name) is None
        assert tags.slots == []
        assert unit.printer.gcode.messages == [
            ("info", f"ACE2 RFID scan: {label}'s tag is at the reader it shares with "
                     f"{name or 'slot 0'} too. Turn {label}'s spool about a quarter turn by "
                     f"hand and scan again.")]
        assert unit.printer.logger.messages == []
        assert unit._ace.commands[-1] == ("mfrc522_reader_power", {"arg": 0})

    def test_a_known_tag_on_the_other_slot_is_read_past(self, monkeypatch):
        reader, unit = ace2_rfid_rig(self.SCAN, lanes=[
            LaneSpec("scan_lane", slot=0), LaneSpec("lane1", slot=1, prep=True)])
        reader._slot_uid[1] = "cafe"
        found = {"uid": "beef", "filament": {"type": "PLA"}}
        tags = Ace2RfidTagScript(monkeypatch, found)
        assert reader._scan_slot(0, duration=5.0) is found
        excluded = tags.calls[0]["is_excluded"]
        assert (excluded("cafe"), excluded("beef")) == (True, False)

    def test_a_read_error_is_logged_and_the_scan_goes_on(self, monkeypatch):
        reader, unit = ace2_rfid_rig(self.SCAN)
        found = {"uid": "beef", "filament": {"type": "PLA"}}
        tags = Ace2RfidTagScript(monkeypatch, RuntimeError("crc"), found)
        assert reader._scan_slot(0, duration=5.0) is found
        assert len(tags.slots) == 2
        assert unit.printer.logger.messages == [("error", "ACE2 RFID scan: read error")]
        assert unit.printer.logger.calls[0][2]["traceback"].splitlines()[-1] == (
            "RuntimeError: crc")

    def test_a_decode_without_a_uid_is_returned(self, monkeypatch):
        reader, unit = ace2_rfid_rig(self.SCAN)
        found = {"uid": None, "filament": {"type": "PLA"}}
        Ace2RfidTagScript(monkeypatch, found)
        assert reader._scan_slot(0, duration=5.0) is found
        assert unit.printer.gcode.messages == []
        assert unit.printer.logger.messages == []

    def test_teardown_failures_are_logged(self, monkeypatch):
        reader, unit = ace2_rfid_rig(dict(self.SCAN, skip_factory_autostage=False))
        # the power on goes through, the off does not
        unit._ace.set_reply("mfrc522_reader_power", {}, RuntimeError("power off wedged"))
        Ace2RfidTagScript(monkeypatch, {"uid": "beef", "filament": {"type": "PLA"}})
        unit._ace.async_hook = lambda method, params: (
            RuntimeError("enable wedged") if params.get("enable") else None)
        assert reader._scan_slot(0, duration=5.0)["uid"] == "beef"
        logger = unit.printer.logger
        assert logger.messages == [
            ("error", "ACE2 RFID: reader power-off failed"),
            ("error", "ACE2 RFID: re-enable identify failed"),
            ("error", "ACE2 RFID: re-enable identify failed")]
        assert [c[2]["traceback"].splitlines()[-1] for c in logger.calls] == [
            "RuntimeError: power off wedged", "RuntimeError: enable wedged",
            "RuntimeError: enable wedged"]


class TestAFCACE2RFIDScanLane:
    SCAN = {"lane_slot_map": "scan_lane:0", "scanner_lanes": "scan_lane",
            "scan_interval": 0.05, "scanner_confirm_reads": 1}
    TAG = {"uid": "abcd", "tag_type": "MifareClassic1k", "filament": {"type": "PLA"}}
    #: The summary of TAG with no Spoolman match.
    LINES = ["Name: PLA", "Material: PLA", "Diameter: 1.75mm"]

    def _rig(self, values: Optional[Dict[str, Any]] = None
             ) -> Tuple[AFC_ACE2_RFID, afcACE2]:
        """
        :param values: options over SCAN
        :return tuple: reader and unit, with scan_lane on slot 0 and Spoolman on
        """
        reader, unit = ace2_rfid_rig(dict(self.SCAN, **(values or {})),
                                     lanes=[LaneSpec("scan_lane", prep=True)])
        unit.printer.afc.spoolman = object()
        return reader, unit

    @staticmethod
    def _sync(monkeypatch: pytest.MonkeyPatch, spool: Optional[Dict[str, Any]] = None) -> Hook:
        """
        Stand in for the Spoolman sync, which answers at once with the spool it staged.

        :param monkeypatch: the test's monkeypatch
        :param spool: that spool's Spoolman record, None when it staged none
        :return Hook: the sync's calls
        """
        def answer(*args: Any, on_done: Callable[[], None], spool_out: Dict[str, Any],
                   **kwargs: Any) -> None:
            spool_out.update(spool or {})
            on_done()

        sync = Hook(answer)
        monkeypatch.setattr(ace2_rfid_module, "sync_rfid_to_spoolman", sync)
        return sync

    def test_the_tag_is_handed_to_spoolman_to_stage_its_spool(self, monkeypatch):
        reader, unit = self._rig()
        afc = unit.printer.afc
        Ace2RfidTagScript(monkeypatch, self.TAG)
        sync = self._sync(monkeypatch)
        gcmd = make_gcmd()
        assert reader.scan_lane("scan_lane", 5, gcmd=gcmd) is self.TAG
        assert len(sync.calls) == 1
        args, kwargs = sync.calls[0]
        assert args[0] is afc
        assert args[1] is afc.lanes["scan_lane"]
        assert args[2]["uid"] == "abcd" and args[2]["material"] == "PLA"
        assert args[3:] == (unit.printer.logger, "ACE2 RFID scan")
        assert sorted(kwargs) == ["allow_create", "gcmd", "on_done", "reactor", "set_next",
                                  "spool_out"]
        assert kwargs["allow_create"] is False
        assert kwargs["set_next"] is True                # staged, not applied
        assert kwargs["reactor"] is reader.reactor       # asked off the reactor
        assert kwargs["gcmd"] is gcmd
        assert afc.lanes["scan_lane"].material is None   # the scanner lane keeps nothing
        assert reader.last_reads_status()["scan_lane"]["uid"] == "abcd"
        assert unit.printer.logger.messages == []
        assert unit.printer.gcode.messages == (
            ace2_rfid_hold_prompt("scan_lane")
            + ace2_rfid_scan_popup(ACE2_RFID_SCAN_TITLE, self.LINES)
            + [("info", "ACE2 RFID scan: read uid=abcd type=PLA on scan_lane, but staged no "
                        "spool for the next load")])

    def test_the_popup_shows_the_spool_that_was_staged(self, monkeypatch):
        reader, unit = self._rig()
        printer = unit.printer
        Ace2RfidTagScript(monkeypatch, self.TAG)
        self._sync(monkeypatch, {"id": 120, "remaining_weight": 750,
                                 "filament": {"name": "Galaxy", "material": "PETG"}})
        reader.scan_lane("scan_lane", 5, gcmd="callback")
        assert printer.gcode.messages == (
            ace2_rfid_hold_prompt("scan_lane")
            + ace2_rfid_scan_popup(ACE2_RFID_SCAN_TITLE, [
                "Name: Galaxy", "Material: PETG", "Diameter: 1.75mm", "Remaining: 750g",
                "Spoolman ID: 120"])
            + [("info", "ACE2 RFID scan: staged next spool from scan_lane, uid=abcd type=PLA "
                        "(spool #120)")])
        printer.gcode.messages.clear()
        printer.reactor.advance(10.0)                    # the popup dismisses itself
        assert printer.gcode.messages == [("raw", "// action:prompt_end")]
        assert unit.printer.logger.messages == []

    def test_nothing_is_reported_until_spoolman_answered(self, monkeypatch):
        reader, unit = self._rig()
        Ace2RfidTagScript(monkeypatch, self.TAG)
        sync = Recorder()                                # still waiting for Spoolman
        monkeypatch.setattr(ace2_rfid_module, "sync_rfid_to_spoolman", sync)
        reader.scan_lane("scan_lane", 5, gcmd="callback")
        assert unit.printer.gcode.messages == ace2_rfid_hold_prompt("scan_lane")
        sync.calls[0][1]["on_done"]()
        assert unit.printer.gcode.messages == (
            ace2_rfid_hold_prompt("scan_lane")
            + ace2_rfid_scan_popup(ACE2_RFID_SCAN_TITLE, self.LINES)
            + [("info", "ACE2 RFID scan: read uid=abcd type=PLA on scan_lane, but staged no "
                        "spool for the next load")])

    def test_scan_lane_no_tag_no_sync(self, monkeypatch):
        reader, unit = self._rig()
        Ace2RfidTagScript(monkeypatch, None)
        sync = Recorder()
        monkeypatch.setattr(ace2_rfid_module, "sync_rfid_to_spoolman", sync)
        assert reader.scan_lane("scan_lane", 5, gcmd="callback") is None
        assert sync.calls == []                          # nothing staged
        assert reader.last_reads_status() == {}
        assert unit.printer.logger.messages == [
            ("info", "ACE2 RFID scan: no tag on scan_lane in 5s")]
        assert unit.printer.gcode.messages == []

    def test_scan_lane_missing_slot_raises(self):
        reader, unit = ace2_rfid_rig({"scanner_lanes": "nolane"})
        with pytest.raises(CommandError) as err:
            reader.scan_lane("nolane", 5, gcmd="callback")
        assert str(err.value) == "lane 'nolane' has no ACE2 reader slot (set lane_slot_map)"
        assert unit._ace.commands == []
        assert unit.printer.logger.messages == []

    def test_no_tag_logs_and_returns_none(self, monkeypatch):
        reader, unit = self._rig({"scan_seconds": 30.0})
        Ace2RfidTagScript(monkeypatch, None)
        assert reader.scan_lane("scan_lane", gcmd="callback") is None  # SECONDS defaults
        assert unit.printer.logger.messages == [
            ("info", "ACE2 RFID scan: no tag on scan_lane in 30s")]

    def test_a_lane_afc_does_not_know_syncs_with_the_unit_default(self, monkeypatch):
        reader, unit = self._rig({"lane_slot_map": "scan_lane:0, spare:1",
                                  "scanner_lanes": "spare", "auto_spoolman_create": True})
        Ace2RfidTagScript(monkeypatch, self.TAG)
        sync = self._sync(monkeypatch)
        assert reader.scan_lane("spare", 5, gcmd="callback") is self.TAG
        args, kwargs = sync.calls[0]
        assert args[1] is None
        assert kwargs["allow_create"] is True
        assert reader.last_reads_status()["spare"]["uid"] == "abcd"
        assert unit.printer.logger.messages == []

    def test_the_lanes_own_unit_may_allow_a_new_spool(self, monkeypatch):
        reader, unit = self._rig()
        unit.printer.afc.lanes["scan_lane"].unit_obj.auto_spoolman_create = True
        Ace2RfidTagScript(monkeypatch, self.TAG)
        sync = self._sync(monkeypatch)
        assert reader.scan_lane("scan_lane", 5, gcmd="callback") is self.TAG
        assert reader.auto_create is False
        assert sync.calls[0][1]["allow_create"] is True


class TestAFCACE2RFIDScanDone:
    def _console(self, spool: Dict[str, Any]) -> List[Tuple[str, str]]:
        """
        :param spool: Spoolman's record of the staged spool, empty for none
        :return list: the console after a scan on lane1 ended with it
        """
        reader, unit = ace2_rfid_rig()
        reader._scan_done(ACE2_RFID_SLOT_INFO, "lane1", spool)
        assert unit.printer.logger.messages == []
        return unit.printer.gcode.messages

    #: What the popup shows of the tag itself.
    TAG_LINES = ["Name: Bambu PLA", "Brand: Bambu", "Material: PLA", "Color: #112233",
                 "Diameter: 1.75mm", "Nozzle temp: 220°C", "Bed temp: 60°C",
                 "Remaining: 1000g"]

    def test_names_the_spool_it_staged(self):
        assert self._console({"id": 42}) == (
            ace2_rfid_scan_popup("Spool Scanned on lane1", self.TAG_LINES + ["Spoolman ID: 42"])
            + [("info", "ACE2 RFID scan: staged next spool from lane1, uid=aa type=PLA "
                        "(spool #42)")])

    def test_says_when_it_staged_none(self):
        assert self._console({}) == (
            ace2_rfid_scan_popup("Spool Scanned on lane1", self.TAG_LINES)
            + [("info", "ACE2 RFID scan: read uid=aa type=PLA on lane1, but staged no spool "
                        "for the next load")])


class TestAFCACE2RFIDSpoolDetails:
    #: What the tag alone gives, written out by hand.
    BASE = {"brand": "Bambu", "material": "PLA", "color": "112233", "diameter": 1.75,
            "ext": 220, "bed": 60, "weight": 1000, "name": ""}

    def test_no_spool_leaves_the_tags_own_values(self):
        reader, _ = ace2_rfid_rig()
        assert reader._spool_details(ACE2_RFID_SLOT_INFO, {}) == self.BASE

    def test_the_spools_record_wins_over_the_tag(self):
        reader, _ = ace2_rfid_rig()
        spool = {"remaining_weight": 750,
                 "filament": {"name": "Galaxy", "material": "PETG", "color_hex": "#ff0000",
                              "diameter": 2.85, "settings_extruder_temp": 240,
                              "settings_bed_temp": 70, "vendor": {"name": "Polymaker"}}}
        assert reader._spool_details(ACE2_RFID_SLOT_INFO, spool) == {
            "brand": "Polymaker", "material": "PETG", "color": "ff0000", "diameter": 2.85,
            "ext": 240, "bed": 70, "weight": 750, "name": "Galaxy"}   # remaining preferred

    def test_weight_falls_back_when_no_remaining(self):
        reader, _ = ace2_rfid_rig()
        spool = {"remaining_weight": None, "filament": {"weight": 500, "vendor": {}}}
        assert reader._spool_details(ACE2_RFID_SLOT_INFO, spool) == dict(self.BASE, weight=500)


class TestAFCACE2RFIDNotifyScan:
    def test_full_details_popup(self):
        reader, unit = ace2_rfid_rig()
        printer = unit.printer
        reader._notify_scan(ACE2_RFID_SLOT_INFO, "lane1", {"id": 120})
        assert printer.gcode.messages == [
            ("info", "Spool Scanned on lane1:\n  Name: Bambu PLA\n  Brand: Bambu\n"
                     "  Material: PLA\n  Color: #112233\n  Diameter: 1.75mm\n"
                     "  Nozzle temp: 220°C\n  Bed temp: 60°C\n  Remaining: 1000g\n"
                     "  Spoolman ID: 120"),
            ("raw", "// action:prompt_begin Spool Scanned on lane1"),
            ("raw", "// action:prompt_text Name: Bambu PLA"),
            ("raw", "// action:prompt_text Brand: Bambu"),
            ("raw", "// action:prompt_text Material: PLA"),
            ("raw", "// action:prompt_text Color: #112233"),
            ("raw", "// action:prompt_text Diameter: 1.75mm"),
            ("raw", "// action:prompt_text Nozzle temp: 220°C"),
            ("raw", "// action:prompt_text Bed temp: 60°C"),
            ("raw", "// action:prompt_text Remaining: 1000g"),
            ("raw", "// action:prompt_text Spoolman ID: 120"),
            ("raw", "// action:prompt_footer_button OK|RESPOND TYPE=command "
                    "MSG=action:prompt_end|info"),
            ("raw", "// action:prompt_show")]
        assert [e.waketime for e in printer.reactor.pending] == [110.0]
        printer.gcode.messages.clear()
        printer.reactor.advance(10.0)                    # auto-dismiss
        assert printer.gcode.messages == [("raw", "// action:prompt_end")]
        assert printer.logger.messages == []

    def test_uid_fallback_when_no_fields(self):
        reader, unit = ace2_rfid_rig()
        reader._notify_scan({"uid": "deadbeef"}, "", {})
        assert unit.printer.gcode.messages == [
            ("info", "Spool Scanned:\n  uid: deadbeef"),
            ("raw", "// action:prompt_begin Spool Scanned"),
            ("raw", "// action:prompt_text uid: deadbeef"),
            ("raw", "// action:prompt_footer_button OK|RESPOND TYPE=command "
                    "MSG=action:prompt_end|info"),
            ("raw", "// action:prompt_show")]
        assert unit.printer.logger.messages == []

    def test_notification_error_logged(self):
        reader, unit = ace2_rfid_rig()
        reader._notify_scan(dict(ACE2_RFID_SLOT_INFO, weight_g="heavy"), "lane1", {"id": 5})
        assert unit.printer.logger.messages == fault_lines(
            "ACE2 RFID scan: notification error: could not convert string to float: 'heavy'")
        assert unit.printer.gcode.messages == []
        assert unit.printer.reactor.pending == []        # no dismiss queued either


class TestAFCACE2RFIDOnPostInsert:
    INSERT = dict(ACE2_RFID_RESTORING, read_on_insert=True, read_on_insert_attempts=1,
                  read_on_insert_delay=0.0)

    def _rig(self, values: Optional[Dict[str, Any]] = None
             ) -> Tuple[AFC_ACE2_RFID, afcACE2]:
        """
        :param values: options over INSERT
        :return tuple: reader and unit with lane1 (slot 0) and laneX (slot 1)
        """
        return ace2_rfid_rig(dict(self.INSERT, lane_slot_map="lane1:0", **(values or {})),
                             lanes=[LaneSpec("lane1", prep=True), LaneSpec("laneX", prep=True)])

    def test_auto_read_on_insert_reads_mapped_lane(self, monkeypatch):
        reader, unit = self._rig()
        printer = unit.printer
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        applied = ace2_rfid_gcmd_spy(monkeypatch, reader, "apply_to_lane")
        reader._on_post_insert(printer.afc.lanes["lane1"])
        assert tags.slots == []                          # deferred onto the reactor
        assert len(printer.reactor.pending) == 1
        printer.reactor.run_callbacks()
        assert tags.slots == [0]
        assert applied == ["callback"]
        assert printer.afc.lanes["lane1"].material == "PLA"
        assert printer.logger.messages == []
        assert printer.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n  Name: PLA\n  Material: PLA\n"
                     "  Diameter: 1.75mm\n  Tag UID: aa")]

    @pytest.mark.parametrize("spool", [7, None])
    def test_the_read_knows_the_spool_set_for_this_insert(self, monkeypatch, spool):
        reader, unit = self._rig()
        reads = Recorder(result=ACE2_RFID_PLA)
        monkeypatch.setattr(reader, "read_lane", reads)
        lane = unit.printer.afc.lanes["lane1"]
        lane._afc_staged_spool_id = spool
        reader._on_post_insert(lane)
        lane._afc_staged_spool_id = None                 # the insert is over before the read
        unit.printer.reactor.run_callbacks()
        assert reads.calls == [(("lane1",), {"gcmd": "callback", "next_spool": spool})]

    def test_auto_read_skips_unmapped_lane(self, monkeypatch):
        reader, unit = self._rig()
        reader._on_post_insert(unit.printer.afc.lanes["laneX"])
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_auto_read_disabled_by_config(self):
        reader, unit = self._rig({"read_on_insert": False})
        reader._on_post_insert(unit.printer.afc.lanes["lane1"])
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_disable_rfid_post_insert_no_read(self):
        reader, unit = self._rig({"disable_rfid": True})
        reader._on_post_insert(unit.printer.afc.lanes["lane1"])
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_post_insert_skipped_when_stage_read(self):
        reader, unit = self._rig({"stage_read": True})   # the stage probe reads instead
        reader._on_post_insert(unit.printer.afc.lanes["lane1"])
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    @pytest.mark.parametrize("staged, noted", [(False, {1: "cafe"}), (True, {0: "aa", 1: "cafe"})])
    def test_an_insert_that_is_not_staged_forgets_the_last_spools_tag(self, staged, noted):
        reader, unit = self._rig({"stage_read": True})
        reader._slot_uid.update({0: "aa", 1: "cafe"})
        lane = unit.printer.afc.lanes["lane1"]
        lane.loaded_to_hub = staged                      # the staging read noted this one
        reader._on_post_insert(lane)
        assert reader._slot_uid == noted

    def test_auto_read_retries_until_tag(self, monkeypatch):
        reader, unit = self._rig({"read_on_insert_attempts": 3})
        printer = unit.printer
        tags = Ace2RfidTagScript(monkeypatch, None, {"uid": "bb", "tag_type": "x",
                                                     "filament": None}, ACE2_RFID_PLA)
        reader._on_post_insert(printer.afc.lanes["lane1"])
        printer.reactor.run_callbacks()
        assert tags.slots == [0, 0]                      # stopped on the first tag
        assert printer.logger.messages == [("info", "ACE2 RFID: no tag read on slot 0")]
        assert printer.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n  Diameter: 1.75mm\n  Tag UID: bb")]


class TestAFCACE2RFIDAutoRead:
    def test_command_error_logged_and_returns(self, monkeypatch):
        reader, unit = ace2_rfid_rig({"read_on_insert_attempts": 3})
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        reader._auto_read("ghost", gcmd="callback")
        assert unit.printer.logger.messages == [
            ("info", "ACE2 RFID auto-read ghost: lane 'ghost' has no ACE2 reader slot (set "
                     "lane_slot_map)")]                  # once: no retry after a user error
        assert tags.slots == []

    def test_retries_then_reports_no_tag(self, monkeypatch):
        reader, unit = ace2_rfid_rig(dict(ACE2_RFID_RESTORING, lane_slot_map="lane1:0",
                                          read_on_insert_attempts=2,
                                          read_on_insert_delay=0.1))
        printer = unit.printer
        tags = Ace2RfidTagScript(monkeypatch, RuntimeError("glitch"))
        reader._auto_read("lane1", gcmd="callback")
        assert tags.slots == [0, 0]
        assert printer.logger.messages == [
            ("error", "ACE2 RFID auto-read failed for lane1"),
            ("error", "ACE2 RFID auto-read failed for lane1"),
            ("info", "ACE2 RFID auto-read lane1: no tag after 2 attempts")]
        assert printer.logger.calls[0][2]["traceback"].splitlines()[-1] == (
            "RuntimeError: glitch")
        # each read settles 0.2s; the 0.1s retry delay runs between the two only
        assert printer.reactor.now == pytest.approx(100.5)

    def test_no_delay_between_attempts_when_delay_is_zero(self, monkeypatch):
        reader, unit = ace2_rfid_rig(dict(ACE2_RFID_RESTORING, lane_slot_map="lane1:0",
                                          read_on_insert_attempts=2,
                                          read_on_insert_delay=0.0))
        Ace2RfidTagScript(monkeypatch, None)
        reader._auto_read("lane1", gcmd="callback")
        assert unit.printer.reactor.now == pytest.approx(100.4)
        assert unit.printer.logger.messages == [
            ("info", "ACE2 RFID: no tag read on slot 0"),
            ("info", "ACE2 RFID: no tag read on slot 0"),
            ("info", "ACE2 RFID auto-read lane1: no tag after 2 attempts")]

    def test_success_stops_without_logging(self, monkeypatch):
        reader, unit = ace2_rfid_rig({"lane_slot_map": "lane1:0", "read_on_insert_attempts": 3})
        tags = Ace2RfidTagScript(monkeypatch, ACE2_RFID_PLA)
        reads = ace2_rfid_gcmd_spy(monkeypatch, reader, "read_lane")
        gcmd = make_gcmd()
        reader._auto_read("lane1", gcmd=gcmd)
        assert tags.slots == [0]
        assert reads == [gcmd]
        assert unit.printer.logger.messages == []

    def test_auto_read_with_no_tag_applies_defaults(self, monkeypatch):
        reader, _, lane = ace2_rfid_untagged_rig()
        monkeypatch.setattr(reader, "read_lane", Recorder(result=None))
        reader._auto_read("lane0", gcmd="callback")
        assert lane.material == "PLA"
        assert reader.logger.messages == [
            ("info", "ACE2 RFID auto-read lane0: no tag after 3 attempts"),
            ("info", "ACE2 RFID: lane0 has no readable tag; AFC defaults applied "
                     "(material PLA, color #ffffff)")]

    def test_auto_read_of_an_undecodable_tag_applies_defaults(self, monkeypatch):
        reader, _, lane = ace2_rfid_untagged_rig()
        monkeypatch.setattr(reader, "read_lane",
                            Recorder(result={"uid": "04a1b2c3", "filament": None}))
        reader._auto_read("lane0", gcmd="callback")
        assert lane.material == "PLA"
        assert reader.logger.messages == [
            ("info", "ACE2 RFID: lane0 has no readable tag; AFC defaults applied "
                     "(material PLA, color #ffffff)")]

    def test_a_decoded_tag_gets_no_defaults(self, monkeypatch):
        reader, _, lane = ace2_rfid_untagged_rig()
        monkeypatch.setattr(reader, "read_lane",
                            Recorder(result={"uid": "04a1b2c3", "filament": {"type": "ABS"}}))
        reader._auto_read("lane0", gcmd="callback")
        assert lane.material == ""
        assert reader.logger.messages == []


class TestAFCACE2RFIDRfidEnabled:
    def test_rfid_enabled_uses_configured_map_as_allowlist(self):
        reader, unit = ace2_rfid_rig({"lane_slot_map": "lane1:1"}, lanes=["lane0", "lane1"])
        assert reader._rfid_enabled("lane1") is True
        assert reader._rfid_enabled("lane0") is False    # on the ACE, but not allowed

    def test_rfid_enabled_auto_from_ace_when_no_map(self):
        reader, unit = ace2_rfid_rig(lanes=["lane0", "lane1"])
        assert reader._rfid_enabled("lane0") is True
        assert reader._rfid_enabled("laneX") is False
        reader.ace2 = types.SimpleNamespace()            # no map at all: nothing enabled
        assert reader._rfid_enabled("lane0") is False


class TestAFCACE2RFIDLaneAtSlot:
    def test_none_when_no_afc(self):
        reader, unit = ace2_rfid_rig(lanes=[LaneSpec("laneA", slot=2)])
        reader.afc = None
        assert reader._lane_at_slot(2) is None

    def test_finds_lane_via_ace_map(self):
        reader, unit = ace2_rfid_rig(lanes=[LaneSpec("laneA", slot=2)])
        assert reader._lane_at_slot(2) is unit.printer.afc.lanes["laneA"]

    def test_none_when_slot_unmapped(self):
        reader, unit = ace2_rfid_rig(lanes=[LaneSpec("laneA", slot=2)])
        assert reader._lane_at_slot(7) is None

    def test_a_mapped_name_afc_does_not_know_is_skipped(self):
        reader, _ = ace2_rfid_rig({"lane_slot_map": "ghost:2"}, lanes=["lane1"])
        assert reader._lane_at_slot(2) is None


class TestAFCACE2RFIDIsSiblingTag:
    @staticmethod
    def _reader(sibling_present: bool = True,
                session_uid: Optional[str] = None) -> AFC_ACE2_RFID:
        """
        Reader 1 serves slots 2 (lane2, active) and 3 (lane3, the sibling).

        :param sibling_present: lane3 holds a spool
        :param session_uid: the UID this session read on slot 3
        :return AFC_ACE2_RFID: the reader
        """
        reader, unit = ace2_rfid_rig(
            dict(ACE2_RFID_RESTORING, lane_slot_map="lane2:2, lane3:3"),
            lanes=[LaneSpec("lane2", slot=2), LaneSpec("lane3", slot=3, prep=sibling_present)])
        if session_uid is not None:
            reader._slot_uid[3] = session_uid
        return reader

    def test_is_sibling_tag_by_session_uid(self):
        assert self._reader(session_uid="beef")._is_sibling_tag(2, "beef") is True

    def test_is_sibling_tag_false_without_a_session_read(self):
        assert self._reader()._is_sibling_tag(2, "4cb2dea6") is False

    def test_is_sibling_tag_false_when_sibling_absent(self):
        # the spool left the sibling slot, so its old tag no longer collides
        reader = self._reader(sibling_present=False, session_uid="4cb2dea6")
        assert reader._is_sibling_tag(2, "4cb2dea6") is False

    def test_is_sibling_tag_false_when_dedup_disabled(self):
        reader = self._reader(session_uid="4cb2dea6")
        reader.shared_reader_dedup = False
        assert reader._is_sibling_tag(2, "4cb2dea6") is False


class TestAFCACE2RFIDSiblingPresent:
    @staticmethod
    def _reader(prep: bool) -> AFC_ACE2_RFID:
        """
        :param prep: lane3 (slot 3) holds a spool
        :return AFC_ACE2_RFID: the reader
        """
        reader, _ = ace2_rfid_rig(lanes=[LaneSpec("lane2", slot=2),
                                         LaneSpec("lane3", slot=3, prep=prep)])
        return reader

    def test_a_loaded_lane_is_present(self):
        assert self._reader(True)._sibling_present(3) is True

    def test_an_empty_lane_is_absent(self):
        reader = self._reader(False)
        reader.afc.lanes["lane3"].prep_state = False
        assert reader._sibling_present(3) is False

    def test_a_slot_without_a_lane_counts_as_present(self):
        assert self._reader(False)._sibling_present(0) is True


class TestAFCACE2RFIDSiblingRuledOut:
    @pytest.mark.parametrize("lane3, known, dedup, ruled_out", [
        (False, {}, True, True),                         # no spool there
        (True, {3: "cafe"}, True, True),                 # its tag is known
        (True, {}, True, False),
        (True, {2: "beef"}, True, False),
        (True, {3: "cafe"}, False, False)])              # known, but not to be passed over
    def test_a_tag_may_be_the_siblings(self, lane3, known, dedup, ruled_out):
        reader, _ = ace2_rfid_rig({"shared_reader_dedup": dedup},
                                  lanes=[LaneSpec("lane2", slot=2, prep=True),
                                         LaneSpec("lane3", slot=3, prep=lane3)])
        reader._slot_uid.update(known)
        assert reader._sibling_ruled_out(2) is ruled_out


class TestAFCACE2RFIDSuppressAssist:
    def test_an_active_assist_is_stopped_by_the_unit_else_on_the_wire(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        stop = Recorder()
        monkeypatch.setattr(unit, "_stop_feed_assist", stop)
        unit._feed_assist_active = {0, 3}
        reader._suppress_assist((0, 1))
        assert reader._assist_slots == (0, 1)
        assert unit._assist_suppressed == {0, 1}
        assert stop.calls == [((0,), {})]                # slot 3 was not asked for
        assert unit._ace.commands == [("stop_feed_assist", {"index": 1})]
        assert reader.logger.messages == ace2_rfid_assist_off(0, 1)

    def test_a_slot_the_user_turned_off_stays_off(self):
        reader, unit = ace2_rfid_rig()
        unit._assist_suppressed = {1}                    # AFC_ACE_FEED_ASSIST ENABLE=0
        reader._suppress_assist((0, 1))
        assert reader._assist_slots == (0,)
        assert unit._assist_suppressed == {0, 1}
        reader._restore_assist()
        assert unit._assist_suppressed == {1}

    def test_a_failed_stop_is_logged_and_the_next_slot_still_stopped(self):
        reader, unit = ace2_rfid_rig()
        unit._ace.set_reply("stop_feed_assist", RuntimeError("assist wedged"), {})
        reader._suppress_assist((0, 1))
        assert unit._ace.commands == [("stop_feed_assist", {"index": s}) for s in (0, 1)]
        assert unit._assist_suppressed == {0, 1}
        assert reader.logger.messages == [
            ("error", "ACE2 RFID: failed to stop feed assist on slot 0")
            ] + ace2_rfid_assist_off(1)
        assert reader.logger.calls[0][2]["traceback"].splitlines()[-1] == (
            "RuntimeError: assist wedged")


class TestAFCACE2RFIDRestoreAssist:
    def test_releases_every_held_slot(self):
        reader, unit = ace2_rfid_rig()
        unit._assist_suppressed = {0, 1, 3}
        reader._assist_slots = (0, 1)
        reader._restore_assist()
        assert reader._assist_slots is None
        assert unit._assist_suppressed == {3}
        assert reader.logger.messages == [
            ("debug", "ACE2 RFID: feed assist restored on slot 0"),
            ("debug", "ACE2 RFID: feed assist restored on slot 1")]

    def test_nothing_held_does_nothing(self):
        reader, unit = ace2_rfid_rig()
        unit._assist_suppressed = {0}
        reader._restore_assist()
        assert unit._assist_suppressed == {0}
        assert reader.logger.messages == []


class TestAFCACE2RFIDProbeExcluder:
    def test_dedup_off_means_no_excluder(self):
        reader, _ = ace2_rfid_rig({"shared_reader_dedup": False})
        reader._slot_uid[1] = "beef"
        assert reader._probe_excluder(0) is None

    def test_an_unknown_sibling_tag_means_no_excluder(self):
        reader, _ = ace2_rfid_rig()
        assert reader._probe_excluder(0) is None

    def test_the_excluder_halts_only_the_siblings_tag(self):
        reader, _ = ace2_rfid_rig(lanes=[LaneSpec("lane0", slot=0),
                                         LaneSpec("lane1", slot=1, prep=True)])
        reader._slot_uid[1] = "beef"
        excl = reader._probe_excluder(0)
        assert (excl("beef"), excl("cafe")) == (True, False)


class TestAFCACE2RFIDSiblingMayTurn:
    @pytest.mark.parametrize("printing, tool_loaded, may_turn", [
        (True, True, True), (True, False, False), (False, True, False)])
    def test_only_a_print_turns_the_spool_in_the_toolhead(self, printing, tool_loaded, may_turn):
        reader, _ = ace2_rfid_rig(lanes=[LaneSpec("lane2", slot=2, prep=True),
                                         LaneSpec("lane3", slot=3, prep=True, load=True,
                                                  tool_loaded=tool_loaded)], printing=printing)
        assert reader._sibling_may_turn(2) is may_turn

    def test_a_slot_without_a_lane_does_not_turn(self):
        reader, _ = ace2_rfid_rig(lanes=[LaneSpec("lane2", slot=2, prep=True)], printing=True)
        assert reader._sibling_may_turn(2) is False


class TestAFCACE2RFIDStageProbeBegin:
    @staticmethod
    def _rig(values: Optional[Dict[str, Any]] = None, **unit_options: Any
             ) -> Tuple[AFC_ACE2_RFID, afcACE2, Ace2RfidMotion]:
        """
        A spool was just put into lane1 (slot 0), 500 + 60mm from the hub. lane2
        (slot 1) shares its reader and holds a spool whose tag is not known.

        :param values: [AFC_ACE2_rfid] options
        :param unit_options: other make_ace2_unit keywords
        :return tuple: reader, unit and its motion
        """
        reader, unit = ace2_rfid_rig({"stage_initial_dist": 500, **(values or {})}, lanes=[
            LaneSpec("lane1", slot=0, prep=True, values={"dist_hub": 60}),
            LaneSpec("lane2", slot=1, prep=True, load=True)], **unit_options)
        reader._slot_uid[0] = "0ld0"                     # the last spool's
        unit.printer.afc.default_material_type = "ABS"
        return reader, unit, Ace2RfidMotion(unit)

    @staticmethod
    def _stage(reader: AFC_ACE2_RFID, gcmd: Any = "callback") -> Dict[str, Any]:
        """
        Run the event the unit sends as it starts to stage lane1.

        :param reader: the reader
        :param gcmd: command context of the load
        :return dict: what the unit gets back
        """
        ctx = {"active": False, "done": False, "initial": 500.0, "fed": 0.0, "removed": False}
        reader._stage_probe_begin(reader.afc.lanes["lane1"], ctx, gcmd)
        return ctx

    @staticmethod
    def _log(unit: afcACE2) -> List[Tuple[str, str]]:
        """
        :param unit: the unit
        :return list: what was logged, the lines about feed assist and the
            unit's own about its moves left out
        """
        return [m for m in ace2_rfid_rescan_log(unit) if "feed assist" not in m[1]]

    def test_the_spools_own_tag_is_read_on_the_way_to_the_hub(self, monkeypatch):
        reader, unit, motion = self._rig()
        ace2_rfid_field(monkeypatch, motion, {"cafe": None, "beef": 200.0})
        applied = ace2_rfid_gcmd_spy(monkeypatch, reader, "apply_to_lane")
        ctx = self._stage(reader, "sub_command")
        assert ctx == {"active": True, "done": True, "initial": 500.0, "removed": False,
                       "fed": pytest.approx(200.0, abs=6.0)}
        assert motion.pos(0) == pytest.approx(ctx["fed"], abs=1.0)
        assert reader._slot_uid == {0: "beef"}
        assert reader.afc.lanes["lane1"].material == "PLA"
        assert applied == ["sub_command"]                # the load's own gcmd, passed through
        assert self._log(unit) == [
            ("info", "ACE2 RFID lane1: tag cafe at the reader, turning the spool to see what "
                     "goes along with it"),
            ("info", "ACE2 RFID lane1: tag beef came to the reader after 192mm"),
            ("info", "ACE2 RFID lane1: read the tag +5mm from where it was seen")]
        assert unit.printer.gcode.messages == [ace2_rfid_read_out("lane1", "beef")]

    def test_the_unit_stages_the_rest(self, monkeypatch):
        reader, unit, motion = self._rig()
        ace2_rfid_field(monkeypatch, motion, {"beef": 200.0})
        lane = reader.afc.lanes["lane1"]
        unit.prep_post_load(lane, gcmd="callback")
        assert lane.loaded_to_hub is True
        assert motion.pos(0) == pytest.approx(560.0, abs=1.0)
        feeds = [c[1] for c in ace2_rfid_moves(unit) if c[0] == "feed_filament"]
        assert feeds[0]["speed"] == 25.0
        assert feeds[-1] == {"index": 0, "length": pytest.approx(360.0, abs=6.0),
                             "speed": unit.feed_speed}
        assert unit._assist_suppressed == set()          # given back at the end of it

    def test_a_tag_that_was_there_from_the_start_is_read_there(self, monkeypatch):
        # It goes back to where the insert left the lane and never past that, though the
        # tag reads best 10mm behind it: the unit's gear could lose the filament.
        reader, unit, motion = self._rig()
        stands: List[float] = []
        tags = ace2_rfid_field(monkeypatch, motion, {"beef": -10.0})
        read = tags.results[0]
        tags.results = [lambda **how: (stands.append(motion.pos(0)), read(**how))[1]]
        ctx = self._stage(reader)
        assert min(stands) >= 0.0 and len(stands) == 7 * 3
        assert (ctx["done"], ctx["fed"]) == (False, pytest.approx(30.0, abs=3.0))
        assert self._log(unit)[1:] == [
            ("info", "ACE2 RFID lane1: tag beef went along with the spool, going back to it"),
            ("info", "ACE2 RFID lane1: the tag was seen but did not read at rest"),
            ("info", "ACE2 RFID: lane1 has no readable tag; AFC defaults applied (material ABS, "
                     "color -)")]

    def test_the_search_ends_at_the_hub(self, monkeypatch):
        reader, unit, motion = self._rig()
        ace2_rfid_field(monkeypatch, motion, {"beef": 575.0})
        ctx = self._stage(reader)
        assert ctx["done"] is False and ctx["fed"] <= 560.0
        assert self._log(unit)[1] == (
            "info", "ACE2 RFID lane1: the tag was seen but did not read at rest")

    @pytest.mark.parametrize("dist, fed", [(600.0, 560.0), (300.0, 300.0)])
    def test_a_spool_without_a_tag_gets_afcs_defaults(self, monkeypatch, dist, fed):
        reader, unit, motion = self._rig({"stage_scan_dist": dist})
        ace2_rfid_field(monkeypatch, motion, {})
        assert self._stage(reader) == {"active": True, "done": False, "initial": 500.0,
                                       "fed": fed, "removed": False}
        assert reader.afc.lanes["lane1"].material == "ABS"
        assert reader._slot_uid == {}
        assert self._log(unit) == [
            ("info", f"ACE2 RFID lane1: no tag of its own came to the reader in {fed:.0f}mm"),
            ("info", "ACE2 RFID: lane1 has no readable tag; AFC defaults applied (material ABS, "
                     "color -)")]

    @pytest.mark.parametrize("values", [
        {"stage_read": False}, {"disable_rfid": True}, {"lane_slot_map": "lane2:1"}])
    def test_with_its_reads_off_the_unit_stages_the_lane_alone(self, values):
        reader, unit, _ = self._rig(values)
        assert self._stage(reader) == {"active": False, "done": False, "initial": 500.0,
                                       "fed": 0.0, "removed": False}
        assert reader._slot_uid == {}                    # forgotten all the same
        assert unit._ace.commands == []
        assert unit.printer.logger.messages == []

    def test_another_units_lane_is_left_alone(self):
        reader, unit, _ = self._rig()
        ctx: Dict[str, Any] = {}
        reader._stage_probe_begin(types.SimpleNamespace(name="elsewhere"), ctx, "callback")
        assert (ctx, reader._slot_uid) == ({}, {0: "0ld0"})
        assert unit._ace.commands == []

    def test_feed_assist_at_the_reader_stays_off_until_the_lane_is_staged(self, monkeypatch):
        reader, unit, motion = self._rig(feed_assist_active=[1, 3])
        ace2_rfid_field(monkeypatch, motion, {})
        self._stage(reader)
        assert unit._feed_assist_active == {3}           # a print may need that one
        assert unit._assist_suppressed == {0, 1}
        unit.printer.logger.clear()
        reader._stage_probe_end(reader.afc.lanes["lane1"], {})
        assert unit._assist_suppressed == set()
        assert reader._assist_slots is None
        assert unit.printer.logger.messages == [
            ("debug", f"ACE2 RFID: feed assist restored on slot {s}") for s in (0, 1)]

    @pytest.mark.parametrize("spool, keep", [(7, True), (None, False)])
    def test_a_spool_set_for_the_insert_outranks_the_tag(self, monkeypatch, spool, keep):
        reader, unit, motion = self._rig()
        unit.printer.afc.spoolman = "http://spoolman:7912"
        lane = reader.afc.lanes["lane1"]
        lane._afc_staged_spool_id = spool
        ace2_rfid_field(monkeypatch, motion, {"beef": 120.0})
        applied = Recorder()
        monkeypatch.setattr(reader, "apply_to_lane", applied)
        self._stage(reader)
        assert applied.calls == [((lane, dict(ACE2_RFID_PLA, uid="beef")),
                                  {"gcmd": "callback", "keep": keep})]

    def test_a_feed_that_fails_is_told(self, monkeypatch):
        reader, unit, motion = self._rig()
        ace2_rfid_field(monkeypatch, motion, {})
        unit._ace.set_reply("feed_filament", RuntimeError("FORBIDDEN"))
        assert self._stage(reader) == {"active": True, "done": False, "initial": 500.0,
                                       "fed": 0.0, "removed": False}
        assert self._log(unit) == [
            ("info", "ACE2 RFID lane1: the 96mm feed on slot 0 failed: FORBIDDEN"),
            ("info", "ACE2 RFID: lane1 has no readable tag; AFC defaults applied (material ABS, "
                     "color -)")]

    def test_a_distance_the_unit_cant_say_counts_as_all_of_it(self, monkeypatch):
        reader, unit, motion = self._rig()
        ace2_rfid_field(monkeypatch, motion, {})
        counts = unit._ace.replies["get_feed_info"][0]
        unit._ace.set_reply("get_feed_info", counts, RuntimeError("gone"))
        assert self._stage(reader)["fed"] == 560.0
        assert self._log(unit)[0] == (
            "info", "ACE2 RFID lane1: the 96mm feed on slot 0 failed: the unit's encoder could "
                    "not be read")

    def test_a_reader_that_does_not_answer_is_logged(self):
        reader, unit, _ = self._rig()
        unit._ace.set_reply("mfrc522_reader_power", ACETimeoutError("power on timed out"))
        assert self._stage(reader)["fed"] == 0.0
        assert self._log(unit) == [
            ("error", "ACE2 RFID: reader power-off failed"),
            ("error", "ACE2 RFID: reading lane1's tag at the insert failed"),
            ("info", "ACE2 RFID: lane1 has no readable tag; AFC defaults applied (material ABS, "
                     "color -)")]
        assert ace2_rfid_traced(unit) == [m for _, m in self._log(unit)[:2]]

    def test_a_tag_that_cant_be_applied_is_logged_and_the_lane_staged(self, monkeypatch):
        reader, unit, motion = self._rig()
        ace2_rfid_field(monkeypatch, motion, {"beef": 120.0})
        monkeypatch.setattr(reader, "apply_to_lane", Hook(RuntimeError("no such color")))
        ctx = self._stage(reader)
        assert (ctx["done"], ctx["fed"]) == (True, pytest.approx(120.0, abs=6.0))
        assert ace2_rfid_traced(unit) == ["ACE2 RFID: reading lane1's tag at the insert failed"]

    def test_a_spool_that_was_pulled_out_again_is_told_to_the_unit(self, monkeypatch):
        reader, unit, motion = self._rig()
        ace2_rfid_field(monkeypatch, motion, {})
        motion.empty_slots = {0}
        ctx = self._stage(reader)
        assert (ctx["done"], ctx["removed"]) == (False, True)
        assert reader.afc.lanes["lane1"].material is None


class TestAFCACE2RFIDStageProbeEnd:
    def test_another_units_lane_is_left_alone(self):
        reader, unit = ace2_rfid_rig(lanes=["lane1"])
        reader._assist_slots = (0, 1, 2, 3)
        reader._stage_probe_end(types.SimpleNamespace(name="elsewhere"), {})
        assert reader._assist_slots == (0, 1, 2, 3)
        assert unit.printer.logger.messages == []


class TestAFCACE2RFIDIsPrinting:
    def test_true_when_printing(self):
        reader, unit = ace2_rfid_rig(printing=True)
        assert reader._is_printing() is True
        unit.printer.afc.function.printing = False
        assert reader._is_printing() is False


class TestAFCACE2RFIDCmdACERFIDRead:
    def test_cmd_read_error_does_not_propagate(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        Ace2RfidTagScript(monkeypatch, RuntimeError("serial timed out"))
        gcmd = make_gcmd(SLOT=0)
        reader.cmd_ACE_RFID_READ(gcmd)                   # a reader glitch is not raised
        assert gcmd.messages == [("info", "ACE2 RFID: read error: serial timed out")]
        logger = unit.printer.logger
        assert logger.messages == [("error", "ACE2 RFID read failed")]
        assert logger.calls[0][2]["traceback"].splitlines()[-1] == (
            "RuntimeError: serial timed out")

    def test_cmd_read_reports_no_tag(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        Ace2RfidTagScript(monkeypatch, None)
        gcmd = make_gcmd(SLOT=0)
        reader.cmd_ACE_RFID_READ(gcmd)
        assert gcmd.messages == [("info", "ACE2 RFID: no tag found")]
        assert unit.printer.logger.messages == []

    def test_success_response_with_color(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        tags = Ace2RfidTagScript(monkeypatch, {
            "uid": "deadbeef", "tag_type": "MifareClassic1k",
            "filament": {"manufacturer": "Bambu", "type": "PLA", "color_argb": 0xFF112233}})
        gcmd = make_gcmd(SLOT=2, REG=3)                  # REG= picks the reader index
        reader.cmd_ACE_RFID_READ(gcmd)
        assert tags.slots == [3]
        assert gcmd.messages == [
            ("info", "ACE2 RFID: uid=deadbeef type=MifareClassic1k brand=Bambu material=PLA "
                     "color=112233")]
        assert unit.printer.logger.messages == []

    def test_success_response_without_color(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        tags = Ace2RfidTagScript(monkeypatch, {
            "uid": "aa", "tag_type": "MifareClassic1k",
            "filament": {"manufacturer": "", "type": "", "color_argb": None}})
        gcmd = make_gcmd(SLOT=2)                         # no REG: slot 2's own reader
        reader.cmd_ACE_RFID_READ(gcmd)
        assert tags.slots == [1]
        assert gcmd.messages == [
            ("info", "ACE2 RFID: uid=aa type=MifareClassic1k brand= material= color=")]
        assert unit.printer.logger.messages == []

    def test_lane_reads_through_its_slot(self, monkeypatch):
        reader, unit = ace2_rfid_rig({"lane_slot_map": "laneA:3"})
        tags = Ace2RfidTagScript(monkeypatch, None)
        gcmd = make_gcmd(LANE="laneA", SLOT=0)           # LANE wins over SLOT
        reads = ace2_rfid_gcmd_spy(monkeypatch, reader, "read_lane")
        reader.cmd_ACE_RFID_READ(gcmd)
        assert reads == [gcmd]
        assert tags.slots == [1]
        assert gcmd.messages == [("info", "ACE2 RFID: no tag found")]
        assert unit.printer.logger.messages == [("info", "ACE2 RFID: no tag read on slot 3")]

    def test_a_command_error_is_raised_to_the_console(self):
        reader, unit = ace2_rfid_rig()
        gcmd = make_gcmd(LANE="nope")
        with pytest.raises(CommandError) as err:
            reader.cmd_ACE_RFID_READ(gcmd)
        assert str(err.value) == "lane 'nope' has no ACE2 reader slot (set lane_slot_map)"
        assert gcmd.messages == []
        assert unit.printer.logger.messages == []


class TestAFCACE2RFIDCmdACERFIDBlocks:
    def test_bad_blocks_string(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        tags = Ace2RfidTagScript(monkeypatch, None)
        gcmd = make_gcmd(SLOT=0, BLOCKS="x,y")
        reader.cmd_ACE_RFID_BLOCKS(gcmd)
        assert gcmd.messages == [("info", "ACE2 RFID DUMP: bad BLOCKS='x,y'")]
        assert tags.slots == []                          # nothing read
        assert unit._ace.commands == []
        assert unit.printer.logger.messages == []

    def test_lane_without_slot_raises(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        tags = Ace2RfidTagScript(monkeypatch, None)
        gcmd = make_gcmd(LANE="nope", BLOCKS="5,16")
        with pytest.raises(CommandError) as err:
            reader.cmd_ACE_RFID_BLOCKS(gcmd)
        assert str(err.value) == "lane 'nope' has no ACE2 reader slot (set lane_slot_map)"
        assert tags.slots == []
        assert gcmd.messages == []
        assert unit.printer.logger.messages == []

    def test_no_tag_found(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        tags = Ace2RfidTagScript(monkeypatch, None)
        gcmd = make_gcmd(SLOT=0, BLOCKS="5,16")
        reader.cmd_ACE_RFID_BLOCKS(gcmd)
        assert tags.calls[0]["dump_blocks"] == (5, 16)
        assert gcmd.messages == [("info", "ACE2 RFID DUMP: no tag found")]
        assert unit.printer.logger.messages == []

    def test_read_error_swallowed(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        Ace2RfidTagScript(monkeypatch, RuntimeError("wedge"))
        gcmd = make_gcmd(SLOT=0, BLOCKS="5,16")
        reader.cmd_ACE_RFID_BLOCKS(gcmd)
        assert gcmd.messages == [("info", "ACE2 RFID DUMP: error: wedge")]
        logger = unit.printer.logger
        assert logger.messages == [("error", "ACE2 RFID dump failed")]
        assert logger.calls[0][2]["traceback"].splitlines()[-1] == "RuntimeError: wedge"

    def test_dump_reports_dual_color(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        tags = Ace2RfidTagScript(monkeypatch, {
            "uid": "aabb", "tag_type": "MifareClassic1k",
            # block 16: format 0x0201, count 2, second color as A, B, G, R
            "raw_blocks": {5: "112233ff", 16: "01020200ff665544"},
            "filament": {"colors_argb": [0xFF112233, 0xFF445566]}})
        gcmd = make_gcmd(SLOT=1)                         # BLOCKS defaults to 5,16
        reader.cmd_ACE_RFID_BLOCKS(gcmd)
        assert tags.calls[0]["dump_blocks"] == (5, 16)
        assert gcmd.messages == [("info", "\n".join([
            "ACE2 RFID DUMP: uid=aabb type=MifareClassic1k",
            "  block5 primary -> #112233 (a=ff)",
            "  block16 fmt=0201 color_count=2 second(ABGR bytes)=ff665544 -> #445566",
            "  VERDICT: DUAL-COLOR (count=2)",
            "  raw block 5: 112233ff",
            "  raw block 16: 01020200ff665544",
            "  decoded colors: #112233, #445566"]))]
        assert unit.printer.logger.messages == []

    def test_dump_reports_single_color_on_a_lane(self, monkeypatch):
        reader, unit = ace2_rfid_rig({"lane_slot_map": "laneA:2"})
        tags = Ace2RfidTagScript(monkeypatch, {
            "uid": "cc", "tag_type": "MifareClassic1k",
            "raw_blocks": {5: "0a0b0c", 16: "0000010000000000"}, "filament": None})
        gcmd = make_gcmd(LANE="laneA", BLOCKS="5, 16,,4")
        reader.cmd_ACE_RFID_BLOCKS(gcmd)
        assert tags.slots == [1]                         # slot 2's reader
        assert tags.calls[0]["dump_blocks"] == (5, 16, 4)
        # block 5 too short for a color; block 4 was never read
        assert gcmd.messages == [("info", "\n".join([
            "ACE2 RFID DUMP: uid=cc type=MifareClassic1k",
            "  block16 fmt=0000 color_count=1 second(ABGR bytes)=00000000 -> #000000",
            "  VERDICT: single color (count=1)",
            "  raw block 5: 0a0b0c",
            "  raw block 16: 0000010000000000",
            "  raw block 4: (not read)"]))]
        assert unit.printer.logger.messages == []

    def test_a_tag_without_raw_blocks_dumps_only_the_header(self, monkeypatch):
        reader, unit = ace2_rfid_rig()
        Ace2RfidTagScript(monkeypatch, {"uid": "dd", "tag_type": "NTAG215",
                                        "filament": {"colors_argb": []}})
        gcmd = make_gcmd(SLOT=0, BLOCKS="5")
        reader.cmd_ACE_RFID_BLOCKS(gcmd)
        assert gcmd.messages == [("info", "\n".join([
            "ACE2 RFID DUMP: uid=dd type=NTAG215",
            "  raw block 5: (not read)"]))]
        assert unit.printer.logger.messages == []


class TestAFCACE2RFIDRescanLane:
    #: The console line every rescan that gets moving starts with.
    START = ("info", "ACE2 RFID: turning lane1's spool past the reader...")
    #: The answer when no tag came past the reader.
    NO_TAG = ("info", "ACE2 RFID: no tag read on lane1 (none came past the reader); the lane is "
                      "back where it was")

    @staticmethod
    def _moves(unit: afcACE2) -> List[Tuple[str, float, float]]:
        """
        :param unit: the unit
        :return list: (method, length, speed) of each feed and unwind sent
        """
        return [(m, p["length"], p["speed"]) for m, p in ace2_rfid_moves(unit)]

    @pytest.mark.parametrize("tag_at, seen", [(210.0, 200), (470.0, 462)])
    def test_reads_applies_and_ends_where_it_started(self, monkeypatch, tag_at, seen):
        reader, unit, motion = ace2_rfid_rescan_rig()
        lane = unit.printer.afc.lanes["lane1"]
        ace2_rfid_field(monkeypatch, motion, {"beef": tag_at})
        gcmd = make_gcmd(LANE="lane1")
        reader.rescan_lane("lane1", gcmd)
        # A look at what stands still, on to the tag, back by what the feed ran on while the tag
        # was named, and a step to where it reads.
        moves = self._moves(unit)
        assert moves[:4] == [("feed_filament", 96.0, 25.0), ("feed_filament", 604.0, 25.0),
                             ("unwind_filament", 17.5, 100.0), ("feed_filament", 5.0, 25.0)]
        # then all the way back at once
        assert moves[4:] == [("unwind_filament", pytest.approx(seen + 5.0, abs=4.0), 100.0)]
        assert motion.pos(0) == pytest.approx(0.0, abs=3.0)
        assert reader._slot_uid == {0: "beef"}
        assert lane.material == "PLA"
        assert unit._operation_active is False
        assert reader._assist_slots is None
        assert unit._assist_suppressed == set()
        assert gcmd.messages == [self.START]
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(
            f"tag beef came to the reader after {seen}mm",
            "read the tag +5mm from where it was seen")
        assert unit.printer.gcode.messages == [ace2_rfid_read_out("lane1", "beef")]

    def test_both_slots_tags_at_the_reader_are_told_apart(self, monkeypatch):
        # As it was on a real unit: the other slot's spool is staged with its tag in the field.
        reader, unit, motion = ace2_rfid_rescan_rig()
        ace2_rfid_field(monkeypatch, motion, {"cafe": None, "beef": 0.0})
        reader.rescan_lane("lane1", make_gcmd(LANE="lane1"))
        assert self._moves(unit) == [("feed_filament", 96.0, 25.0),
                                     ("unwind_filament", 96.0, 100.0)]
        assert reader._slot_uid == {0: "beef"}
        assert unit.printer.afc.lanes["lane1"].material == "PLA"
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(
            "tag cafe and beef at the reader, turning the spool to see what goes along with it",
            "tag beef went along with the spool, going back to it")
        assert unit.printer.gcode.messages == [ace2_rfid_read_out("lane1", "beef")]

    def test_scans_in_a_row_do_not_walk_the_lane_away(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        motion.start_delay = 2.0                         # an ACE that is slow to start
        tags = ace2_rfid_field(monkeypatch, motion, {"beef": 260.0})
        for _ in range(3):
            gcmd = make_gcmd(LANE="lane1")
            reader.rescan_lane("lane1", gcmd)
            assert motion.pos(0) == pytest.approx(0.0, abs=3.0)
            assert gcmd.messages == [self.START]
        assert len(tags.calls) == 6                      # two reads at rest each time
        assert unit.printer.gcode.messages == [ace2_rfid_read_out("lane1", "beef")] * 3

    def test_with_the_toolhead_taken_the_lane_winds_back_and_stays_behind(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        unit.printer.afc.lanes["lane1"].hub_obj.state = True
        ace2_rfid_field(monkeypatch, motion, {"beef": -100.0})
        far: List[float] = []
        poll = reader._poll_tag
        monkeypatch.setattr(reader, "_poll_tag",
                            lambda *args: far.append(motion.pos(0)) or poll(*args))
        gcmd = make_gcmd(LANE="lane1")
        reader.rescan_lane("lane1", gcmd)
        assert self._moves(unit)[:3] == [("unwind_filament", 700.0, 100.0),
                                         ("feed_filament", 96.0, 25.0),
                                         ("feed_filament", 604.0, 25.0)]
        assert max(far) <= 0.0
        assert motion.pos(0) == pytest.approx(0.0, abs=3.0)
        assert unit.printer.afc.lanes["lane1"].material == "PLA"
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(
            "the way to its toolhead is taken, winding back 700mm first",
            "tag beef came to the reader after 590mm", "read the tag +5mm from where it was seen")

    def test_dist_and_speed_are_the_commands(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig(values={"stage_scan_speed": 40.0})
        ace2_rfid_field(monkeypatch, motion, {})
        reader.rescan_lane("lane1", make_gcmd(LANE="lane1"))
        reader.rescan_lane("lane1", make_gcmd(LANE="lane1", DIST=200, SPEED=30))
        assert self._moves(unit) == [("feed_filament", 96.0, 40.0), ("feed_filament", 604.0, 40.0),
                                     ("unwind_filament", 700.0, 100.0),
                                     ("feed_filament", 96.0, 30.0), ("feed_filament", 104.0, 30.0),
                                     ("unwind_filament", 200.0, 100.0)]

    def test_no_tag_is_reported_and_the_lane_put_back(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        ace2_rfid_field(monkeypatch, motion, {})
        gcmd = make_gcmd(LANE="lane1")
        reader.rescan_lane("lane1", gcmd)
        assert unit.printer.afc.lanes["lane1"].material is None
        assert motion.pos(0) == 0.0
        assert gcmd.messages == [self.START, self.NO_TAG]
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(
            "no tag of its own came to the reader in 700mm")
        assert unit.printer.gcode.messages == []

    def test_a_tag_that_came_but_will_not_read_is_reported(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        tags = ace2_rfid_field(monkeypatch, motion, {"beef": 210.0})
        tags.results = [None]                            # it never decodes at rest
        gcmd = make_gcmd(LANE="lane1")
        reader.rescan_lane("lane1", gcmd)
        assert motion.pos(0) == pytest.approx(0.0, abs=3.0)
        assert reader._slot_uid == {}
        assert gcmd.messages == [self.START, (
            "info", "ACE2 RFID: no tag read on lane1; the lane is back where it was")]
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(
            "tag beef came to the reader after 200mm", "the tag was seen but did not read at rest")

    def test_a_refused_feed_is_the_commands_error(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        ace2_rfid_field(monkeypatch, motion, {"beef": 210.0})
        unit._ace.set_reply("feed_filament", RuntimeError("busy"))
        gcmd = make_gcmd(LANE="lane1")
        with pytest.raises(CommandError) as err:
            reader.rescan_lane("lane1", gcmd)
        assert str(err.value) == (
            "the 96mm feed on slot 0 failed: busy; the lane is back where it was")
        assert self._moves(unit) == [("feed_filament", 96.0, 25.0)]
        assert unit._operation_active is False
        assert reader._assist_slots is None
        assert gcmd.messages == [self.START]
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(
            failed="the 96mm feed on slot 0 failed: busy")
        assert unit.printer.gcode.messages == []

    @pytest.mark.parametrize("lane1,unit_options,msg", [
        ({"tool_loaded": True}, {},
         "lane1 is loaded to the toolhead; unload it before its spool is turned past the "
         "reader"),
        ({"load": False}, {},
         "lane1 is not staged, so there is no filament to turn the spool with"),
        ({}, {"printing": True},
         "turning the spool past the reader moves filament; not while printing"),
    ])
    def test_refusals_move_nothing(self, monkeypatch, lane1, unit_options, msg):
        reader, unit, motion = ace2_rfid_rescan_rig(lane1, **unit_options)
        ace2_rfid_field(monkeypatch, motion, {"beef": 210.0})
        gcmd = make_gcmd(LANE="lane1")
        with pytest.raises(CommandError) as err:
            reader.rescan_lane("lane1", gcmd)
        assert str(err.value) == msg
        assert unit._ace.commands == []
        assert gcmd.messages == []
        assert unit.printer.logger.messages == []

    def test_a_lane_without_room_moves_nothing(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        unit.printer.afc.lanes["lane1"].hub_obj.state = True
        unit._hub_load_suppressed.add("lane1")           # unloaded since it was staged
        gcmd = make_gcmd(LANE="lane1")
        with pytest.raises(CommandError, match="^lane1's spool can't be turned past the reader"):
            reader.rescan_lane("lane1", gcmd)
        assert ace2_rfid_moves(unit) == []
        assert gcmd.messages == []

    def test_a_tag_without_a_uid_is_applied_but_not_noted(self, monkeypatch):
        reader, unit, _ = ace2_rfid_rescan_rig()
        tag = {"uid": None, "tag_type": "MifareClassic1k", "filament": {"type": "PLA"}}
        runs: List[Tuple[Any, ...]] = []
        monkeypatch.setattr(reader, "_rescan_run",
                            lambda *args: runs.append(args) or (tag, True))
        applied = Recorder()
        monkeypatch.setattr(reader, "apply_to_lane", applied)
        gcmd = make_gcmd(LANE="lane1")
        reader.rescan_lane("lane1", gcmd)
        assert runs == [("lane1", 0, 0.0, 700.0, 25.0)]
        assert reader._slot_uid == {}
        assert applied.calls == [((unit.printer.afc.lanes["lane1"], tag), {"gcmd": gcmd})]


class TestAFCACE2RFIDRescanTarget:
    @staticmethod
    def _refused(reader: AFC_ACE2_RFID, lane_name: str = "lane1") -> str:
        """
        :param reader: the reader
        :param lane_name: the lane asked for
        :return str: the refusal
        """
        with pytest.raises(StageError) as err:
            reader._rescan_target(lane_name)
        return str(err.value)

    def test_a_staged_idle_lane_is_the_target(self):
        reader, unit, _ = ace2_rfid_rescan_rig()
        assert reader._rescan_target("lane2") == (unit.printer.afc.lanes["lane2"], 1)

    def test_an_unmapped_lane(self):
        reader, _, _ = ace2_rfid_rescan_rig()
        assert self._refused(reader, "ghost") == (
            "lane 'ghost' has no ACE2 slot (set lane_slot_map)")

    def test_rfid_disabled(self):
        reader, _, _ = ace2_rfid_rescan_rig({}, {"disable_rfid": True})
        assert self._refused(reader) == "ACE2 RFID is off for lane1"

    def test_a_lane_left_out_of_the_reader_map(self):
        reader, _, _ = ace2_rfid_rescan_rig({}, {"lane_slot_map": "lane2:1"})
        assert self._refused(reader) == "ACE2 RFID is off for lane1"

    def test_a_lane_afc_does_not_know(self):
        reader, _, _ = ace2_rfid_rescan_rig()
        del reader.afc.lanes["lane1"]
        assert self._refused(reader) == "lane1 is not an AFC lane"

    def test_no_afc(self):
        reader, _, _ = ace2_rfid_rescan_rig()
        reader.afc = None
        assert self._refused(reader) == "lane1 is not an AFC lane"

    def test_loaded_to_the_toolhead(self):
        reader, _, _ = ace2_rfid_rescan_rig({"tool_loaded": True})
        assert self._refused(reader) == (
            "lane1 is loaded to the toolhead; unload it before its spool is turned past the "
            "reader")

    def test_printing(self):
        reader, _, _ = ace2_rfid_rescan_rig(printing=True)
        assert self._refused(reader) == (
            "turning the spool past the reader moves filament; not while printing")

    def test_not_staged(self):
        reader, _, _ = ace2_rfid_rescan_rig({"load": False})
        assert self._refused(reader) == (
            "lane1 is not staged, so there is no filament to turn the spool with")

    def test_no_link(self):
        reader, unit, _ = ace2_rfid_rescan_rig()
        unit._ace = None
        assert self._refused(reader) == "ACE serial not connected"

    def test_a_link_that_is_down(self):
        reader, unit, _ = ace2_rfid_rescan_rig()
        unit._ace.connected = False
        assert self._refused(reader) == "ACE serial not connected"

    def test_the_unit_is_busy(self):
        reader, unit, _ = ace2_rfid_rescan_rig()
        unit._operation_active = True
        assert self._refused(reader) == (
            "the ACE is loading or unloading; try again when it is done")


class TestAFCACE2RFIDRescanRoom:
    @staticmethod
    def _rig(taken: bool = False, bowden: float = 900.0, dist_hub: float = 250.0,
             initial: float = 330.0) -> Tuple[AFC_ACE2_RFID, afcACE2, Any]:
        """
        :param taken: another filament is in the way to lane1's toolhead
        :param bowden: mm from the hub to the toolhead
        :param dist_hub: lane1's dist_hub
        :param initial: the unit's stage_initial_dist
        :return tuple: (reader, unit, lane1)
        """
        reader, unit, _ = ace2_rfid_rescan_rig()
        unit.stage_initial_dist = initial
        lane = unit.printer.afc.lanes["lane1"]
        lane.dist_hub = dist_hub
        lane.hub_obj.state = taken
        lane.hub_obj.afc_bowden_length = bowden
        return reader, unit, lane

    @pytest.mark.parametrize("bowden, dist, room", [
        (900.0, 650.0, 650.0),
        (900.0, 200.0, 200.0),
        (500.0, 650.0, 450.0),         # ends 50mm before the toolhead
    ])
    def test_with_the_way_free_the_lane_feeds_on(self, bowden, dist, room):
        reader, unit, lane = self._rig(bowden=bowden)
        assert reader._rescan_room(lane, 0, dist) == (0.0, room)
        assert unit._ace.commands == []                  # how much is staged doesn't matter

    @pytest.mark.parametrize("dist, room", [(650.0, 501.0), (200.0, 200.0)])
    def test_with_a_filament_in_the_way_it_winds_back_first(self, dist, room):
        reader, _, lane = self._rig(taken=True)
        # 95% of the 580mm staged less the 50mm margin
        assert reader._rescan_room(lane, 0, dist) == (pytest.approx(room), pytest.approx(room))

    def test_a_toolhead_with_a_filament_is_in_the_way_too(self):
        reader, _, lane = self._rig()
        lane.extruder_obj.lane_loaded = "lane2"
        assert reader._rescan_room(lane, 0, 200.0) == (200.0, 200.0)

    @pytest.mark.parametrize("bowden, room", [(60.0, (0.0, 10.0)), (59.0, (200.0, 200.0))])
    def test_a_short_way_leaves_no_room_ahead(self, bowden, room):
        reader, _, lane = self._rig(bowden=bowden)
        assert reader._rescan_room(lane, 0, 200.0) == room

    def test_a_lane_that_feeds_straight_to_its_toolhead_winds_back(self):
        reader, _, lane = self._rig()
        lane.hub_obj = types.SimpleNamespace(state=False, move_dis=0.0)
        assert reader._rescan_room(lane, 0, 200.0) == (200.0, 200.0)

    def test_a_lane_that_may_stand_shorter_is_not_wound_back(self, monkeypatch):
        reader, _, lane = self._rig(taken=True)
        monkeypatch.setattr(reader, "_still_staged", lambda lane, slot: False)
        with pytest.raises(StageError) as err:
            reader._rescan_room(lane, 0, 650.0)
        assert str(err.value) == (
            "lane1's spool can't be turned past the reader now: the way to its toolhead is "
            "taken, and winding it back could pull it out of its slot. Unload the toolhead and "
            "scan again")

    def test_too_little_staged_is_refused(self):
        reader, _, lane = self._rig(taken=True, dist_hub=60.0, initial=0.0)
        with pytest.raises(StageError) as err:
            reader._rescan_room(lane, 0, 650.0)
        assert str(err.value) == (
            "lane1 has too little filament staged to turn its spool past the reader")


class TestAFCACE2RFIDStillStaged:
    @staticmethod
    def _staged(*counts: float, suppressed: Tuple[str, ...] = ()) -> bool:
        """
        :param counts: the motor's and the encoder's count of lane1's last
            move, none for a unit that does not answer
        :param suppressed: lanes that were unloaded since their insert
        :return bool: what it says of lane1
        """
        reader, unit, motion = ace2_rfid_rescan_rig()
        unit._hub_load_suppressed.update(suppressed)
        if counts:
            motion.counts[0] = counts
        else:
            unit._ace.set_reply("get_feed_info", RuntimeError("no answer"))
        return reader._still_staged(unit.printer.afc.lanes["lane1"], 0)

    def test_a_lane_whose_last_move_was_a_feed(self):
        assert self._staged(330.0, 317.0) is True

    def test_another_lanes_unload_does_not_count(self):
        assert self._staged(330.0, 317.0, suppressed=("lane2",)) is True

    def test_a_lane_that_was_unloaded(self):
        assert self._staged(330.0, 317.0, suppressed=("lane1",)) is False

    @pytest.mark.parametrize("counts", [(1700.0, -1675.0), (0.0, 0.0)])
    def test_a_lane_whose_last_move_pulled_it_back(self, counts):
        assert self._staged(*counts) is False

    def test_a_unit_that_does_not_answer(self):
        assert self._staged() is False


class TestAFCACE2RFIDRescanRun:
    TAG = {"uid": "beef", "tag_type": "MifareClassic1k", "filament": {"type": "PLA"}}

    def _search(self, monkeypatch: pytest.MonkeyPatch, reader: AFC_ACE2_RFID,
                pos: Optional[float], own: Any) -> List[Tuple[Any, ...]]:
        """
        Stand in for the search for lane1's tag, which then reads at rest.

        :param monkeypatch: the test's monkeypatch
        :param reader: the reader
        :param pos: where the search leaves the lane, mm past where that stood
        :param own: the UID it finds, None for none, or the exception it raises
        :return list: (slot, dist, speed, unit busy) of each call
        """
        calls: List[Tuple[Any, ...]] = []

        def find(slot: int, tags: Any, turn: Any, dist: float, speed: float, log: Any) -> Any:
            """
            :param slot: the lane's slot
            :param tags: its reader
            :param turn: the spool's turn
            :param dist: how far to feed at the most
            :param speed: the feed's speed
            :param log: step logger
            :return Any: the UID
            """
            calls.append((slot, dist, speed, reader.ace2._operation_active))
            turn.pos = pos
            if isinstance(own, BaseException):
                raise own
            return own
        monkeypatch.setattr(reader, "_find_own_tag", find)
        Ace2RfidTagScript(monkeypatch, self.TAG)
        return calls

    def test_reader_unit_and_lane_are_given_back(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        calls = self._search(monkeypatch, reader, 40.0, "beef")
        assert reader._rescan_run("lane1", 0, 0.0, 650.0, 25.0) == (self.TAG, True)
        assert calls == [(0, 650.0, 25.0, True)]
        assert motion.pos(0) == -40.0
        assert unit._operation_active is False
        assert unit._assist_suppressed == set()
        sent = [c for c in ace2_rfid_sent(unit)
                if c[0] not in ("get_feed_info", "get_sensor_state")]
        assert sent == [("stop_feed_assist", {"index": s}) for s in range(4)] + [
            ("set_rfid_enable", {"index": 0, "enable": False}),
            ("set_rfid_enable", {"index": 1, "enable": False}),
            ("mfrc522_reader_power", {"arg": 1}),
            ("mfrc522_reader_power", {"arg": 0}),
            ("set_rfid_enable", {"index": 0, "enable": True}),
            ("set_rfid_enable", {"index": 1, "enable": True}),
            ("unwind_filament", {"index": 0, "length": 40.0, "speed": 100.0, "mode": "normal"})]
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs()

    def test_identify_stays_off_when_the_unit_stages(self, monkeypatch):
        reader, unit, _ = ace2_rfid_rescan_rig(values={"skip_factory_autostage": True})
        self._search(monkeypatch, reader, 0.0, None)
        assert reader._rescan_run("lane1", 0, 0.0, 650.0, 25.0) == (None, False)
        assert [c for c in ace2_rfid_sent(unit) if c[0] == "set_rfid_enable"] == [
            ("set_rfid_enable", {"index": 0, "enable": False}),
            ("set_rfid_enable", {"index": 1, "enable": False})]

    def test_a_failed_scan_puts_the_lane_back_and_says_so(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        self._search(monkeypatch, reader, 40.0, RuntimeError("no reply"))
        with pytest.raises(StageError) as err:
            reader._rescan_run("lane1", 0, 0.0, 650.0, 25.0)
        assert str(err.value) == "no reply; the lane is back where it was"
        assert motion.pos(0) == -40.0
        assert unit._operation_active is False
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(failed="no reply")
        assert ace2_rfid_traced(unit) == ["ACE2 RFID: the scan of lane1 failed: no reply"]

    def test_a_reader_that_does_not_answer_is_no_klipper_error(self, monkeypatch):
        reader, unit, _ = ace2_rfid_rescan_rig()
        unit._ace.set_reply("mfrc522_reader_power", ACETimeoutError("power on timed out"))
        with pytest.raises(StageError) as err:
            reader._rescan_run("lane1", 0, 0.0, 650.0, 25.0)
        assert str(err.value) == "power on timed out; the lane is back where it was"
        assert ace2_rfid_moves(unit) == []

    @pytest.mark.parametrize("error, told", [
        (None, ""), (RuntimeError("no reply"), "no reply; ")])
    def test_a_way_back_that_fails_is_told_too(self, monkeypatch, error, told):
        reader, unit, _ = ace2_rfid_rescan_rig()
        self._search(monkeypatch, reader, 40.0, error or "beef")
        unit._ace.set_reply("unwind_filament", RuntimeError("jammed"))
        with pytest.raises(StageError) as err:
            reader._rescan_run("lane1", 0, 0.0, 650.0, 25.0)
        assert str(err.value) == (
            f"{told}the 40mm wind back on slot 0 failed: jammed; the lane stands 40mm past "
            f"where it was, check it before loading")
        assert unit._operation_active is False
        assert reader._assist_slots is None

    def test_a_lane_whose_place_is_unknown_is_left_alone(self, monkeypatch):
        reader, unit, _ = ace2_rfid_rescan_rig()
        self._search(monkeypatch, reader, None,
                     StageError("the 650mm feed on slot 0 failed: gone"))
        with pytest.raises(StageError) as err:
            reader._rescan_run("lane1", 0, 0.0, 650.0, 25.0)
        assert str(err.value) == (
            "the 650mm feed on slot 0 failed: gone; how far the lane stands from where it was is "
            "unknown, check it before loading")
        assert ace2_rfid_moves(unit) == []
        assert reader._assist_slots is None


class TestAFCACE2RFIDTurnAndRead:
    @staticmethod
    def _run(monkeypatch: pytest.MonkeyPatch, spots: Dict[str, Optional[float]],
             back: float = 0.0, hold: Optional[Callable[..., Any]] = None
             ) -> Tuple[Optional[str], bool, List[str]]:
        """
        Scan lane1 with tags at its reader, feeding 300mm at 25mm/s.

        :param monkeypatch: the test's monkeypatch
        :param spots: see ace2_rfid_field
        :param back: how far to wind back first, mm
        :param hold: run with the tag at rest
        :return tuple: (the UID read, whether one was the lane's, the log's steps)
        """
        reader, unit, motion = ace2_rfid_rescan_rig()
        ace2_rfid_field(monkeypatch, motion, spots)
        tag, seen = reader._turn_and_read("lane1", 0, ace2_rfid_module._SpoolTurn(unit, 0),
                                          300.0, 25.0, back=back, hold=hold)
        return ((tag or {}).get("uid"), seen,
                [m[len("ACE2 RFID lane1: "):] for _, m in ace2_rfid_rescan_log(unit)])

    def test_the_lanes_tag_is_read_past_the_other_slots(self, monkeypatch):
        assert self._run(monkeypatch, {"cafe": None, "beef": 120.0}) == ("beef", True, [
            "tag cafe at the reader, turning the spool to see what goes along with it",
            "tag beef came to the reader after 110mm",
            "read the tag +5mm from where it was seen"])

    def test_it_can_wind_back_first(self, monkeypatch):
        assert self._run(monkeypatch, {"beef": -80.0}, back=200.0) == ("beef", True, [
            "the way to its toolhead is taken, winding back 200mm first",
            "tag beef came to the reader after 110mm",
            "read the tag +5mm from where it was seen"])

    def test_a_write_runs_with_the_tag_at_rest(self, monkeypatch):
        held: List[Tuple[bool, bool]] = []
        result = self._run(monkeypatch, {"cafe": None, "beef": 0.0},
                           hold=lambda excluded: held.append((excluded("cafe"),
                                                              excluded("beef"))))
        assert held == [(True, False)]
        assert result == ("beef", True, [
            "tag cafe and beef at the reader, turning the spool to see what goes along with it",
            "tag beef went along with the spool, going back to it",
            "holding tag beef at the reader for the write"])

    def test_without_a_tag_of_its_own_nothing_is_read_or_written(self, monkeypatch):
        hold = Recorder()
        assert self._run(monkeypatch, {"cafe": None}, hold=hold) == (None, False, [
            "tag cafe at the reader, turning the spool to see what goes along with it",
            "no tag of its own came to the reader in 300mm"])
        assert hold.calls == []


class TestAFCACE2RFIDFindOwnTag:
    """Which of the tags at the reader is lane1's: "beef" turns with its spool,
    "cafe" is on lane2's, which stands still."""

    #: The step that says which tags were there from the start.
    AT_READER = "tag {} at the reader, turning the spool to see what goes along with it"

    @staticmethod
    def _find(monkeypatch: pytest.MonkeyPatch, field: Any, known: Optional[Dict[int, str]] = None,
              lane2: bool = True, dist: float = 300.0, printing: bool = False
              ) -> Tuple[Optional[str], float, List[str]]:
        """
        Look for lane1's tag, feeding at 25mm/s.

        :param monkeypatch: the test's monkeypatch
        :param field: the tags at the reader as ace2_rfid_field takes
            them, or a reader of the test's own
        :param known: tag UIDs known by slot
        :param lane2: lane2 holds a spool
        :param dist: how far to feed at the most, mm
        :param printing: a print runs off lane2's spool, which may turn then
        :return tuple: (the UID, where the lane stands then, the steps logged)
        """
        reader, unit, motion = ace2_rfid_rescan_rig(printing=printing)
        reader._slot_uid.update(known or {})
        unit.printer.afc.lanes["lane2"].prep_state = lane2
        unit.printer.afc.lanes["lane2"].tool_loaded = printing
        if isinstance(field, dict):
            ace2_rfid_field(monkeypatch, motion, field)
            field = ace2_rfid_module.MifareClassic(None)
        turn = ace2_rfid_module._SpoolTurn(unit, 0)
        log: List[str] = []
        return reader._find_own_tag(0, field, turn, dist, 25.0, log.append), turn.pos, log

    @staticmethod
    def _reader(looks: List[List[str]], polls: Iterable[str] = ()) -> Any:
        """
        :param looks: the tags each list_tags() names
        :param polls: the tag each poll names, no more come after them
        :return Any: a reader that answers so
        """
        looks, polls = iter(looks), iter(polls)
        return types.SimpleNamespace(list_tags=lambda: next(looks),
                                     next_tag=lambda wake: next(polls, None))

    @pytest.mark.parametrize("known, lane2", [({1: "cafe"}, True), ({}, False)])
    def test_a_tag_at_the_reader_is_the_lanes_when_it_cant_be_the_other_slots(
            self, monkeypatch, known, lane2):
        assert self._find(monkeypatch, {"beef": 8.0}, known, lane2) == (
            "beef", 0.0, ["tag beef is at the reader"])

    def test_the_other_slots_known_tag_is_passed_over(self, monkeypatch):
        assert self._find(monkeypatch, {"cafe": None, "beef": 8.0}, {1: "cafe"}) == (
            "beef", 0.0, ["tag beef is at the reader"])
        assert self._find(monkeypatch, {"cafe": None, "beef": 120.0}, {1: "cafe"}) == (
            "beef", pytest.approx(112.0, abs=3.0), ["tag beef came to the reader after 112mm"])

    @pytest.mark.parametrize("field, there", [
        ({"beef": 8.0}, "beef"), ({"cafe": None, "beef": 8.0}, "cafe and beef")])
    def test_the_tag_that_goes_along_with_the_spool_is_the_lanes(self, monkeypatch, field, there):
        assert self._find(monkeypatch, field) == (
            "beef", 0.0, [self.AT_READER.format(there),
                          "tag beef went along with the spool, going back to it"])

    @pytest.mark.parametrize("field, steps", [
        ({"beef": 120.0}, []), ({"cafe": None, "beef": 120.0}, [AT_READER.format("cafe")])])
    def test_once_the_others_stand_still_the_next_one_is_the_lanes(self, monkeypatch, field, steps):
        assert self._find(monkeypatch, field) == (
            "beef", pytest.approx(110.0, abs=3.0),
            steps + ["tag beef came to the reader after 110mm"])

    def test_a_tag_that_comes_before_that_has_to_leave_first(self, monkeypatch):
        # It could be the other slot's, just not heard at the start.
        assert self._find(monkeypatch, {"beef": 50.0}) == (
            "beef", pytest.approx(40.0, abs=4.0),
            ["tag beef went along with the spool, going back to it"])

    @pytest.mark.parametrize("field, known, steps", [
        ({}, {}, []),
        ({"cafe": None}, {}, [AT_READER.format("cafe")]),
        ({"cafe": None}, {1: "cafe"}, [])])
    def test_without_a_tag_of_its_own_the_lane_gets_none(self, monkeypatch, field, known, steps):
        assert self._find(monkeypatch, field, known) == (
            None, 300.0, steps + ["no tag of its own came to the reader in 300mm"])

    @pytest.mark.parametrize("spot, dist", [(250.0, 270.0), (50.0, 60.0)])
    def test_near_the_end_a_tag_is_left_behind_instead(self, monkeypatch, spot, dist):
        # There is no room to see it leave ahead, and with a print turning the other
        # spool, or before the others stood still, it has to be seen leaving.
        assert self._find(monkeypatch, {"beef": spot}, dist=dist, printing=spot == 250.0) == (
            "beef", pytest.approx(spot - 10.0, abs=4.0),
            ["tag beef went along with the spool, going back to it"])

    def test_a_turn_can_be_too_short_to_tell(self, monkeypatch):
        assert self._find(monkeypatch, {"beef": 8.0}, dist=10.0) == (
            None, pytest.approx(10.0, abs=3.0), [
                self.AT_READER.format("beef"), "no tag of its own came to the reader in 10mm"])

    @pytest.mark.parametrize("field, steps", [
        ({"beef": 120.0}, ["tag beef went along with the spool, going back to it"]),
        ({"cafe": None, "beef": 120.0}, [AT_READER.format("cafe"),
                                         "tag beef came to the reader after 110mm"])])
    def test_in_a_print_an_empty_reader_says_nothing_about_the_next_tag(
            self, monkeypatch, field, steps):
        # The print can bring the other spool's tag at any time, but only one of it.
        assert self._find(monkeypatch, field, printing=True) == (
            "beef", pytest.approx(110.0, abs=4.0), steps)

    def test_one_tag_can_hide_the_other(self, monkeypatch):
        # Once lane1's is gone the other one is heard, and then has to stand still.
        reader = self._reader([["beef"], ["cafe"], ["cafe"]])
        assert self._find(monkeypatch, reader) == (
            "beef", 0.0, [self.AT_READER.format("beef"),
                          "tag beef went along with the spool, going back to it"])

    @pytest.mark.parametrize("looks, pos", [
        ([["cafe"], ["cafe"], []], 300.0),       # it stood still before
        ([["beef", "cafe"], []], 96.0)])         # only one of them can have gone
    def test_a_tag_that_is_only_missed_is_not_the_lanes(self, monkeypatch, looks, pos):
        assert self._find(monkeypatch, self._reader(looks)) == (
            None, pos, [self.AT_READER.format(" and ".join(looks[0])),
                        f"no tag of its own came to the reader in {pos:.0f}mm"])

    def test_it_does_not_go_on_for_ever(self, monkeypatch):
        # Tag after tag comes, and none of them long enough ago to have left.
        polls = [f"{n:08x}" for n in range(20)]
        uid, _, log = self._find(monkeypatch, self._reader([[]], polls))
        assert (uid, log) == (None, ["no tag of its own came to the reader in 0mm"])


class TestAFCACE2RFIDReadAtRest:
    TAG = {"uid": "beef", "tag_type": "MifareClassic1k", "filament": {"type": "PLA"}}

    def _seek(self, monkeypatch: pytest.MonkeyPatch, *reads: Any, need_decode: bool = True
              ) -> Tuple[Optional[dict], List[float], List[str], Ace2RfidTagScript]:
        """
        Look for a tag at rest where the feed stopped, 200mm on.

        :param monkeypatch: the test's monkeypatch
        :param reads: what each read at rest answers, the last one repeats
        :param need_decode: False to settle for a tag that only answers
        :return tuple: (the tag, where the lane stood for each stop, the log, the reads)
        """
        reader, unit, _ = ace2_rfid_rescan_rig()
        turn = ace2_rfid_module._SpoolTurn(unit, 0)
        turn.pos = 200.0
        stops: List[float] = []

        def go_to(target: float, speed: float) -> None:
            """
            :param target: mm past where the lane was
            :param speed: mm/s
            """
            assert speed == 25.0
            turn.pos = target
            stops.append(target - 200.0)
        turn.go_to = go_to
        tags = Ace2RfidTagScript(monkeypatch, *reads)
        log: List[str] = []
        tag = reader._read_at_rest(reader._new_link(0, power_index=0), turn, 25.0, "excluded",
                                  log.append, need_decode=need_decode)
        return tag, stops, log, tags

    def test_a_tag_that_reads_where_it_was_seen(self, monkeypatch):
        tag, stops, log, tags = self._seek(monkeypatch, self.TAG)
        assert (tag, stops, log) == (self.TAG, [0.0], [])
        assert tags.calls[0]["is_excluded"] == "excluded"

    def test_a_read_error_goes_on_to_the_next_spot(self, monkeypatch):
        tag, stops, log, _ = self._seek(monkeypatch, RuntimeError("crc"), None, self.TAG)
        assert (tag, stops) == (self.TAG, [0.0, 5.0, -5.0])
        assert log == ["read the tag -5mm from where it was seen"]

    def test_the_search_stays_within_30mm(self, monkeypatch):
        tag, stops, log, _ = self._seek(monkeypatch, None)
        assert tag is None
        assert stops == [0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0, 20.0, -20.0, 25.0, -25.0,
                         30.0, -30.0]
        assert log == ["the tag was seen but did not read at rest"]

    @pytest.mark.parametrize("need_decode, found", [(True, False), (False, True)])
    def test_a_blank_tag_is_enough_for_a_write(self, monkeypatch, need_decode, found):
        blank = {"uid": "beef", "tag_type": "MifareClassic1k", "filament": None}
        tag, _, _, _ = self._seek(monkeypatch, blank, need_decode=need_decode)
        assert tag == (blank if found else None)


class TestAFCACE2RFIDScanInBackground:
    @staticmethod
    def _rig(monkeypatch: pytest.MonkeyPatch, result: Any) -> Tuple[AFC_ACE2_RFID, afcACE2]:
        """
        :param monkeypatch: the test's monkeypatch
        :param result: what scan_lane returns, or an exception it raises
        :return tuple: (reader, unit) with the scan marked running
        """
        reader, unit = ace2_rfid_rig({"lane_slot_map": "scan_lane:0"},
                                     lanes=[LaneSpec("scan_lane", prep=True)])

        def scan(lane_name: str, seconds: float, gcmd: Any) -> Any:
            if isinstance(result, BaseException):
                raise result
            return result

        monkeypatch.setattr(reader, "scan_lane", scan)
        reader._scan_running = True
        unit.printer.gcode.messages.clear()
        return reader, unit

    @pytest.mark.parametrize("tag", [{"uid": "abcd", "filament": {"type": "PLA"}}, None])
    def test_the_outcome_is_left_to_the_scan_to_report(self, monkeypatch, tag):
        reader, unit = self._rig(monkeypatch, tag)
        reader._scan_in_background("scan_lane", 5.0, gcmd="callback")
        assert reader._scan_running is False
        assert unit.printer.gcode.messages == []
        assert unit.printer.logger.messages == []

    def test_even_a_command_error_is_reported_not_raised(self, monkeypatch):
        reader, unit = self._rig(monkeypatch, CommandError("lane gone"))
        reader._scan_in_background("scan_lane", 5.0, gcmd="callback")
        assert reader._scan_running is False
        assert unit.printer.gcode.messages == [("info", "ACE2 RFID scan: error: lane gone")]
        assert unit.printer.logger.messages == [("error", "ACE2 RFID scan failed")]


class TestAFCACE2RFIDStageWriteAround:
    """A tag write with LANE= turns the spool the way AFC_ACE_RFID_RESCAN does and
    writes where the tag comes to rest. A blank tag answers but has nothing to
    decode, so at rest an answer is enough."""

    #: The steps of a write whose tag came 200mm into the feed.
    HELD = ("tag beef came to the reader after 200mm",
            "read the tag +5mm from where it was seen",
            "holding tag beef at the reader for the write")

    def test_a_blank_tag_is_written_at_rest_and_the_lane_put_back(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        ace2_rfid_field(monkeypatch, motion, {"beef": 210.0}, filament=None)
        seen: List[Tuple[float, bool]] = []
        reader._stage_write_around(
            "lane1", 0, lambda excluded: seen.append((motion.pos(0), unit._operation_active)))
        # written with the tag at rest and the unit's heartbeat kept off
        assert seen == [(pytest.approx(210.0, abs=6.0), True)]
        assert motion.pos(0) == pytest.approx(0.0, abs=3.0)   # back where it started
        assert unit.printer.afc.lanes["lane1"].material is None   # the write applies it
        assert reader._slot_uid == {}
        assert unit._operation_active is False
        assert reader._assist_slots is None
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(*self.HELD)
        assert unit.printer.gcode.messages == []

    def test_the_siblings_known_tag_is_excluded_from_the_write(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        ace2_rfid_field(monkeypatch, motion, {"cafe": None, "beef": 210.0}, filament=None)
        reader._slot_uid[1] = "cafe"
        got: List[Any] = []
        reader._stage_write_around("lane1", 0, got.append)
        assert len(got) == 1
        assert got[0]("cafe") is True
        assert got[0]("beef") is False
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(
            "tag beef came to the reader after 202mm", *self.HELD[1:])

    def test_the_wrong_slots_reader_is_refused(self):
        reader, unit, _ = ace2_rfid_rescan_rig()
        body = Recorder()
        with pytest.raises(StageError) as err:
            reader._stage_write_around("lane1", 1, body)
        assert str(err.value) == "lane1 is on slot 0; write it with READER=ace2:slot0"
        # The name it gives is one the write command takes.
        target, problem = rfid_write_mod.resolve_reader(reader.printer, "ace2:slot0")
        assert (target.unit, problem) == (reader, None)
        assert body.calls == []
        assert unit._ace.commands == []
        assert unit.printer.logger.messages == []

    @pytest.mark.parametrize("lane1,unit_options,msg", [
        ({"tool_loaded": True}, {},
         "lane1 is loaded to the toolhead; unload it before its spool is turned past the "
         "reader"),
        ({"load": False}, {},
         "lane1 is not staged, so there is no filament to turn the spool with"),
        ({}, {"printing": True},
         "turning the spool past the reader moves filament; not while printing"),
    ])
    def test_refusals_move_nothing(self, lane1, unit_options, msg):
        reader, unit, _ = ace2_rfid_rescan_rig(lane1, **unit_options)
        with pytest.raises(StageError) as err:
            reader._stage_write_around("lane1", 0, Recorder())
        assert str(err.value) == msg
        assert unit._ace.commands == []
        assert unit.printer.logger.messages == []

    @pytest.mark.parametrize("spots, reads, msg, steps", [
        ({}, DEFAULT, "came past", ["no tag of its own came to the reader in 700mm"]),
        ({"beef": 210.0}, None, "came to rest at",
         ["tag beef came to the reader after 200mm",
          "the tag was seen but did not read at rest"]),
    ])
    def test_without_a_tag_at_rest_nothing_is_written(self, monkeypatch, spots, reads, msg,
                                                      steps):
        reader, unit, motion = ace2_rfid_rescan_rig()
        tags = ace2_rfid_field(monkeypatch, motion, spots)
        if reads is not DEFAULT:
            tags.results = [reads]
        body = Recorder()
        with pytest.raises(StageError) as err:
            reader._stage_write_around("lane1", 0, body)
        assert str(err.value) == (
            f"no tag on lane1 {msg} the reader; the lane is back where it was")
        assert body.calls == []
        assert motion.pos(0) == pytest.approx(0.0, abs=3.0)
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(*steps)

    def test_a_failed_write_still_puts_the_lane_back(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        ace2_rfid_field(monkeypatch, motion, {"beef": 210.0}, filament=None)
        with pytest.raises(StageError) as err:
            reader._stage_write_around("lane1", 0,
                                       Recorder(raises=RuntimeError("serial went away")))
        assert str(err.value) == "serial went away; the lane is back where it was"
        assert motion.pos(0) == pytest.approx(0.0, abs=3.0)
        assert unit._operation_active is False
        assert reader._assist_slots is None
        assert ace2_rfid_rescan_log(unit) == ace2_rfid_rescan_logs(
            *self.HELD, failed="serial went away")


class TestAFCACE2RFIDApplyWrittenTag:
    def test_the_written_tag_is_applied_and_noted_for_the_slot(self, monkeypatch):
        reader, unit, motion = ace2_rfid_rescan_rig()
        applied = ace2_rfid_gcmd_spy(monkeypatch, reader, "apply_to_lane")
        gcmd = make_gcmd()
        reader.apply_written_tag("lane1", {"uid": "04ab", "tag_type": "MifareClassic1k",
                                           "filament": {"type": "PETG"}}, gcmd)
        assert applied == [gcmd]
        assert reader._slot_uid == {0: "04ab"}
        assert unit.printer.afc.lanes["lane1"].material == "PETG"
        assert unit.printer.logger.messages == []
        assert unit.printer.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n  Name: PETG\n  Material: PETG\n"
                     "  Diameter: 1.75mm\n  Tag UID: 04ab")]

    def test_a_tag_without_uid_is_applied_but_not_noted(self):
        reader, unit, motion = ace2_rfid_rescan_rig()
        reader.apply_written_tag("lane1", {"tag_type": "MifareClassic1k",
                                           "filament": {"type": "PETG"}}, "callback")
        assert reader._slot_uid == {}
        assert unit.printer.afc.lanes["lane1"].material == "PETG"
        assert unit.printer.logger.messages == []
        assert unit.printer.gcode.messages == [
            ("info", "ACE2 RFID: read spool on lane1\n  Name: PETG\n  Material: PETG\n"
                     "  Diameter: 1.75mm")]

    def test_an_unknown_lane_raises(self):
        reader, unit, motion = ace2_rfid_rescan_rig()
        with pytest.raises(RuntimeError, match="^ghost is not an AFC lane$"):
            reader.apply_written_tag("ghost", {"uid": "04ab"}, "callback")
        assert reader._slot_uid == {}
        assert unit.printer.logger.messages == []


class TestAFCACE2RFIDCmdACERFIDScan:
    SCAN = {"lane_slot_map": "scan_lane:0", "scanner_lanes": "scan_lane",
            "scan_interval": 0.05, "scanner_confirm_reads": 1}
    TAG = {"uid": "abcd", "tag_type": "MifareClassic1k", "filament": {"type": "PLA"}}
    #: The scan summary of TAG.
    LINES = ["Name: PLA", "Material: PLA", "Diameter: 1.75mm"]

    def _rig(self, values: Optional[Dict[str, Any]] = None
             ) -> Tuple[AFC_ACE2_RFID, afcACE2]:
        """
        :param values: options over SCAN
        :return tuple: reader and unit, with scan_lane on slot 0
        """
        return ace2_rfid_rig(dict(self.SCAN, **(values or {})),
                             lanes=[LaneSpec("scan_lane", prep=True)])

    def _scanned(self, *lines: str) -> List[Tuple[str, str]]:
        """
        :param lines: summary lines past the tag's own
        :return list: the console after a scan of TAG that staged no spool
        """
        return (ace2_rfid_hold_prompt("scan_lane")
                + ace2_rfid_scan_popup(ACE2_RFID_SCAN_TITLE, self.LINES + list(lines))
                + [("info", "ACE2 RFID scan: read uid=abcd type=PLA on scan_lane, but staged no "
                            "spool for the next load")])

    @staticmethod
    def _started(seconds: int) -> List[Tuple[str, str]]:
        """
        :param seconds: the scan's length
        :return list: what the command itself answers
        """
        return [("info", f"ACE2 RFID scan: present the tag to scan_lane (scanning "
                         f"{seconds}s)...")]

    def test_cmd_scan_defaults_to_sole_scanner_lane(self, monkeypatch):
        reader, unit = self._rig()
        printer = unit.printer
        printer.afc.spool.next_spool_id = None
        tags = Ace2RfidTagScript(monkeypatch, self.TAG)
        gcmd = make_gcmd()                               # no LANE: the one scanner lane
        reader.cmd_ACE_RFID_SCAN(gcmd)
        assert gcmd.messages == self._started(30)        # scan_seconds default
        printer.reactor.run_callbacks()
        assert tags.slots == [0]
        assert reader._scan_running is False
        assert printer.logger.messages == []
        assert printer.gcode.messages == self._scanned()

    def test_cmd_scan_returns_before_the_scan_runs(self, monkeypatch):
        reader, unit = self._rig()
        printer = unit.printer
        tags = Ace2RfidTagScript(monkeypatch, self.TAG)
        gcmd = make_gcmd(LANE="scan_lane")
        scans = ace2_rfid_gcmd_spy(monkeypatch, reader, "scan_lane")
        reader.cmd_ACE_RFID_SCAN(gcmd)
        assert tags.calls == []                          # the command did not scan
        assert scans == []
        assert reader._scan_running is True
        assert len(printer.reactor.pending) == 1         # handed to the reactor
        assert printer.reactor.now == 100.0
        assert gcmd.messages == self._started(30)
        assert printer.gcode.messages == []              # nothing shown before the scan
        printer.reactor.run_callbacks()
        assert scans == ["callback"]
        assert tags.slots == [0]
        assert reader._scan_running is False
        assert gcmd.messages == self._started(30)        # nothing more on the command
        assert printer.logger.messages == []
        assert printer.gcode.messages == self._scanned()

    def test_a_second_scan_is_refused_while_one_is_running(self, monkeypatch):
        reader, unit = self._rig()
        Ace2RfidTagScript(monkeypatch, self.TAG)
        first = make_gcmd()
        reader.cmd_ACE_RFID_SCAN(first)
        assert first.messages == self._started(30)
        second = make_gcmd()
        with pytest.raises(CommandError) as err:
            reader.cmd_ACE_RFID_SCAN(second)
        assert str(err.value) == "ACE2 RFID scan: a scan is already running"
        assert second.messages == []
        assert len(unit.printer.reactor.pending) == 1    # still the first scan only
        assert reader._scan_running is True
        assert unit.printer.logger.messages == []

    def test_the_running_flag_clears_even_when_the_scan_raises(self, monkeypatch):
        # Otherwise one failed scan locks the command out for good. Even a
        # command error is only reported: there is no command left to raise to.
        reader, unit = self._rig()
        printer = unit.printer
        first = make_gcmd(LANE="ghost")
        reader.cmd_ACE_RFID_SCAN(first)
        assert first.messages == [
            ("info", "ACE2 RFID scan: present the tag to ghost (scanning 30s)...")]
        printer.reactor.run_callbacks()                  # does not raise
        assert reader._scan_running is False
        assert printer.logger.messages == [("error", "ACE2 RFID scan failed")]
        assert printer.logger.calls[0][2]["traceback"].splitlines()[-1].endswith(
            "lane 'ghost' has no ACE2 reader slot (set lane_slot_map)")
        assert printer.gcode.messages == [
            ("info", "ACE2 RFID scan: error: lane 'ghost' has no ACE2 reader slot (set "
                     "lane_slot_map)")]
        gcmd = make_gcmd()
        reader.cmd_ACE_RFID_SCAN(gcmd)                   # and the command works again
        assert gcmd.messages == self._started(30)
        assert reader._scan_running is True

    def test_cmd_scan_requires_lane_when_multiple_scanners(self):
        reader, unit = self._rig({"scanner_lanes": "a, b"})
        gcmd = make_gcmd()
        with pytest.raises(CommandError) as err:
            reader.cmd_ACE_RFID_SCAN(gcmd)
        assert str(err.value) == "ACE_RFID_SCAN requires LANE= (no single scanner_lanes lane)"
        assert gcmd.messages == []
        assert reader._scan_running is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_error_swallowed(self, monkeypatch):
        reader, unit = self._rig()
        printer = unit.printer
        unit._ace.set_reply("mfrc522_reader_power", RuntimeError("glitch"), {})
        gcmd = make_gcmd(LANE="scan_lane")
        reader.cmd_ACE_RFID_SCAN(gcmd)
        assert gcmd.messages == self._started(30)
        printer.reactor.run_callbacks()
        assert reader._scan_running is False
        assert printer.logger.messages == [("error", "ACE2 RFID scan failed")]
        assert printer.logger.calls[0][2]["traceback"].splitlines()[-1] == (
            "RuntimeError: glitch")
        assert printer.gcode.messages == [("info", "ACE2 RFID scan: error: glitch")]

    def test_no_tag(self, monkeypatch):
        reader, unit = self._rig()
        printer = unit.printer
        Ace2RfidTagScript(monkeypatch, None)
        gcmd = make_gcmd(LANE="scan_lane", SECONDS=1)
        reader.cmd_ACE_RFID_SCAN(gcmd)
        assert gcmd.messages == self._started(1)
        printer.reactor.run_callbacks()
        assert reader._scan_running is False
        assert printer.logger.messages == [
            ("info", "ACE2 RFID scan: no tag on scan_lane in 1s")]
        assert printer.gcode.messages == []

    def test_an_earlier_scans_spool_is_neither_shown_nor_left_staged(self, monkeypatch):
        reader, unit = self._rig()
        printer = unit.printer
        printer.afc.spoolman = "http://spoolman:7912"
        printer.afc.moonraker = RfidSpoolmanMoonraker(
            {("GET", "/v1/info"): {"version": "0.22.1"}, ("GET", "/v1/spool"): [],
             ("GET", "/v1/spool/42"): {"id": 42, "filament": {"name": "Old spool"}}},
            logger=printer.logger)
        printer.afc.spool.next_spool_id = 42
        Ace2RfidTagScript(monkeypatch, self.TAG)
        reader.cmd_ACE_RFID_SCAN(make_gcmd(LANE="scan_lane"))
        printer.reactor.run_callbacks()
        assert printer.afc.spool.next_spool_id is None
        assert printer.logger.messages == [
            ("info", "ACE2 RFID scan: no Spoolman spool matches UID ABCD and auto-create is OFF "
                     "(set auto_spoolman_create: True in the tag reader's section to create one)")]
        assert printer.gcode.messages == self._scanned("Bed temp: 60°C")

    def test_the_tags_spool_is_staged_and_reported(self, monkeypatch):
        reader, unit = self._rig()
        printer = unit.printer
        printer.afc.spoolman = "http://spoolman:7912"
        spool = {"id": 43, "remaining_weight": 750, "extra": {"card_uids": '"ABCD"'},
                 "filament": {"id": 8, "name": "Galaxy", "material": "PLA", "diameter": 1.75}}
        printer.afc.moonraker = RfidSpoolmanMoonraker(
            {("GET", "/v1/info"): {"version": "0.22.1"}, ("GET", "/v1/spool"): [spool],
             ("GET", "/v1/spool/43"): spool,
             ("GET", "/v1/field/spool"): [{"key": "card_uids"}]}, logger=printer.logger)
        Ace2RfidTagScript(monkeypatch, self.TAG)
        reader.cmd_ACE_RFID_SCAN(make_gcmd(LANE="scan_lane"))
        printer.reactor.run_callbacks()
        assert printer.afc.spool.next_spool_id == 43
        assert printer.gcode.messages == (
            ace2_rfid_hold_prompt("scan_lane")
            + ace2_rfid_scan_popup(ACE2_RFID_SCAN_TITLE, [
                "Name: Galaxy", "Material: PLA", "Diameter: 1.75mm", "Bed temp: 60°C",
                "Remaining: 750g", "Spoolman ID: 43"])
            + [("info", "ACE2 RFID scan: staged next spool from scan_lane, uid=abcd type=PLA "
                        "(spool #43)")])


class TestAFCACE2RFIDApplyUntaggedDefaults:
    @staticmethod
    def _loose_lane(**fields: Any) -> types.SimpleNamespace:
        """
        A lane AFC does not know, with no material or color.

        :param fields: more lane attributes
        :return SimpleNamespace: the lane
        """
        return types.SimpleNamespace(name="loose", material="", color="", extruder_temp=None,
                                     bed_temp=None, **fields)

    def test_defaults_fill_an_empty_lane(self, monkeypatch):
        reader, unit, lane = ace2_rfid_untagged_rig()
        lit = Recorder()
        monkeypatch.setattr(unit, "lane_illuminate_spool", lit)
        reader._apply_untagged_defaults(lane)
        assert lane.material == "PLA"
        assert lit.calls == [((lane,), {})]
        assert reader.afc.save_vars.call_count == 1
        assert reader.logger.messages == [
            ("info", "ACE2 RFID: lane0 has no readable tag; AFC defaults applied "
                     "(material PLA, color #ffffff)")]

    def test_defaults_never_overwrite(self):
        reader, _, lane = ace2_rfid_untagged_rig()
        lane.material = "PETG"
        reader._apply_untagged_defaults("lane0")
        assert lane.material == "PETG"
        assert reader.afc.save_vars.call_count == 0
        assert reader.logger.messages == []

    def test_no_afc_does_nothing(self):
        reader, _, lane = ace2_rfid_untagged_rig()
        afc = reader.afc
        reader.afc = None
        reader._apply_untagged_defaults(lane)
        assert lane.material == ""
        assert afc.save_vars.call_count == 0
        assert reader.logger.messages == []

    def test_an_unknown_lane_name_does_nothing(self):
        reader, _, lane = ace2_rfid_untagged_rig()
        reader._apply_untagged_defaults("ghost")
        assert lane.material == ""
        assert reader.afc.save_vars.call_count == 0
        assert reader.logger.messages == []

    def test_a_lane_afc_does_not_know_is_filled_as_given(self):
        reader, _, _ = ace2_rfid_untagged_rig()
        lane = self._loose_lane(unit_obj=None)
        reader._apply_untagged_defaults(lane)
        assert lane.material == "PLA"
        assert reader.afc.save_vars.call_count == 1
        assert reader.logger.messages == [
            ("info", "ACE2 RFID: loose has no readable tag; AFC defaults applied "
                     "(material PLA, color -)")]

    def test_an_afc_without_lanes_fills_the_lane_given(self):
        reader, _, _ = ace2_rfid_untagged_rig()
        reader.afc = types.SimpleNamespace(default_material_type="ABS", default_color="#00ff00",
                                           save_vars=Recorder())
        lane = self._loose_lane(unit_obj=types.SimpleNamespace())
        reader._apply_untagged_defaults(lane)
        assert (lane.material, lane.color) == ("ABS", "#00ff00")
        assert reader.afc.save_vars.call_count == 1
        assert reader.logger.messages == [
            ("info", "ACE2 RFID: loose has no readable tag; AFC defaults applied "
                     "(material ABS, color #00ff00)")]

    def test_a_failure_is_logged(self, monkeypatch):
        reader, _, lane = ace2_rfid_untagged_rig()

        def broken(*args: Any, **kwargs: Any) -> None:
            raise RuntimeError("defaults broke")

        monkeypatch.setattr(ace2_rfid_module, "apply_filament_defaults", broken)
        reader._apply_untagged_defaults(lane)
        assert lane.material == ""
        assert reader.afc.save_vars.call_count == 0
        assert reader.logger.messages == [("error", "ACE2 RFID: applying defaults failed")]
        assert reader.logger.calls[0][2]["traceback"].splitlines()[-1] == (
            "RuntimeError: defaults broke")


def _exec_ace2_rfid_with_blocked_import(monkeypatch: pytest.MonkeyPatch, blocked: str) -> None:
    """
    Run a throwaway copy of AFC_ACE2_rfid.py with one dependency made unimportable.

    :param monkeypatch: restores the blocked sys.modules entry afterward
    :param blocked: module name whose import should fail
    """
    monkeypatch.setitem(sys.modules, blocked, None)
    spec = importlib.util.spec_from_file_location("extras._ace2_rfid_import_guard_probe",
                                                  ace2_rfid_module.__file__)
    spec.loader.exec_module(importlib.util.module_from_spec(spec))


class TestAFCACE2RFIDModuleImportGuards:
    def test_afc_utils_import_failure_raises_config_error(self, monkeypatch):
        with pytest.raises(configparser.Error) as exc_info:
            _exec_ace2_rfid_with_blocked_import(monkeypatch, "extras.AFC_utils")
        assert str(exc_info.value).startswith(
            "Error when trying to import AFC_utils.ERROR_STR")

    def test_afc_rfid_import_failure_raises_config_error(self, monkeypatch):
        with pytest.raises(configparser.Error) as exc_info:
            _exec_ace2_rfid_with_blocked_import(monkeypatch, "extras.AFC_RFID")
        assert str(exc_info.value).startswith(
            "Error trying to import AFC_RFID, please rerun install-afc.sh")


class TestLoadConfig:
    def test_builds_the_reader_from_its_section(self):
        printer = AcePrinter()
        reader = load_config(AceConfig("AFC_ACE2_rfid", printer, {"scan_seconds": 45}))
        assert type(reader) is AFC_ACE2_RFID
        assert reader.printer is printer
        assert reader.scan_seconds == 45.0

    def test_every_option_the_template_offers_is_read(self, monkeypatch):
        # Klipper does not start with an option that nothing read.
        template = pathlib.Path(__file__).resolve().parents[1] / "templates" / "AFC_ACE2_1.cfg"
        offered: Dict[str, Dict[str, Any]] = {}
        for name in ("AFC_ACE2 Ace2_1", "AFC_ACE2_rfid"):
            section = re.split(rf"\n#?\[{name}\]\n", template.read_text())[1].split("\n[")[0]
            offered[name] = dict(re.findall(r"^#?(\w+): *([^#\n]*?) *(?:#.*)?$", section, re.M))
        unit, reader = offered.values()
        # What names things of the user's own.
        unit.update(buffer=None, ace_uid=None)
        reader.update({key: "00" * 16 for key in reader if key.endswith("_key")})
        read: Dict[str, Set[str]] = {name: set() for name in offered}
        real_get = AceConfig._get

        def spy(config: AceConfig, option: str, *args: Any, **kwargs: Any) -> Any:
            """
            Note which options of the two sections are read.

            :param option: option name
            :return Any: the option's value
            """
            read.setdefault(config.get_name(), set()).add(option)
            return real_get(config, option, *args, **kwargs)

        monkeypatch.setattr(AceConfig, "_get", spy)
        make_ace2_rfid(reader, ace2=make_ace2_unit(values=unit))
        assert {name: sorted(set(offered[name]) - read[name]) for name in offered} == {
            "AFC_ACE2 Ace2_1": [], "AFC_ACE2_rfid": []}
