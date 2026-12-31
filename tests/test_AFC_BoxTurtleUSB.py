"""Unit tests for extras/AFC_BoxTurtleUSB.py"""

from __future__ import annotations

import errno
import fcntl
import hashlib
import hmac
import json
import os
import select
import socket
import termios
from types import SimpleNamespace
from typing import Any, Dict, List, Optional
from unittest.mock import MagicMock, patch

import pytest

from extras import AFC_BoxTurtleUSB as mod
import afc_lib.boxturtle_usb.lanes as lanes_mod
import afc_lib.boxturtle_usb.protocol as proto_mod
import afc_lib.hub.link as hub_link
from afc_lib.hub.link import check_link_key
from extras.AFC_BoxTurtle import afcBoxTurtle
from extras.AFC_BoxTurtleUSB import afcBoxTurtleUSB, load_config_prefix
from afc_lib.boxturtle_usb.drive import TurtleDrive, TurtleRotation
from afc_lib.boxturtle_usb.link import TurtleLink
from afc_lib.boxturtle_usb.neck import TurtleNeck
from afc_lib.boxturtle_usb.protocol import (LINE_MAX, PROTO, encode_line, led_hex, parse_turtle_led,
                                           split_fields)
from extras.AFC_lane import (AFCLane, AFCLaneState, AFCMoveWarning, AssistActive, MoveDirection,
                              SpeedMode)
from afc_lib.unit import afcUnit
from tests.conftest import MockConfig, MockGCodeCommand, MockLogger, MockPrinter

# Command context the tests pass through and check errors for
GCMD = MagicMock()


# Reactor fakes

class FakeCompletion:
    """Reactor completion: wait() runs the fake reactor until it completes."""

    def __init__(self, reactor: "FakeReactor") -> None:
        self.reactor = reactor
        self.done = False
        self.result: Any = None

    def test(self) -> bool:
        return self.done

    def complete(self, value: Any) -> None:
        self.done = True
        self.result = value

    def wait(self, waketime: Optional[float] = None, waketime_result: Any = None) -> Any:
        while not self.done:
            if (waketime is not None
                and self.reactor.now >= waketime):
                return waketime_result
            self.reactor.step()
        return self.result


class FakeReactor:
    """Time moves only when something waits; fds are polled with select."""
    NOW = 0.0
    NEVER = 9_999_999_999.0

    def __init__(self) -> None:
        self.now = 100.0
        self.timers: List[Dict[str, Any]] = []
        self.fds: Dict[int, Any] = {}
        self.callbacks: List[Any] = []
        self.callback_times: List[Any] = []
        self.pumps: List[Any] = []

    def monotonic(self) -> float:
        return self.now

    def register_timer(self, callback, waketime=None):
        timer = {"cb": callback, "when": self.NEVER if waketime is None else waketime}
        self.timers.append(timer)
        return timer

    def update_timer(self, timer, waketime) -> None:
        timer["when"] = waketime

    def register_fd(self, fd, callback):
        self.fds[fd] = callback
        return fd

    def unregister_fd(self, handle) -> None:
        self.fds.pop(handle, None)

    def register_callback(self, callback, waketime=None) -> None:
        self.callbacks.append(callback)
        self.callback_times.append(waketime)

    def completion(self) -> FakeCompletion:
        return FakeCompletion(self)

    def mutex(self, is_locked=False):
        return MagicMock()

    def step(self, dt: float = 0.005) -> None:
        for pump in list(self.pumps):
            pump()
        for fd, callback in list(self.fds.items()):
            if (fd in self.fds
                and select.select([fd], [], [], 0)[0]):
                callback(self.now)
        self.now += dt

    def pause(self, until: float) -> float:
        while self.now < until:
            self.step()
        return self.now

    def run_callbacks(self) -> None:
        while self.callbacks:
            self.callbacks.pop(0)(self.now)


# Link fakes

class LinkUnit:
    """What TurtleLink needs from its unit."""

    def __init__(self, reactor: FakeReactor) -> None:
        self.name = "Turtle_1"
        self.reactor = reactor
        self.logger = MockLogger()
        self.link_up: List[Dict[str, Any]] = []
        self.link_down: List[tuple] = []
        self.events: List[Dict[str, Any]] = []
        self.up_result = True
        self.tcp_key: Optional[str] = None
        self.saved_key: Optional[str] = None
        self.new_key: Optional[str] = "ab" * 16
        self.key_calls: List[bool] = []
        self.bootloader = False

    def link_key(self, make):
        self.key_calls.append(make)
        if (self.tcp_key
            or self.saved_key):
            return self.tcp_key or self.saved_key
        if (make
            and self.new_key):
            self.saved_key = self.new_key
        return self.saved_key

    def handle_link_up(self, info):
        self.link_up.append(info)
        return self.up_result

    def pick_port(self, ports):
        self.picked = list(ports)
        return ports[0] if ports else None

    def in_bootloader(self):
        return self.bootloader

    def handle_link_down(self, reason, was_connected):
        self.link_down.append((reason, was_connected))

    def handle_event(self, msg, eventtime):
        self.events.append(msg)


class PtyBoard:
    """The board end of a pty: reads request lines, writes replies."""

    def __init__(self, master: int, reactor: FakeReactor) -> None:
        self.master = master
        os.set_blocking(master, False)
        self.received: List[Dict[str, Any]] = []
        self.raw: List[bytes] = []
        self.buf = b""
        self.info = {"ok": True, "proto": PROTO, "fw": "fw1",
                     "uid": "UID1", "reset": "power"}
        self.handler = self.default
        reactor.pumps.append(self.service)

    def default(self, msg):
        if msg.get("cmd") == "info":
            return [dict(self.info, id=msg["id"])]
        return [{"id": msg.get("id"), "ok": True}]

    def service(self, wait: float = 0.0) -> None:
        """Reads what the link wrote."""
        while select.select([self.master], [], [], wait)[0]:
            try:
                data = os.read(self.master, 4096)
            except (BlockingIOError, OSError):
                break
            if not data:
                break
            self.buf += data
        self._lines()

    def drain(self) -> None:
        self.service(wait=0.05)

    def _lines(self) -> None:
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            if not line.strip():
                continue
            msg = json.loads(line)
            self.raw.append(line)
            self.received.append(msg)
            for reply in self.handler(msg) or []:
                self.write(reply)

    def write(self, obj) -> None:
        data = obj if isinstance(obj, bytes) else (json.dumps(obj) + "\n").encode()
        os.write(self.master, data)


@pytest.fixture
def pty():
    master, slave = os.openpty()
    path = os.ttyname(slave)
    reactor = FakeReactor()
    unit = LinkUnit(reactor)
    link = TurtleLink(unit, path, None)
    board = PtyBoard(master, reactor)
    yield link, board, unit, reactor, path
    link.close("test done", notify=False)
    for fd in (master, slave):
        try:
            os.close(fd)
        except OSError:
            pass


def wait_readable(link: TurtleLink) -> None:
    """Waits for bytes the board wrote to reach the link's end of the pty."""
    assert select.select([link.fd], [], [], 1.0)[0]


def connect(link: TurtleLink, reactor: FakeReactor, path: str) -> None:
    """Opens the pty and runs the handshake."""
    assert link.open(path)
    reactor.run_callbacks()
    assert link.connected


@pytest.fixture
def tcp():
    """A link to a loopback listener; accept() hands back the board end."""
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    url = f"tcp://127.0.0.1:{server.getsockname()[1]}"
    reactor = FakeReactor()
    unit = LinkUnit(reactor)
    link = TurtleLink(unit, url, None)
    ends = []

    def accept() -> PtyBoard:
        end, _ = server.accept()
        ends.append(end)
        board = PtyBoard(end.fileno(), reactor)
        board.sock = end
        return board

    yield link, unit, reactor, url, accept
    link.close("test done", notify=False)
    for sock in ends + [server]:
        sock.close()


def refused_url() -> str:
    """A loopback address nothing listens on."""
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    return f"tcp://127.0.0.1:{port}"


def wait_connected(link: TurtleLink) -> None:
    """Waits for the link's connect to finish, one way or the other."""
    assert select.select([], [link.fd], [], 1.0)[1]


# The firmware's host test (firmwares/BridgeHub/test) checks the same answer.
HUB_KEY = "0123456789abcdef0123456789abcdef"
HUB_NONCE = bytes(range(16))
HUB_MAC = "84aa390f3f68d40d3b8f2b5ee2ad3517c13e31649284a43e867a8fa5974500bc"


def make_hub(board: PtyBoard, key: Optional[str]) -> PtyBoard:
    """
    Makes the board end act as a BridgeHub that holds key (None: an open hub): it greets, then
    checks the answer or takes the claim.
    """
    board.hub_key = key
    unit_handler = board.handler

    def handler(msg):
        if msg.get("cmd") == "auth":
            want = hmac.new(board.hub_key.encode(), HUB_NONCE, hashlib.sha512).hexdigest()
            return [{"evt": "auth", "ok": int(msg.get("mac") == want[:64])}]
        if msg.get("cmd") == "linkkey":
            board.hub_key = msg["key"]
            return [{"evt": "auth", "ok": 1}]
        return unit_handler(msg)

    board.handler = handler
    board.write({"evt": "auth", "nonce": HUB_NONCE.hex()} if key else {"evt": "auth", "open": 1})
    return board


def tcp_handshake(link: TurtleLink, reactor: FakeReactor, url: str, accept,
                  key: Optional[str] = None, hub: bool = True) -> PtyBoard:
    """Connects to the listener, which answers as a hub (or not), and runs the handshake."""
    assert link.open(url)
    board = accept()
    if hub:
        make_hub(board, key)
    wait_connected(link)
    assert link._connect_pending(101.0) is False
    reactor.run_callbacks()
    return board


# Unit fakes

class FakeLink:
    """Records what the unit sends; replies and events are scripted."""

    def __init__(self, reactor: FakeReactor) -> None:
        self.reactor = reactor
        self.connected = True
        self.port = "/dev/serial/by-id/usb-AFC_BoxTurtle_UID1-if00"
        self.info = {"fw": "fw1", "uid": "UID1", "reset": "power"}
        self.last_error = ""
        self.bootloader = False
        self.sent: List[tuple] = []
        self.requests: List[tuple] = []
        self.replies: Dict[str, Any] = {}
        self.events: List[Any] = []
        self.waiters: List[tuple] = []
        self.started = False
        self.up_results: List[bool] = []
        self.up_waits: List[float] = []

    def start(self) -> None:
        self.started = True

    def wait_up(self, timeout):
        self.up_waits.append(timeout)
        if self.up_results:
            return self.up_results.pop(0)
        return self.connected

    def send(self, cmd, **fields) -> None:
        self.sent.append((cmd, fields))

    def request(self, cmd, timeout=1.0, **fields):
        self.requests.append((cmd, fields))
        reply = self.replies.get(cmd, {"ok": True})
        if isinstance(reply, list):
            reply = reply.pop(0) if reply else {"ok": True}
        return reply

    def expect(self, predicate):
        completion = FakeCompletion(self.reactor)
        self.waiters.append((predicate, completion))
        return completion

    def wait(self, completion, timeout):
        if (not completion.done
            and self.events
            and timeout > 0):
            event = self.events.pop(0)
            if event is None:
                return None
            completion.complete(event)
        if completion.done:
            return completion.result
        return completion.wait(self.reactor.now + timeout, None)


class FakeToolhead:
    """Toolhead whose queued moves end at last_move_time (print time)."""

    def __init__(self) -> None:
        self.last_move_time = 0.0
        self.calls = 0

    def get_last_move_time(self) -> float:
        self.calls += 1
        return self.last_move_time


class UnitConfig(MockConfig):
    """MockConfig with the [AFC_lane] sections the unit reads."""

    def __init__(self, name, printer, values, sections=()):
        super().__init__(name=name, printer=printer, values=values)
        self.sections = list(sections)

    def get_prefix_sections(self, prefix):
        return [s for s in self.sections if s.get_name().startswith(prefix)]


class TurtlePrinter(MockPrinter):
    """MockPrinter with Klipper's add_object."""

    def add_object(self, name, obj):
        """
        :param name: Printer object name
        :param obj: The object
        """
        if name in self._objects:
            error_string = f"Printer object '{name}' already created"
            raise Exception(error_string)
        self._objects[name] = obj


VAR_FILE = ""


@pytest.fixture(autouse=True)
def _own_var_file(tmp_path, monkeypatch):
    """Each test's units save their boards in its own AFC.var.turtle, never a shared one."""
    monkeypatch.setitem(globals(), "VAR_FILE", str(tmp_path / "AFC.var"))


def make_unit(values=None, lane_sections=(), fake_link=True):
    printer = TurtlePrinter()
    printer._afc.VarFile = VAR_FILE
    reactor = FakeReactor()
    printer._reactor = printer.reactor = reactor
    sections = [MockConfig(name=f"AFC_lane {n}", printer=printer, values=v)
                for n, v in lane_sections]
    config = UnitConfig("AFC_BoxTurtleUSB Turtle_1", printer, values or {}, sections)
    unit = afcBoxTurtleUSB(config)
    unit.afc.function.is_printing = MagicMock(return_value=False)
    unit.afc.function.in_print = MagicMock(return_value=False)
    if fake_link:
        unit.link = FakeLink(reactor)
    unit.mcu = MagicMock()
    unit.mcu.estimated_print_time = lambda eventtime: eventtime - 1.0
    printer._objects["toolhead"] = FakeToolhead()
    return unit


def make_lane(unit, name="lane8", index=1, buffer=None, add=True):
    lane = MagicMock()
    lane.name = name
    lane.index = index
    lane.buffer_obj = buffer
    lane.extruder_obj = MagicMock()
    lane.extruder_obj.tool_load_speed = 25
    lane.extruder_obj.tool_end_state = False
    lane.assisted_unload = True
    lane.short_moves_speed = 50.0
    lane.short_moves_accel = 400.0
    lane.calculate_pwm_value = MagicMock(side_effect=lambda speed, rev=False: 0.4 if rev else 0.6)
    lane.espooler.enable_kick_start = True
    lane.espooler.enable_assist = True
    lane.espooler.enable_assist_weight = 100.0
    lane.espooler.espooler_values.delta_movement = 150.0
    lane.espooler.espooler_values.kick_start_time = 0.07
    lane.espooler.espooler_values.calculate_cruise_time = MagicMock(return_value=0.5)
    lane.weight = 50.0
    lane.dist_hub = 180.0
    lane.extruder_clear_dis = 50.0
    lane.get_speed_accel = MagicMock(return_value=(60.0, 300.0))
    lane.raw_load_state = False
    lane.prep_state = True
    lane.drive_stepper = TurtleDrive(unit, lane)
    if add:
        unit.lanes[name] = lane
        unit.sync[name] = False
        unit.buffer_on[name] = False
    return lane


def ext_buffer(lane=None, enable=True):
    buffer = MagicMock()
    buffer.enable = enable
    buffer.current_lane = lane
    return buffer


# Encode_line

class TestEncodeLine:
    def test_types(self):
        line = encode_line({"id": 3, "cmd": "move", "mm": 1.5, "hold": True,
                            "watch": False, "until": "load"})
        assert line == (b'{"id":3,"cmd":"move","mm":1.500,"hold":true,'
                        b'"watch":false,"until":"load"}\n')

    def test_float_never_uses_an_exponent(self):
        assert encode_line({"pos": 1e-7}) == b'{"pos":0.000}\n'

    def test_other_values_become_strings(self):
        assert encode_line({"x": None}) == b'{"x":"None"}\n'


# Split_fields

# Ten fields of 48 bytes each (',"k0":"' + 40 x + '"').
TEN = {f"k{i}": "x" * 40 for i in range(10)}


class TestSplitFields:
    def test_fits_one_line(self):
        assert split_fields("cfg", {"a": 1, "b": 2.5}) == [{"a": 1, "b": 2.5}]

    def test_splits_before_the_field_that_overflows(self):
        parts = split_fields("cfg", TEN)
        keys = [list(part) for part in parts]
        assert keys == [["k0", "k1", "k2", "k3"], ["k4", "k5", "k6", "k7"], ["k8", "k9"]]
        assert all(part[k] == "x" * 40 for part in parts for k in part)

    def test_keep_goes_on_every_line(self):
        # '{"id":9999999,"cmd":"lane_cfg","lane":2' is 39 bytes: still four per line
        parts = split_fields("lane_cfg", {"lane": 2, **TEN}, keep=("lane",))
        keys = [list(part) for part in parts]
        assert keys == [["lane", "k0", "k1", "k2", "k3"], ["lane", "k4", "k5", "k6", "k7"],
                        ["lane", "k8", "k9"]]
        assert [part["lane"] for part in parts] == [2, 2, 2]

    def test_keep_field_missing(self):
        assert split_fields("lane_cfg", {"a": 1}, keep=("lane",)) == [{"a": 1}]

    def test_oversized_field_goes_alone(self):
        big = "x" * 300
        assert split_fields("cfg", {"big": big, "a": 1}) == [{"big": big}, {"a": 1}]

    def test_nothing_to_send(self):
        assert split_fields("cfg", {}) == [{}]


# Led_hex

class TestLedHex:
    def test_string(self):
        assert led_hex("1,0.5,0,0") == "FF800000"

    def test_list_and_padding(self):
        assert led_hex([0, 1, 0]) == "00FF0000"

    def test_clamped(self):
        assert led_hex("2,-1,0,1") == "FF0000FF"

    def test_bad_string(self):
        assert led_hex("red") is None

    def test_bad_type(self):
        assert led_hex(None) is None


# TurtleLink

class TestParseTurtleLed:
    COUNTS = {1: 4, 2: 64, 3: 0, 4: 0}

    @pytest.mark.parametrize("spec, expected", [
        ("RGB1:1", [(1, 1, 1)]),
        ("RGB2:25-32", [(2, 25, 32)]),
        ("rgb2:25-32, RGB1:3", [(2, 25, 32), (1, 3, 3)]),
        ("RGB1:4-4", [(1, 4, 4)]),
    ])
    def test_good(self, spec, expected):
        assert parse_turtle_led(spec, self.COUNTS) == expected

    @pytest.mark.parametrize("spec", [
        "25-32", "RGB5:1", "RGB:1", "LED1:1", "RGB1:", "RGB1:0", "RGB1:3-2",
        "RGB1:a", "RGB1:1-x", "",
    ])
    def test_malformed(self, spec):
        with pytest.raises(ValueError) as e:
            parse_turtle_led(spec, self.COUNTS)
        assert str(e.value) == f"turtle_led {spec} is not RGB<1-4>:<first>[-<last>]"

    @pytest.mark.parametrize("spec, part, count, header", [
        ("RGB1:5", "RGB1:5", 4, 1),
        ("RGB1:1, RGB2:60-65", "RGB2:60-65", 64, 2),
        ("RGB3:1", "RGB3:1", 0, 3),
    ])
    def test_past_the_header(self, spec, part, count, header):
        with pytest.raises(ValueError) as e:
            parse_turtle_led(spec, self.COUNTS)
        assert str(e.value) == (f"turtle_led {part} is past the {count} LEDs "
                                f"of rgb{header}_chain_count")


class TestTurtleLinkInit:
    def test_fields(self, pty):
        link, _, unit, reactor, path = pty
        assert link.port_cfg == path
        assert link.uid is None
        assert link.fd is None
        assert link.connected is False
        assert link.bootloader is False
        assert reactor.timers[0]["cb"] == link._timer_cb


class TestTurtleLinkStart:
    def test_wakes_timer_now(self, pty):
        link, _, _, reactor, _ = pty
        link.start()
        assert link.timer["when"] == reactor.NOW


class TestTurtleLinkStop:
    def test_closes_without_telling_the_unit(self, pty):
        link, _, unit, reactor, path = pty
        connect(link, reactor, path)
        link.stop()
        assert link.timer["when"] == reactor.NEVER
        assert link.fd is None
        assert link.last_error == "klipper stopping"
        assert unit.link_down == []
        assert unit.logger.messages == []


class TestTurtleLinkFindPort:
    def test_fixed_path_exists(self, pty):
        link, _, _, _, path = pty
        assert link.find_port() == path

    def test_fixed_path_missing(self, pty):
        link, *_ = pty
        link.port_cfg = "/dev/nope-turtle"
        assert link.find_port() is None

    def test_auto_hands_the_unit_the_sorted_boards(self, pty):
        link, *_ = pty
        link.port_cfg = "auto"
        with patch.object(mod.glob, "glob", return_value=["/b-if00", "/a-if00"]) as g:
            assert link.find_port() == "/a-if00"
        g.assert_called_once_with(proto_mod.PORT_GLOB)
        assert link.unit.picked == ["/a-if00", "/b-if00"]

    def test_auto_filters_by_uid(self, pty):
        link, *_ = pty
        link.port_cfg = "auto"
        link.uid = "B51"
        with patch.object(mod.glob, "glob", return_value=["/x_A11-if00", "/x_B51-if00"]):
            assert link.find_port() == "/x_B51-if00"

    def test_auto_none(self, pty):
        link, *_ = pty
        link.port_cfg = "auto"
        with patch.object(mod.glob, "glob", return_value=[]):
            assert link.find_port() is None

    def test_tcp_always_tried(self, tcp):
        link, _, _, url, _ = tcp
        assert link.find_port() == url


class TestTurtleLinkTimerCb:
    def test_no_board(self, pty):
        link, *_ = pty
        link.port_cfg = "/dev/nope-turtle"
        assert link._timer_cb(200.0) == 200.0 + TurtleLink.RETRY_TIME
        assert link.fd is None

    def test_opens_board(self, pty):
        link, _, _, _, path = pty
        assert link._timer_cb(200.0) == 200.0 + TurtleLink.RETRY_TIME
        assert link.port == path
        assert link.fd is not None

    def test_a_board_waiting_in_its_bootloader_is_noted(self, pty):
        link, _, unit, _, _ = pty
        link.port_cfg = "/dev/nope-turtle"
        unit.bootloader = True
        link._timer_cb(200.0)
        assert link.bootloader is True
        unit.bootloader = False
        link._timer_cb(202.0)
        assert link.bootloader is False

    def test_a_board_that_opened_waits_in_no_bootloader(self, pty):
        link, _, unit, _, _ = pty
        unit.bootloader = link.bootloader = True
        link._timer_cb(200.0)
        assert link.fd is not None
        assert link.bootloader is False

    def test_quiet_link_closes(self, pty):
        link, _, unit, reactor, path = pty
        connect(link, reactor, path)
        unit.logger.messages.clear()
        now = link._last_rx + TurtleLink.RX_TIMEOUT + 0.1
        # Dropped just now: look again soon.
        assert link._timer_cb(now) == now + TurtleLink.FAST_RETRY_TIME
        assert link.fd is None
        assert unit.logger.messages == [("warning", f"Turtle_1: closed {path}: no reply for 3 s")]
        assert unit.link_down == [("no reply for 3 s", True)]

    def test_pings_while_connected(self, pty):
        link, board, _, reactor, path = pty
        connect(link, reactor, path)
        now = link._last_rx + 0.1
        assert link._timer_cb(now) == now + TurtleLink.PING_TIME
        board.drain()
        assert board.received[-1]["cmd"] == "ping"

    def test_no_ping_before_handshake(self, pty):
        link, board, _, _, path = pty
        assert link.open(path)
        now = link._last_rx + 0.1
        assert link._timer_cb(now) == now + TurtleLink.PING_TIME
        board.drain()
        assert board.received == []

    def test_starts_connect(self, tcp):
        link, _, _, url, _ = tcp
        assert link._timer_cb(200.0) == 200.0 + TurtleLink.CONNECT_POLL_TIME
        assert link.port == url
        assert link.connecting is True

    def test_connected_starts_handshake(self, tcp):
        link, _, reactor, _, accept = tcp
        assert link.open(link.port_cfg)
        accept()
        wait_connected(link)
        now = link._last_rx + 0.1
        assert link._timer_cb(now) == now + TurtleLink.PING_TIME
        assert link.connecting is False
        assert link._last_rx == now
        assert reactor.callbacks == [link._handshake]

    def test_still_connecting(self, tcp):
        link, unit, reactor, _, _ = tcp
        assert link.open(link.port_cfg)
        now = link._last_rx + 0.1
        with patch.object(select, "select", return_value=([], [], [])):
            assert link._timer_cb(now) == now + TurtleLink.CONNECT_POLL_TIME
        assert link.connecting is True
        assert reactor.callbacks == []
        assert unit.logger.messages == []

    def test_connect_times_out(self, tcp):
        link, unit, _, url, _ = tcp
        assert link.open(link.port_cfg)
        now = link._last_rx + TurtleLink.RX_TIMEOUT + 0.1
        with patch.object(select, "select", return_value=([], [], [])):
            assert link._timer_cb(now) == now + TurtleLink.RETRY_TIME
        assert link.fd is None and link.sock is None
        assert link.connecting is False
        assert unit.logger.messages == [("warning", f"Turtle_1: closed {url}: connect timed out")]
        assert unit.link_down == [("connect timed out", False)]

    def test_connect_refused(self, tcp):
        link, unit, reactor, _, _ = tcp
        url = refused_url()
        assert link.open(url)
        wait_connected(link)
        now = link._last_rx + 0.1
        assert link._timer_cb(now) == now + TurtleLink.RETRY_TIME
        assert link.fd is None
        assert reactor.callbacks == []
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: closed {url}: cannot connect: Connection refused")]
        assert unit.link_down == [("cannot connect: Connection refused", False)]


class TestTurtleLinkRetryTime:
    def test_never_dropped(self, pty):
        link, *_ = pty
        assert link.retry_time(200.0) == TurtleLink.RETRY_TIME

    def test_soon_after_a_drop(self, pty):
        link, *_ = pty
        link._dropped_at = 195.0
        assert link.retry_time(200.0) == TurtleLink.FAST_RETRY_TIME

    def test_long_after_a_drop(self, pty):
        link, *_ = pty
        link._dropped_at = 200.0 - TurtleLink.FAST_RETRY_WINDOW
        assert link.retry_time(200.0) == TurtleLink.RETRY_TIME


class TestTurtleLinkOpen:
    def test_opens_raw_exclusive(self, pty):
        link, _, _, reactor, path = pty
        with patch.object(fcntl, "ioctl", wraps=fcntl.ioctl) as ioctl:
            assert link.open(path) is True
        assert ioctl.call_args[0][1] == termios.TIOCEXCL
        attrs = termios.tcgetattr(link.fd)
        assert attrs[3] == 0
        assert attrs[4] == attrs[5] == termios.B115200
        assert link.port == path
        assert link.fd in reactor.fds
        assert reactor.callbacks == [link._handshake]

    def test_missing_port_warns_once(self, pty):
        link, _, unit, _, _ = pty
        assert link.open("/dev/nope-turtle") is False
        assert link.open("/dev/nope-turtle") is False
        msg = ("Turtle_1: cannot open /dev/nope-turtle: [Errno 2] No such file or "
               "directory: '/dev/nope-turtle'")
        assert unit.logger.messages == [("warning", msg)]
        assert link.last_error == msg

    def test_not_a_tty(self, pty):
        link, _, unit, _, _ = pty
        assert link.open("/dev/null") is False
        msg = "Turtle_1: cannot set up /dev/null: [Errno 25] Inappropriate ioctl for device"
        assert unit.logger.messages == [("warning", msg)]
        assert link.last_error == msg
        assert link.fd is None

    def test_open_drops_old_auth_lines(self, pty):
        link, _, _, _, path = pty
        link._auth_lines = [{"evt": "auth", "ok": 1}]
        assert link.open(path)
        assert link._auth_lines == []

    def test_tcp_port_starts_a_connect(self, tcp):
        link, _, reactor, url, _ = tcp
        assert link.open(url) is True
        assert link.sock is not None
        assert link.connecting is True
        assert reactor.callbacks == []


class TestTurtleLinkOpenTcp:
    def test_starts_connect_without_handshake(self, tcp):
        link, _, reactor, url, _ = tcp
        assert link.open(url) is True
        assert link.connecting is True
        assert link.fd == link.sock.fileno()
        assert link.sock.getblocking() is False
        assert link.sock.getsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY) != 0
        assert link.port == url
        assert link._last_rx == 100.0
        assert link.fd in reactor.fds
        assert reactor.callbacks == []

    def test_talks_to_the_board(self, tcp):
        link, unit, reactor, url, accept = tcp
        assert link.open(url)
        board = accept()
        wait_connected(link)
        assert link._connect_pending(101.0) is False
        reactor.run_callbacks()
        assert link.connected is True
        assert board.received[0]["cmd"] == "info"
        assert unit.link_up == [link.info]

    def test_connect_error_warns_once(self, tcp):
        link, unit, _, url, _ = tcp
        with patch.object(socket.socket, "connect_ex", return_value=errno.ENETUNREACH):
            assert link.open(url) is False
            assert link.open(url) is False
        msg = f"Turtle_1: cannot connect to {url}: Network is unreachable"
        assert unit.logger.messages == [("warning", msg)]
        assert link.last_error == msg
        assert link.fd is None and link.sock is None
        assert link.connecting is False

    def test_ipv6_address(self, tcp):
        link, _, reactor, _, _ = tcp
        sock = MagicMock()
        sock.connect_ex.return_value = errno.EINPROGRESS
        sock.fileno.return_value = 99
        with patch.object(socket, "socket", return_value=sock) as make:
            assert link.open("tcp://[fe80::1]:4002") is True
        make.assert_called_once_with(socket.AF_INET6, socket.SOCK_STREAM)
        sock.connect_ex.assert_called_once_with(("fe80::1", 4002))
        assert link.fd == 99 and 99 in reactor.fds

    def test_no_socket(self, tcp):
        link, unit, _, url, _ = tcp
        with patch.object(socket, "socket", side_effect=OSError("no sockets")):
            assert link.open(url) is False
        assert unit.logger.messages == [("warning", f"Turtle_1: cannot open {url}: no sockets")]
        assert link.fd is None


class TestTurtleLinkConnectPending:
    def test_still_connecting(self, tcp):
        link, unit, reactor, _, _ = tcp
        assert link.open(link.port_cfg)
        with patch.object(select, "select", return_value=([], [], [])):
            assert link._connect_pending(link._last_rx + TurtleLink.RX_TIMEOUT) is True
        assert link.connecting is True
        assert link.fd is not None
        assert reactor.callbacks == []
        assert unit.logger.messages == []

    def test_times_out(self, tcp):
        link, unit, reactor, url, _ = tcp
        assert link.open(link.port_cfg)
        with patch.object(select, "select", return_value=([], [], [])):
            assert link._connect_pending(link._last_rx + TurtleLink.RX_TIMEOUT + 0.1) is False
        assert link.fd is None
        assert link.connecting is False
        assert link.last_error == "connect timed out"
        assert reactor.callbacks == []
        assert unit.logger.messages == [("warning", f"Turtle_1: closed {url}: connect timed out")]

    def test_connect_failed(self, tcp):
        link, unit, reactor, _, _ = tcp
        url = refused_url()
        assert link.open(url)
        wait_connected(link)
        assert link._connect_pending(101.0) is False
        assert link.fd is None
        assert link.last_error == "cannot connect: Connection refused"
        assert reactor.callbacks == []
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: closed {url}: cannot connect: Connection refused")]

    def test_connected(self, tcp):
        link, unit, reactor, _, accept = tcp
        assert link.open(link.port_cfg)
        accept()
        wait_connected(link)
        assert link._connect_pending(150.0) is False
        assert link.connecting is False
        assert link._last_rx == 150.0
        assert link.fd is not None
        assert reactor.callbacks == [link._handshake]
        assert unit.logger.messages == []


class TestTurtleLinkAttach:
    def test_takes_the_port_into_use(self, pty):
        link, _, _, reactor, path = pty
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        link._rx = b"old"
        link._tx = b"old"
        link._auth_lines = [{"evt": "auth", "ok": 1}]
        reactor.now = 123.0
        link._attach(fd, path)
        assert link.fd == fd
        assert link.port == path
        assert link._rx == b"" and link._tx == b""
        assert link._auth_lines == []
        assert link._last_rx == 123.0
        assert link.fd_handle == fd
        assert reactor.fds[fd] == link._read_cb
        assert reactor.callbacks == []


class TestTurtleLinkWarnOnce:
    def test_new_warning(self, pty):
        link, _, unit, _, _ = pty
        link.last_error = "old"
        link._warn_once("Turtle_1: gone")
        assert link.last_error == "Turtle_1: gone"
        assert unit.logger.messages == [("warning", "Turtle_1: gone")]

    def test_same_warning_again(self, pty):
        link, _, unit, _, _ = pty
        link.last_error = "Turtle_1: gone"
        link._warn_once("Turtle_1: gone")
        assert link.last_error == "Turtle_1: gone"
        assert unit.logger.messages == []


class TestTurtleLinkHandshake:
    def test_connects(self, pty):
        link, board, unit, reactor, path = pty
        connect(link, reactor, path)
        assert board.received[0]["cmd"] == "info"
        assert link.info["fw"] == "fw1"
        assert link.last_error == ""
        assert unit.link_up == [link.info]

    def test_wrong_protocol(self, pty):
        link, board, unit, reactor, path = pty
        board.info["proto"] = "boxturtle-0"
        assert link.open(path)
        reactor.run_callbacks()
        msg = (f"Turtle_1: board at {path} speaks boxturtle-0, not {PROTO}; "
               "flash the matching firmware")
        assert link.connected is False
        assert link.fd is None
        assert unit.logger.messages == [("warning", f"Turtle_1: closed {path}: {msg}")]
        assert unit.link_down == [(msg, False)]

    def test_no_answer(self, pty):
        link, board, unit, reactor, path = pty
        board.handler = lambda msg: []
        assert link.open(path)
        reactor.run_callbacks()
        assert link.fd is None
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: closed {path}: no answer to info (timeout)")]

    def test_settings_refused(self, pty):
        link, _, unit, reactor, path = pty
        unit.up_result = False
        assert link.open(path)
        reactor.run_callbacks()
        assert link.connected is False
        assert unit.link_down == [("settings were refused", True)]

    def test_hub_refuses_the_key(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.saved_key = "not-the-key"
        board = tcp_handshake(link, reactor, url, accept, key=HUB_KEY)
        board.drain()
        assert [m.get("cmd") for m in board.received] == ["auth"]
        assert link.fd is None
        assert link.connected is False
        assert unit.link_up == []
        assert link.last_error == ("the hub refused the link key; hold the hub's BOOT button "
                                   "for 10 s to clear it")

    def test_hub_takes_the_key(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.saved_key = HUB_KEY
        board = tcp_handshake(link, reactor, url, accept, key=HUB_KEY)
        assert [m.get("cmd") for m in board.received][:2] == ["auth", "info"]
        assert link.connected is True
        assert unit.link_up == [link.info]


class TestTurtleLinkAuthLine:
    def test_line_already_read(self, pty):
        link, _, _, reactor, path = pty
        assert link.open(path)
        link._handle_line(b'{"evt":"auth","ok":1}', 1.0)
        start = reactor.now
        assert link._auth_line(1.0) == {"evt": "auth", "ok": 1}
        assert reactor.now == start
        assert link._auth_wait is None

    def test_closed_link(self, pty):
        link, _, _, reactor, _ = pty
        start = reactor.now
        assert link._auth_line(1.0) is None
        assert reactor.now == start

    def test_waits_and_gets_nothing(self, pty):
        link, _, _, reactor, path = pty
        assert link.open(path)
        start = reactor.now
        assert link._auth_line(0.05) is None
        assert reactor.now >= start + 0.05
        assert link._auth_wait is None

    def test_waits_for_a_line(self, pty):
        link, board, _, reactor, path = pty
        assert link.open(path)
        board.write({"evt": "auth", "ok": 1})
        assert link._auth_line(1.0) == {"evt": "auth", "ok": 1}
        assert link._auth_lines == []
        assert link._auth_wait is None


class TestTurtleLinkHubAuth:
    BOOT = "hold the hub's BOOT button for 10 s to clear it"

    def test_answers_the_challenge(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.saved_key = HUB_KEY
        board = tcp_handshake(link, reactor, url, accept, key=HUB_KEY)
        assert link.connected is True
        # Byte for byte what the hub's firmware reads (no spaces).
        assert board.raw[0] == f'{{"cmd":"auth","mac":"{HUB_MAC}"}}'.encode()
        assert board.received[1]["cmd"] == "info"
        assert unit.key_calls == [False]
        assert unit.logger.messages == []
        assert unit.link_up == [link.info]

    def test_tcp_key_answers_the_challenge(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.tcp_key = HUB_KEY
        board = tcp_handshake(link, reactor, url, accept, key=HUB_KEY)
        assert link.connected is True
        assert board.received[0] == {"cmd": "auth", "mac": HUB_MAC}
        assert unit.logger.messages == []

    def test_claims_an_open_hub(self, tcp):
        link, unit, reactor, url, accept = tcp
        board = tcp_handshake(link, reactor, url, accept)
        assert link.connected is True
        # The hub's firmware takes a claim only in exactly this form.
        assert board.raw[0] == b'{"cmd":"linkkey","key":"' + b"ab" * 16 + b'"}'
        assert board.received[1]["cmd"] == "info"
        assert board.hub_key == "ab" * 16
        assert unit.key_calls == [True]
        assert unit.logger.messages == [
            ("info", f"Turtle_1: link key stored on the hub at {url}")]

    def test_open_hub_with_no_key_to_give(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.new_key = None
        board = tcp_handshake(link, reactor, url, accept)
        board.drain()
        assert link.fd is None
        assert board.received == []
        assert unit.link_down == [("no link key to give the hub", False)]
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: closed {url}: no link key to give the hub")]

    def test_keyed_hub_this_printer_has_no_key_for(self, tcp):
        link, unit, reactor, url, accept = tcp
        board = tcp_handshake(link, reactor, url, accept, key=HUB_KEY)
        board.drain()
        reason = f"the hub holds a link key this printer doesn't have; {self.BOOT}"
        assert link.fd is None
        assert board.received == []
        assert unit.key_calls == [False]
        assert unit.link_down == [(reason, False)]
        assert unit.logger.messages == [("warning", f"Turtle_1: closed {url}: {reason}")]

    def test_wrong_key_refused(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.saved_key = "not-the-hubs-key"
        board = tcp_handshake(link, reactor, url, accept, key=HUB_KEY)
        board.drain()
        reason = f"the hub refused the link key; {self.BOOT}"
        assert link.fd is None
        assert [m["cmd"] for m in board.received] == ["auth"]
        assert unit.link_down == [(reason, False)]
        assert unit.logger.messages == [("warning", f"Turtle_1: closed {url}: {reason}")]

    def test_no_answer_to_the_key(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.saved_key = HUB_KEY
        assert link.open(url)
        board = make_hub(accept(), HUB_KEY)
        board.handler = lambda msg: []
        wait_connected(link)
        link._connect_pending(101.0)
        start = reactor.now
        reactor.run_callbacks()
        assert reactor.now >= start + TurtleLink.AUTH_REPLY_TIME
        assert link.fd is None
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: closed {url}: no answer from the hub to the link key")]

    def test_bad_challenge(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.saved_key = HUB_KEY
        assert link.open(url)
        accept().write({"evt": "auth", "nonce": "zz"})
        wait_connected(link)
        link._connect_pending(101.0)
        reactor.run_callbacks()
        assert link.fd is None
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: closed {url}: the hub sent a bad challenge")]

    def test_unknown_greeting(self, tcp):
        link, unit, reactor, url, accept = tcp
        assert link.open(url)
        accept().write({"evt": "auth", "open": 0})
        wait_connected(link)
        link._connect_pending(101.0)
        reactor.run_callbacks()
        reason = "the hub sent an unknown greeting {'evt': 'auth', 'open': 0}"
        assert link.fd is None
        assert unit.key_calls == []
        assert unit.logger.messages == [("warning", f"Turtle_1: closed {url}: {reason}")]

    def test_no_greeting(self, tcp):
        link, unit, reactor, url, accept = tcp
        start = reactor.now
        board = tcp_handshake(link, reactor, url, accept, hub=False)
        assert reactor.now >= start + TurtleLink.GREETING_TIME
        assert link.connected is True
        assert board.received[0]["cmd"] == "info"
        assert unit.key_calls == []
        assert unit.logger.messages == []

    def test_no_greeting_with_tcp_key_warns_once(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.tcp_key = HUB_KEY
        tcp_handshake(link, reactor, url, accept, hub=False)
        assert link.connected is True
        link._hub_auth()
        msg = f"Turtle_1: {url} asked for no link key, so tcp_key is not used"
        assert unit.logger.messages == [("warning", msg)]
        assert unit.key_calls == []

    def test_hangs_up_before_the_greeting(self, tcp):
        link, unit, reactor, url, accept = tcp
        assert link.open(url)
        board = accept()
        board.sock.shutdown(socket.SHUT_RDWR)
        wait_connected(link)
        link._connect_pending(101.0)
        reactor.run_callbacks()
        assert link.fd is None
        assert unit.key_calls == []
        assert unit.link_down == [("port closed", False)]

    def test_hangs_up_after_the_answer(self, tcp):
        link, unit, reactor, url, accept = tcp
        unit.saved_key = HUB_KEY
        assert link.open(url)
        board = make_hub(accept(), HUB_KEY)
        board.handler = lambda msg: board.sock.shutdown(socket.SHUT_RDWR)
        wait_connected(link)
        link._connect_pending(101.0)
        reactor.run_callbacks()
        assert link.fd is None
        assert [m["cmd"] for m in board.received] == ["auth"]
        assert unit.link_down == [("port closed", False)]

    def test_serial_port_has_no_hub(self, pty):
        link, board, unit, reactor, path = pty
        connect(link, reactor, path)
        assert board.received[0]["cmd"] == "info"
        assert unit.key_calls == []


class TestTurtleLinkClose:
    def test_not_open(self, pty):
        link, _, unit, _, _ = pty
        link.close("nothing")
        assert link.last_error == ""
        assert unit.link_down == []

    def test_fails_waiting_requests_and_events(self, pty):
        link, _, unit, reactor, path = pty
        connect(link, reactor, path)
        pending = reactor.completion()
        link._pending[99] = pending
        waiter = link.expect(lambda m: True)
        link.close("unplugged")
        assert pending.result == {"ok": False, "err": "disconnected"}
        assert waiter.result == {"ev": "link_down"}
        assert link._pending == {} and link._waiters == []
        assert link.connected is False
        assert link.fd_handle is None
        assert unit.link_down == [("unplugged", True)]
        # A drop of a working link: look for the board again at once.
        assert link._dropped_at == reactor.now
        assert link.timer["when"] == reactor.NOW

    def test_quiet_close_of_a_working_link(self, pty):
        link, _, _, reactor, path = pty
        connect(link, reactor, path)
        link.timer["when"] = reactor.NEVER
        link.close("klipper stopping", notify=False)
        assert link._dropped_at is None
        assert link.timer["when"] == reactor.NEVER

    def test_same_reason_logged_once(self, pty):
        link, _, unit, _, path = pty
        link.last_error = "unplugged"
        assert link.open(path)
        link.close("unplugged")
        assert unit.logger.messages == []
        assert unit.link_down == [("unplugged", False)]
        # Never answered: no fast retry.
        assert link._dropped_at is None

    def test_no_fd_handler(self, pty):
        link, _, _, reactor, path = pty
        assert link.open(path)
        fd = link.fd
        link.fd_handle = None
        link.close("x", notify=False)
        assert fd in reactor.fds
        assert link.fd is None

    def test_closes_the_socket(self, tcp):
        link, _, reactor, url, _ = tcp
        assert link.open(url)
        sock = link.sock
        link.close("x", notify=False)
        assert sock.fileno() == -1
        assert link.sock is None and link.fd is None
        assert link.connecting is False
        assert reactor.fds == {}

    def test_os_close_error_ignored(self, pty):
        link, _, _, _, path = pty
        assert link.open(path)
        fd = link.fd
        with patch.object(mod.os, "close", side_effect=OSError("gone")):
            link.close("x", notify=False)
        os.close(fd)
        assert link.fd is None

    def test_ends_a_wait_for_the_hub(self, pty):
        link, _, _, reactor, path = pty
        assert link.open(path)
        link._auth_wait = waiting = reactor.completion()
        link.close("x", notify=False)
        assert waiting.done is True and waiting.result is None


class TestTurtleLinkReadCb:
    def test_nothing_to_read(self, pty):
        link, _, unit, _, path = pty
        assert link.open(path)
        link._read_cb(101.0)
        assert link.fd is not None
        assert link._last_rx == 100.0

    def test_ready_but_would_block(self, pty):
        link, board, unit, _, path = pty
        assert link.open(path)
        board.write(b"x")
        wait_readable(link)
        with patch.object(mod.os, "read", side_effect=BlockingIOError()):
            link._read_cb(101.0)
        assert link.fd is not None
        assert link._last_rx == 100.0

    def test_read_error_closes(self, pty):
        link, board, unit, _, path = pty
        assert link.open(path)
        board.write(b"x")
        wait_readable(link)
        with patch.object(mod.os, "read", side_effect=OSError("boom")):
            link._read_cb(101.0)
        assert link.fd is None
        assert unit.logger.messages == [("warning", f"Turtle_1: closed {path}: read failed: boom")]

    def test_eof_closes(self, pty):
        link, board, unit, _, path = pty
        assert link.open(path)
        board.write(b"x")
        wait_readable(link)
        with patch.object(mod.os, "read", return_value=b""):
            link._read_cb(101.0)
        assert link.last_error == "port closed"

    def test_lines_and_overflow(self, pty):
        link, board, unit, _, path = pty
        assert link.open(path)
        board.write(b"x")
        wait_readable(link)
        data = [b'{"ev":"log","msg":"hi"}\n' + b"x" * 4096, b"x" * 4096]
        with patch.object(mod.os, "read", side_effect=data):
            link._read_cb(101.0)
            assert link._rx == b"x" * 4096
            link._read_cb(101.0)
        assert unit.events == [{"ev": "log", "msg": "hi"}]
        assert link._rx == b""
        assert link._last_rx == 101.0

    def test_flushes_pending_tx(self, pty):
        link, board, _, _, path = pty
        assert link.open(path)
        board.write(b"\n")
        wait_readable(link)
        link._tx = b'{"cmd":"ping"}\n'
        link._read_cb(101.0)
        board.drain()
        assert link._tx == b""
        assert board.received == [{"cmd": "ping"}]

    def test_read_while_connecting_finishes_the_connect(self, tcp):
        link, unit, _, _, _ = tcp
        url = refused_url()
        assert link.open(url)
        assert select.select([link.fd], [], [], 1.0)[0]
        link._read_cb(101.0)
        assert link.fd is None
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: closed {url}: cannot connect: Connection refused")]


class TestTurtleLinkHandleLine:
    def test_junk_ignored(self, pty):
        link, _, unit, _, _ = pty
        link._handle_line(b"AT", 1.0)
        link._handle_line(b"{bad", 1.0)
        assert unit.events == []

    def test_event_to_matching_waiter_and_unit(self, pty):
        link, _, unit, reactor, path = pty
        assert link.open(path)
        hit = link.expect(lambda m: m.get("lane") == 2)
        miss = link.expect(lambda m: m.get("lane") == 3)
        link._handle_line(b'{"ev":"move_done","lane":2}', 1.0)
        assert hit.result == {"ev": "move_done", "lane": 2}
        assert miss.done is False
        assert link._waiters == [(link._waiters[0][0], miss)]
        assert unit.events == [{"ev": "move_done", "lane": 2}]

    def test_hub_auth_line(self, pty):
        link, _, unit, reactor, path = pty
        assert link.open(path)
        waiter = link.expect(lambda m: True)
        link._auth_wait = waiting = reactor.completion()
        link._handle_line(b'{"evt":"auth","ok":1}', 1.0)
        assert waiting.result == {"evt": "auth", "ok": 1}
        assert link._auth_lines == [{"evt": "auth", "ok": 1}]
        assert waiter.done is False
        assert unit.events == []

    def test_reply_by_id(self, pty):
        link, *_ = pty
        reactor = link.reactor
        completion = reactor.completion()
        link._pending[5] = completion
        link._handle_line(b'{"id":7,"ok":true}', 1.0)
        assert completion.done is False
        link._handle_line(b'{"id":5,"ok":true}', 1.0)
        assert completion.result == {"id": 5, "ok": True}
        assert link._pending == {}

    def test_hub_auth_line_with_nobody_waiting(self, pty):
        link, _, unit, _, path = pty
        assert link.open(path)
        link._handle_line(b'{"evt":"auth","ok":1}', 1.0)
        link._handle_line(b'{"evt":"auth","ok":0}', 1.0)
        assert link._auth_lines == [{"evt": "auth", "ok": 1}, {"evt": "auth", "ok": 0}]
        assert link._auth_wait is None
        assert unit.events == []


class TestTurtleLinkWrite:
    def test_not_open(self, pty):
        link, *_ = pty
        link._write(b"abc")
        assert link._tx == b""

    def test_keeps_what_the_kernel_did_not_take(self, pty):
        link, _, _, _, path = pty
        assert link.open(path)
        with patch.object(mod.os, "write", side_effect=[2, BlockingIOError()]):
            link._write(b"abcdef")
        assert link._tx == b"cdef"

    def test_write_error_closes(self, pty):
        link, _, unit, _, path = pty
        assert link.open(path)
        with patch.object(mod.os, "write", side_effect=OSError("io")):
            link._write(b"abc")
        assert link.fd is None
        assert link.last_error == "write failed: io"

    def test_writes_it_all(self, pty):
        link, board, _, _, path = pty
        assert link.open(path)
        link._tx = b'{"cmd":"a"}\n'
        link._write(b'{"cmd":"ping"}\n')
        assert link._tx == b""
        board.drain()
        assert board.raw == [b'{"cmd":"a"}', b'{"cmd":"ping"}']

    def test_nothing_to_write(self, pty):
        link, board, _, _, path = pty
        assert link.open(path)
        with patch.object(mod.os, "write") as write:
            link._write(b"")
        write.assert_not_called()
        assert link._tx == b""


class TestTurtleLinkSend:
    def test_not_open(self, pty):
        link, *_ = pty
        link.send("ping")
        assert link._next_id == 1

    def test_numbers_each_line(self, pty):
        link, board, _, _, path = pty
        assert link.open(path)
        link.send("ping")
        link.send("e", lane=2, pos=1.25)
        board.drain()
        assert board.received == [{"id": 1, "cmd": "ping"},
                                  {"id": 2, "cmd": "e", "lane": 2, "pos": 1.25}]
        assert link._next_id == 3

    def test_too_long_not_sent(self, pty):
        link, board, unit, _, path = pty
        assert link.open(path)
        link.send("cfg", big="x" * 300)
        link.send("ping")
        board.drain()
        assert board.received == [{"id": 2, "cmd": "ping"}]
        # '{"id":1,"cmd":"cfg","big":"' (27) + 300 + '"}\n' (3)
        assert unit.logger.messages == [
            ("error", "Turtle_1: cfg line is 330 bytes, over the board's 255; not sent")]


class TestTurtleLinkRequest:
    def test_not_open(self, pty):
        link, *_ = pty
        assert link.request("status") == {"ok": False, "err": "not connected"}

    def test_reply(self, pty):
        link, _, _, reactor, path = pty
        connect(link, reactor, path)
        assert link.request("status") == {"id": 2, "ok": True}
        assert link._pending == {}

    def test_timeout(self, pty):
        link, board, _, reactor, path = pty
        connect(link, reactor, path)
        board.handler = lambda msg: []
        start = reactor.now
        assert link.request("status", timeout=0.2) == {"ok": False, "err": "timeout"}
        assert reactor.now >= start + 0.2
        assert link._pending == {}

    def test_too_long(self, pty):
        link, board, unit, reactor, path = pty
        connect(link, reactor, path)
        board.drain()
        sent = list(board.received)
        unit.logger.messages.clear()
        assert link.request("cfg", big="x" * 300) == {"ok": False, "err": "line too long"}
        assert link._pending == {}
        assert link._next_id == 3
        assert board.received == sent
        # '{"id":2,"cmd":"cfg","big":"' (27) + 300 + '"}\n' (3)
        assert unit.logger.messages == [
            ("error", "Turtle_1: cfg line is 330 bytes, over the board's 255; not sent")]


class TestTurtleLinkTooLong:
    def test_at_the_limit(self, pty):
        link, _, unit, _, _ = pty
        assert link._too_long("cfg", b"x" * LINE_MAX) is False
        assert unit.logger.messages == []

    def test_over_the_limit(self, pty):
        link, _, unit, _, _ = pty
        assert link._too_long("led", b"x" * 256) is True
        assert unit.logger.messages == [
            ("error", "Turtle_1: led line is 256 bytes, over the board's 255; not sent")]


class TestTurtleLinkExpect:
    def test_not_open(self, pty):
        link, *_ = pty
        assert link.expect(lambda m: True).result == {"ev": "link_down"}
        assert link._waiters == []

    def test_registers(self, pty):
        link, _, _, _, path = pty
        assert link.open(path)
        completion = link.expect(lambda m: True)
        assert link._waiters[0][1] is completion


class TestTurtleLinkWait:
    def test_event(self, pty):
        link, board, _, reactor, path = pty
        assert link.open(path)
        completion = link.expect(lambda m: m.get("ev") == "job_done")
        board.write({"ev": "job_done", "lane": 1})
        assert link.wait(completion, 1.0) == {"ev": "job_done", "lane": 1}

    def test_timeout_drops_the_waiter(self, pty):
        link, _, _, _, path = pty
        assert link.open(path)
        completion = link.expect(lambda m: False)
        assert link.wait(completion, 0.05) is None
        assert link._waiters == []


class TestTurtleLinkWaitUp:
    def test_already_up(self, pty):
        link, _, _, reactor, path = pty
        connect(link, reactor, path)
        start = reactor.now
        assert link.wait_up(1.0) is True
        assert reactor.now == start

    def test_comes_up(self, pty):
        link, _, _, reactor, _ = pty
        start = reactor.now

        def up():
            if reactor.now >= start + 0.2:
                link.connected = True
        reactor.pumps.append(up)
        assert link.wait_up(1.0) is True
        assert start + 0.2 <= reactor.now < start + 0.3

    def test_stays_down(self, pty):
        link, _, _, reactor, _ = pty
        start = reactor.now
        assert link.wait_up(0.5) is False
        assert reactor.now == pytest.approx(start + 0.5, abs=0.06)


# TurtleNeck

@pytest.fixture
def neck():
    unit = MagicMock()
    unit.name = "Turtle_1"
    unit.assist_fault_mm = 80.0
    return TurtleNeck(unit), unit


class TestTurtleNeckInit:
    def test_fields(self, neck):
        tn, _ = neck
        assert tn.name == "Turtle_1_TurtleNeck"
        assert tn.type == "TurtleNeck"
        assert tn.advance_pin is None
        assert (tn.advance_state, tn.trailing_state, tn.enable) == (False, False, False)
        assert tn.fault_detection is True


class TestTurtleNeckEnableBuffer:
    def test_with_lane(self, neck):
        tn, unit = neck
        lane = MagicMock()
        tn.enable_buffer(lane)
        assert tn.enable is True and tn.current_lane is lane
        unit.buffer_changed.assert_called_once_with(lane, True)

    def test_keeps_current_lane(self, neck):
        tn, unit = neck
        lane = MagicMock()
        tn.current_lane = lane
        tn.enable_buffer()
        unit.buffer_changed.assert_called_once_with(lane, True)

    def test_no_lane(self, neck):
        tn, unit = neck
        tn.enable_buffer()
        assert tn.enable is True
        unit.buffer_changed.assert_not_called()


class TestTurtleNeckDisableBuffer:
    def test_with_lane(self, neck):
        tn, unit = neck
        lane = MagicMock()
        tn.enable = True
        tn.current_lane = lane
        tn.disable_buffer()
        assert tn.enable is False
        unit.buffer_changed.assert_called_once_with(lane, False)

    def test_no_lane(self, neck):
        tn, unit = neck
        tn.enable = True
        tn.disable_buffer()
        assert tn.enable is False
        unit.buffer_changed.assert_not_called()


class TestTurtleNeckSetSwitch:
    @pytest.mark.parametrize("name,value,state", [("tn_adv", 1, "Trailing"),
                                                  ("tn_adv", 0, "Trailing"),
                                                  ("tn_trl", 1, "Advancing"),
                                                  ("tn_trl", 0, "Advancing")])
    def test_set_switch(self, neck, name, value, state):
        tn, _ = neck
        tn.set_switch(name, value)
        assert tn.buffer_status() == state
        assert tn.advance_state is (name == "tn_adv" and bool(value))
        assert tn.trailing_state is (name == "tn_trl" and bool(value))

    def test_holds_with_both_open(self, neck):
        tn, _ = neck
        tn.set_switch("tn_adv", 1)
        tn.set_switch("tn_adv", 0)
        assert tn.buffer_status() == "Trailing"
        tn.set_switch("tn_trl", 1)
        tn.set_switch("tn_trl", 0)
        assert tn.buffer_status() == "Advancing"
        assert (tn.advance_state, tn.trailing_state) == (False, False)


class TestTurtleNeckSyncSwitches:
    @pytest.mark.parametrize("adv,trl,state", [(1, 0, "Trailing"),
                                               (1, 1, "Trailing"),
                                               (0, 1, "Advancing"),
                                               (0, 0, "Advancing")])
    def test_sync_switches(self, neck, adv, trl, state):
        tn, _ = neck
        tn.last_state = "Advancing"
        tn.sync_switches(adv, trl)
        assert tn.buffer_status() == state
        assert (tn.advance_state, tn.trailing_state) == (bool(adv), bool(trl))

    def test_both_open_keeps_the_last_state(self, neck):
        tn, _ = neck
        tn.last_state = "Trailing"
        tn.sync_switches(0, 0)
        assert tn.buffer_status() == "Trailing"
        assert (tn.advance_state, tn.trailing_state) == (False, False)

    def test_trailing_alone(self, neck):
        tn, _ = neck
        tn.last_state = "Trailing"
        tn.sync_switches(0, 1)
        assert tn.buffer_status() == "Advancing"
        assert (tn.advance_state, tn.trailing_state) == (False, True)


class TestTurtleNeckBufferStatus:
    def test_unknown_until_a_switch(self, neck):
        tn, _ = neck
        assert tn.buffer_status() == "Unknown"

    def test_the_last_state(self, neck):
        tn, _ = neck
        tn.last_state = "Trailing"
        assert tn.buffer_status() == "Trailing"


class TestTurtleNeckDisableFaultSensitivity:
    def test_disable(self, neck):
        tn, unit = neck
        tn.disable_fault_sensitivity()
        assert tn.fault_detection is False
        unit.send_fault_mm.assert_called_once_with(0.0)


class TestTurtleNeckRestoreFaultSensitivity:
    def test_restore(self, neck):
        tn, unit = neck
        tn.fault_detection = False
        tn.restore_fault_sensitivity()
        assert tn.fault_detection is True
        unit.send_fault_mm.assert_called_once_with(80.0)


class TestTurtleNeckUpdateFilamentErrorPos:
    def test_board_does_this(self, neck):
        tn, unit = neck
        assert tn.update_filament_error_pos(1, x=2) is None
        assert unit.mock_calls == []
        assert tn.fault_detection is True


class TestTurtleNeckEnableAdvanceLatch:
    def test_board_does_this(self, neck):
        tn, unit = neck
        assert tn.enable_advance_latch() is None
        assert unit.mock_calls == []
        assert tn.advance_state is False


class TestTurtleNeckClearAdvanceLatch:
    def test_board_does_this(self, neck):
        tn, unit = neck
        tn.advance_state = True
        assert tn.clear_advance_latch() is None
        assert unit.mock_calls == []
        assert tn.advance_state is True


class TestTurtleNeckGetStatus:
    def test_with_lane(self, neck):
        tn, _ = neck
        lane = MagicMock()
        lane.name = "lane8"
        tn.current_lane = lane
        tn.set_switch("tn_trl", 1)
        assert tn.get_status() == {"state": "Advancing", "advance": False, "trailing": True,
                                   "enabled": False, "lane": "lane8", "fault_detection": True}

    def test_no_lane(self, neck):
        tn, _ = neck
        assert tn.get_status()["lane"] is None


# TurtleRotation and TurtleDrive

class TestTurtleRotationGetRotationDistance:
    def test_lane_settings_and_multiplier(self):
        unit = make_unit(lane_sections=[("lane8", {"unit": "Turtle_1:1",
                                                   "rotation_distance": 5.0,
                                                   "microsteps": 32})])
        lane = make_lane(unit)
        lane.drive_stepper.multiplier = 1.25
        assert lane.drive_stepper.rotation.get_rotation_distance() == (4.0, 6400)

    def test_unit_defaults(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.drive_stepper.multiplier = 0
        rotation = TurtleRotation(lane.drive_stepper)
        assert rotation.stepper is rotation
        assert rotation.get_rotation_distance() == (4.65, 3200)


class TestTurtleRotationInit:
    def test_fields(self):
        unit = make_unit()
        lane = make_lane(unit)
        rotation = TurtleRotation(lane.drive_stepper)
        assert rotation.drive is lane.drive_stepper
        assert rotation.stepper is rotation


class TestTurtleDriveInit:
    def test_fields(self):
        unit = make_unit()
        lane = make_lane(unit)
        drive = lane.drive_stepper
        assert drive.name == "lane8"
        assert drive.extruder_stepper is None
        assert drive._endstops == {"tool_start": None}
        assert drive.polled == {}
        assert drive.assist_move is lane.assist_move
        assert drive.multiplier == 1.0
        assert drive.rotation.drive is drive


class TestTurtleDriveMove:
    def test_delegates(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_move") as fw_move:
            lane.drive_stepper.move(10, 50, 400, True, gcmd=GCMD)
        fw_move.assert_called_once_with(lane, 10, 50, 400, True, gcmd=GCMD)


class TestTurtleDriveHomeTo:
    def test_delegates(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_home", return_value=(True, 5.0, False)) as fw_home:
            assert lane.drive_stepper.home_to("hub", 100, 50, 400, False, True, False,
                                              gcmd=GCMD) == (True, 5.0, False)
        fw_home.assert_called_once_with(lane, "hub", 100, 50, 400, False, True, False, gcmd=GCMD)


class TestTurtleDriveAddPolledEndstop:
    def test_keeps_each_check_under_its_key(self):
        unit = make_unit()
        lane = make_lane(unit)
        first, second = MagicMock(), MagicMock()
        lane.drive_stepper.add_polled_endstop("filament_switch", first)
        lane.drive_stepper.add_polled_endstop("other", second)
        assert lane.drive_stepper.polled == {"filament_switch": first, "other": second}

    def test_a_key_that_is_given_again_takes_the_new_check(self):
        unit = make_unit()
        lane = make_lane(unit)
        first, second = MagicMock(), MagicMock()
        lane.drive_stepper.add_polled_endstop("filament_switch", first)
        lane.drive_stepper.add_polled_endstop("filament_switch", second)
        assert lane.drive_stepper.polled == {"filament_switch": second}


class TestTurtleDriveDoEnable:
    def test_sends(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.drive_stepper.do_enable(1)
        assert unit.link.sent == [("enable", {"lane": 1, "on": True})]


class TestTurtleDriveSyncToExtruder:
    def test_with_current(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "set_current") as cur, patch.object(unit, "set_sync") as sync:
            lane.drive_stepper.sync_to_extruder(gcmd=GCMD)
        cur.assert_called_once_with(lane, True)
        sync.assert_called_once_with(lane, True)

    def test_without_current(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "set_current") as cur, patch.object(unit, "set_sync"):
            lane.drive_stepper.sync_to_extruder(False, gcmd=GCMD)
        cur.assert_not_called()

    def test_takes_the_command_by_keyword(self):
        # AFC's lane passes the running command to its drive stepper by keyword.
        import inspect
        assert "gcmd" in inspect.signature(TurtleDrive.sync_to_extruder).parameters


class TestTurtleDriveUnsyncToExtruder:
    def test_with_current(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "set_current") as cur, patch.object(unit, "set_sync") as sync:
            lane.drive_stepper.unsync_to_extruder(gcmd=GCMD)
        sync.assert_called_once_with(lane, False)
        cur.assert_called_once_with(lane, False)

    def test_without_current(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "set_current") as cur, patch.object(unit, "set_sync"):
            lane.drive_stepper.unsync_to_extruder(False, gcmd=GCMD)
        cur.assert_not_called()

    def test_takes_the_command_by_keyword(self):
        # AFC's lane passes the running command to its drive stepper by keyword.
        import inspect
        assert "gcmd" in inspect.signature(TurtleDrive.unsync_to_extruder).parameters


class TestTurtleDriveSetLoadCurrent:
    def test_run_current(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "set_current") as cur:
            lane.drive_stepper.set_load_current(gcmd=GCMD)
        assert cur.call_args_list == [((lane, False),)]

    def test_takes_the_command_by_keyword(self):
        # AFC's lane passes the running command to its drive stepper by keyword.
        import inspect
        assert "gcmd" in inspect.signature(TurtleDrive.set_load_current).parameters


class TestTurtleDriveSetPrintCurrent:
    def test_print_current(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "set_current") as cur:
            lane.drive_stepper.set_print_current(gcmd=GCMD)
        assert cur.call_args_list == [((lane, True),)]

    def test_takes_the_command_by_keyword(self):
        # AFC's lane passes the running command to its drive stepper by keyword.
        import inspect
        assert "gcmd" in inspect.signature(TurtleDrive.set_print_current).parameters


class TestTurtleDriveUpdateRotationDistance:
    def test_stores(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.drive_stepper.update_rotation_distance(1.15)
        assert lane.drive_stepper.multiplier == 1.15

    def test_zero_is_one(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.drive_stepper.update_rotation_distance(0)
        assert lane.drive_stepper.multiplier == 1.0


class TestTurtleDriveGetCurrentRotationDistance:
    def test_the_multiplier_is_applied(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.drive_stepper.multiplier = 1.25
        assert lane.drive_stepper.get_current_rotation_distance() == pytest.approx(3.72)


class TestTurtleDriveSetCurrentRotationDistance:
    def test_a_saved_distance_brings_its_multiplier_back(self):
        unit = make_unit()
        lane = make_lane(unit)
        drive = lane.drive_stepper
        drive.multiplier = 1.25
        # As a calibration does: save, go to the base distance, put it back.
        saved = drive.get_current_rotation_distance()
        drive.update_rotation_distance(1)
        drive.set_current_rotation_distance(saved)
        assert drive.multiplier == pytest.approx(1.25)

    def test_no_multiplier_counts_as_one(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.drive_stepper.multiplier = 0
        lane.drive_stepper.set_current_rotation_distance(4.65)
        assert lane.drive_stepper.multiplier == pytest.approx(1.0)

    def test_no_distance_is_no_multiplier(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.drive_stepper.multiplier = 1.25
        lane.drive_stepper.set_current_rotation_distance(0)
        assert lane.drive_stepper.multiplier == 1.0


# AfcBoxTurtleUSB construction

class TestAfcBoxTurtleUSBInit:
    def test_defaults(self):
        unit = make_unit(fake_link=False)
        assert unit.type == "BoxTurtleUSB"
        assert unit.serial_port == "auto"
        assert unit.serial_uid is None
        assert unit.link_timeout == 2.0
        assert (unit.rotation_distance, unit.microsteps, unit.full_steps) == (4.65, 16, 200)
        assert unit.invert_dir is True
        assert unit.use_turtleneck is True
        assert (unit.multiplier_high, unit.multiplier_low) == (1.05, 0.95)
        assert unit.assist_fault_mm == 0.0 and unit.fault_mm == 0.0
        assert unit.espool_cycle_time == 0.1
        assert unit.switch_invert == {}
        assert unit.switch_debounce_ms is None
        assert unit.led_chains == {1: (4, "GRBW"), 2: (0, "GRB"), 3: (0, "GRB"), 4: (0, "GRB")}
        assert isinstance(unit.link, TurtleLink)
        assert unit.link.port_cfg == "auto"
        assert unit.sync == {} and unit.buffer_on == {} and unit.assist_mode == {}
        assert unit.e_last == {} and unit.e_sent == {}
        assert unit.lane_current == {}
        handlers = unit.printer._event_handlers
        assert handlers["klippy:shutdown"] == [unit.link.stop]
        assert handlers["klippy:disconnect"] == [unit.link.stop]
        assert [t["cb"] for t in unit.reactor.timers[-3:]] == [
            unit._e_stream_cb, unit._claim_cb, unit._release_cb]
        assert unit.hotswap is False and unit.claimed is True and unit.pool is False
        assert unit.release_grace == 10.0
        assert unit.board is None and unit.held == {}
        assert "afc:save_vars" not in handlers

    def test_options(self):
        unit = make_unit({"serial_port": "/dev/ttyACM3", "filament_error_sensitivity": 0,
                          "turtleneck": False, "prep_invert": True, "tn_trailing_invert": False,
                          "switch_debounce_ms": 20, "rgb1_chain_count": 0,
                          "rgb2_chain_count": 64, "rgb4_color_order": "rgbw"})
        assert unit.serial_port == "/dev/ttyACM3"
        assert unit.assist_fault_mm == 0.0
        assert unit.use_turtleneck is False
        assert unit.switch_invert == {"prep1": True, "prep2": True, "prep3": True,
                                      "prep4": True, "tn_trl": False}
        assert unit.switch_debounce_ms == 20
        assert unit.led_chains == {1: (0, "GRBW"), 2: (64, "GRB"), 3: (0, "GRB"), 4: (0, "RGBW")}

    def test_bad_color_order(self):
        with pytest.raises(mod.error) as e:
            make_unit({"rgb3_color_order": "BGR"})
        assert str(e.value) == "rgb3_color_order BGR is not one of GRB, GRBW, RGB, RGBW"

    def test_tcp_port(self):
        unit = make_unit({"serial_port": "tcp://192.168.1.50:4001"}, fake_link=False)
        assert unit.serial_port == "tcp://192.168.1.50:4001"
        assert unit.link.port_cfg == "tcp://192.168.1.50:4001"

    def test_bad_tcp_port(self):
        with pytest.raises(mod.error) as e:
            make_unit({"serial_port": "tcp://hub.local:4001"})
        assert str(e.value) == "serial_port tcp://hub.local:4001 is not tcp://<ip address>[:<port>]"

    def test_tcp_without_port(self):
        unit = make_unit({"serial_port": "tcp://192.168.1.50"}, fake_link=False)
        assert unit.link.port_cfg == "tcp://192.168.1.50"
        assert unit.tcp_key is None

    def test_tcp_key(self):
        unit = make_unit({"tcp_key": HUB_KEY})
        assert unit.tcp_key == HUB_KEY

    @pytest.mark.parametrize("key", ["has space", "x" * 65, 'q"uote'])
    def test_bad_tcp_key(self, key):
        with pytest.raises(mod.error) as e:
            make_unit({"tcp_key": key})
        assert str(e.value) == ("tcp_key must be 1 to 64 characters with no spaces, "
                                "quotes or backslashes")

    def test_sensitivity_sets_fault_distance(self):
        unit = make_unit({"filament_error_sensitivity": 8})
        assert unit.assist_fault_mm == 30.0
        assert unit.fault_mm == 30.0

    def test_microsteps_the_driver_does_not_have(self):
        with pytest.raises(mod.error) as e:
            make_unit({"microsteps": 20})
        assert str(e.value) == ("Option 'microsteps' in section 'AFC_BoxTurtleUSB Turtle_1' must "
                                "be 1, 2, 4, 8, 16, 32, 64, 128 or 256, not 20")

    def test_hotswap_needs_auto(self):
        with pytest.raises(mod.error, match="Turtle_1: hotswap needs serial_port: auto"):
            make_unit({"hotswap": True, "serial_port": "/dev/ttyACM0"})

    def test_hotswap_options(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, values={"release_grace": 30})
        assert unit.hotswap is True and unit.release_grace == 30.0
        assert unit.printer._event_handlers["afc:save_vars"] == [unit._handle_save_vars]

    @pytest.mark.parametrize("values, registered", [
        ({}, True), ({"serial_uid": "C3"}, False), ({"serial_port": "/dev/ttyACM0"}, False)])
    def test_forget_is_there_only_for_a_unit_that_keeps_a_board(self, values, registered):
        printer = TurtlePrinter()
        printer._reactor = printer.reactor = FakeReactor()
        gcode = printer.lookup_object("gcode")
        with patch.object(gcode, "register_mux_command") as register:
            afcBoxTurtleUSB(UnitConfig("AFC_BoxTurtleUSB Turtle_1", printer, values))
        commands = [c.args[0] for c in register.call_args_list]
        assert ("AFC_TURTLE_FORGET" in commands) is registered

    def test_rfid_true_attaches_the_boxturtle_reader(self):
        from afc_lib.rfid.boxturtle import AFC_BoxTurtle_rfid
        unit = make_unit({"rfid": True, "rfid_serial": "/dev/serial/by-id/usb-pico-if00",
                          "rfid_reader0_bus": 0, "rfid_reader0_lanes": "lane8, lane9",
                          "rfid_reader1_bus": 1, "rfid_reader1_lanes": "lane10, lane11"})
        assert isinstance(unit.rfid, AFC_BoxTurtle_rfid)
        assert unit.rfid.unit is unit
        assert unit.rfid.serial_port == "/dev/serial/by-id/usb-pico-if00"
        assert [(rdr.bus, rdr.lanes) for rdr in unit.rfid._readers] == [
            (0, ["lane8", "lane9"]), (1, ["lane10", "lane11"])]


class TestAfcBoxTurtleUSBLinkKey:
    @pytest.fixture
    def unit(self, tmp_path):
        unit = make_unit()
        unit.afc.VarFile = str(tmp_path / "AFC.var")
        return unit

    def path(self, unit):
        return hub_link.link_key_file(unit.afc.VarFile)

    def saved(self, unit):
        with open(self.path(unit)) as f:
            return json.load(f)

    def test_tcp_key_wins(self, unit):
        unit.tcp_key = HUB_KEY
        assert unit.link_key(make=True) == HUB_KEY
        assert not os.path.exists(self.path(unit))

    def test_none_saved(self, unit):
        assert unit.link_key(make=False) is None
        assert not os.path.exists(self.path(unit))

    def test_makes_and_saves(self, unit):
        with open(self.path(unit), "w") as f:
            json.dump({"Turtle_2": "other"}, f)
        with patch.object(hub_link.secrets, "token_hex", return_value=HUB_KEY) as token:
            assert unit.link_key(make=True) == HUB_KEY
        token.assert_called_once_with(16)
        assert self.saved(unit) == {"Turtle_2": "other", "Turtle_1": HUB_KEY}
        assert not os.path.exists(f"{self.path(unit)}.tmp")
        assert unit.link_key(make=False) == HUB_KEY

    def test_made_key_is_one_the_hub_takes(self, unit):
        key = unit.link_key(make=True)
        assert check_link_key(key) and len(key) == 32

    def test_reads_the_saved_key(self, unit):
        with open(self.path(unit), "w") as f:
            json.dump({"Turtle_1": HUB_KEY}, f)
        with patch.object(hub_link.secrets, "token_hex") as token:
            assert unit.link_key(make=True) == HUB_KEY
        token.assert_not_called()

    @pytest.mark.parametrize("text", ["not json", "[1, 2]", '{"Turtle_1": 5}',
                                      '{"Turtle_1": "has space"}'])
    def test_unusable_file_makes_a_new_key(self, unit, text):
        with open(self.path(unit), "w") as f:
            f.write(text)
        with patch.object(hub_link.secrets, "token_hex", return_value=HUB_KEY):
            assert unit.link_key(make=True) == HUB_KEY
        assert self.saved(unit)["Turtle_1"] == HUB_KEY

    def test_cannot_save(self, unit, tmp_path):
        unit.afc.VarFile = str(tmp_path / "missing" / "AFC.var")
        path = self.path(unit)
        unit.logger.messages.clear()
        assert unit.link_key(make=True) is None
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: cannot save the hub's link key in {path}: "
                        f"[Errno 2] No such file or directory: '{path}.tmp'")]


class TestAfcBoxTurtleUSBReadLaneSettings:
    def test_only_this_units_lanes(self):
        unit = make_unit({"rgb2_chain_count": 64}, lane_sections=[
            ("lane8", {"unit": "Turtle_1:1", "rotation_distance": 4.8,
                       "turtle_led": "RGB2:25-32"}),
            ("lane1", {"unit": "Other:1"})])
        assert list(unit.lane_settings) == ["lane8"]
        assert unit.lane_settings["lane8"] == {
            "rotation_distance": 4.8, "microsteps": 16, "invert_dir": True,
            "run_current": 0.8, "hold_current": None, "print_current": None,
            "turtle_led": [(2, 25, 32)]}

    def test_called_directly(self):
        unit = make_unit()
        config = UnitConfig("AFC_BoxTurtleUSB Turtle_1", unit.printer, {}, [
            MockConfig(name="AFC_lane lane9", printer=unit.printer,
                       values={"unit": "Turtle_1:2", "microsteps": 32, "print_current": 0.5}),
            MockConfig(name="AFC_lane lane3", printer=unit.printer,
                       values={"unit": "Turtle_2:2"})])
        assert unit._read_lane_settings(config) == {"lane9": {
            "rotation_distance": 4.65, "microsteps": 32, "invert_dir": True,
            "run_current": 0.8, "hold_current": None, "print_current": 0.5,
            "turtle_led": [(1, 2, 2)]}}

    def test_microsteps_the_driver_does_not_have(self):
        with pytest.raises(mod.error) as e:
            make_unit(lane_sections=[("lane8", {"unit": "Turtle_1:1", "microsteps": 20})])
        assert str(e.value) == ("Option 'microsteps' in section 'AFC_lane lane8' must be 1, 2, 4, "
                                "8, 16, 32, 64, 128 or 256, not 20")


class TestAfcBoxTurtleUSBReadMicrosteps:
    def _read(self, values, default=16):
        config = MockConfig(name="AFC_lane lane8", values=values)
        return afcBoxTurtleUSB._read_microsteps(config, default)

    def test_not_set(self):
        assert self._read({}, default=32) == 32

    @pytest.mark.parametrize("value", [1, 2, 4, 8, 16, 32, 64, 128, 256])
    def test_every_value_of_the_driver(self, value):
        assert self._read({"microsteps": value}) == value

    @pytest.mark.parametrize("value", [3, 20, 255])
    def test_any_other_value_is_refused(self, value):
        with pytest.raises(mod.error) as e:
            self._read({"microsteps": value})
        assert str(e.value) == ("Option 'microsteps' in section 'AFC_lane lane8' must be 1, 2, 4, "
                                f"8, 16, 32, 64, 128 or 256, not {value}")


class TestAfcBoxTurtleUSBLaneLeds:
    def _leds(self, lane_values, unit_values=None):
        unit = make_unit(unit_values, lane_sections=[("lane9", lane_values)])
        return unit.lane_settings["lane9"]["turtle_led"]

    def test_stock_default_is_rgb1(self):
        assert self._leds({"unit": "Turtle_1:3"}) == [(1, 3, 3)]

    @pytest.mark.parametrize("unit_values", [{"rgb1_chain_count": 2}, {"rgb1_chain_count": 0}])
    def test_no_default_past_rgb1(self, unit_values):
        assert self._leds({"unit": "Turtle_1:3"}, unit_values) == []

    def test_no_default_without_a_lane_number(self):
        assert self._leds({"unit": "Turtle_1"}) == []

    def test_bad_spec_names_the_lane(self):
        with pytest.raises(mod.error) as e:
            self._leds({"unit": "Turtle_1:2", "turtle_led": "25-32"})
        assert str(e.value) == "lane9: turtle_led 25-32 is not RGB<1-4>:<first>[-<last>]"

    def test_no_default_for_lane_zero(self):
        assert self._leds({"unit": "Turtle_1:0"}) == []

    def test_called_directly(self):
        unit = make_unit({"rgb2_chain_count": 64})
        assert unit._lane_leds("lane9", "Turtle_1:4", None) == [(1, 4, 4)]
        assert unit._lane_leds("lane9", "Turtle_1:4", "RGB2:25-32") == [(2, 25, 32)]
        with pytest.raises(mod.error) as e:
            unit._lane_leds("lane9", "Turtle_1:4", "spam")
        assert str(e.value) == "lane9: turtle_led spam is not RGB<1-4>:<first>[-<last>]"


class TestAfcBoxTurtleUSBHandleConnect:
    def _connect(self, unit):
        lane = make_lane(unit, add=False)
        unit.lanes["lane8"] = lane
        with patch.object(afcBoxTurtle, "handle_connect") as base:
            unit.handle_connect()
        base.assert_called_once_with()
        return lane

    def test_turtleneck_and_drives(self):
        unit = make_unit()
        lane = self._connect(unit)
        assert isinstance(unit.buffer_obj, TurtleNeck)
        assert unit.printer.lookup_object("AFC_buffer Turtle_1_TurtleNeck") is unit.buffer_obj
        assert isinstance(lane.drive_stepper, TurtleDrive)
        assert lane.extruder_stepper is lane.drive_stepper.rotation
        assert lane._load_state is False
        assert unit.sync == {"lane8": False} and unit.buffer_on == {"lane8": False}
        assert unit.mcu is not None
        assert unit.link.started is True

    def test_turtleneck_name_taken(self):
        unit = make_unit()
        other = object()
        unit.printer._objects["AFC_buffer Turtle_1_TurtleNeck"] = other
        self._connect(unit)
        assert isinstance(unit.buffer_obj, TurtleNeck)
        assert unit.printer.lookup_object("AFC_buffer Turtle_1_TurtleNeck") is other

    def test_turtleneck_off(self):
        unit = make_unit({"turtleneck": False})
        self._connect(unit)
        assert unit.buffer_obj is None
        assert unit.printer.lookup_object("AFC_buffer Turtle_1_TurtleNeck") is None

    def test_named_buffer(self):
        unit = make_unit({"buffer": "PSF_buffer3"})
        self._connect(unit)
        assert not isinstance(unit.buffer_obj, TurtleNeck)

    def test_keeps_its_saved_board(self, tmp_path):
        unit = make_unit()
        with open(f"{unit.afc.VarFile}.turtle", "w") as f:
            json.dump({"Turtle_1": "AB12", "Turtle_2": "CD34"}, f)
        self._connect(unit)
        assert unit.keeps_board is True
        assert unit.board == "AB12"

    def test_a_unit_that_keeps_no_board_reads_none(self, tmp_path):
        unit = make_unit({"serial_uid": "AB12"})
        with open(f"{unit.afc.VarFile}.turtle", "w") as f:
            json.dump({"Turtle_1": "CD34"}, f)
        self._connect(unit)
        assert unit.board is None

    def test_a_hotswap_slot_connects_its_lanes(self, tmp_path):
        printer = TurtlePrinter()
        printer._reactor = printer.reactor = FakeReactor()
        printer._afc.VarFile = VAR_FILE
        unit = afcBoxTurtleUSB(UnitConfig("AFC_BoxTurtleUSB Turtle_1", printer,
                                          {"hotswap": True}))
        lane = slot_lane(unit, "lane8", 1)
        unit.link = FakeLink(unit.reactor)
        with patch.object(afcBoxTurtle, "handle_connect"):
            unit.handle_connect()
        assert unit.slot_lanes == [lane]
        assert lane.unassigned is True
        assert isinstance(lane.drive_stepper, TurtleDrive)
        assert unit.sync == {"lane8": False}


class TestAfcBoxTurtleUSBLaneByIndex:
    def test_found_and_missing(self):
        unit = make_unit()
        lane = make_lane(unit, index=2)
        assert unit.lane_by_index(2) is lane
        assert unit.lane_by_index(3) is None


class TestAfcBoxTurtleUSBLaneCfg:
    def test_fields(self):
        unit = make_unit(lane_sections=[("lane8", {"unit": "Turtle_1:1", "rotation_distance": 5.0,
                                                   "invert_dir": False, "run_current": 0.6,
                                                   "hold_current": 0.3})])
        lane = make_lane(unit)
        cfg = unit._lane_cfg(lane)
        assert cfg == {"lane": 1, "steps_per_mm": 640.0, "dir_invert": False,
                       "run_current": 0.6, "hold_current": 0.3, "sense_resistor": 0.11,
                       "microsteps": 16, "stealthchop": False, "sgthrs": 0,
                       "espool_pulse_mm": 150.0, "espool_pulse_ms": 570}

    def test_hold_defaults_to_run(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._lane_cfg(lane)["hold_current"] == 0.8

    def test_the_current_in_force_goes_before_the_configured_one(self):
        unit = make_unit(lane_sections=[("lane8", {"unit": "Turtle_1:1", "run_current": 0.6})])
        lane = make_lane(unit)
        unit.lane_current["lane8"] = 0.4
        cfg = unit._lane_cfg(lane)
        assert (cfg["run_current"], cfg["hold_current"]) == (0.4, 0.6)


class TestAfcBoxTurtleUSBPulseSettings:
    def test_from_weight(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit.pulse_settings(lane) == (150.0, 570)
        lane.espooler.espooler_values.calculate_cruise_time.assert_called_once_with(50.0)

    def test_no_values(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.espooler.espooler_values = None
        assert unit.pulse_settings(lane) == (0.0, 0)

    def test_bad_delta(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.espooler.espooler_values.delta_movement = None
        assert unit.pulse_settings(lane) == (0.0, 0)

    def test_assist_off(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.espooler.enable_assist = False
        assert unit.pulse_settings(lane) == (150.0, 0)

    def test_no_weight_limit(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.espooler.enable_assist_weight = None
        assert unit.pulse_settings(lane) == (150.0, 0)

    def test_heavy_spool(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.weight = 100.0
        assert unit.pulse_settings(lane) == (150.0, 0)

    def test_cruise_error(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.espooler.espooler_values.calculate_cruise_time.side_effect = ZeroDivisionError
        assert unit.pulse_settings(lane) == (150.0, 0)

    def test_capped(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.espooler.espooler_values.calculate_cruise_time.return_value = 9.0
        assert unit.pulse_settings(lane) == (150.0, 5000)

    def test_never_negative(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.espooler.espooler_values.calculate_cruise_time.return_value = -1.0
        assert unit.pulse_settings(lane) == (150.0, 0)


# Link up and down

class TestAfcBoxTurtleUSBHandleLinkUp:
    def _unit(self, **values):
        unit = make_unit(values)
        lane = make_lane(unit)
        unit.link.replies["status"] = {"ok": True, "sw": {"prep1": 1, "load1": 0}}
        return unit, lane

    def _switch_settings(self, unit):
        return [fields for cmd, fields in unit.link.requests if cmd == "sw_cfg"]

    def test_sends_every_setting(self):
        unit, lane = self._unit(prep_invert=True, switch_debounce_ms=15, rgb2_chain_count=64)
        assert unit.handle_link_up({"fw": "fw1", "reset": "power"}) is True
        cmds = [c for c, _ in unit.link.requests]
        assert cmds == ["cfg", "cfg", "lane_cfg", "sw_cfg", "sw_cfg", "sw_cfg", "sw_cfg",
                        "sw_cfg", "led_cfg", "led_cfg", "led_cfg", "led_cfg", "status"]
        # Through job_tries the first line is 251 bytes with a 7 digit id.
        assert unit.link.requests[0][1] == {
            "link_timeout_ms": 2000, "assist_high": 1.05, "assist_low": 0.95,
            "assist_fault_mm": 0.0, "assist_fallback_speed": 30.0,
            "assist_max_speed": 80.0, "espool_kick_ms": 70, "espool_brake_ms": 200,
            "espool_cycle_us": 100000, "job_tries": 2}
        assert unit.link.requests[1][1] == {"job_backoff_mm": 20.0, "job_snag_backoff_mm": 30.0,
                                            "job_repush_mm": 10.0, "verify_mm": 20.0}
        assert self._switch_settings(unit) == [
            {"sw": "prep1", "invert": True}, {"sw": "prep2", "invert": True},
            {"sw": "prep3", "invert": True}, {"sw": "prep4", "invert": True}, {"debounce_ms": 15}]
        # Every header, an unused one with no LEDs so it goes dark.
        assert [f for c, f in unit.link.requests if c == "led_cfg"] == [
            {"strip": 1, "count": 4, "order": "GRBW"}, {"strip": 2, "count": 64, "order": "GRB"},
            {"strip": 3, "count": 0, "order": "GRB"}, {"strip": 4, "count": 0, "order": "GRB"}]
        assert unit.switches == {"prep1": 1, "load1": 0}
        assert lane.prep_state is True and lane._load_state is False
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle firmware fw1 on "
                     "/dev/serial/by-id/usb-AFC_BoxTurtle_UID1-if00 (reset power)"),
            ("info", "Turtle_1: takes BoxTurtle UID1; this unit is kept for it until "
                     "AFC_TURTLE_FORGET UNIT=Turtle_1")]

    @pytest.mark.parametrize("values, sent", [
        ({"hub_invert": False}, [{"sw": "hub", "invert": False}]),
        ({"switch_debounce_ms": 15}, [{"debounce_ms": 15}]),
        ({}, []),
    ])
    def test_switch_settings_work_without_each_other(self, values, sent):
        unit, _ = self._unit(**values)
        unit.handle_link_up({})
        assert self._switch_settings(unit) == sent

    def test_refused(self):
        unit, lane = self._unit()
        unit.sync["lane8"] = True
        unit.link.replies["cfg"] = {"ok": False, "err": "bad key"}
        assert unit.handle_link_up({"fw": "fw1", "reset": "power"}) is False
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle firmware fw1 on "
                     "/dev/serial/by-id/usb-AFC_BoxTurtle_UID1-if00 (reset power)"),
            ("error", "Turtle_1: board refused settings: cfg (bad key), cfg (bad key)")]
        assert "status" not in [c for c, _ in unit.link.requests]
        assert unit.link.sent == []

    def test_status_failed(self):
        unit, _ = self._unit()
        unit.sync["lane8"] = True
        unit.link.replies["status"] = {"ok": False, "err": "timeout"}
        assert unit.handle_link_up({}) is False
        assert unit.link.sent == []

    def test_a_lane_synced_before_the_first_connect_gets_its_assist(self):
        unit, lane = self._unit()
        unit.link.connected = False
        unit.set_sync(lane, True)
        assert unit.e_timer["when"] == unit.reactor.NEVER
        unit.link.sent.clear()
        unit.link.connected = True
        assert unit.handle_link_up({}) is True
        assert unit.link.sent == [("assist", {"lane": 1, "on": True, "mode": "follow",
                                              "espool_fwd": 0.6, "espool_rwd": 0.4,
                                              "espool_kick": True})]
        assert unit.e_timer["when"] == unit.reactor.NOW

    def test_a_reconnect_keeps_the_current_and_the_clog_check_in_force(self):
        unit = make_unit({"filament_error_sensitivity": 5},
                         lane_sections=[("lane8", {"unit": "Turtle_1:1", "print_current": 0.5})])
        lane = make_lane(unit)

        def connect_and_read():
            unit.link.requests.clear()
            assert unit.handle_link_up({}) is True
            fields = {key: value for _, part in unit.link.requests for key, value in part.items()}
            return fields["assist_fault_mm"], fields["run_current"]

        assert connect_and_read() == (60.0, 0.8)
        unit.set_current(lane, True)
        unit.send_fault_mm(0.0)
        assert connect_and_read() == (0.0, 0.5)

    def test_a_new_board_is_saved_and_the_claim_starts(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        unit.link = FakeLink(unit.reactor)
        unit.link.port = port_of("AB12")
        assert unit.handle_link_up({"fw": "fw1"}) is True
        assert unit.board == "AB12"
        with open(f"{unit.afc.VarFile}.turtle") as f:
            assert json.load(f) == {"Turtle_1": "AB12"}
        assert unit.claim_timer["when"] == unit.reactor.NOW
        # Every lane of the slot gets its settings, in AFC or not.
        assert [c for c, _ in unit.link.requests].count("lane_cfg") == 1

    def test_the_slots_own_board_is_not_saved_again(self, tmp_path):
        unit = slot_up(tmp_path, port_of("AB12"), board="AB12")
        assert unit.board == "AB12"
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle firmware fw1 on "
                     "/dev/serial/by-id/usb-AFC_BoxTurtle_AB12-if00 (reset None)")]
        assert unit.claim_timer["when"] == unit.reactor.NOW

    def test_a_port_with_no_serial_is_not_saved(self, tmp_path):
        unit = slot_up(tmp_path, "/dev/ttyACM0")
        assert unit.board is None
        assert not os.path.exists(f"{unit.afc.VarFile}.turtle")
        assert unit.claim_timer["when"] == unit.reactor.NOW

    def test_a_new_board_is_logged(self, tmp_path):
        unit = slot_up(tmp_path, port_of("AB12"))
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle firmware fw1 on "
                     "/dev/serial/by-id/usb-AFC_BoxTurtle_AB12-if00 (reset None)"),
            ("info", "Turtle_1: takes BoxTurtle AB12; this unit is kept for it until "
                     "AFC_TURTLE_FORGET UNIT=Turtle_1")]

    def test_a_claimed_slot_does_not_claim_again(self, tmp_path):
        unit = slot_up(tmp_path, port_of("AB12"), board="AB12",
                       records={"lane8": {"tool_loaded": True}})
        assert unit.claimed is True
        assert unit.claim_timer["when"] == unit.reactor.NEVER

    def test_the_first_board_is_saved(self, tmp_path):
        unit = plain_unit(tmp_path)
        unit.link.port = port_of("AB12")
        assert unit.handle_link_up({"fw": "fw1"}) is True
        assert unit.board == "AB12"
        with open(f"{unit.afc.VarFile}.turtle") as f:
            assert json.load(f) == {"Turtle_1": "AB12"}
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle firmware fw1 on "
                     "/dev/serial/by-id/usb-AFC_BoxTurtle_AB12-if00 (reset None)"),
            ("info", "Turtle_1: takes BoxTurtle AB12; this unit is kept for it until "
                     "AFC_TURTLE_FORGET UNIT=Turtle_1")]
        assert unit.claim_timer["when"] == unit.reactor.NEVER

    def test_a_serial_uid_unit_keeps_none(self, tmp_path):
        unit = plain_unit(tmp_path, values={"serial_uid": "AB12"})
        unit.link.port = port_of("AB12")
        assert unit.handle_link_up({"fw": "fw1"}) is True
        assert unit.board is None
        assert not os.path.exists(f"{unit.afc.VarFile}.turtle")


class TestAfcBoxTurtleUSBApplySwitches:
    def test_lanes_hub_and_turtleneck(self):
        unit = make_unit()
        lane = make_lane(unit)
        hub = MagicMock()
        unit.hub_obj = hub
        unit.buffer_obj = TurtleNeck(unit)
        unit.switches = {"prep1": 0, "load1": 1, "hub": 1, "tn_adv": 1, "tn_trl": 0}
        unit._apply_switches()
        assert lane.prep_state is False and lane._load_state is True
        hub.switch_pin_callback.assert_called_once_with(100.0, 1)
        assert unit.buffer_obj.advance_state is True
        assert unit.buffer_obj.trailing_state is False
        assert unit.buffer_obj.buffer_status() == "Trailing"

    def test_hub_without_callback(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.hub_obj = object()
        unit.switches = {"prep1": 1}
        unit._apply_switches()
        assert lane.prep_state is True

    def test_no_hub_and_external_buffer(self):
        unit = make_unit()
        make_lane(unit).hub_obj = None
        buffer = ext_buffer()
        buffer.advance_state = "untouched"
        unit.buffer_obj = buffer
        unit.switches = {"tn_adv": 1}
        unit._apply_switches()
        assert buffer.advance_state == "untouched"


class TestAfcBoxTurtleUSBHub:
    def test_unit_hub(self):
        unit = make_unit()
        unit.hub_obj = "hub"
        assert unit._hub() == "hub"

    def test_lane_hub(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._hub() is lane.hub_obj

    def test_none(self):
        unit = make_unit()
        make_lane(unit).hub_obj = None
        assert unit._hub() is None

    def test_lane_hub_without_callback(self):
        unit = make_unit()
        make_lane(unit).hub_obj = object()
        assert unit._hub() is None


class TestAfcBoxTurtleUSBResumeAfterReconnect:
    def test_rearms_and_relights(self):
        unit = make_unit()
        synced = make_lane(unit)
        idle = make_lane(unit, "lane9", 2)
        unit.sync["lane8"] = True
        unit.led_colors["lane9"] = "0,1,0,0"
        with patch.object(unit, "_send_assist") as assist, \
                patch.object(unit, "board_led") as led, \
                patch.object(unit, "_update_e_timer") as timer:
            unit._resume_after_reconnect()
        assist.assert_called_once_with(synced)
        led.assert_called_once_with(idle, "0,1,0,0")
        timer.assert_called_once_with()

    def test_lane_in_a_move_waits(self):
        unit = make_unit()
        make_lane(unit)
        unit.sync["lane8"] = True
        unit.moving.add("lane8")
        with patch.object(unit, "_send_assist") as assist, \
                patch.object(unit, "_update_e_timer"):
            unit._resume_after_reconnect()
        assist.assert_not_called()


class TestAfcBoxTurtleUSBHandleLinkDown:
    def test_never_connected(self):
        unit = make_unit()
        unit.handle_link_down("gone", False)
        assert unit.reactor.callbacks == []

    def test_connected(self):
        unit = make_unit()
        with patch.object(unit, "_link_lost") as lost:
            unit.handle_link_down("gone", True)
            assert unit.reactor.callback_times == [unit.reactor.now + unit.LINK_PAUSE_WAIT]
            unit.reactor.run_callbacks()
        lost.assert_called_once_with("gone", gcmd="callback")

    def test_link_down_starts_the_wait(self, tmp_path):
        unit, _ = claimed_slot(tmp_path)
        unit.handle_link_down("gone", True)
        assert unit.release_timer["when"] == unit.reactor.now + 10.0

    def test_an_unclaimed_slot_has_nothing_to_release(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        assert unit.claimed is False
        unit.handle_link_down("gone", True)
        assert unit.release_timer["when"] == unit.reactor.NEVER
        assert unit.reactor.callback_times == [unit.reactor.now + unit.LINK_PAUSE_WAIT]


class TestAfcBoxTurtleUSBLinkLost:
    def test_came_back(self):
        unit = make_unit()
        make_lane(unit)
        unit.afc.current = "lane8"
        unit.afc.function.is_printing.return_value = True
        unit.logger.messages.clear()
        unit._link_lost("port closed", gcmd="callback")
        unit.afc.error.AFC_error.assert_not_called()
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle USB link dropped (port closed) and came back")]

    def test_printing_on_this_unit(self):
        unit = make_unit()
        make_lane(unit)
        unit.link.connected = False
        unit.afc.current = "lane8"
        unit.afc.function.is_printing.return_value = True
        unit._link_lost("port closed", gcmd="callback")
        unit.afc.error.AFC_error.assert_called_once_with(
            "Turtle_1: BoxTurtle USB link lost (port closed), pausing. Plug it back in and resume.",
            pause=True, gcmd="callback")

    def test_other_unit(self):
        unit = make_unit()
        make_lane(unit)
        unit.link.connected = False
        unit.afc.current = "lane1"
        unit.afc.function.is_printing.return_value = True
        unit._link_lost("port closed", gcmd="callback")
        unit.afc.error.AFC_error.assert_not_called()

    def test_not_printing(self):
        unit = make_unit()
        make_lane(unit)
        unit.link.connected = False
        unit.afc.current = "lane8"
        unit._link_lost("port closed", gcmd="callback")
        unit.afc.error.AFC_error.assert_not_called()


# Board events

class TestAfcBoxTurtleUSBHandleEvent:
    def test_switch(self):
        unit = make_unit()
        with patch.object(unit, "switch_changed") as changed:
            unit.handle_event({"ev": "sw", "sw": "load1", "v": 1}, 5.0)
            assert unit.switches == {"load1": 1}
            unit.reactor.run_callbacks()
        changed.assert_called_once_with("load1", 1, 100.0, gcmd="callback")

    def test_fault(self):
        unit = make_unit()
        msg = {"ev": "fault", "code": "clog", "lane": 1}
        with patch.object(unit, "fault") as fault:
            unit.handle_event(msg, 5.0)
            unit.reactor.run_callbacks()
        fault.assert_called_once_with(msg, 100.0, gcmd="callback")

    def test_job_recovering(self):
        unit = make_unit()
        unit.handle_event({"ev": "job", "state": "recovering", "lane": 2, "job": "feed",
                           "try": 1, "why": "snag"}, 5.0)
        assert unit.logger.messages == [("info", "Turtle_1 lane 2: feed retry 1 (snag)")]

    def test_job_other_state(self):
        unit = make_unit()
        unit.handle_event({"ev": "job", "state": "running"}, 5.0)
        assert unit.logger.messages == []

    def test_log(self):
        unit = make_unit()
        unit.handle_event({"ev": "log", "msg": "tmc ok"}, 5.0)
        assert unit.logger.messages == [("info", "Turtle_1: tmc ok")]

    def test_unknown(self):
        unit = make_unit()
        unit.handle_event({"ev": "move_done"}, 5.0)
        assert unit.reactor.callbacks == [] and unit.logger.messages == []


class TestAfcBoxTurtleUSBSwitchChanged:
    def test_load(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switch_changed("load1", 1, 5.0, gcmd="callback")
        lane.load_callback.assert_called_once_with(5.0, True)

    def test_prep_inserted(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switch_changed("prep1", 1, 5.0, gcmd="callback")
        lane.prep_callback.assert_called_once_with(5.0, 1)

    def test_prep_removed(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "prep_removed") as removed:
            unit.switch_changed("prep1", 0, 5.0, gcmd="callback")
        removed.assert_called_once_with(lane, 5.0)

    @staticmethod
    def _glitch(unit):
        """The prep switch opens and closes again, as the board reports it."""
        for value in (0, 1):
            unit.handle_event({"ev": "sw", "sw": "prep1", "v": value}, 5.0)
            unit.reactor.callbacks.pop()(5.0)

    def test_a_prep_glitch_in_a_print_starts_the_turtleneck_assist_again(self):
        unit = make_unit()
        lane = feeding_lane(unit)
        unit.buffer_on["lane8"] = True
        unit.set_sync(lane, True)
        assist = unit.link.sent[-1]
        assert (assist[0], assist[1]["on"], assist[1]["mode"]) == ("assist", True, "tn")
        unit.link.sent.clear()
        self._glitch(unit)
        assert unit.link.sent == [assist]
        unit.reactor.run_callbacks()
        lane._start_runout.assert_not_called()

    @pytest.mark.parametrize("buffer_on, synced, moving", [
        (False, True, False), (True, False, False), (True, True, True)])
    def test_a_prep_glitch_sends_nothing_when_no_assist_was_ended(self, buffer_on, synced, moving):
        unit = make_unit()
        lane = feeding_lane(unit)
        unit.buffer_on["lane8"] = buffer_on
        unit.set_sync(lane, synced)
        if moving:
            unit.moving.add("lane8")
        unit.link.sent.clear()
        self._glitch(unit)
        assert unit.link.sent == []

    def test_unknown_lane(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switch_changed("load3", 1, 5.0, gcmd="callback")
        lane.load_callback.assert_not_called()

    def _hub_unit(self, current="lane8", runout=True, printing_lane=True):
        unit = make_unit()
        lane = make_lane(unit)
        hub = MagicMock()
        hub.name = "Turtle_1"
        hub.enable_runout = runout
        unit.hub_obj = hub
        unit.afc.current = current
        unit.afc.lanes = {"lane8": lane} if printing_lane else {}
        return unit, lane, hub

    def test_hub_runout(self):
        unit, lane, hub = self._hub_unit()
        unit.switch_changed("hub", 0, 5.0, gcmd="callback")
        hub.switch_pin_callback.assert_called_once_with(5.0, 0)
        lane.handle_hub_runout.assert_called_once_with(gcmd="callback", sensor="Turtle_1")

    def test_hub_triggered_is_not_runout(self):
        unit, lane, _ = self._hub_unit()
        unit.switch_changed("hub", 1, 5.0, gcmd="callback")
        lane.handle_hub_runout.assert_not_called()

    def test_hub_no_current(self):
        unit, lane, _ = self._hub_unit(current=None)
        unit.switch_changed("hub", 0, 5.0, gcmd="callback")
        lane.handle_hub_runout.assert_not_called()

    def test_hub_current_on_other_unit(self):
        unit, lane, _ = self._hub_unit()
        other = MagicMock()
        other.name = "lane1"
        unit.afc.lanes = {"lane8": other}
        unit.switch_changed("hub", 0, 5.0, gcmd="callback")
        other.handle_hub_runout.assert_not_called()

    def test_hub_runout_off(self):
        unit, lane, _ = self._hub_unit(runout=False)
        unit.switch_changed("hub", 0, 5.0, gcmd="callback")
        lane.handle_hub_runout.assert_not_called()

    def test_no_hub(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.hub_obj = None
        unit.switch_changed("hub", 0, 5.0, gcmd="callback")
        lane.handle_hub_runout.assert_not_called()

    def test_turtleneck(self):
        unit = make_unit()
        unit.buffer_obj = TurtleNeck(unit)
        unit.switch_changed("tn_adv", 1, 5.0, gcmd="callback")
        assert unit.buffer_obj.buffer_status() == "Trailing"
        unit.switch_changed("tn_trl", 1, 5.0, gcmd="callback")
        assert unit.buffer_obj.advance_state is True
        assert unit.buffer_obj.trailing_state is True
        assert unit.buffer_obj.buffer_status() == "Advancing"

    def test_turtleneck_ignored_with_external_buffer(self):
        unit = make_unit()
        buffer = ext_buffer()
        buffer.advance_state = False
        unit.buffer_obj = buffer
        unit.switch_changed("tn_adv", 1, 5.0, gcmd="callback")
        assert buffer.advance_state is False

    def test_a_switch_it_does_not_know(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.buffer_obj = TurtleNeck(unit)
        unit.switch_changed("spam", 1, 5.0, gcmd=GCMD)
        assert unit.buffer_obj.last_state == "Unknown"
        lane.load_callback.assert_not_called()
        lane.prep_callback.assert_not_called()

    def test_turtleneck_switch_with_another_buffer(self):
        unit = make_unit()
        unit.buffer_obj = MagicMock()
        unit.switch_changed("tn_adv", 1, 5.0, gcmd=GCMD)
        unit.buffer_obj.set_switch.assert_not_called()


def feeding_lane(unit, **attrs):
    lane = make_lane(unit)
    lane._afc_prep_done = True
    lane.status = AFCLaneState.TOOLED
    lane.raw_load_state = True
    lane.runout_lane = None
    for key, value in attrs.items():
        setattr(lane, key, value)
    unit.afc.current = "lane8"
    unit.afc.function.is_printing.return_value = True
    return lane


class TestAfcBoxTurtleUSBPrepRemoved:
    def test_a_runout_starts_once_it_is_confirmed(self):
        unit = make_unit()
        lane = feeding_lane(unit)
        unit.switches["prep1"] = 0
        unit.prep_removed(lane, 5.0)
        assert lane.prep_state is False
        assert unit.reactor.callback_times == [unit.reactor.now + unit.RUNOUT_CONFIRM]
        lane._start_runout.assert_not_called()
        unit.reactor.run_callbacks()
        lane._start_runout.assert_called_once_with(gcmd="callback")
        lane.handle_prep_runout.assert_not_called()

    def test_a_glitch_is_not_a_runout(self):
        unit = make_unit()
        lane = feeding_lane(unit)
        unit.switches["prep1"] = 0
        unit.prep_removed(lane, 5.0)
        unit.switches["prep1"] = 1
        unit.reactor.run_callbacks()
        lane._start_runout.assert_not_called()

    def test_no_runout_once_the_lane_stopped_feeding(self):
        unit = make_unit()
        lane = feeding_lane(unit)
        unit.switches["prep1"] = 0
        unit.prep_removed(lane, 5.0)
        unit.afc.current = "lane9"
        unit.reactor.run_callbacks()
        lane._start_runout.assert_not_called()

    @pytest.mark.parametrize("change", [
        {"printer_state": "Printer is starting"},
        {"_afc_prep_done": False},
        {"status": AFCLaneState.TOOL_UNLOADING},
        {"current": "lane9"},
        {"printing": False},
        {"raw_load_state": False},
        {"status": AFCLaneState.EJECTING},
    ])
    def test_otherwise_normal_removal(self, change):
        unit = make_unit()
        lane = feeding_lane(unit)
        if "printer_state" in change:
            unit.printer.state_message = change["printer_state"]
        if "current" in change:
            unit.afc.current = change["current"]
        if "printing" in change:
            unit.afc.function.is_printing.return_value = False
        for key in ("_afc_prep_done", "status", "raw_load_state"):
            if key in change:
                setattr(lane, key, change[key])
        unit.prep_removed(lane, 5.0)
        assert unit.reactor.callbacks == []
        lane.handle_prep_runout.assert_called_once_with(5.0, False)
        lane._start_runout.assert_not_called()


class TestAfcBoxTurtleUSBRunoutApplies:
    def test_feeding_the_print(self):
        unit = make_unit()
        assert unit._runout_applies(feeding_lane(unit)) is True

    @pytest.mark.parametrize("change", [
        {"printer_state": "Printer is starting"},
        {"_afc_prep_done": False},
        {"status": AFCLaneState.TOOL_UNLOADING},
        {"current": "lane9"},
        {"printing": False},
        {"raw_load_state": False},
        {"status": AFCLaneState.EJECTING},
    ])
    def test_each_condition_alone_says_no(self, change):
        unit = make_unit()
        lane = feeding_lane(unit)
        if "printer_state" in change:
            unit.printer.state_message = change["printer_state"]
        if "current" in change:
            unit.afc.current = change["current"]
        if "printing" in change:
            unit.afc.function.is_printing.return_value = False
        for key in ("_afc_prep_done", "status", "raw_load_state"):
            if key in change:
                setattr(lane, key, change[key])
        assert unit._runout_applies(lane) is False


class TestAfcBoxTurtleUSBConfirmRunout:
    def test_switch_closed_again(self):
        unit = make_unit()
        lane = feeding_lane(unit)
        unit.switches["prep1"] = 1
        unit._confirm_runout(lane, gcmd=GCMD)
        lane._start_runout.assert_not_called()
        assert unit.logger.messages == [
            ("info", "lane8: prep switch was open for under 0.3 s, not a runout")]

    def test_lane_no_longer_feeds_the_print(self):
        unit = make_unit()
        lane = feeding_lane(unit)
        unit.switches["prep1"] = 0
        unit.afc.current = "lane9"
        unit._confirm_runout(lane, gcmd=GCMD)
        lane._start_runout.assert_not_called()
        assert unit.logger.messages == []

    def _run_out(self, finish_tail):
        """A confirmed runout of a lane with a toolhead sensor, through AFC's own start."""
        unit = make_unit({"finish_tail_on_runout": finish_tail})
        lane = feeding_lane(unit, unit_obj=unit, tail_pending=False)
        lane._tail_length.return_value = 0.0
        lane.tail_sensor_usable.return_value = True
        lane._start_runout.side_effect = lambda gcmd: AFCLane._start_runout(lane, gcmd)
        unit.switches["prep1"] = 0
        unit._confirm_runout(lane, gcmd=GCMD)
        return lane

    def test_a_confirmed_runout_is_handled(self):
        lane = self._run_out(finish_tail=False)
        lane._perform_runout.assert_called_once_with(gcmd=GCMD)
        assert lane.tail_pending is False

    def test_the_tail_is_used_up_first(self):
        lane = self._run_out(finish_tail=True)
        lane._perform_runout.assert_not_called()
        assert lane.tail_pending is True


class TestAfcBoxTurtleUSBFault:
    def test_assist_fault_while_printing(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True
        unit.afc.current = "lane8"
        unit.afc.function.is_printing.return_value = True
        with patch.object(unit, "_send_assist") as assist:
            unit.fault({"code": "clog", "lane": 1, "msg": "TurtleNeck stayed full"}, 5.0,
                       gcmd="callback")
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: TurtleNeck stayed full (clog)", pause=True, gcmd="callback")
        assist.assert_called_once_with(lane)

    def test_assist_fault_printing_unsynced_lane(self):
        unit = make_unit()
        make_lane(unit)
        unit.afc.current = "lane8"
        unit.afc.function.is_printing.return_value = True
        with patch.object(unit, "_send_assist") as assist:
            unit.fault({"code": "clog", "lane": 1, "msg": "full"}, 5.0, gcmd="callback")
        unit.afc.error.AFC_error.assert_called_once_with("lane8: full (clog)", pause=True,
                                                         gcmd="callback")
        assist.assert_not_called()

    def test_assist_fault_idle(self):
        unit = make_unit()
        make_lane(unit)
        with patch.object(unit, "_send_assist") as assist:
            unit.fault({"code": "not_feeding", "lane": 1, "msg": "pulled"}, 5.0, gcmd="callback")
        assert unit.logger.messages == [("warning", "lane8: pulled (not_feeding)")]
        unit.afc.error.AFC_error.assert_not_called()
        assist.assert_not_called()

    def test_assist_fault_no_lane(self):
        unit = make_unit()
        with patch.object(unit, "_send_assist") as assist:
            unit.fault({"code": "clog", "msg": "x"}, 5.0, gcmd="callback")
        assert unit.logger.messages == [("warning", "Turtle_1: x (clog)")]
        assist.assert_not_called()

    def test_tmc_fault(self):
        unit = make_unit()
        make_lane(unit)
        unit.afc.current = "lane8"
        unit.afc.function.is_printing.return_value = True
        unit.fault({"code": "tmc_short", "lane": 1, "msg": "short"}, 5.0, gcmd="callback")
        unit.afc.error.AFC_error.assert_called_once_with("lane8: short (tmc_short)", pause=True,
                                                         gcmd="callback")

    def test_tmc_fault_other_lane_printing(self):
        unit = make_unit()
        make_lane(unit)
        unit.afc.current = "lane9"
        unit.afc.function.is_printing.return_value = True
        unit.fault({"code": "tmc_ot", "lane": 1, "msg": "hot"}, 5.0, gcmd="callback")
        unit.afc.error.AFC_error.assert_called_once_with("lane8: hot (tmc_ot)", pause=False,
                                                         gcmd="callback")

    def test_open_coil(self):
        unit = make_unit()
        make_lane(unit)
        unit.fault({"code": "tmc_open", "lane": 1, "msg": "open coil: motor not connected?"}, 5.0,
                   gcmd="callback")
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: open coil: motor not connected? (tmc_open)", pause=False, gcmd="callback")

    def test_link_lost(self):
        unit = make_unit()
        with patch.object(unit, "_resume_after_reconnect") as resume:
            unit.fault({"code": "link_lost", "msg": "no host"}, 5.0, gcmd="callback")
        assert unit.logger.messages == [("warning", "Turtle_1: no host (link_lost)")]
        resume.assert_called_once_with()

    def test_warning(self):
        unit = make_unit()
        unit.fault({"code": "tmc_otpw", "lane": 0, "msg": "warm"}, 5.0, gcmd="callback")
        assert unit.logger.messages == [("info", "Turtle_1: warm (tmc_otpw)")]

    def test_healthy_driver_gets_its_assist_back(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True
        with patch.object(unit, "_send_assist") as assist:
            unit.fault({"code": "tmc_ok", "lane": 1}, 5.0, gcmd="callback")
        assert unit.logger.messages == [("info", "lane8: tmc_ok")]
        assist.assert_called_once_with(lane)

    @pytest.mark.parametrize("synced,moving", [(False, False), (True, True)])
    def test_healthy_driver_without_assist(self, synced, moving):
        unit = make_unit()
        make_lane(unit)
        unit.sync["lane8"] = synced
        if moving:
            unit.moving.add("lane8")
        with patch.object(unit, "_send_assist") as assist:
            unit.fault({"code": "tmc_ok", "lane": 1}, 5.0, gcmd="callback")
        assist.assert_not_called()

    def test_unknown_code(self):
        unit = make_unit()
        unit.fault({"code": "cancelled", "msg": "x"}, 5.0, gcmd="callback")
        assert unit.logger.messages == []
        unit.afc.error.AFC_error.assert_not_called()

    def test_healthy_driver_with_no_lane(self):
        unit = make_unit()
        make_lane(unit)
        unit.sync["lane8"] = True
        with patch.object(unit, "_send_assist") as assist:
            unit.fault({"code": "tmc_ok"}, 5.0, gcmd="callback")
        assert unit.logger.messages == [("info", "Turtle_1: tmc_ok")]
        assist.assert_not_called()


# Moves

class TestAfcBoxTurtleUSBEspoolFields:
    def test_no_assist(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._espool_fields(lane, 50, False) == {
            "espool_fwd": 0.0, "espool_rwd": 0.0, "espool_kick": False}

    def test_from_afc(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._espool_fields(lane, 50, True) == {
            "espool_fwd": 0.6, "espool_rwd": 0.4, "espool_kick": True}
        assert lane.calculate_pwm_value.call_args_list == [((50,),), ((50, True),)]

    def test_capped_and_no_kick(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.calculate_pwm_value.side_effect = lambda speed, rev=False: 1.7
        lane.espooler.enable_kick_start = False
        assert unit._espool_fields(lane, 50, True) == {
            "espool_fwd": 1.0, "espool_rwd": 1.0, "espool_kick": False}

    def test_math_error(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.calculate_pwm_value.side_effect = ZeroDivisionError
        assert unit._espool_fields(lane, 50, True)["espool_fwd"] == 0.5


class TestAfcBoxTurtleUSBReport:
    @pytest.mark.parametrize("in_print", [True, False])
    def test_pause_follows_print(self, in_print):
        unit = make_unit()
        lane = make_lane(unit)
        unit.afc.function.in_print.return_value = in_print
        unit._report(lane, "stuck", gcmd=GCMD)
        unit.afc.error.AFC_error.assert_called_once_with("lane8: stuck", pause=in_print, gcmd=GCMD)


class TestAfcBoxTurtleUSBFwMove:
    def test_zero(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit.fw_move(lane, 0, 50, 400, False, gcmd=GCMD) == ("done", 0.0)
        assert unit.link.requests == []

    def test_move_with_until(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "move_done", "lane": 1, "end": "triggered", "mm": 42.5}]
        assert unit.fw_move(lane, 100, 0, 0, False, until="hub", until_v=0,
                            gcmd=GCMD) == ("triggered", 42.5)
        assert unit.link.requests == [("move", {
            "lane": 1, "mm": 100.0, "speed": 50.0, "accel": 400.0, "hold": True,
            "until": "hub", "until_v": 0, "espool_fwd": 0.0, "espool_rwd": 0.0,
            "espool_kick": False, "seq": 1}), ("status", {})]
        assert unit.printer.lookup_object("toolhead").calls == 1
        assert unit.moving == set()

    def test_synced_lane_pauses_assist(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True
        unit.link.events = [{"ev": "move_done", "lane": 1, "end": "done", "mm": 10}]
        with patch.object(unit, "_send_assist") as assist:
            assert unit.fw_move(lane, 10, 30, 200, True, gcmd=GCMD) == ("done", 10.0)
        assert unit.link.requests == [
            ("assist", {"lane": 1, "on": False}),
            ("move", {"lane": 1, "mm": 10.0, "speed": 30.0, "accel": 200.0, "hold": True,
                      "espool_fwd": 0.6, "espool_rwd": 0.4, "espool_kick": True, "seq": 1}),
            ("status", {})]
        assist.assert_called_once_with(lane)

    def test_unsynced_during_move_stays_off(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True

        def unsync(timeout_unused=None):
            unit.sync["lane8"] = False
            return {"ev": "move_done", "lane": 1, "end": "done", "mm": 10}

        unit.link.events = [unsync()]
        with patch.object(unit, "_send_assist") as assist:
            unit.fw_move(lane, 10, 50, 400, True, gcmd=GCMD)
        assist.assert_not_called()

    def test_move_with_watch(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "move_done", "lane": 1, "end": "opened", "mm": 12}]
        assert unit.fw_move(lane, 100, 0, 0, False, watch="prep1",
                            gcmd=GCMD) == ("opened", 12.0)
        assert unit.link.requests[0] == ("move", {
            "lane": 1, "mm": 100.0, "speed": 50.0, "accel": 400.0, "hold": True,
            "watch": "prep1", "espool_fwd": 0.0, "espool_rwd": 0.0, "espool_kick": False,
            "seq": 1})


class TestAfcBoxTurtleUSBSettleSwitches:
    def test_copies_the_board_switches(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switches = {"prep1": 1, "load1": 0, "hub": 0}
        unit.link.replies["status"] = {"ok": True, "sw": {"load1": 1, "hub": 1}}
        with patch.object(unit, "_apply_switches") as apply:
            unit._settle_switches()
        assert unit.switches == {"prep1": 1, "load1": 1, "hub": 1}
        apply.assert_called_once_with()
        assert unit.link.requests == [("status", {})]

    def test_refused(self):
        unit = make_unit()
        make_lane(unit)
        unit.switches = {"load1": 0}
        unit.link.replies["status"] = {"ok": False, "err": "timeout", "sw": {"load1": 1}}
        with patch.object(unit, "_apply_switches") as apply:
            unit._settle_switches()
        assert unit.switches == {"load1": 0}
        apply.assert_not_called()

    def test_no_switches_in_reply(self):
        unit = make_unit()
        make_lane(unit)
        unit.switches = {"load1": 0}
        unit.link.replies["status"] = {"ok": True}
        with patch.object(unit, "_apply_switches") as apply:
            unit._settle_switches()
        assert unit.switches == {"load1": 0}
        apply.assert_not_called()


class TestAfcBoxTurtleUSBPauseAssist:
    def test_synced(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True
        assert unit._pause_assist(lane) is True
        assert unit.link.requests == [("assist", {"lane": 1, "on": False})]

    def test_not_synced(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._pause_assist(lane) is False
        assert unit.link.requests == []


class TestAfcBoxTurtleUSBResumeAssist:
    @pytest.mark.parametrize("was,now,called", [(True, True, True), (True, False, False),
                                                (False, True, False)])
    def test_cases(self, was, now, called):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = now
        with patch.object(unit, "_send_assist") as assist:
            unit._resume_assist(lane, was)
        assert assist.called is called


class TestAfcBoxTurtleUSBStartMove:
    def test_ok(self):
        unit = make_unit()
        lane = make_lane(unit)
        done = unit._start_move(lane, {"lane": 1}, gcmd=GCMD)
        assert done is unit.link.waiters[0][1]
        predicate = unit.link.waiters[0][0]
        assert predicate({"ev": "move_done", "lane": 1}) is True
        assert predicate({"ev": "move_done", "lane": 2}) is False
        assert predicate({"ev": "job_done", "lane": 1}) is False

    def test_busy_then_ok(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.replies["move"] = [{"ok": False, "err": "lane busy"}, {"ok": True}]
        assert unit._start_move(lane, {"lane": 1}, gcmd=GCMD) is not None
        assert len(unit.link.requests) == 2
        assert unit.reactor.now >= 100.05

    def test_refused(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.replies["move"] = {"ok": False, "err": "bad lane"}
        assert unit._start_move(lane, {"lane": 1}, gcmd=GCMD) is None
        assert len(unit.link.requests) == 1
        assert unit.link.sent == []
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: BoxTurtle refused a move (bad lane)", pause=False, gcmd=GCMD)

    def test_no_answer_stops_the_lane(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.replies["move"] = {"ok": False, "err": "timeout"}
        assert unit._start_move(lane, {"lane": 1}, gcmd=GCMD) is None
        assert unit.link.requests == [("move", {"lane": 1})]
        assert unit.link.sent == [("stop", {"lane": 1})]
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: BoxTurtle refused a move (timeout)", pause=False, gcmd=GCMD)

    def test_always_busy(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.replies["move"] = [{"ok": False, "err": "lane busy"}] * 20
        assert unit._start_move(lane, {"lane": 1}, gcmd=GCMD) is None
        assert len(unit.link.requests) == 20
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: BoxTurtle refused a move (lane busy)", pause=False, gcmd=GCMD)


class TestAfcBoxTurtleUSBStopUnanswered:
    @pytest.mark.parametrize("reply, sent", [
        ({"ok": False, "err": "timeout"}, [("stop", {"lane": 2})]),
        ({"ok": False, "err": "lane busy"}, []),
        ({"ok": True}, [])])
    def test_only_a_missing_answer_stops_the_lane(self, reply, sent):
        unit = make_unit()
        lane = make_lane(unit, "lane9", 2)
        unit._stop_unanswered(lane, reply)
        assert unit.link.sent == sent


class TestAfcBoxTurtleUSBRunMove:
    def test_refused(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.replies["move"] = {"ok": False, "err": "bad"}
        assert unit._run_move(lane, {}, 10, 50, 400, gcmd=GCMD) == ("fault", 0.0)

    def test_timeout(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._run_move(lane, {}, 10, 50, 400, gcmd=GCMD) == ("fault", 0.0)
        # 10 mm at 50 mm/s, 50/400 s to speed up, plus 10 s slack
        assert unit.reactor.now == pytest.approx(100.0 + 0.2 + 0.125 + 10.0, abs=0.01)
        assert unit.link.sent == [("stop", {"lane": 1})]
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: BoxTurtle move of 10.0 mm did not finish", pause=False, gcmd=GCMD)

    def test_link_down(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "link_down"}]
        assert unit._run_move(lane, {}, 10, 50, 400, gcmd=GCMD) == ("fault", 0.0)
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: BoxTurtle disconnected during a move", pause=False, gcmd=GCMD)

    def test_defaults(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "move_done", "lane": 1}]
        assert unit._run_move(lane, {}, 10, 50, 400, gcmd=GCMD) == ("done", 0.0)

    def test_link_stays_down(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "link_down"}]
        unit.link.up_results = [False]
        assert unit._run_move(lane, {}, 10, 50, 400, gcmd=GCMD) == ("fault", 0.0)
        assert unit.link.requests == [("move", {"mm": 10.0, "seq": 1})]
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: BoxTurtle disconnected during a move", pause=False, gcmd=GCMD)

    def test_link_back_during_the_move(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.logger.messages.clear()
        unit.link.events = [{"ev": "link_down"},
                            {"ev": "move_done", "lane": 1, "seq": 1, "end": "done", "mm": 10}]
        assert unit._run_move(lane, {}, 10, 50, 400, gcmd=GCMD) == ("done", 10.0)
        assert unit.link.requests == [("move", {"mm": 10.0, "seq": 1}),
                                      ("replay", {"lane": 1}), ("status", {})]
        assert unit.logger.messages == [("info", "lane8: BoxTurtle link came back during a move")]

    def test_stopped_on_a_drop_moves_the_rest(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.logger.messages.clear()
        unit.link.events = [{"ev": "move_done", "lane": 1, "seq": 1, "end": "link_lost", "mm": 4},
                            {"ev": "move_done", "lane": 1, "seq": 2, "end": "triggered", "mm": 5}]
        assert unit._run_move(lane, {"until": "hub"}, 10, 50, 400, gcmd=GCMD) == ("triggered", 9.0)
        assert unit.link.requests == [("move", {"until": "hub", "mm": 10.0, "seq": 1}),
                                      ("move", {"until": "hub", "mm": 6.0, "seq": 2}),
                                      ("status", {})]
        assert unit.logger.messages == [
            ("info", "lane8: BoxTurtle stopped on a link drop, moving the last 6.0 mm")]

    @pytest.mark.parametrize("fields,end", [({}, "done"), ({"until": "hub"}, "no_trigger")])
    @pytest.mark.parametrize("distance,mm", [(10, 10), (10, 10.004), (-10, -10.5)])
    def test_stopped_on_a_drop_with_nothing_left(self, fields, end, distance, mm):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "move_done", "lane": 1, "seq": 1, "end": "link_lost", "mm": mm}]
        assert unit._run_move(lane, fields, distance, 50, 400, gcmd=GCMD) == (end, mm)
        assert unit.link.requests[-1] == ("status", {})
        assert len(unit.link.requests) == 2

    def test_keeps_dropping(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "move_done", "lane": 1, "seq": n, "end": "link_lost", "mm": 1}
                            for n in range(1, 5)]
        assert unit._run_move(lane, {}, 10, 50, 400, gcmd=GCMD) == ("fault", 4.0)
        assert [r[1]["mm"] for r in unit.link.requests] == [10.0, 9.0, 8.0, 7.0]
        unit.afc.error.AFC_error.assert_called_once_with(
            "lane8: BoxTurtle link kept dropping during a move", pause=False, gcmd=GCMD)


class TestAfcBoxTurtleUSBFwMovePoll:
    def test_already_there(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._fw_move_poll(lane, 50, 25, 400, False, lambda: True, True,
                                  gcmd=GCMD) == ("triggered", 0.0)
        assert unit.link.requests == []

    def test_given_speed(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "_poll_move", return_value=("done", 5.0)) as poll:
            unit._fw_move_poll(lane, 50, 30, 200, False, lambda: False, True, gcmd=GCMD)
        assert poll.call_args[0][1]["speed"] == 30.0
        assert poll.call_args[0][1]["accel"] == 200.0
        assert poll.call_args[0][3:5] == (30.0, 200.0)

    def test_fields_and_assist_pause(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True
        with patch.object(unit, "_poll_move", return_value=("done", 5.0)) as poll, \
                patch.object(unit, "_send_assist") as assist:
            assert unit._fw_move_poll(lane, 50, 0, 0, False, lambda: False, True,
                                      gcmd=GCMD) == ("done", 5.0)
        fields = poll.call_args[0][1]
        assert fields == {"lane": 1, "mm": 50.0, "speed": 50.0, "accel": 400.0, "hold": True,
                          "espool_fwd": 0.0, "espool_rwd": 0.0, "espool_kick": False}
        assert unit.link.requests == [("assist", {"lane": 1, "on": False})]
        assist.assert_called_once_with(lane)


class TestAfcBoxTurtleUSBPollMove:
    def _complete_at(self, unit, when, event):
        def pump():
            if (unit.reactor.now >= when
                and unit.link.waiters):
                completion = unit.link.waiters[-1][1]
                if not completion.done:
                    completion.complete(event)
        unit.reactor.pumps.append(pump)

    def test_refused(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.replies["move"] = {"ok": False, "err": "bad"}
        assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                               gcmd=GCMD) == ("fault", 0.0)

    def test_sensor_hit_stops_lane(self):
        unit = make_unit()
        lane = make_lane(unit)
        reactor = unit.reactor
        self._complete_at(unit, 100.06, {"ev": "move_done", "lane": 1, "end": "stopped", "mm": 1.5})
        result = unit._poll_move(lane, {}, 50, 25, 400, lambda: reactor.now >= 100.03, True,
                                 gcmd=GCMD)
        assert result == ("triggered", 1.5)
        assert unit.link.sent == [("stop", {"lane": 1})]

    def test_move_ends_without_sensor(self):
        unit = make_unit()
        lane = make_lane(unit)
        self._complete_at(unit, 100.03, {"ev": "move_done", "lane": 1, "end": "done", "mm": 50})
        assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                               gcmd=GCMD) == ("done", 50.0)
        assert unit.link.sent == []

    def test_sensor_reads_true_after_the_move(self):
        unit = make_unit()
        lane = make_lane(unit)
        reactor = unit.reactor
        self._complete_at(unit, 100.03, {"ev": "move_done", "lane": 1, "mm": 50})
        assert unit._poll_move(lane, {}, 50, 25, 400,
                               lambda: reactor.now >= 100.035, True,
                               gcmd=GCMD) == ("triggered", 50.0)

    def test_overrun_stops(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "move_done", "lane": 1, "end": "stopped", "mm": 0.1}]
        start = unit.reactor.now
        assert unit._poll_move(lane, {}, 0.1, 100, 1000, lambda: False, True,
                               gcmd=GCMD) == ("stopped", 0.1)
        assert unit.link.sent == [("stop", {"lane": 1})]
        assert unit.reactor.now > start + 10.0

    def test_no_move_done(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [None]
        with patch.object(unit, "_report") as report:
            assert unit._poll_move(lane, {}, 0.1, 100, 1000, lambda: False, True,
                                   gcmd=GCMD) == ("fault", 0.0)
        assert unit.link.sent == [("stop", {"lane": 1}), ("stop", {"lane": 1})]
        report.assert_called_once_with(
            lane, "BoxTurtle move to a Klipper-side sensor did not finish", gcmd=GCMD)

    def test_link_down(self):
        unit = make_unit()
        lane = make_lane(unit)
        self._complete_at(unit, 100.02, {"ev": "link_down"})
        with patch.object(unit, "_report") as report:
            assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                                   gcmd=GCMD) == ("fault", 0.0)
        report.assert_called_once()

    def _script(self, unit, ends):
        """ends: (time, event) per waiter, in the order the waiters are made."""
        def pump():
            for i, (predicate_unused, completion) in enumerate(unit.link.waiters):
                if (i < len(ends)
                    and not completion.done
                    and unit.reactor.now >= ends[i][0]):
                    completion.complete(ends[i][1])
        unit.reactor.pumps.append(pump)

    def test_sensor_reached_while_down(self):
        unit = make_unit()
        lane = make_lane(unit)
        reactor = unit.reactor
        self._script(unit, [(100.02, {"ev": "link_down"}),
                            (100.05, {"ev": "move_done", "lane": 1, "seq": 1,
                                      "end": "stopped", "mm": 3})])
        result = unit._poll_move(lane, {}, 50, 25, 400, lambda: reactor.now >= 100.04, True,
                                 gcmd=GCMD)
        assert result == ("triggered", 3.0)
        assert unit.link.sent == [("stop", {"lane": 1})]
        assert unit.link.requests == [("move", {"mm": 50.0, "seq": 1}),
                                      ("replay", {"lane": 1}), ("status", {})]

    def test_moves_the_rest(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.logger.messages.clear()
        self._script(unit, [(100.02, {"ev": "link_down"}),
                            (100.03, {"ev": "move_done", "lane": 1, "seq": 1,
                                      "end": "stopped", "mm": 20}),
                            (100.05, {"ev": "move_done", "lane": 1, "seq": 2,
                                      "end": "done", "mm": 30})])
        assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                               gcmd=GCMD) == ("done", 50.0)
        assert unit.link.requests == [("move", {"mm": 50.0, "seq": 1}),
                                      ("replay", {"lane": 1}),
                                      ("move", {"mm": 30.0, "seq": 2}), ("status", {})]
        assert unit.logger.messages == [
            ("info", "lane8: BoxTurtle link dropped during a move to a Klipper-side "
                     "sensor, moving the last 30.0 mm")]

    def test_board_stopped_it_on_a_drop(self):
        unit = make_unit()
        lane = make_lane(unit)
        self._script(unit, [(100.02, {"ev": "move_done", "lane": 1, "seq": 1,
                                      "end": "link_lost", "mm": 10}),
                            (100.04, {"ev": "move_done", "lane": 1, "seq": 2,
                                      "end": "done", "mm": 40})])
        assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                               gcmd=GCMD) == ("done", 50.0)
        assert unit.link.sent == []
        assert [r[1] for r in unit.link.requests[:2]] == [{"mm": 50.0, "seq": 1},
                                                           {"mm": 40.0, "seq": 2}]

    def test_nothing_left(self):
        unit = make_unit()
        lane = make_lane(unit)
        self._script(unit, [(100.02, {"ev": "link_down"}),
                            (100.03, {"ev": "move_done", "lane": 1, "seq": 1,
                                      "end": "done", "mm": 50})])
        assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                               gcmd=GCMD) == ("done", 50.0)
        assert unit.link.requests[-1] == ("status", {})

    def test_link_stays_down(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.up_results = [False]
        self._script(unit, [(100.02, {"ev": "link_down"})])
        with patch.object(unit, "_report") as report:
            assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                                   gcmd=GCMD) == ("fault", 0.0)
        assert unit.link.sent == [("stop", {"lane": 1})]
        report.assert_called_once_with(
            lane, "BoxTurtle move to a Klipper-side sensor did not finish", gcmd=GCMD)

    def test_keeps_dropping(self):
        unit = make_unit()
        lane = make_lane(unit)
        self._script(unit, [(100.02, {"ev": "move_done", "lane": 1, "seq": n,
                                      "end": "link_lost", "mm": 1}) for n in range(1, 5)])
        with patch.object(unit, "_report") as report:
            assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                                   gcmd=GCMD) == ("fault", 4.0)
        report.assert_called_once_with(lane, "BoxTurtle link kept dropping during a move",
                                       gcmd=GCMD)

    def test_moved_past_the_distance_on_a_drop(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.logger.messages.clear()
        self._script(unit, [(100.02, {"ev": "link_down"}),
                            (100.03, {"ev": "move_done", "lane": 1, "seq": 1,
                                      "end": "stopped", "mm": 60})])
        assert unit._poll_move(lane, {}, 50, 25, 400, lambda: False, True,
                               gcmd=GCMD) == ("done", 60.0)
        assert unit.link.requests == [("move", {"mm": 50.0, "seq": 1}),
                                      ("replay", {"lane": 1}), ("status", {})]
        assert unit.logger.messages == []


class TestAfcBoxTurtleUSBAfterDrop:
    def test_board_stays_gone(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.up_results = [False]
        assert unit._after_drop(lane, "move_done", 3, 5.0) is None
        assert unit.link.up_waits == [unit.RECONNECT_WAIT]
        assert unit.link.requests == []

    def test_end_event(self):
        unit = make_unit()
        lane = make_lane(unit)
        done = {"ev": "move_done", "lane": 1, "seq": 3, "end": "done"}
        unit.link.events = [done]
        assert unit._after_drop(lane, "move_done", 3, 5.0) == done
        assert unit.link.requests == [("replay", {"lane": 1})]
        assert unit.link.sent == []
        predicate = unit.link.waiters[0][0]
        assert predicate({"ev": "move_done", "lane": 1, "seq": 3}) is True
        assert predicate({"ev": "move_done", "lane": 1, "seq": 2}) is False
        assert predicate({"ev": "move_done", "lane": 2, "seq": 3}) is False
        assert predicate({"ev": "job_done", "lane": 1, "seq": 3}) is False

    def test_stop_first(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "move_done", "lane": 1, "seq": 3}]
        unit._after_drop(lane, "move_done", 3, 5.0, stop=True)
        assert unit.link.sent == [("stop", {"lane": 1})]

    def test_drops_again(self):
        unit = make_unit()
        lane = make_lane(unit)
        done = {"ev": "job_done", "lane": 1, "seq": 3, "ok": True}
        unit.link.events = [{"ev": "link_down"}, done]
        assert unit._after_drop(lane, "job_done", 3, 5.0) == done
        assert unit.link.requests == [("replay", {"lane": 1}), ("replay", {"lane": 1})]
        assert unit.link.up_waits == [unit.RECONNECT_WAIT] * 2

    def test_keeps_dropping(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "link_down"}] * unit.DROP_TRIES
        assert unit._after_drop(lane, "move_done", 3, 5.0) is None
        assert len(unit.link.requests) == unit.DROP_TRIES

    def test_never_ends(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._after_drop(lane, "move_done", 3, 5.0) is None
        assert unit.reactor.now == pytest.approx(105.0, abs=0.01)


class TestAfcBoxTurtleUSBNextSeq:
    def test_counts_up(self):
        unit = make_unit()
        assert [unit._next_seq() for _ in range(3)] == [1, 2, 3]


class TestAfcBoxTurtleUSBWaitToolhead:
    def test_waits_for_queued_moves(self):
        unit = make_unit()
        # print time is monotonic - 1, so moves queued to 99.25 end at 100.25
        unit.printer.lookup_object("toolhead").last_move_time = 99.25
        unit.wait_toolhead()
        assert unit.reactor.now == pytest.approx(100.25, abs=0.01)

    def test_nothing_queued(self):
        unit = make_unit()
        unit.printer.lookup_object("toolhead").last_move_time = 50.0
        unit.wait_toolhead()
        assert unit.reactor.now == 100.0

    def test_printer_not_ready(self):
        unit = make_unit()
        unit.printer.state_message = "Printer is not ready"
        unit.wait_toolhead()
        assert unit.printer.lookup_object("toolhead").calls == 0

    def test_no_mcu(self):
        unit = make_unit()
        unit.mcu = None
        unit.wait_toolhead()
        assert unit.printer.lookup_object("toolhead").calls == 0

    def test_no_toolhead(self):
        unit = make_unit()
        with patch.object(unit.printer, "lookup_object", return_value=None) as lookup:
            unit.wait_toolhead()
        lookup.assert_called_once_with("toolhead", None)
        assert unit.reactor.now == 100.0


class TestAfcBoxTurtleUSBEndstopSwitch:
    @pytest.mark.parametrize("spec,switch", [("load", "load"), ("lane8_load", "load"),
                                             ("prep", "prep"), ("lane8_prep", "prep"),
                                             ("hub", "hub"), ("lane8_hub", "hub")])
    def test_board_switches(self, spec, switch):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit.endstop_switch(lane, spec) == switch

    @pytest.mark.parametrize("spec,switch", [("buffer", "tn_adv"), ("buffer_advance", "tn_adv"),
                                             ("lane8_buffer", "tn_adv"),
                                             ("buffer_trailing", "tn_trl"), ("tool", None)])
    def test_turtleneck(self, spec, switch):
        unit = make_unit()
        lane = make_lane(unit, buffer=TurtleNeck(unit))
        assert unit.endstop_switch(lane, spec) == switch

    def test_external_buffer_is_klipper_side(self):
        unit = make_unit()
        lane = make_lane(unit, buffer=ext_buffer())
        assert unit.endstop_switch(lane, "buffer") is None

    def test_none(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit.endstop_switch(lane, None) is None


class TestAfcBoxTurtleUSBSensorPredicate:
    @pytest.mark.parametrize("spec", ["tool", "tool_start", "lane8_tool_start"])
    def test_tool_start(self, spec):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._sensor_predicate(lane, spec) == lane.get_toolhead_pre_sensor_state

    def test_tool_end(self):
        unit = make_unit()
        lane = make_lane(unit)
        predicate = unit._sensor_predicate(lane, "tool_end")
        assert predicate() is False
        lane.extruder_obj.tool_end_state = 1
        assert predicate() is True

    @pytest.mark.parametrize("spec,attr", [("buffer", "advance_state"),
                                           ("buffer_advance", "advance_state"),
                                           ("buffer_trailing", "trailing_state")])
    def test_buffer(self, spec, attr):
        unit = make_unit()
        buffer = ext_buffer()
        buffer.advance_state = buffer.trailing_state = False
        lane = make_lane(unit, buffer=buffer)
        predicate = unit._sensor_predicate(lane, spec)
        assert predicate() is False
        setattr(buffer, attr, True)
        assert predicate() is True

    @pytest.mark.parametrize("spec", ["buffer", "buffer_trailing", "spam", None])
    def test_unknown(self, spec):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._sensor_predicate(lane, spec) is None

    def test_polled(self):
        unit = make_unit()
        lane = make_lane(unit)
        reads = {"triggered": False}
        lane.drive_stepper.add_polled_endstop("filament_switch", lambda: reads["triggered"])
        predicate = unit._sensor_predicate(lane, "filament_switch")
        assert predicate() is False
        reads["triggered"] = True
        assert predicate() is True

    def test_polled_key_comes_before_a_sensor_of_that_name(self):
        unit = make_unit()
        lane = make_lane(unit)
        check = MagicMock()
        lane.drive_stepper.add_polled_endstop("tool_start", check)
        assert unit._sensor_predicate(lane, "tool_start") is check

    def test_polled_key_of_another_lane_is_unknown(self):
        unit = make_unit()
        lane = make_lane(unit)
        other = make_lane(unit, "lane9")
        other.drive_stepper.add_polled_endstop("filament_switch", MagicMock())
        assert unit._sensor_predicate(lane, "filament_switch") is None


class TestAfcBoxTurtleUSBFwHome:
    def test_board_switch(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_move", return_value=("triggered", -12.0)) as move:
            assert unit.fw_home(lane, "hub", -100, 50, 400, False, True, True,
                                gcmd=GCMD) == (True, 12.0, False)
        move.assert_called_once_with(lane, -100, 50, 400, True, until="hub", until_v=0, watch=None,
                                     gcmd=GCMD)

    def test_board_switch_triggered(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_move", return_value=("triggered", 5.0)) as move:
            unit.fw_home(lane, "load", 100, 50, 400, True, True, False, gcmd=GCMD)
        assert move.call_args[1] == {"until": "load", "until_v": 1, "watch": None, "gcmd": GCMD}

    def test_klipper_sensor(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "_fw_move_poll", return_value=("triggered", 30.0)) as poll:
            assert unit.fw_home(lane, "tool", 100, 50, 400, 1, True, True,
                                gcmd=GCMD) == (True, 30.0, False)
        assert poll.call_args[0][:5] == (lane, 100, 50, 400, True)
        assert poll.call_args[0][5] == lane.get_toolhead_pre_sensor_state
        assert poll.call_args[0][6] is True

    def test_polled_endstop(self):
        unit = make_unit()
        lane = make_lane(unit)
        check = MagicMock(return_value=False)
        lane.drive_stepper.add_polled_endstop("filament_switch", check)
        with patch.object(unit, "_fw_move_poll", return_value=("triggered", 240.0)) as poll:
            assert lane.drive_stepper.home_to("filament_switch", 1500, 50, 400, True, True,
                                              False, gcmd=GCMD) == (True, 240.0, False)
        poll.assert_called_once_with(lane, 1500, 50, 400, False, check, True, gcmd=GCMD)

    def test_unknown_endstop(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "_report") as report:
            assert unit.fw_home(lane, "spam", 100, 50, 400, True, True, True,
                                gcmd=GCMD) == (False, 0.0, True)
        report.assert_called_once_with(lane, "BoxTurtle cannot home to endstop spam", gcmd=GCMD)

    @pytest.mark.parametrize("end", ["done", "no_trigger"])
    def test_not_reached_checked(self, end):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_move", return_value=(end, 80.0)):
            assert unit.fw_home(lane, "hub", -100, 50, 400, True, True, True,
                                gcmd=GCMD) == (False, 100, False)

    def test_not_reached_unchecked(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_move", return_value=("done", -80.0)):
            assert unit.fw_home(lane, "hub", -100, 50, 400, True, False, True,
                                gcmd=GCMD) == (True, 80.0, False)

    def test_fault(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_move", return_value=("fault", -3.0)):
            assert unit.fw_home(lane, "hub", -100, 50, 400, True, True, True,
                                gcmd=GCMD) == (False, 3.0, True)

    def test_hub_retract_watches_the_load_switch(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switches = {"load1": 1, "hub": 1}
        with patch.object(unit, "fw_move", return_value=("triggered", -40.0)) as move:
            assert unit.fw_home(lane, "hub", -100, 50, 400, False, False, True,
                                gcmd=GCMD) == (True, 40.0, False)
        assert move.call_args[1]["watch"] == "load"

    def test_hub_stuck_before_the_retract(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switches = {"load1": 0, "hub": 1}
        with patch.object(unit, "fw_move") as move, patch.object(unit, "_report") as report:
            assert unit.fw_home(lane, "hub", -100, 50, 400, False, False, True,
                                gcmd=GCMD) == (False, 0.0, True)
        move.assert_not_called()
        report.assert_called_once_with(lane, proto_mod.HUB_STUCK, gcmd=GCMD)

    def test_hub_already_clear_has_no_watch(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switches = {"load1": 0, "hub": 0}
        with patch.object(unit, "fw_move", return_value=("triggered", 0.0)) as move:
            unit.fw_home(lane, "hub", -100, 50, 400, False, False, True, gcmd=GCMD)
        assert move.call_args[1]["watch"] is None

    def test_tail_left_the_lane_first(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switches = {"load1": 1, "hub": 1}
        with patch.object(unit, "fw_move", return_value=("watch", -60.0)), \
                patch.object(unit, "_report") as report:
            assert unit.fw_home(lane, "hub", -100, 50, 400, False, False, True,
                                gcmd=GCMD) == (False, 60.0, True)
        report.assert_called_once_with(lane, proto_mod.HUB_STUCK, gcmd=GCMD)

    def test_feed_onto_a_switch_already_triggered_warns(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_move", return_value=("triggered", 0.0)), \
                patch.object(unit, "logger") as logger:
            assert unit.fw_home(lane, "load", 100, 50, 400, True, True, False,
                                gcmd=GCMD) == (True, 0.0, False)
        logger.warning.assert_called_once_with(
            "lane8: load already read triggered when the move to it started")

    def test_toolhead_buffer_is_verified(self):
        unit = make_unit()
        lane = make_lane(unit, buffer=TurtleNeck(unit))
        with patch.object(unit, "fw_move", return_value=("triggered", 120.0)), \
                patch.object(unit, "_verify_at_extruder",
                             return_value=(True, 125.0, False)) as verify:
            assert unit.fw_home(lane, "buffer", 500, 50, 400, True, True, False,
                                gcmd=GCMD) == (True, 125.0, False)
        verify.assert_called_once_with(lane, 380.0, 50, 400, 120.0, True, False, gcmd=GCMD)

    def test_no_verify_while_calibrating(self):
        unit = make_unit()
        lane = make_lane(unit, buffer=TurtleNeck(unit))
        lane.status = AFCLaneState.CALIBRATING
        with patch.object(unit, "fw_move", return_value=("triggered", 120.0)), \
                patch.object(unit, "_verify_at_extruder") as verify:
            assert unit.fw_home(lane, "buffer", 500, 50, 400, True, True, False,
                                gcmd=GCMD) == (True, 120.0, False)
        verify.assert_not_called()

    def test_no_verify_on_a_retract(self):
        unit = make_unit()
        lane = make_lane(unit, buffer=TurtleNeck(unit))
        with patch.object(unit, "fw_move", return_value=("triggered", -20.0)), \
                patch.object(unit, "_verify_at_extruder") as verify:
            unit.fw_home(lane, "buffer_trailing", -100, 50, 400, True, True, False, gcmd=GCMD)
        verify.assert_not_called()

    def test_hub_feed_does_not_check_for_a_stuck_hub(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.switches = {"load1": 0, "hub": 1}
        with patch.object(unit, "fw_move", return_value=("triggered", 40.0)) as move, \
                patch.object(unit, "_report") as report:
            assert unit.fw_home(lane, "hub", 100, 50, 400, False, False, True,
                                gcmd=GCMD) == (True, 40.0, False)
        assert move.call_args[1]["watch"] is None
        report.assert_not_called()

    def test_no_verify_on_a_retract_to_the_advance_switch(self):
        unit = make_unit()
        lane = make_lane(unit, buffer=TurtleNeck(unit))
        with patch.object(unit, "fw_move", return_value=("triggered", -20.0)), \
                patch.object(unit, "_verify_at_extruder") as verify:
            assert unit.fw_home(lane, "buffer", -100, 50, 400, True, True, False,
                                gcmd=GCMD) == (True, 20.0, False)
        verify.assert_not_called()


class TestAfcBoxTurtleUSBVerifyAtExtruder:
    DRAG = {"ok": False, "code": "not_at_extruder", "mm": 800.0}
    FED_ON = "lane8: the filament was not at the extruder when the TurtleNeck filled, " \
             "feeding on for the 1850 mm left"

    def test_ok(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value={"ok": True, "mm": 6.0}) as job:
            assert unit._verify_at_extruder(lane, 120.0, 50.0, 400.0, 300.0, True, False,
                                            gcmd=GCMD) == (True, 306.0, False)
        job.assert_called_once_with(lane, "verify", mm=120.0, speed=50.0, accel=400.0, hold=True)

    @pytest.mark.parametrize("remaining,mm", [(5.0, 50.0), (900.0, 300.0)])
    def test_search_distance_is_bounded(self, remaining, mm):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value={"ok": True, "mm": -2.0}) as job:
            assert unit._verify_at_extruder(lane, remaining, 50.0, 400.0, 10.0, True, False,
                                            gcmd=GCMD) == (True, 10.0, False)
        assert job.call_args[1]["mm"] == mm

    @pytest.mark.parametrize("result,why", [
        ({"ok": False, "code": "not_at_extruder", "mm": 130.0}, "not_at_extruder"),
        ({"ok": False, "code": "not_at_extruder", "mm": 120.0, "msg": "TurtleNeck never filled"},
         "TurtleNeck never filled"),
    ])
    def test_not_at_extruder_at_the_end_of_the_feed(self, result, why):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value=result), \
                patch.object(unit, "fw_move") as move, \
                patch.object(unit, "_report") as report:
            assert unit._verify_at_extruder(lane, 120.0, 50.0, 400.0, 300.0, True, False,
                                            gcmd=GCMD) == (False, 300.0 + result["mm"], True)
        move.assert_not_called()
        report.assert_called_once_with(
            lane, f"filament did not reach the extruder, the TurtleNeck filled early ({why})",
            gcmd=GCMD)

    def test_another_failure_does_not_feed_on(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value={"ok": False, "code": "buffer_stuck"}), \
                patch.object(unit, "fw_move") as move, \
                patch.object(unit, "_report") as report:
            assert unit._verify_at_extruder(lane, 2650.0, 50.0, 400.0, 350.0, True, False,
                                            gcmd=GCMD) == (False, 350.0, True)
        move.assert_not_called()
        report.assert_called_once_with(
            lane, "filament did not reach the extruder, the TurtleNeck filled early "
            "(buffer_stuck)", gcmd=GCMD)

    def test_a_drag_with_distance_left_feeds_on_to_the_gears(self):
        unit = make_unit()
        lane = make_lane(unit)
        jobs = [self.DRAG, {"ok": True, "mm": 4.0}]
        with patch.object(unit, "fw_job", side_effect=jobs) as job, \
                patch.object(unit, "fw_move", return_value=("triggered", 1300.0)) as move, \
                patch.object(unit, "logger") as logger:
            assert unit._verify_at_extruder(lane, 2650.0, 50.0, 400.0, 350.0, True, True,
                                            gcmd=GCMD) == (True, 2454.0, False)
        assert [call[1]["mm"] for call in job.call_args_list] == [300.0, 300.0]
        move.assert_called_once_with(lane, 1850.0, 50.0, 400.0, True, until="tn_adv", gcmd=GCMD)
        logger.info.assert_called_once_with(self.FED_ON)

    @pytest.mark.parametrize("end", ["done", "no_trigger"])
    @pytest.mark.parametrize("check_trigger,homed", [(True, False), (False, True)])
    def test_feeding_on_to_the_end_without_a_fill(self, end, check_trigger, homed):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value=self.DRAG) as job, \
                patch.object(unit, "fw_move", return_value=(end, 1850.0)), \
                patch.object(unit, "_report") as report:
            assert unit._verify_at_extruder(lane, 2650.0, 50.0, 400.0, 350.0, check_trigger, True,
                                            gcmd=GCMD) == (homed, 3000.0, False)
        job.assert_called_once()
        report.assert_not_called()

    def test_feeding_on_into_a_fault(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value=self.DRAG) as job, \
                patch.object(unit, "fw_move", return_value=("fault", -20.0)), \
                patch.object(unit, "_report") as report:
            assert unit._verify_at_extruder(lane, 2650.0, 50.0, 400.0, 350.0, True, True,
                                            gcmd=GCMD) == (False, 1170.0, True)
        job.assert_called_once()
        report.assert_not_called()

    @pytest.mark.parametrize("tries,jobs,moved", [(0, 1, 450.0), (1, 2, 650.0), (2, 3, 850.0)])
    def test_feeds_on_at_most_job_tries_times(self, tries, jobs, moved):
        unit = make_unit({"job_tries": tries})
        lane = make_lane(unit)
        drag = {"ok": False, "code": "not_at_extruder", "mm": 100.0}
        with patch.object(unit, "fw_job", return_value=drag) as job, \
                patch.object(unit, "fw_move", return_value=("triggered", 100.0)) as move, \
                patch.object(unit, "_report") as report:
            assert unit._verify_at_extruder(lane, 2650.0, 50.0, 400.0, 350.0, True, True,
                                            gcmd=GCMD) == (False, moved, True)
        assert job.call_count == jobs
        assert move.call_count == tries
        report.assert_called_once_with(
            lane, "filament did not reach the extruder, the TurtleNeck filled early "
            "(not_at_extruder)", gcmd=GCMD)


class TestAfcBoxTurtleUSBMoveToHub:
    @staticmethod
    def _lane(unit):
        lane = make_lane(unit)
        lane.hub_endstop_name = "hub"
        lane.homing_overshoot = 50.0
        lane.homing_delta = 300.0
        lane.get_active_assist = MagicMock(return_value=True)
        return lane

    def test_feeds_with_the_board_job(self):
        unit = make_unit()
        lane = self._lane(unit)
        with patch.object(unit, "select_lane") as select, \
                patch.object(unit, "fw_job", return_value={"ok": True, "mm": 640.0}) as job:
            assert unit.move_to_hub(lane, 700.0, MoveDirection.POS, gcmd=GCMD) == (
                True, 640.0, AFCMoveWarning.NONE)
        select.assert_called_once_with(lane, gcmd=GCMD)
        lane.get_speed_accel.assert_called_once_with(SpeedMode.HUB)
        lane.get_active_assist.assert_called_once_with(700.0, AssistActive.DYNAMIC)
        job.assert_called_once_with(lane, "feed", until="hub", mm=750.0, speed=60.0, accel=300.0,
                                    watch="prep", hold=True, espool_fwd=0.6, espool_rwd=0.4,
                                    espool_kick=True)

    def test_short_of_the_distance_warns(self):
        unit = make_unit()
        lane = self._lane(unit)
        with patch.object(unit, "select_lane"), \
                patch.object(unit, "fw_job", return_value={"ok": True, "mm": 300.0}):
            assert unit.move_to_hub(lane, 700.0, MoveDirection.POS, gcmd=GCMD) == (
                True, 300.0, AFCMoveWarning.WARN)

    def test_failed_feed_is_an_error(self):
        unit = make_unit()
        lane = self._lane(unit)
        with patch.object(unit, "select_lane"), \
                patch.object(unit, "fw_job",
                             return_value={"ok": False, "code": "no_hub", "mm": 790.0}), \
                patch.object(unit, "_report") as report:
            assert unit.move_to_hub(lane, 700.0, MoveDirection.POS, gcmd=GCMD) == (
                False, 790.0, AFCMoveWarning.ERROR)
        report.assert_called_once_with(
            lane, "can't feed to the hub sensor, check the filament path (no_hub)", gcmd=GCMD)

    @pytest.mark.parametrize("dir,homing,mode,hub", [
        (MoveDirection.NEG, True, SpeedMode.HUB, "hub"),
        (MoveDirection.POS, False, SpeedMode.HUB, "hub"),
        (MoveDirection.POS, True, SpeedMode.CALIBRATION, "hub"),
        (MoveDirection.POS, True, SpeedMode.HUB, "tool"),
    ])
    def test_other_moves_go_through_afc(self, dir, homing, mode, hub):
        unit = make_unit()
        lane = self._lane(unit)
        lane.hub_endstop_name = hub
        lane.move_to.return_value = (True, 0, AFCMoveWarning.NONE)
        with patch.object(unit, "fw_job") as job:
            assert unit.move_to_hub(lane, 700.0, dir, homing, mode, gcmd=GCMD) == (
                True, 0, AFCMoveWarning.NONE)
        job.assert_not_called()
        lane.move_to.assert_called_once()

    def test_no_overshoot(self):
        unit = make_unit()
        lane = self._lane(unit)
        lane.homing_overshoot = None
        with patch.object(unit, "select_lane"), \
                patch.object(unit, "fw_job", return_value={"ok": True, "mm": 640.0}) as job:
            unit.move_to_hub(lane, 700.0, MoveDirection.POS, gcmd=GCMD)
        assert job.call_args[1]["mm"] == 700.0

    def test_failed_feed_with_the_boards_message(self):
        unit = make_unit()
        lane = self._lane(unit)
        with patch.object(unit, "select_lane"), \
                patch.object(unit, "fw_job", return_value={"ok": False, "code": "no_hub",
                                                           "msg": "hub never closed"}), \
                patch.object(unit, "_report") as report:
            assert unit.move_to_hub(lane, 700.0, MoveDirection.POS, gcmd=GCMD) == (
                False, 0.0, AFCMoveWarning.ERROR)
        report.assert_called_once_with(
            lane, "can't feed to the hub sensor, check the filament path (hub never closed)",
            gcmd=GCMD)


# Sync and assist

class TestAfcBoxTurtleUSBSetSync:
    def test_on(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.e_last["lane8"] = unit.e_sent["lane8"] = 5.0
        with patch.object(unit, "_send_assist") as assist, \
                patch.object(unit, "_update_e_timer") as timer:
            unit.set_sync(lane, True)
        assert unit.sync["lane8"] is True
        assert "lane8" not in unit.e_last and "lane8" not in unit.e_sent
        assist.assert_called_once_with(lane)
        timer.assert_called_once_with()

    def test_off(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.assist_mode["lane8"] = "tn"
        with patch.object(unit, "_update_e_timer"):
            unit.set_sync(lane, False)
        assert unit.sync["lane8"] is False
        assert unit.assist_mode == {}
        assert unit.link.sent == [("assist", {"lane": 1, "on": False})]

    def test_waits_for_the_toolhead(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.printer.lookup_object("toolhead").last_move_time = 99.5
        with patch.object(unit, "_update_e_timer"):
            unit.set_sync(lane, False)
        assert unit.reactor.now == pytest.approx(100.5, abs=0.01)


class TestAfcBoxTurtleUSBBufferChanged:
    def test_unknown_lane(self):
        unit = make_unit()
        lane = make_lane(unit, add=False)
        unit.buffer_changed(lane, True)
        assert unit.buffer_on == {}

    def test_not_synced(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "_send_assist") as assist:
            unit.buffer_changed(lane, True)
        assert unit.buffer_on["lane8"] is True
        assist.assert_not_called()

    def test_synced_on(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True
        with patch.object(unit, "_send_assist") as assist, \
                patch.object(unit, "_send_pulses") as pulses:
            unit.buffer_changed(lane, True)
        pulses.assert_called_once_with(lane)
        assist.assert_called_once_with(lane)

    def test_synced_off(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True
        unit.buffer_on["lane8"] = True
        with patch.object(unit, "_send_assist") as assist, \
                patch.object(unit, "_send_pulses") as pulses:
            unit.buffer_changed(lane, False)
        assert unit.buffer_on["lane8"] is False
        pulses.assert_not_called()
        assist.assert_called_once_with(lane)


class TestAfcBoxTurtleUSBExternalBufferOn:
    def test_on_for_this_lane(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.buffer_obj = ext_buffer(lane)
        assert unit.external_buffer_on(lane) is True

    def test_no_buffer(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit.external_buffer_on(lane) is False

    def test_turtleneck_is_not_external(self):
        unit = make_unit()
        lane = make_lane(unit)
        neck = TurtleNeck(unit)
        neck.enable, neck.current_lane = True, lane
        lane.buffer_obj = neck
        assert unit.external_buffer_on(lane) is False

    def test_disabled(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.buffer_obj = ext_buffer(lane, enable=False)
        assert unit.external_buffer_on(lane) is False

    def test_other_lane(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.buffer_obj = ext_buffer(MagicMock())
        assert unit.external_buffer_on(lane) is False


class TestAfcBoxTurtleUSBWantedMode:
    def test_tn(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.buffer_on["lane8"] = True
        lane.buffer_obj = ext_buffer(lane)
        assert unit._wanted_mode(lane) == "tn"

    def test_ext(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.buffer_obj = ext_buffer(lane)
        assert unit._wanted_mode(lane) == "ext"

    def test_follow(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._wanted_mode(lane) == "follow"


class TestAfcBoxTurtleUSBSendAssist:
    def test_follow(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.extruder_obj.tool_load_speed = 30
        unit._send_assist(lane)
        assert unit.link.sent == [("assist", {"lane": 1, "on": True, "mode": "follow",
                                              "espool_fwd": 0.6, "espool_rwd": 0.4,
                                              "espool_kick": True})]
        assert unit.assist_mode == {"lane8": "follow"}
        assert lane.calculate_pwm_value.call_args_list[0] == ((30.0,),)

    def test_ext_sends_pulses_first(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.buffer_obj = ext_buffer(lane)
        lane.assisted_unload = False
        lane.extruder_obj.tool_load_speed = None
        unit._send_assist(lane)
        assert lane.calculate_pwm_value.call_count == 0
        assert unit.link.sent == [
            ("lane_cfg", {"lane": 1, "espool_pulse_mm": 150.0, "espool_pulse_ms": 570}),
            ("assist", {"lane": 1, "on": True, "mode": "ext", "espool_fwd": 0.0,
                        "espool_rwd": 0.0, "espool_kick": False})]
        assert unit.assist_mode == {"lane8": "ext"}

    def test_tn(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.buffer_on["lane8"] = True
        unit._send_assist(lane)
        assert [c for c, _ in unit.link.sent] == ["assist"]
        assert unit.link.sent[0][1]["mode"] == "tn"


class TestAfcBoxTurtleUSBSendPulses:
    def test_sends(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit._send_pulses(lane)
        assert unit.link.sent == [("lane_cfg", {"lane": 1, "espool_pulse_mm": 150.0,
                                                "espool_pulse_ms": 570})]


class TestAfcBoxTurtleUSBSendFaultMm:
    def test_sends(self):
        unit = make_unit({"filament_error_sensitivity": 8})
        unit.send_fault_mm(0.0)
        assert unit.link.sent == [("cfg", {"assist_fault_mm": 0.0})]
        assert unit.fault_mm == 0.0
        assert unit.assist_fault_mm == 30.0


class TestAfcBoxTurtleUSBSetCurrent:
    def test_print_current(self):
        unit = make_unit(lane_sections=[("lane8", {"unit": "Turtle_1:1", "print_current": 0.5})])
        lane = make_lane(unit)
        unit.set_current(lane, True)
        assert unit.link.sent == [("lane_cfg", {"lane": 1, "run_current": 0.5})]
        assert unit.lane_current == {"lane8": 0.5}

    def test_no_print_current(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.set_current(lane, True)
        assert unit.link.sent == []
        assert unit.lane_current == {}

    def test_run_current(self):
        unit = make_unit(lane_sections=[("lane8", {"unit": "Turtle_1:1", "run_current": 0.7,
                                                   "print_current": 0.5})])
        lane = make_lane(unit)
        unit.set_current(lane, False)
        assert unit.link.sent == [("lane_cfg", {"lane": 1, "run_current": 0.7})]
        assert unit.lane_current == {"lane8": 0.7}

    def test_unit_run_current(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.lane_settings = {}
        unit.set_current(lane, False)
        assert unit.link.sent == [("lane_cfg", {"lane": 1, "run_current": 0.8})]


class TestAfcBoxTurtleUSBUpdateETimer:
    def test_active(self):
        unit = make_unit()
        unit.sync["lane8"] = True
        unit._update_e_timer()
        assert unit.e_timer["when"] == unit.reactor.NOW

    def test_nothing_synced(self):
        unit = make_unit()
        unit.sync["lane8"] = False
        unit.e_timer["when"] = 5.0
        unit._update_e_timer()
        assert unit.e_timer["when"] == unit.reactor.NEVER

    def test_not_connected(self):
        unit = make_unit()
        unit.sync["lane8"] = True
        unit.link.connected = False
        unit._update_e_timer()
        assert unit.e_timer["when"] == unit.reactor.NEVER


class TestAfcBoxTurtleUSBLanePosition:
    def test_first_sample(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit.lane_position(lane, 120.0) == 120.0
        assert unit.e_last["lane8"] == unit.e_sent["lane8"] == 120.0

    def test_follow_is_unscaled(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.assist_mode["lane8"] = "follow"
        lane.drive_stepper.multiplier = 1.5
        unit.lane_position(lane, 100.0)
        assert unit.lane_position(lane, 110.0) == 110.0

    def test_ext_scales_each_move(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.assist_mode["lane8"] = "ext"
        unit.lane_position(lane, 100.0)
        lane.drive_stepper.multiplier = 0.5
        assert unit.lane_position(lane, 110.0) == 105.0
        lane.drive_stepper.multiplier = 2.0
        assert unit.lane_position(lane, 111.0) == 107.0
        assert unit.e_last["lane8"] == 111.0

    def test_sent_missing_rebaselines(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.e_last["lane8"] = 50.0
        assert unit.lane_position(lane, 60.0) == 60.0


class TestAfcBoxTurtleUSBEStreamCb:
    def _unit(self):
        unit = make_unit()
        extruder = MagicMock()
        extruder.find_past_position = MagicMock(return_value=200.0)
        a = make_lane(unit)
        b = make_lane(unit, "lane9", 2)
        for lane in (a, b):
            lane.extruder_obj.toolhead_extruder = extruder
            unit.sync[lane.name] = True
            unit.assist_mode[lane.name] = "follow"
        return unit, a, b, extruder

    def test_idle(self):
        unit = make_unit()
        assert unit._e_stream_cb(100.0) == unit.reactor.NEVER

    def test_not_connected(self):
        unit, *_ = self._unit()
        unit.link.connected = False
        assert unit._e_stream_cb(100.0) == unit.reactor.NEVER

    def test_sends_each_lane(self):
        unit, a, b, extruder = self._unit()
        assert unit._e_stream_cb(100.0) == pytest.approx(100.1)
        assert unit.link.sent == [("e", {"lane": 1, "pos": 200.0}),
                                  ("e", {"lane": 2, "pos": 200.0})]
        extruder.find_past_position.assert_called_once_with(99.0)

    def test_skips_lanes_without_extruder_and_unsynced(self):
        unit, a, b, _ = self._unit()
        a.extruder_obj.toolhead_extruder = None
        unit.sync["lane9"] = False
        unit._e_stream_cb(100.0)
        assert unit.link.sent == []

    def test_switches_mode_when_buffer_turns_on(self):
        unit, a, b, _ = self._unit()
        a.buffer_obj = ext_buffer(a)
        unit._e_stream_cb(100.0)
        assert unit.assist_mode == {"lane8": "ext", "lane9": "follow"}
        assert [c for c, _ in unit.link.sent] == ["lane_cfg", "assist", "e", "e"]

    def test_pulses_every_30_s(self):
        unit, a, b, _ = self._unit()
        unit.assist_mode["lane8"] = "tn"
        unit.buffer_on["lane8"] = True
        unit._pulse_tick = 299
        unit._e_stream_cb(100.0)
        assert unit._pulse_tick == 0
        assert unit.link.sent[-1] == ("lane_cfg", {"lane": 1, "espool_pulse_mm": 150.0,
                                                   "espool_pulse_ms": 570})
        assert [c for c, _ in unit.link.sent].count("lane_cfg") == 1

    def test_pulse_tick_counts(self):
        unit, *_ = self._unit()
        unit._e_stream_cb(100.0)
        assert unit._pulse_tick == 1

    def test_pulse_skips_unsynced(self):
        unit, a, b, _ = self._unit()
        unit.assist_mode["lane8"] = "ext"
        a.buffer_obj = ext_buffer(a)
        unit.sync["lane8"] = False
        unit._pulse_tick = 299
        unit._e_stream_cb(100.0)
        assert "lane_cfg" not in [c for c, _ in unit.link.sent]


# AFC unit hooks

class TestAfcBoxTurtleUSBWaitForBoard:
    def test_connected(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit._wait_for_board(lane) is True
        assert unit.reactor.now == 100.0

    def test_gives_up(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.connected = False
        assert unit._wait_for_board(lane) is False
        assert unit.reactor.now >= 100.0 + unit.CONNECT_WAIT

    def test_only_the_first_lane_waits(self):
        unit = make_unit()
        make_lane(unit)
        second = make_lane(unit, "lane9", 2)
        unit.link.connected = False
        assert unit._wait_for_board(second) is False
        assert unit.reactor.now == 100.0

    def test_board_comes_up_while_waiting(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.connected = False

        def pump():
            if unit.reactor.now >= 100.5:
                unit.link.connected = True
        unit.reactor.pumps.append(pump)
        assert unit._wait_for_board(lane) is True
        assert 100.5 <= unit.reactor.now < 100.0 + unit.CONNECT_WAIT


class TestAfcBoxTurtleUSBSystemTest:
    def test_no_board(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.last_error = "cannot open"
        with patch.object(unit, "_wait_for_board", return_value=False) as wait, \
                patch.object(unit, "lane_fault") as fault, \
                patch.object(afcBoxTurtle, "system_Test") as base:
            assert unit.system_Test(lane, 0, True, True, gcmd=GCMD) is False
        wait.assert_called_once_with(lane)
        assert unit.logger.messages == [
            ("info", "lane8 <span class=error--text>Turtle_1: BoxTurtle not found on USB "
                     "(cannot open)</span>")]
        fault.assert_called_once_with(lane, gcmd=GCMD)
        lane.send_lane_data.assert_called_once_with()
        lane.set_afc_prep_done.assert_called_once_with()
        base.assert_not_called()

    @pytest.mark.parametrize("assign, commands", [(True, {"T4": "lane8"}), (False, {})])
    def test_a_lane_has_its_t_command_with_the_board_away(self, assign, commands):
        unit = make_unit()
        lane = make_lane(unit)
        lane.map = ["T4"]
        unit.link.connected = False
        unit.afc.tool_cmds = {}
        unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
        with patch.object(unit, "lane_fault"):
            assert unit.system_Test(lane, 0, assign, True, gcmd=GCMD) is False
        assert unit.afc.tool_cmds == commands

    def test_no_board_no_error(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "_wait_for_board", return_value=False), \
                patch.object(unit, "lane_fault"):
            unit.system_Test(lane, 0, True, True, gcmd=GCMD)
        assert unit.logger.messages == [
            ("info", "lane8 <span class=error--text>Turtle_1: BoxTurtle not found on USB</span>")]

    def test_board_in_its_bootloader(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.last_error = "cannot open"
        with patch.object(unit, "_wait_for_board", return_value=False), \
                patch.object(unit, "_katapult_port", return_value="/dev/katapult"), \
                patch.object(unit, "lane_fault") as fault:
            assert unit.system_Test(lane, 0, True, True, gcmd=GCMD) is False
        assert unit.logger.messages == [
            ("info", "lane8 <span class=error--text>Turtle_1: BoxTurtle is waiting in its "
                     "bootloader; run AFC_TURTLE_FLASH to finish its update</span>")]
        fault.assert_called_once_with(lane, gcmd=GCMD)

    def test_board(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(afcBoxTurtle, "system_Test", return_value=True) as base:
            assert unit.system_Test(lane, 0, True, False, gcmd=GCMD) is True
        base.assert_called_once_with(lane, 0, True, False, GCMD)


class TestAfcBoxTurtleUSBPrepLoad:
    def test_already_loaded(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.raw_load_state = True
        with patch.object(unit, "fw_job") as job:
            unit.prep_load(lane, gcmd=GCMD)
        job.assert_not_called()

    def test_ok(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value={"ok": True}) as job:
            unit.prep_load(lane, gcmd=GCMD)
        job.assert_called_once_with(lane, "feed", until="load", mm=100.0, speed=50.0,
                                    accel=400.0, watch="prep", hold=True, espool_fwd=0.0,
                                    espool_rwd=0.0, espool_kick=False)
        unit.afc.error.AFC_error.assert_not_called()

    def test_failed(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.status = AFCLaneState.LOADED
        with patch.object(unit, "fw_job", return_value={"ok": False, "code": "snag"}), \
                patch.object(unit, "lane_fault") as fault:
            unit.prep_load(lane, gcmd=GCMD)
        msg = (" FAILED TO LOAD, CHECK FILAMENT AT TRIGGER (snag)"
               "\n||==>--||----||------||\nTRG   LOAD   HUB    TOOL")
        unit.afc.error.AFC_error.assert_called_once_with(msg, False, gcmd=GCMD)
        fault.assert_called_once_with(lane, gcmd=GCMD)
        assert lane.status == AFCLaneState.NONE

    def test_failed_message_wins(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value={"ok": False, "code": "snag",
                                                        "msg": "stuck at 30 mm"}), \
                patch.object(unit, "lane_fault"):
            unit.prep_load(lane, gcmd=GCMD)
        assert unit.afc.error.AFC_error.call_args[0][0] == (
            " FAILED TO LOAD, CHECK FILAMENT AT TRIGGER (stuck at 30 mm)"
            "\n||==>--||----||------||\nTRG   LOAD   HUB    TOOL")

    def test_failed_after_removal(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane.prep_state = False
        lane.status = AFCLaneState.LOADED
        with patch.object(unit, "fw_job", return_value={"ok": False, "code": "cancelled"}):
            unit.prep_load(lane, gcmd=GCMD)
        unit.afc.error.AFC_error.assert_not_called()
        assert lane.status == AFCLaneState.LOADED


class TestAfcBoxTurtleUSBEjectLane:
    def test_ok(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value={"ok": True}) as job:
            unit.eject_lane(lane, gcmd=GCMD)
        job.assert_called_once_with(lane, "unload", until="load", mm=280.0, speed=60.0,
                                    accel=300.0, extra_mm=50.0, espool_fwd=0.6,
                                    espool_rwd=0.4, espool_kick=True)
        lane.do_enable.assert_called_once_with(False)
        unit.afc.error.AFC_error.assert_not_called()

    def test_failed(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value={"ok": False, "code": "not_clear"}):
            unit.eject_lane(lane, gcmd=GCMD)
        unit.afc.error.AFC_error.assert_called_once_with(" Failed to eject lane8 (not_clear)",
                                                         False, gcmd=GCMD)
        lane.do_enable.assert_called_once_with(False)

    def test_disables_even_on_error(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", side_effect=RuntimeError("x")):
            with pytest.raises(RuntimeError):
                unit.eject_lane(lane, gcmd=GCMD)
        lane.do_enable.assert_called_once_with(False)

    def test_failed_with_the_boards_message(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(unit, "fw_job", return_value={"ok": False, "code": "not_clear",
                                                        "msg": "load switch stuck"}):
            unit.eject_lane(lane, gcmd=GCMD)
        unit.afc.error.AFC_error.assert_called_once_with(
            " Failed to eject lane8 (load switch stuck)", False, gcmd=GCMD)


class TestAfcBoxTurtleUSBFwJob:
    def test_refused(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.replies["job"] = {"ok": False, "err": "lane busy"}
        assert unit.fw_job(lane, "feed", mm=100.0) == {"ok": False, "code": "lane busy"}
        assert unit.link.sent == []

    def test_no_answer_stops_the_lane(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.replies["job"] = {"ok": False, "err": "timeout"}
        assert unit.fw_job(lane, "feed", mm=100.0) == {"ok": False, "code": "timeout"}
        assert unit.link.requests == [("job", {"job": "feed", "lane": 1, "seq": 1, "mm": 100.0})]
        assert unit.link.sent == [("stop", {"lane": 1})]
        assert unit.moving == set()

    @pytest.mark.parametrize("reply, requests", [
        ({"ok": True}, ["assist", "job", "status"]),
        ({"ok": False, "err": "lane busy"}, ["assist", "job"])])
    def test_the_assist_of_a_synced_lane_is_off_until_the_job_ends(self, reply, requests):
        unit = make_unit()
        lane = make_lane(unit)
        unit.sync["lane8"] = True
        unit.link.replies["job"] = reply
        unit.link.events = [{"ev": "job_done", "lane": 1, "ok": True}]
        seen = []
        with patch.object(unit, "_send_assist",
                          side_effect=lambda ln: seen.append((ln, len(unit.link.requests)))):
            unit.fw_job(lane, "feed", mm=100.0)
        assert [cmd for cmd, _ in unit.link.requests] == requests
        assert unit.link.requests[0] == ("assist", {"lane": 1, "on": False})
        assert seen == [(lane, len(requests))]

    def test_done(self):
        unit = make_unit()
        lane = make_lane(unit)
        done = {"ev": "job_done", "lane": 1, "ok": True}
        unit.link.events = [done]
        assert unit.fw_job(lane, "feed", mm=100.0, speed=50.0) == done
        assert unit.link.requests == [("job", {"job": "feed", "lane": 1, "seq": 1,
                                               "mm": 100.0, "speed": 50.0}), ("status", {})]
        predicate = unit.link.waiters[0][0]
        assert predicate({"ev": "job_done", "lane": 1, "seq": 1}) is True
        assert predicate({"ev": "job_done", "lane": 1, "seq": 2}) is False
        assert predicate({"ev": "job_done", "lane": 1}) is False
        assert predicate({"ev": "job_done", "lane": 2, "seq": 1}) is False
        assert predicate({"ev": "move_done", "lane": 1, "seq": 1}) is False
        assert unit.printer.lookup_object("toolhead").calls == 1
        assert unit.moving == set()
        assert unit.link.sent == []

    def test_switches_current_when_it_returns(self):
        # The job ended on the load switch before AFC ran its change.
        unit = make_unit()
        lane = make_lane(unit)
        lane._load_state = False
        unit.link.events = [{"ev": "job_done", "lane": 1, "ok": True}]
        unit.link.replies["status"] = {"ok": True, "sw": {"prep1": 1, "load1": 1}}
        unit.fw_job(lane, "feed", until="load", mm=100.0)
        assert lane._load_state is True

    def test_timeout(self):
        unit = make_unit()
        lane = make_lane(unit)
        assert unit.fw_job(lane, "feed", speed=0) == {"ok": False, "code": "timeout"}
        assert unit.link.sent == [("stop", {"lane": 1})]
        # 3 tries of 200 mm at 50, 25 and 12.5 mm/s (the 50 mm/s fallback, halved each retry)
        # plus 10 s each
        assert unit.reactor.now == pytest.approx(100.0 + 14.0 + 18.0 + 26.0, abs=0.01)

    def test_timeout_without_slowdown(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.fw_job(lane, "unload", speed=50.0, mm=100.0)
        assert unit.reactor.now == pytest.approx(100.0 + 3 * 14.0, abs=0.01)

    def test_timeout_from_job_fields(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.fw_job(lane, "feed", speed=100.0, mm=50.0, tries=0)
        assert unit.reactor.now == pytest.approx(100.0 + 1.0 + 10.0, abs=0.01)

    def test_link_down(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "link_down"}]
        unit.link.up_results = [False]
        assert unit.fw_job(lane, "unload") == {"ok": False, "code": "link_down"}
        assert unit.moving == set()

    def test_link_back(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.logger.messages.clear()
        done = {"ev": "job_done", "lane": 1, "seq": 1, "ok": True}
        unit.link.events = [{"ev": "link_down"}, done]
        assert unit.fw_job(lane, "feed", mm=100.0) == done
        assert unit.link.requests == [("job", {"job": "feed", "lane": 1, "seq": 1, "mm": 100.0}),
                                      ("replay", {"lane": 1}), ("status", {})]
        assert unit.logger.messages == [
            ("info", "lane8: BoxTurtle link came back during the feed job")]

    def test_stopped_on_a_drop_runs_again(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.logger.messages.clear()
        done = {"ev": "job_done", "lane": 1, "seq": 2, "ok": True}
        unit.link.events = [{"ev": "job_done", "lane": 1, "seq": 1, "ok": False,
                             "code": "link_lost"}, done]
        assert unit.fw_job(lane, "unload", mm=80.0) == done
        assert unit.link.requests == [
            ("job", {"job": "unload", "lane": 1, "seq": 1, "mm": 80.0}),
            ("job", {"job": "unload", "lane": 1, "seq": 2, "mm": 80.0}), ("status", {})]
        assert unit.logger.messages == [
            ("info", "lane8: BoxTurtle stopped the unload job on a link drop, running it again")]

    def test_keeps_dropping(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.link.events = [{"ev": "job_done", "lane": 1, "seq": n, "ok": False,
                             "code": "link_lost"} for n in range(1, 5)]
        assert unit.fw_job(lane, "feed") == {"ok": False, "code": "link_lost"}
        assert [r[1]["seq"] for r in unit.link.requests] == [1, 2, 3, 4]
        assert unit.moving == set()

    def test_lane_is_moving_during_the_job(self):
        unit = make_unit()
        lane = make_lane(unit)
        seen = []
        wait = unit.link.wait

        def spy(completion, timeout):
            seen.append(set(unit.moving))
            return wait(completion, timeout)

        unit.link.events = [{"ev": "job_done", "lane": 1, "seq": 1, "ok": True}]
        with patch.object(unit.link, "wait", side_effect=spy):
            unit.fw_job(lane, "feed")
        assert seen == [{"lane8"}]
        assert unit.moving == set()


class TestAfcBoxTurtleUSBTriggerLedState:
    def test_static_color_goes_to_board(self):
        unit = make_unit()
        lane = make_lane(unit)
        with patch.object(afcUnit, "_trigger_led_state") as base, \
                patch.object(unit, "board_led") as led:
            unit._trigger_led_state(lane, static_color="0,1,0,0", gcmd=GCMD)
        base.assert_called_once_with(lane, None, "0,1,0,0", None, None, gcmd=GCMD)
        led.assert_called_once_with(lane, "0,1,0,0")

    @pytest.mark.parametrize("with_lane,color", [(False, "0,1,0,0"), (True, None)])
    def test_needs_lane_and_color(self, with_lane, color):
        unit = make_unit()
        lane = make_lane(unit) if with_lane else None
        with patch.object(afcUnit, "_trigger_led_state"), \
                patch.object(unit, "board_led") as led:
            unit._trigger_led_state(lane, static_color=color, gcmd=GCMD)
        led.assert_not_called()


class TestAfcBoxTurtleUSBBoardLed:
    def _unit(self, led="RGB2:25-32"):
        lane_values = {"unit": "Turtle_1:1"}
        if led is not None:
            lane_values["turtle_led"] = led
        unit = make_unit({"rgb2_chain_count": 64}, lane_sections=[("lane8", lane_values)])
        return unit, make_lane(unit)

    def test_range(self):
        unit, lane = self._unit()
        unit.board_led(lane, "1,0,0,0")
        assert unit.led_colors == {"lane8": "1,0,0,0"}
        assert unit.link.sent == [("led", {"strip": 2, "i": 25, "n": 8, "color": "FF000000"})]

    def test_single(self):
        unit, lane = self._unit(led="RGB2:7")
        unit.board_led(lane, "0,0,1,0")
        assert unit.link.sent == [("led", {"strip": 2, "i": 7, "n": 1, "color": "0000FF00"})]

    def test_several_ranges(self):
        unit, lane = self._unit(led="RGB1:1, RGB2:25-26")
        unit.board_led(lane, "0,1,0,0")
        assert unit.link.sent == [("led", {"strip": 1, "i": 1, "n": 1, "color": "00FF0000"}),
                                  ("led", {"strip": 2, "i": 25, "n": 2, "color": "00FF0000"})]

    def test_stock_default(self):
        unit, lane = self._unit(led=None)
        unit.board_led(lane, "0,0,0,1")
        assert unit.link.sent == [("led", {"strip": 1, "i": 1, "n": 1, "color": "000000FF"})]

    def test_bad_color_not_sent(self):
        unit, lane = self._unit()
        unit.board_led(lane, "red")
        assert unit.led_colors == {"lane8": "red"}
        assert unit.link.sent == []

    def test_lane_without_leds(self):
        unit, _ = self._unit()
        other = make_lane(unit, name="lane9", index=2)
        unit.board_led(other, "1,0,0,0")
        assert unit.led_colors == {"lane9": "1,0,0,0"}
        assert unit.link.sent == []


class TestAfcBoxTurtleUSBGetStatus:
    def test_turtleneck(self):
        unit = make_unit()
        unit.flash_tool = "/x/flashtool.py"
        unit.buffer_obj = TurtleNeck(unit)
        unit.link.last_error = "x"
        unit.assist_mode["lane8"] = "tn"
        with patch.object(afcBoxTurtle, "get_status", return_value={"lanes": []}):
            status = unit.get_status()
        assert status == {"lanes": [], "turtle": {
            "connected": True, "port": unit.link.port, "firmware": "fw1", "uid": "UID1",
            "reset": "power", "error": "x", "turtleneck": unit.buffer_obj.get_status(),
            "assist": {"lane8": "tn"}, "proto": PROTO, "flash_tool": True,
            "flash": {"state": "", "message": "", "progress": -1, "version": ""}}}

    def test_external_buffer(self):
        unit = make_unit()
        unit.buffer_obj = ext_buffer()
        with patch.object(afcBoxTurtle, "get_status", return_value={}):
            assert unit.get_status()["turtle"]["turtleneck"] is None

    @pytest.mark.parametrize("waiting", [True, False])
    def test_bootloader_while_away(self, waiting):
        unit = make_unit()
        unit.link.connected = False
        unit.link.bootloader = waiting
        unit.board = "UID1"
        with patch.object(afcBoxTurtle, "get_status", return_value={}), \
                patch.object(mod.glob, "glob", return_value=[]) as look:
            assert unit.get_status()["turtle"]["bootloader"] is waiting
        # Klipper asks four times a second.
        look.assert_not_called()

    def test_no_bootloader_key_while_connected(self):
        unit = make_unit()
        with patch.object(afcBoxTurtle, "get_status", return_value={}):
            assert "bootloader" not in unit.get_status()["turtle"]

    def test_hotswap_slot(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12")
        with patch.object(afcBoxTurtle, "get_status", return_value={}):
            assert unit.get_status()["turtle"]["slot"] == {"board": "AB12", "in_afc": False}


# Gcode

class TestAfcBoxTurtleUSBCmdAfcTurtleStatus:
    def test_not_connected(self):
        unit = make_unit()
        unit.link.connected = False
        gcmd = MagicMock()
        unit.cmd_AFC_TURTLE_STATUS(gcmd)
        gcmd.respond_info.assert_called_once_with("Turtle_1: not connected (no board found)")

    def test_not_connected_with_error(self):
        unit = make_unit()
        unit.link.connected = False
        unit.link.last_error = "busy"
        gcmd = MagicMock()
        unit.cmd_AFC_TURTLE_STATUS(gcmd)
        gcmd.respond_info.assert_called_once_with("Turtle_1: not connected (busy)")

    def test_connected(self):
        unit = make_unit()
        unit.link.replies["status"] = {"ok": True, "sw": {"hub": 1}, "lanes": [{"pos": 1}]}
        gcmd = MagicMock()
        unit.cmd_AFC_TURTLE_STATUS(gcmd)
        gcmd.respond_info.assert_called_once_with(
            f"Turtle_1: firmware fw1 on {unit.link.port}\n"
            "switches: {'hub': 1}\nlanes: [{'pos': 1}]")


class TestAfcBoxTurtleUSBCmdAfcTurtleSend:
    def test_sends(self):
        unit = make_unit()
        unit.link.replies["tmc_read"] = {"ok": True, "val": 5}
        gcmd = MockGCodeCommand({"CMD": "tmc_read", "ARGS": '{"lane": 1, "reg": 111}'})
        gcmd.respond_info = MagicMock()
        unit.cmd_AFC_TURTLE_SEND(gcmd)
        assert unit.link.requests == [("tmc_read", {"lane": 1, "reg": 111})]
        gcmd.respond_info.assert_called_once_with("{'ok': True, 'val': 5}")

    def test_no_args(self):
        unit = make_unit()
        gcmd = MockGCodeCommand({"CMD": "ping"})
        gcmd.respond_info = MagicMock()
        unit.cmd_AFC_TURTLE_SEND(gcmd)
        assert unit.link.requests == [("ping", {})]

    def test_bad_json(self):
        unit = make_unit()
        gcmd = MagicMock()
        gcmd.get = MagicMock(
            side_effect=lambda key, default=None: {"CMD": "x", "ARGS": "{"}.get(key, default))
        gcmd.error = ValueError
        with pytest.raises(ValueError) as err:
            unit.cmd_AFC_TURTLE_SEND(gcmd)
        assert str(err.value).startswith("ARGS is not JSON: ")
        assert unit.link.requests == []

    @pytest.mark.parametrize("args", ["[]", "5", "null", '{"cmd": "info"}', '{"timeout": 1}',
                                      '{"lane": 1, "id": 2}', '{"self": 1}'])
    def test_args_no_request_can_carry(self, args):
        unit = make_unit()
        gcmd = MockGCodeCommand({"CMD": "tmc_read", "ARGS": args})
        gcmd.error = ValueError
        with pytest.raises(ValueError) as err:
            unit.cmd_AFC_TURTLE_SEND(gcmd)
        assert str(err.value) == ("ARGS must be a JSON object with no field named cmd, id, "
                                  "timeout or self")
        assert unit.link.requests == []


class TestAfcBoxTurtleUSBCmdAfcTurtleBootloader:
    def test_refused_while_printing(self):
        unit = make_unit()
        unit.afc.function.is_printing.return_value = True
        gcmd = MagicMock()
        gcmd.error = ValueError
        with pytest.raises(ValueError,
                           match="Cannot restart the BoxTurtle into its bootloader while printing"):
            unit.cmd_AFC_TURTLE_BOOTLOADER(gcmd)
        assert unit.link.requests == []

    def test_restarts(self):
        unit = make_unit()
        gcmd = MagicMock()
        unit.cmd_AFC_TURTLE_BOOTLOADER(gcmd)
        assert unit.link.requests == [("bootloader", {})]
        gcmd.respond_info.assert_called_once_with("{'ok': True}")


# Firmware updates

def firmware(tmp_path, name="boxturtle.bin", version="0.2.0", proto=PROTO, vector=0x08020101,
             manifest=None):
    """Writes an image and its manifest; returns the image's path."""
    import hashlib
    import struct
    image = struct.pack("<II", 0x20000000, vector) + b"\x55" * 100
    path = tmp_path / name
    path.write_bytes(image)
    if manifest is None:
        manifest = {"format": "BTFW1", "version": version, "proto": proto, "len": len(image),
                    "sha256": hashlib.sha256(image).hexdigest()}
    (tmp_path / (name + ".json")).write_text(json.dumps(manifest))
    return str(path)


class TestReadFirmware:
    def test_good(self, tmp_path):
        assert proto_mod.read_firmware(firmware(tmp_path)) == "0.2.0"

    def test_no_manifest(self, tmp_path):
        path = firmware(tmp_path)
        os.remove(path + ".json")
        with pytest.raises(OSError):
            proto_mod.read_firmware(path)

    @pytest.mark.parametrize("manifest, why", [
        ([], "is not a BoxTurtle firmware manifest"),
        ({"format": "X"}, "is not a BoxTurtle firmware manifest"),
    ])
    def test_not_a_manifest(self, tmp_path, manifest, why):
        with pytest.raises(ValueError, match=why):
            proto_mod.read_firmware(firmware(tmp_path, manifest=manifest))

    def test_other_protocol(self, tmp_path):
        with pytest.raises(ValueError, match="speaks boxturtle-2 and this AFC speaks boxturtle-1; "
                                             "update AFC first"):
            proto_mod.read_firmware(firmware(tmp_path, proto="boxturtle-2"))

    def test_changed_image(self, tmp_path):
        path = firmware(tmp_path)
        with open(path, "ab") as f:
            f.write(b"x")
        with pytest.raises(ValueError, match="does not match its manifest"):
            proto_mod.read_firmware(path)

    def test_over_the_bootloader(self, tmp_path):
        with pytest.raises(ValueError, match="does not start above the bootloader"):
            proto_mod.read_firmware(firmware(tmp_path, vector=0x08000101))

    def test_no_version(self, tmp_path):
        with pytest.raises(ValueError, match="names no version"):
            proto_mod.read_firmware(firmware(tmp_path, version=""))

    def test_same_length_other_bytes(self, tmp_path):
        path = firmware(tmp_path)
        with open(path, "r+b") as f:
            f.seek(20)
            f.write(b"x")
        with pytest.raises(ValueError, match="does not match its manifest"):
            proto_mod.read_firmware(path)

    def test_too_short_for_a_vector_table(self, tmp_path):
        import hashlib
        image = b"\x00" * 4
        (tmp_path / "tiny.bin").write_bytes(image)
        (tmp_path / "tiny.bin.json").write_text(json.dumps(
            {"format": "BTFW1", "version": "0.2.0", "proto": PROTO, "len": 4,
             "sha256": hashlib.sha256(image).hexdigest()}))
        with pytest.raises(ValueError) as e:
            proto_mod.read_firmware(str(tmp_path / "tiny.bin"))
        assert str(e.value) == "tiny.bin does not start above the bootloader"

    def test_version_not_a_string(self, tmp_path):
        with pytest.raises(ValueError) as e:
            proto_mod.read_firmware(firmware(tmp_path, version=5))
        assert str(e.value) == "boxturtle.bin.json names no version"


class TestFindFlashTool:
    def test_first_found(self, tmp_path, monkeypatch):
        (tmp_path / "b.py").write_text("")
        monkeypatch.setattr(proto_mod, "FLASH_TOOLS",
                            (str(tmp_path / "a.py"), str(tmp_path / "b.py")))
        assert proto_mod.find_flash_tool() == str(tmp_path / "b.py")

    def test_none(self, tmp_path, monkeypatch):
        monkeypatch.setattr(proto_mod, "FLASH_TOOLS", (str(tmp_path / "a.py"),))
        assert proto_mod.find_flash_tool() is None


class FakeProc:
    """flashtool: prints its progress bars over a few polls, then exits."""

    def __init__(self, chunks, code=0, polls=3):
        self.read_fd, write_fd = os.pipe()
        for chunk in chunks:
            os.write(write_fd, chunk)
        os.close(write_fd)
        self.stdout = os.fdopen(self.read_fd, "rb")
        self.code = code
        self.polls = polls
        self.returncode = None
        self.killed = False

    def poll(self):
        self.polls -= 1
        if self.polls < 0:
            self.returncode = self.code
        return self.returncode

    def kill(self):
        self.killed = True
        self.returncode = -9

    def wait(self):
        return self.returncode


def flash_setup(tmp_path, monkeypatch, **fw):
    unit = make_unit()
    unit.flash_tool = None
    cfg = tmp_path / "config"
    cfg.mkdir()
    unit.printer.get_start_args = lambda: {"config_file": str(cfg / "printer.cfg")}
    (cfg / "boxturtle").mkdir()
    firmware(cfg / "boxturtle", **fw)
    (tmp_path / "flashtool.py").write_text("")
    monkeypatch.setattr(proto_mod, "FLASH_TOOLS", (str(tmp_path / "flashtool.py"),))
    kat = tmp_path / "dev"
    kat.mkdir()
    monkeypatch.setattr(mod, "KATAPULT_GLOB",
                        str(kat / "usb-katapult_stm32h723xx_{serial}-if00"))
    gcmd = MockGCodeCommand({"FILE": "boxturtle/boxturtle.bin"})
    gcmd.respond_info = MagicMock()
    return unit, gcmd, cfg, kat


def bootloader_appears(unit, kat, after=1.0):
    """The board's Katapult device shows up `after` s once AFC asks for the bootloader."""
    start = {}
    link = unit.link

    def request(cmd, timeout=1.0, **fields):
        link.requests.append((cmd, fields))
        if cmd == "bootloader":
            link.connected = False
            start["t"] = unit.reactor.now
        return {"ok": False, "err": "disconnected"}

    def pump():
        if ("t" in start
            and unit.reactor.now - start["t"] >= after):
            (kat / "usb-katapult_stm32h723xx_UID1-if00").write_text("")

    link.request = request
    unit.reactor.pumps.append(pump)


def comes_back(unit, version):
    def wait_up(timeout):
        unit.link.connected = True
        unit.link.info = {"fw": version}
        return True
    unit.link.wait_up = wait_up


class TestAfcBoxTurtleUSBCmdAfcTurtleFlash:
    def test_updates(self, tmp_path, monkeypatch):
        unit, gcmd, cfg, kat = flash_setup(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        comes_back(unit, "0.2.0")
        calls = []

        def popen(args, **kwargs):
            calls.append(args)
            return FakeProc([b"Flashing...\n[" + b"#" * 50 + b"]\n",
                             b"Verifying\n[" + b"#" * 50 + b"]\n"])

        with patch.object(mod.subprocess, "Popen", side_effect=popen):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)
        port = str(kat / "usb-katapult_stm32h723xx_UID1-if00")
        assert calls == [[mod.sys.executable, str(tmp_path / "flashtool.py"), "-d", port,
                          "-f", str(cfg / "boxturtle" / "boxturtle.bin")]]
        assert unit.link.requests == [("bootloader", {})]
        assert unit.flash == {"state": "done", "progress": 100, "version": "0.2.0",
                              "message": "Turtle_1 now runs BoxTurtle firmware 0.2.0 (was fw1)"}
        gcmd.respond_info.assert_called_once_with(
            "Turtle_1 now runs BoxTurtle firmware 0.2.0 (was fw1)")

    def test_finishes_one_left_in_the_bootloader(self, tmp_path, monkeypatch):
        unit, gcmd, cfg, kat = flash_setup(tmp_path, monkeypatch)
        unit.link.connected = False
        unit.board = "UID1"
        (kat / "usb-katapult_stm32h723xx_UID1-if00").write_text("")
        comes_back(unit, "0.2.0")
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([b"ok\n"])):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert unit.link.requests == []
        assert unit.flash["message"] == "Turtle_1 now runs BoxTurtle firmware 0.2.0"

    def test_refused_while_printing(self, tmp_path, monkeypatch):
        unit, gcmd, _, _ = flash_setup(tmp_path, monkeypatch)
        unit.afc.function.is_printing.return_value = True
        with pytest.raises(Exception, match="Turtle_1: not while printing"):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert unit.link.requests == [] and unit.flash["state"] == ""

    def test_refused_while_a_lane_moves(self, tmp_path, monkeypatch):
        unit, gcmd, _, _ = flash_setup(tmp_path, monkeypatch)
        unit.moving.add("lane8")
        with pytest.raises(Exception, match="busy"):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)

    def test_bad_image(self, tmp_path, monkeypatch):
        unit, gcmd, _, _ = flash_setup(tmp_path, monkeypatch, proto="boxturtle-2")
        with pytest.raises(Exception, match="update AFC first"):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert unit.link.requests == []

    def test_file_outside_the_config_folder(self, tmp_path, monkeypatch):
        unit, _, _, _ = flash_setup(tmp_path, monkeypatch)
        gcmd = MockGCodeCommand({"FILE": "../x.bin"})
        with pytest.raises(Exception, match="outside the config folder"):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)

    def test_no_flashtool(self, tmp_path, monkeypatch):
        unit, gcmd, _, _ = flash_setup(tmp_path, monkeypatch)
        monkeypatch.setattr(proto_mod, "FLASH_TOOLS", (str(tmp_path / "none.py"),))
        with pytest.raises(Exception, match="Katapult's flashtool is not installed"):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert unit.link.requests == []

    def test_not_connected(self, tmp_path, monkeypatch):
        unit, gcmd, _, _ = flash_setup(tmp_path, monkeypatch)
        unit.link.connected = False
        unit.board = "UID1"
        with pytest.raises(Exception, match="its BoxTurtle is not connected"):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)

    def test_unknown_board(self, tmp_path, monkeypatch):
        unit, gcmd, _, _ = flash_setup(tmp_path, monkeypatch)
        unit.link.port = "/dev/ttyACM0"
        monkeypatch.setattr(mod, "PORT_GLOB", str(tmp_path / "none-*"))
        with pytest.raises(Exception, match="can't tell which board is this unit's"):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)

    def test_no_bootloader(self, tmp_path, monkeypatch):
        unit, gcmd, _, kat = flash_setup(tmp_path, monkeypatch)
        with patch.object(mod.subprocess, "Popen") as popen:
            with pytest.raises(Exception, match="did not start its bootloader"):
                unit.cmd_AFC_TURTLE_FLASH(gcmd)
        popen.assert_not_called()
        assert unit.flash["state"] == "failed"
        assert unit.flash["message"] == (
            "Turtle_1: the BoxTurtle did not start its bootloader; reboot the host or power the "
            "BoxTurtle off and on, then update it again")

    def test_flashtool_fails(self, tmp_path, monkeypatch):
        unit, gcmd, _, kat = flash_setup(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        with patch.object(mod.subprocess, "Popen",
                          return_value=FakeProc([b"Flashing\nError: no ack\n"], code=1)):
            with pytest.raises(Exception, match="Katapult's flashtool failed: Error: no ack"):
                unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert unit.flash["state"] == "failed"

    def test_flashtool_hangs(self, tmp_path, monkeypatch):
        unit, gcmd, _, kat = flash_setup(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        proc = FakeProc([b"Flashing\n"], polls=10 ** 9)
        with patch.object(mod.subprocess, "Popen", return_value=proc):
            with pytest.raises(Exception, match="flashtool failed"):
                unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert proc.killed

    def test_board_does_not_come_back(self, tmp_path, monkeypatch):
        unit, gcmd, _, kat = flash_setup(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        unit.link.wait_up = lambda timeout: False
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([b"ok\n"])):
            with pytest.raises(Exception, match="did not come back after the update"):
                unit.cmd_AFC_TURTLE_FLASH(gcmd)

    def test_board_back_on_another_version(self, tmp_path, monkeypatch):
        unit, gcmd, _, kat = flash_setup(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        comes_back(unit, "0.1.1")
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([b"ok\n"])):
            with pytest.raises(Exception, match="came back on 0.1.1, not 0.2.0"):
                unit.cmd_AFC_TURTLE_FLASH(gcmd)

    def test_progress(self, tmp_path, monkeypatch):
        unit, gcmd, _, kat = flash_setup(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        comes_back(unit, "0.2.0")
        seen = []
        real_step = unit._flash_step

        def step(message, progress, version, state="running"):
            seen.append(progress)
            real_step(message, progress, version, state)

        unit._flash_step = step
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([b"[" + b"#" * 30])):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert 30 in seen and seen[-1] == 100

    def test_default_file(self, tmp_path, monkeypatch):
        unit, _, cfg, kat = flash_setup(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        comes_back(unit, "0.2.0")
        gcmd = MockGCodeCommand({})
        gcmd.respond_info = MagicMock()
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([b"ok\n"])) as popen:
            unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert popen.call_args[0][0][-1] == str(cfg / "boxturtle" / "boxturtle.bin")

    def test_refused_while_an_update_runs(self, tmp_path, monkeypatch):
        unit, gcmd, _, _ = flash_setup(tmp_path, monkeypatch)
        unit.flash["state"] = "running"
        with pytest.raises(Exception, match="Turtle_1: busy, try again once it is idle"):
            unit.cmd_AFC_TURTLE_FLASH(gcmd)
        assert unit.link.requests == []


def flash_ready(tmp_path, monkeypatch):
    """A unit as cmd_AFC_TURTLE_FLASH leaves it before _flash_run, and its image's path."""
    unit, _, cfg, kat = flash_setup(tmp_path, monkeypatch)
    unit.flash_tool = str(tmp_path / "flashtool.py")
    unit.flash_serial = "UID1"
    unit.logger.messages.clear()
    return unit, str(cfg / "boxturtle" / "boxturtle.bin"), kat


class TestAfcBoxTurtleUSBFlashRun:
    def test_updates(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        comes_back(unit, "0.2.0")
        calls = []

        def popen(args, **kwargs):
            calls.append((args, kwargs))
            return FakeProc([b"Flashing\n[" + b"#" * 50 + b"]\n", b"Verifying\n[" + b"#" * 50
                             + b"]\nDone\n"])

        with patch.object(mod.subprocess, "Popen", side_effect=popen):
            assert unit._flash_run(path, "0.2.0") is None
        port = str(kat / "usb-katapult_stm32h723xx_UID1-if00")
        assert calls == [([mod.sys.executable, str(tmp_path / "flashtool.py"), "-d", port,
                           "-f", path],
                          {"stdin": mod.subprocess.DEVNULL, "stdout": mod.subprocess.PIPE,
                           "stderr": mod.subprocess.STDOUT, "start_new_session": True})]
        assert unit.link.requests == [("bootloader", {})]
        assert unit.flash == {"state": "running", "progress": 99, "version": "0.2.0",
                              "message": "Waiting for the BoxTurtle to start"}
        assert unit.logger.messages == [
            ("info", f"Turtle_1: writing boxturtle.bin (0.2.0) through {port}"),
            ("info", "Turtle_1: Writing the firmware"),
            ("info", "Turtle_1: flashtool exit 0: Flashing | Verifying | Done"),
            ("info", "Turtle_1: Waiting for the BoxTurtle to start")]

    def test_board_already_in_its_bootloader(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        unit.link.connected = False
        (kat / "usb-katapult_stm32h723xx_UID1-if00").write_text("")
        comes_back(unit, "0.2.0")
        start = unit.reactor.now
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([b"ok\n"], polls=0)):
            assert unit._flash_run(path, "0.2.0") is None
        assert unit.link.requests == []
        # One look finds it.
        assert start + 0.25 <= unit.reactor.now < start + 0.5

    def test_no_bootloader(self, tmp_path, monkeypatch):
        unit, path, _ = flash_ready(tmp_path, monkeypatch)
        unit.link.connected = False
        start = unit.reactor.now
        with patch.object(mod.subprocess, "Popen") as popen:
            assert unit._flash_run(path, "0.2.0") == (
                "the BoxTurtle did not start its bootloader; reboot the host or power the "
                "BoxTurtle off and on, then update it again")
        popen.assert_not_called()
        assert unit.reactor.now >= start + 15.0
        assert unit.logger.messages == []
        assert unit.flash["state"] == ""

    def test_flashtool_will_not_run(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        with patch.object(mod.subprocess, "Popen", side_effect=OSError("no python")):
            assert unit._flash_run(path, "0.2.0") == (
                "could not run Katapult's flashtool: no python")
        assert unit.flash["message"] == "Writing the firmware"

    def test_flashtool_fails(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        with patch.object(mod.subprocess, "Popen",
                          return_value=FakeProc([b"Flashing\nError: no ack\n"], code=1)):
            assert unit._flash_run(path, "0.2.0") == "Katapult's flashtool failed: Error: no ack"
        port = str(kat / "usb-katapult_stm32h723xx_UID1-if00")
        assert unit.logger.messages == [
            ("info", f"Turtle_1: writing boxturtle.bin (0.2.0) through {port}"),
            ("info", "Turtle_1: Writing the firmware"),
            ("info", "Turtle_1: flashtool exit 1: Flashing | Error: no ack")]

    def test_flashtool_fails_saying_nothing(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([], code=2)):
            assert unit._flash_run(path, "0.2.0") == "Katapult's flashtool failed (exit 2)"
        port = str(kat / "usb-katapult_stm32h723xx_UID1-if00")
        assert unit.logger.messages == [
            ("info", f"Turtle_1: writing boxturtle.bin (0.2.0) through {port}"),
            ("info", "Turtle_1: Writing the firmware"),
            ("info", "Turtle_1: flashtool exit 2: ")]

    def test_flashtool_hangs(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        proc = FakeProc([b"Flashing\n"], polls=10 ** 9)
        with patch.object(mod.subprocess, "Popen", return_value=proc):
            assert unit._flash_run(path, "0.2.0") == "Katapult's flashtool failed: Flashing"
        assert proc.killed is True
        port = str(kat / "usb-katapult_stm32h723xx_UID1-if00")
        assert unit.logger.messages == [
            ("info", f"Turtle_1: writing boxturtle.bin (0.2.0) through {port}"),
            ("info", "Turtle_1: Writing the firmware"),
            ("info", "Turtle_1: flashtool exit -9: Flashing")]

    def test_progress_follows_the_bars(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        comes_back(unit, "0.2.0")
        seen = []
        real_step = unit._flash_step

        def step(message, progress, version, state="running"):
            seen.append(progress)
            real_step(message, progress, version, state)

        unit._flash_step = step
        with patch.object(mod.subprocess, "Popen",
                          return_value=FakeProc([b"[" + b"#" * 130], polls=1)):
            assert unit._flash_run(path, "0.2.0") is None
        assert seen == [0, 99, 99]

    def test_board_does_not_come_back(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        waits = []
        unit.link.wait_up = lambda timeout: waits.append(timeout) or False
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([b"ok\n"])):
            assert unit._flash_run(path, "0.2.0") == (
                "the BoxTurtle did not come back after the update")
        assert waits == [30.0]

    def test_board_back_on_another_version(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        comes_back(unit, "0.1.1")
        with patch.object(mod.subprocess, "Popen", return_value=FakeProc([b"ok\n"])):
            assert unit._flash_run(path, "0.2.0") == "the BoxTurtle came back on 0.1.1, not 0.2.0"

    def test_blank_lines_are_left_out_of_the_log(self, tmp_path, monkeypatch):
        unit, path, kat = flash_ready(tmp_path, monkeypatch)
        bootloader_appears(unit, kat)
        comes_back(unit, "0.2.0")
        with patch.object(mod.subprocess, "Popen",
                          return_value=FakeProc([b"Flashing\n\n   \nDone\n"])):
            assert unit._flash_run(path, "0.2.0") is None
        port = str(kat / "usb-katapult_stm32h723xx_UID1-if00")
        assert unit.logger.messages == [
            ("info", f"Turtle_1: writing boxturtle.bin (0.2.0) through {port}"),
            ("info", "Turtle_1: Writing the firmware"),
            ("info", "Turtle_1: flashtool exit 0: Flashing | Done"),
            ("info", "Turtle_1: Waiting for the BoxTurtle to start")]


class TestAfcBoxTurtleUSBReadSome:
    def test_reads_to_the_end(self):
        read_fd, write_fd = os.pipe()
        os.write(write_fd, b"x" * 5000)
        os.close(write_fd)
        with os.fdopen(read_fd, "rb") as pipe:
            assert afcBoxTurtleUSB._read_some(pipe) == b"x" * 5000

    def test_nothing_yet(self):
        read_fd, write_fd = os.pipe()
        os.set_blocking(read_fd, False)
        os.write(write_fd, b"abc")
        with os.fdopen(read_fd, "rb") as pipe:
            assert afcBoxTurtleUSB._read_some(pipe) == b"abc"
            assert afcBoxTurtleUSB._read_some(pipe) == b""
        os.close(write_fd)

    def test_closed_pipe(self):
        pipe = MagicMock()
        pipe.fileno.return_value = -1
        assert afcBoxTurtleUSB._read_some(pipe) == b""


class TestAfcBoxTurtleUSBFlashStep:
    def test_new_running_step_is_logged(self):
        unit = make_unit()
        unit._flash_step("Writing the firmware", 10, "0.2.0")
        assert unit.flash == {"state": "running", "message": "Writing the firmware",
                              "progress": 10, "version": "0.2.0"}
        assert unit.logger.messages == [("info", "Turtle_1: Writing the firmware")]

    def test_same_running_step_is_not_logged_again(self):
        unit = make_unit()
        unit._flash_step("Writing the firmware", 10, "0.2.0")
        unit._flash_step("Writing the firmware", 20, "0.2.0")
        assert unit.flash["progress"] == 20
        assert unit.logger.messages == [("info", "Turtle_1: Writing the firmware")]

    def test_done_is_logged_even_when_the_message_is_the_same(self):
        unit = make_unit()
        unit.flash["message"] = "Turtle_1 now runs BoxTurtle firmware 0.2.0"
        unit._flash_step("Turtle_1 now runs BoxTurtle firmware 0.2.0", 100, "0.2.0", "done")
        assert unit.flash == {"state": "done", "progress": 100, "version": "0.2.0",
                              "message": "Turtle_1 now runs BoxTurtle firmware 0.2.0"}
        assert unit.logger.messages == [("info", "Turtle_1 now runs BoxTurtle firmware 0.2.0")]

    def test_failed_is_an_error(self):
        unit = make_unit()
        unit._flash_step("Turtle_1: no bootloader", -1, "0.2.0", "failed")
        assert unit.flash["state"] == "failed"
        assert unit.logger.messages == [("error", "Turtle_1: no bootloader")]


class TestAfcBoxTurtleUSBFirmwarePath:
    def _unit(self, config_file):
        unit = make_unit()
        unit.printer.get_start_args = lambda: (
            {} if config_file is False else {"config_file": config_file})
        return unit

    def test_absolute_file(self, tmp_path):
        unit = self._unit(str(tmp_path / "config" / "printer.cfg"))
        assert unit._firmware_path("/x/y.bin") == "/x/y.bin"

    def test_relative_to_the_config_folder(self, tmp_path):
        unit = self._unit(str(tmp_path / "config" / "printer.cfg"))
        assert unit._firmware_path("boxturtle/./fw.bin") == str(
            tmp_path / "config" / "boxturtle" / "fw.bin")

    @pytest.mark.parametrize("config_file", [False, None, ""])
    def test_no_config_file_uses_the_usual_folder(self, config_file):
        unit = self._unit(config_file)
        assert unit._firmware_path("fw.bin") == os.path.expanduser(
            "~/printer_data/config/fw.bin")

    def test_outside_the_config_folder(self, tmp_path):
        unit = self._unit(str(tmp_path / "config" / "printer.cfg"))
        with pytest.raises(ValueError) as e:
            unit._firmware_path("../fw.bin")
        assert str(e.value) == "../fw.bin is outside the config folder"

    def test_a_sibling_folder_with_the_same_prefix_is_outside(self, tmp_path):
        unit = self._unit(str(tmp_path / "config" / "printer.cfg"))
        with pytest.raises(ValueError) as e:
            unit._firmware_path("../config2/fw.bin")
        assert str(e.value) == "../config2/fw.bin is outside the config folder"


class TestAfcBoxTurtleUSBBoardSerial:
    def test_connected_on_its_by_id_port(self):
        unit = make_unit()
        unit.link.port = port_of("AB12")
        assert unit._board_serial() == "AB12"

    def test_connected_on_a_tty_found_by_id(self, tmp_path, monkeypatch):
        unit = make_unit()
        tty = tmp_path / "ttyACM0"
        tty.write_text("")
        by_id = tmp_path / "usb-AFC_BoxTurtle_CD34-if00"
        by_id.symlink_to(tty)
        (tmp_path / "usb-AFC_BoxTurtle_EF56-if00").write_text("")
        monkeypatch.setattr(mod, "PORT_GLOB", str(tmp_path / "usb-AFC_BoxTurtle_*-if00"))
        unit.link.port = str(tty)
        assert unit._board_serial() == "CD34"

    def test_connected_on_a_tty_with_no_by_id_name(self, tmp_path, monkeypatch):
        unit = make_unit()
        monkeypatch.setattr(mod, "PORT_GLOB", str(tmp_path / "usb-AFC_BoxTurtle_*-if00"))
        unit.link.port = str(tmp_path / "ttyACM0")
        assert unit._board_serial() is None

    def test_connected_with_no_port(self, monkeypatch):
        unit = make_unit()
        unit.link.port = None
        monkeypatch.setattr(mod.glob, "glob", MagicMock(side_effect=AssertionError))
        assert unit._board_serial() is None

    def test_unplugged_saved_board(self):
        unit = make_unit({"serial_uid": "UID9", "serial_port": port_of("PORT9")})
        unit.link.connected = False
        unit.board = "AB12"
        unit.flash_serial = "FL1"
        assert unit._board_serial() == "AB12"

    def test_unplugged_serial_uid(self):
        unit = make_unit({"serial_uid": "UID9", "serial_port": port_of("PORT9")})
        unit.link.connected = False
        unit.flash_serial = "FL1"
        assert unit._board_serial() == "UID9"

    def test_unplugged_by_id_serial_port(self):
        unit = make_unit({"serial_port": port_of("PORT9")})
        unit.link.connected = False
        unit.flash_serial = "FL1"
        assert unit._board_serial() == "PORT9"

    def test_unplugged_last_flashed(self):
        unit = make_unit()
        unit.link.connected = False
        unit.flash_serial = "FL1"
        assert unit._board_serial() == "FL1"


class TestAfcBoxTurtleUSBKatapultPort:
    def test_no_serial(self, monkeypatch):
        unit = make_unit()
        unit.link.connected = False
        unit.flash_serial = None
        monkeypatch.setattr(mod.glob, "glob", MagicMock(side_effect=AssertionError))
        assert unit._katapult_port() is None

    def test_first_bootloader_of_the_board(self, tmp_path, monkeypatch):
        unit = make_unit()
        monkeypatch.setattr(mod, "KATAPULT_GLOB", str(tmp_path / "kat_{serial}_*"))
        (tmp_path / "kat_UID1_b").write_text("")
        (tmp_path / "kat_UID1_a").write_text("")
        (tmp_path / "kat_UID2_a").write_text("")
        assert unit._katapult_port() == str(tmp_path / "kat_UID1_a")

    def test_serial_is_matched_literally(self, tmp_path, monkeypatch):
        unit = make_unit()
        unit.link.port = port_of("U[1]")
        monkeypatch.setattr(mod, "KATAPULT_GLOB", str(tmp_path / "kat_{serial}"))
        (tmp_path / "kat_U1").write_text("")
        assert unit._katapult_port() is None
        (tmp_path / "kat_U[1]").write_text("")
        assert unit._katapult_port() == str(tmp_path / "kat_U[1]")

    def test_not_in_its_bootloader(self, tmp_path, monkeypatch):
        unit = make_unit()
        monkeypatch.setattr(mod, "KATAPULT_GLOB", str(tmp_path / "kat_{serial}"))
        assert unit._katapult_port() is None


class TestAfcBoxTurtleUSBInBootloader:
    def test_its_own_board_waits_there(self, tmp_path, monkeypatch):
        unit = make_unit()
        unit.link.connected = False
        unit.board = "UID1"
        monkeypatch.setattr(mod, "KATAPULT_GLOB", str(tmp_path / "kat_{serial}"))
        (tmp_path / "kat_UID2").write_text("")
        assert unit.in_bootloader() is False
        (tmp_path / "kat_UID1").write_text("")
        assert unit.in_bootloader() is True


class TestLoadConfigPrefix:
    def test_builds_unit(self):
        printer = MockPrinter()
        printer._reactor = printer.reactor = FakeReactor()
        config = UnitConfig("AFC_BoxTurtleUSB Turtle_2", printer, {})
        unit = load_config_prefix(config)
        assert isinstance(unit, afcBoxTurtleUSB)
        assert unit.name == "Turtle_2"


# Hot swap

def port_of(serial):
    return f"/dev/serial/by-id/usb-AFC_BoxTurtle_{serial}-if00"


def slot_lane(unit, name, index):
    """A lane object of the slot, registered with Klipper the way AFC_lane is."""
    lane = make_lane(unit, name=name, index=index, add=False)
    lane.unit = unit.name
    lane.unit_obj = unit
    lane.afc = unit.afc
    lane.fullname = f"AFC_lane {name}"
    lane.hub_obj = None
    lane.buffer_obj = None
    lane.extruder_obj.lanes = {}
    lane.unassigned = False
    lane.map, lane._map, lane.current_map = [], [], ""
    lane.tool_loaded = False
    unit.printer._objects[f"AFC_lane {name}"] = lane
    return lane


def hotswap_unit(tmp_path, name="Turtle_1", printer=None, values=None, lanes=(), board=None,
                 records=None):
    """A connected hot swap slot over its own var files, with its lanes out of AFC."""
    if printer is None:
        printer = TurtlePrinter()
        printer._reactor = printer.reactor = FakeReactor()
        printer._afc.VarFile = str(tmp_path / "AFC.var")
        printer._afc.prep_done = True
    var = printer._afc.VarFile
    if board is not None:
        boards = {}
        if os.path.exists(f"{var}.turtle"):
            with open(f"{var}.turtle") as f:
                boards = json.load(f)
        boards[name] = board
        with open(f"{var}.turtle", "w") as f:
            json.dump(boards, f)
    if records is not None:
        with open(f"{var}.unit", "w") as f:
            json.dump({name: records}, f)
    config = UnitConfig(f"AFC_BoxTurtleUSB {name}", printer,
                        dict({"hotswap": True}, **(values or {})))
    unit = afcBoxTurtleUSB(config)
    printer._objects[f"AFC_BoxTurtleUSB {name}"] = unit
    unit.afc.function.is_printing = MagicMock(return_value=False)
    made = [slot_lane(unit, ln, i) for i, ln in enumerate(lanes, 1)]
    with patch.object(afcBoxTurtle, "handle_connect"):
        unit.handle_connect()
    unit.link.connected = False
    unit.logo, unit.logo_error = "READY", "ERROR"
    return unit, made


class TestAfcBoxTurtleUSBConnectSlot:
    def test_lanes_stay_out_until_a_board_is_up(self, tmp_path):
        unit, (a, b) = hotswap_unit(tmp_path, lanes=("lane9", "lane8"), board="AB12",
                                    records={"lane9": {"map": "T4"}, "lane8": {},
                                             "lane1": {"map": "T0"}})
        assert unit.slot_lanes == [a, b]
        assert a.unassigned is True and b.unassigned is True
        assert unit.board == "AB12"
        assert unit.held == {"lane9": {"map": "T4"}}
        assert unit.claimed is False and unit.pool is True
        assert unit.lanes == {}
        assert unit.hotswap_held_tools() == {"T4"}
        # Every lane of the slot gets its drive.
        assert isinstance(a.drive_stepper, TurtleDrive)

    def test_a_lane_saved_in_a_toolhead_keeps_the_lanes_in(self, tmp_path):
        unit, (a,) = hotswap_unit(tmp_path, lanes=("lane8",),
                                  records={"lane8": {"map": "T4", "tool_loaded": True}})
        assert a.unassigned is False
        assert unit.claimed is True and unit.pool is False
        assert unit.held == {} and unit.hotswap_held_tools() == set()

    def test_no_saved_files(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        assert unit.board is None and unit.held == {}

    def test_its_saved_board_is_loaded(self, tmp_path):
        unit = plain_unit(tmp_path, board="AB12")
        assert unit.hotswap is False and unit.claimed is True
        assert unit.board == "AB12"

    def test_a_saved_file_that_is_not_a_dict(self, tmp_path):
        (tmp_path / "AFC.var.unit").write_text("[1, 2]")
        unit, (a,) = hotswap_unit(tmp_path, lanes=("lane8",))
        assert unit.held == {}
        assert unit.claimed is False and a.unassigned is True

    def test_only_usable_records_of_its_own_lanes_are_held(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8", "lane9", "lane10"),
                               records={"lane8": "junk", "lane9": {}, "lane10": {"map": "T2"},
                                        "lane1": {"map": "T0"}})
        assert unit.held == {"lane10": {"map": "T2"}}


class TestAfcBoxTurtleUSBPickPort:
    def _two(self, tmp_path, first=None, second=None, second_values=None):
        one, _ = hotswap_unit(tmp_path, board=first)
        two, _ = hotswap_unit(tmp_path, name="Turtle_2", printer=one.printer, board=second,
                              values=second_values)
        return one, two

    def test_a_board_another_unit_has_open_is_skipped(self, tmp_path):
        one, two = self._two(tmp_path)
        one.link.fd, one.link.port = 5, port_of("A1")
        assert two.pick_port([port_of("A1"), port_of("B2")]) == port_of("B2")

    def test_a_new_board_goes_to_the_first_unit_waiting(self, tmp_path):
        one, two = self._two(tmp_path)
        ports = [port_of("A1")]
        assert two.pick_port(ports) is None
        assert one.pick_port(ports) == port_of("A1")

    def test_a_slot_waits_for_its_own_board(self, tmp_path):
        one, two = self._two(tmp_path, first="B2")
        assert one.pick_port([port_of("A1")]) is None
        assert one.pick_port([port_of("A1"), port_of("B2")]) == port_of("B2")
        # The other slot never takes a board a slot is kept for.
        assert two.pick_port([port_of("B2")]) is None
        assert two.pick_port([port_of("A1"), port_of("B2")]) == port_of("A1")

    def test_a_fixed_port_or_uid_is_never_taken(self, tmp_path):
        one, two = self._two(tmp_path, second_values={"serial_uid": "C3"})
        assert one.pick_port([port_of("C3")]) is None
        assert two.pick_port([port_of("A1"), port_of("C3")]) == port_of("A1")

    def test_a_board_with_no_free_slot_is_told_once(self, tmp_path):
        one, two = self._two(tmp_path, first="A1", second="B2")
        two.link.connected = True
        ports = [port_of("A1"), port_of("C3")]
        one.logger.messages.clear()
        assert one.pick_port(ports) == port_of("A1")
        assert one.pick_port(ports) == port_of("A1")
        assert one.logger.messages == [
            ("warning", "BoxTurtle C3 is plugged in, but every BoxTurtle unit is kept for its own "
                        "board; AFC_TURTLE_FORGET UNIT=<unit> frees an unplugged one (Turtle_1) "
                        "for it")]

    def test_another_units_fixed_port_is_never_taken(self, tmp_path):
        one, _ = hotswap_unit(tmp_path)
        config = UnitConfig("AFC_BoxTurtleUSB Turtle_2", one.printer,
                            {"serial_port": port_of("C3")})
        one.printer._objects["AFC_BoxTurtleUSB Turtle_2"] = afcBoxTurtleUSB(config)
        assert one.pick_port([port_of("C3")]) is None
        assert one.pick_port([port_of("A1"), port_of("C3")]) == port_of("A1")

    def test_an_open_link_with_no_port_holds_nothing(self, tmp_path):
        one, two = self._two(tmp_path)
        one.link.fd, one.link.port = 5, None
        assert two.pick_port([port_of("A1")]) == port_of("A1")


def tcmd_assign(afc):
    def assign(lane):
        for cmd in lane.map:
            if cmd != "NONE":
                afc.tool_cmds[cmd] = lane.name
        if not lane.current_map:
            lane.current_map = lane.map[0]
    return assign


class OtherHotSwapUnit:
    def __init__(self, held):
        self.held = held

    def hotswap_held_tools(self):
        return set(self.held)


class TestAfcBoxTurtleUSBClaim:
    def _unit(self, tmp_path, records):
        unit, lanes = hotswap_unit(tmp_path, lanes=("lane8", "lane9", "lane10"), board="AB12",
                                   records=records)
        unit.link = FakeLink(unit.reactor)
        unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
        unit.printer._objects["AFC_prep"] = MagicMock(delay=0.2, enable=True)
        return unit, lanes

    def test_lanes_come_in_with_their_spools_and_tools(self, tmp_path):
        unit, (a, b, c) = self._unit(tmp_path, {
            "lane8": {"map": "T4", "current_map": "T4", "material": "PETG", "color": "#ff0000",
                      "weight": "800", "bed_temp": "", "spool_id": None, "runout_lane": "NONE",
                      "loaded_to_hub": True},
            "lane9": {"map": "T1"}})
        unit.afc.lanes["lane1"] = MagicMock(map=["T0"], _map=[])
        unit.afc.tool_cmds["T0"] = "lane1"
        unit.printer._objects["AFC_BridgeBox Chain_1"] = OtherHotSwapUnit({"T1", "T2"})
        during = []

        def system_test(*_args: Any) -> bool:
            during.append((unit.claimed, unit._claiming, unit.arriving))
            return True

        assert (unit._claiming, unit.arriving) == (False, True)
        with patch.object(afcBoxTurtleUSB, "system_Test", side_effect=system_test) as test:
            unit._claim(gcmd=GCMD)
        assert unit.claimed is True and unit.pool is False and unit.held == {}
        # Its lanes count as on their way until each one is checked.
        assert during == [(True, True, True)] * 3
        assert (unit._claiming, unit.arriving) == (False, False)
        assert list(unit.lanes) == ["lane8", "lane9", "lane10"]
        assert all(unit.afc.lanes.get(n) is lane for n, lane in
                   (("lane8", a), ("lane9", b), ("lane10", c)))
        assert (a.material, a.color, a.weight, a.bed_temp) == ("PETG", "#ff0000", 800.0, None)
        assert a.runout_lane is None and a.loaded_to_hub is True
        # Its saved T4 is free; T1 is kept for an unplugged unit, so lane9 takes the lowest free.
        assert (a.map, a.current_map) == (["T4"], "T4")
        assert (b.map, c.map) == (["T3"], ["T5"])
        assert unit.afc.tool_cmds == {"T0": "lane1", "T4": "lane8", "T3": "lane9", "T5": "lane10"}
        assert [call.args[1:] for call in test.call_args_list] == [(0.2, False, True, GCMD)] * 3
        unit.afc.save_vars.assert_called_once_with()
        assert unit.logger.messages == [
            ("warning", "lane9: saved T1 is held by an unplugged unit -- not restored"),
            ("warning", "lane9 is on T3 now"),
            ("raw", "READY"),
            ("debug", f"Turtle_1: {a.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("debug", f"Turtle_1: {b.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("debug", f"Turtle_1: {c.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("info", "Turtle_1: BoxTurtle AB12 plugged in, its lanes are in AFC")]

    def test_a_lane_saved_with_no_tool_stays_with_none(self, tmp_path):
        unit, (a, b, c) = self._unit(tmp_path, {"lane8": {"map": "NONE"}})
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        assert a.map == ["NONE"] and (b.map, c.map) == (["T0"], ["T1"])

    def test_the_extruder_leaves_standalone_mode(self, tmp_path):
        unit, lanes = self._unit(tmp_path, {})
        stand_in = MagicMock(map=["T9"])
        stand_in.name = "extruder5"
        ext = MagicMock(no_lanes=True, tc_lane=stand_in, lanes={})
        ext.name = "extruder5"
        for lane in lanes:
            lane.extruder_obj = ext
        unit.afc.tool_cmds["T9"] = "extruder5"
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True), \
                patch.object(unit.afc.gcode, "register_command") as register:
            unit._claim(gcmd=GCMD)
        assert ext.no_lanes is False
        assert "T9" not in unit.afc.tool_cmds
        register.assert_any_call("T9", None)

    def test_a_saved_tool_a_waiting_stand_in_took_comes_back(self, tmp_path):
        unit, (a, b, c) = self._unit(tmp_path, {"lane8": {"map": "T4"}})
        stand_in = MagicMock(map=["T4"], current_map="T4")
        stand_in.name = "extruder4"
        ext = MagicMock(no_lanes=True, hand_fed=False, tc_lane=stand_in,
                        _lanes_pending=lambda: True)
        stand_in.extruder_obj = ext
        unit.afc.lanes["extruder4"] = stand_in
        unit.afc.tool_cmds["T4"] = "extruder4"
        unit.afc.current = None
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        assert a.map == ["T4"]
        assert unit.afc.tool_cmds["T4"] == "lane8"
        # The stand-in takes the next T# after the unit's lanes.
        assert stand_in.map == ["T2"]
        assert unit.logger.messages == [
            ("debug", "Turtle_1: lane8 takes back its saved T4 from extruder4, which waits for "
                      "its own pool lanes"),
            ("raw", "READY"),
            ("debug", f"Turtle_1: {a.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("debug", f"Turtle_1: {b.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("debug", f"Turtle_1: {c.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("info", "Turtle_1: BoxTurtle AB12 plugged in, its lanes are in AFC")]

    def test_an_extruder_still_holding_its_stand_in_stays_standalone(self, tmp_path):
        unit, lanes = self._unit(tmp_path, {})
        stand_in = MagicMock(map=[])
        stand_in.name = "extruder5"
        ext = MagicMock(no_lanes=True, tc_lane=stand_in, lanes={"extruder5": stand_in})
        for lane in lanes:
            lane.extruder_obj = ext
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        assert ext.no_lanes is True

    def test_only_once_and_only_with_the_board_up(self, tmp_path):
        unit, _ = self._unit(tmp_path, {})
        unit.link.connected = False
        with patch.object(afcBoxTurtleUSB, "system_Test") as test:
            unit._claim(gcmd=GCMD)
            assert unit.claimed is False
            unit.link.connected = True
            unit._claim(gcmd=GCMD)
            unit._claim(gcmd=GCMD)
        assert test.call_count == 3

    def test_a_failed_lane_check_shows_the_error_logo(self, tmp_path):
        unit, (a,) = mapped_slot(tmp_path, {})
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=False):
            unit._claim(gcmd=GCMD)
        assert unit.logger.messages == [
            ("raw", "ERROR"),
            ("debug", f"Turtle_1: {a.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("info", "Turtle_1: BoxTurtle AB12 plugged in, its lanes are in AFC")]

    def test_a_lane_with_no_free_tool_gets_none(self, tmp_path):
        unit, (a,) = mapped_slot(tmp_path, {})
        unit.printer._objects["AFC_BridgeBox Chain_1"] = OtherHotSwapUnit(
            {f"T{n}" for n in range(99)})
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        assert a.map == ["NONE"]
        assert unit.logger.messages == [
            ("warning", "lane8 has no T# -- T0-T98 are all held; use SET_MAP"),
            ("raw", "READY"),
            ("debug", f"Turtle_1: {a.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("info", "Turtle_1: BoxTurtle AB12 plugged in, its lanes are in AFC")]

    def test_a_macro_keeps_its_saved_tool(self, tmp_path):
        unit, (a,) = mapped_slot(tmp_path, {"lane8": {"map": "T0"}})
        unit.afc.gcode.ready_gcode_handlers = {"T0": lambda gcmd: None}
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        assert a.map == ["T1"]
        assert unit.logger.messages == [
            ("warning", "lane8: saved T0 is held by a macro -- not restored"),
            ("warning", "lane8 is on T1 now"),
            ("raw", "READY"),
            ("debug", f"Turtle_1: {a.extruder_obj.name} left standalone mode "
                      "(claimed lanes attached)"),
            ("info", "Turtle_1: BoxTurtle AB12 plugged in, its lanes are in AFC")]


def slot_in_afc(tmp_path, lanes=("lane8",)):
    """A hot swap slot whose lanes were just put back in AFC, before their T#s are given."""
    from extras.AFC_BridgeBox import activate_from_pool
    unit, made = hotswap_unit(tmp_path, lanes=lanes, board="AB12")
    unit.link = FakeLink(unit.reactor)
    unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
    for lane in made:
        activate_from_pool(lane)
    unit.logger.messages.clear()
    return unit, made


def waiting_stand_in(unit, tools):
    """An extruder's stand-in lane that took T#s at ready and waits for its own pool lanes."""
    stand_in = MagicMock(map=list(tools), current_map=tools[0], _map=[])
    stand_in.name = "extruder4"
    ext = MagicMock(no_lanes=True, hand_fed=False, tc_lane=stand_in, _lanes_pending=lambda: True)
    stand_in.extruder_obj = ext
    unit.afc.lanes["extruder4"] = stand_in
    for tool in tools:
        unit.afc.tool_cmds[tool] = "extruder4"
    unit.afc.current = None
    return stand_in


def claimed_slot(tmp_path):
    unit, lanes = hotswap_unit(tmp_path, lanes=("lane8", "lane9"), board="AB12",
                               records={"lane8": {"map": "T6"}})
    unit.link = FakeLink(unit.reactor)
    unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
    with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
        unit._claim(gcmd=GCMD)
    for lane in lanes:
        lane.get_status = MagicMock(return_value={"map": lane.map[0], "material": "PLA"})
    unit.link.connected = False
    unit.afc.save_vars.reset_mock()
    return unit, lanes


class TestAfcBoxTurtleUSBRelease:
    pass

    def test_a_tool_the_table_gives_a_lane_off_its_map_goes_too(self, tmp_path):
        unit, (a,) = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12",
                                  records={"lane8": {"map": "T6"}})
        unit.link = FakeLink(unit.reactor)
        unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        unit.afc.tool_cmds["T9"] = "lane8"
        a.get_status = MagicMock(return_value={"map": "T6"})
        unit.link.connected = False
        unit.logger.messages.clear()
        unit._release()
        assert unit.printer.lookup_object("gcode")._commands == {"T6": None, "T9": None}
        assert unit.afc.tool_cmds == {}
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle AB12 unplugged, its lanes are out of AFC; T6, T9 stay "
                     "its own")]

    def test_a_tool_of_another_lane_stays(self, tmp_path):
        unit, (a,) = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12",
                                  records={"lane8": {"map": "T6"}})
        unit.link = FakeLink(unit.reactor)
        unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        unit.afc.tool_cmds["T2"] = "lane1"
        a.get_status = MagicMock(return_value={"map": "T6"})
        unit.link.connected = False
        unit._release()
        assert unit.printer.lookup_object("gcode")._commands == {"T6": None}
        assert unit.afc.tool_cmds == {"T2": "lane1"}
        assert unit.held == {"lane8": {"map": "T6"}}
        assert unit.claimed is False

    def test_no_tools(self, tmp_path):
        unit, (a,) = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12",
                                  records={"lane8": {"map": "NONE"}})
        unit.link = FakeLink(unit.reactor)
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        a.get_status = MagicMock(return_value={"map": "NONE"})
        unit.logger.messages.clear()
        unit._release()
        assert unit.printer.lookup_object("gcode")._commands == {}
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle AB12 unplugged, its lanes are out of AFC")]

    def test_a_lane_with_no_map(self, tmp_path):
        unit, (a,) = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12",
                                  records={"lane8": {"map": "T6"}})
        unit.link = FakeLink(unit.reactor)
        unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        a.map = None
        a.get_status = MagicMock(return_value={"map": "T6"})
        unit.logger.messages.clear()
        unit._release()
        assert unit.printer.lookup_object("gcode")._commands == {"T6": None}
        assert unit.afc.tool_cmds == {}
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle AB12 unplugged, its lanes are out of AFC; T6 stay "
                     "its own")]

    def test_blank_map_entries_are_skipped(self, tmp_path):
        unit, (a,) = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12",
                                  records={"lane8": {"map": "T6"}})
        unit.link = FakeLink(unit.reactor)
        unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        a.map = ["", "T6"]
        a.get_status = MagicMock(return_value={"map": "T6"})
        unit.logger.messages.clear()
        unit._release()
        assert unit.printer.lookup_object("gcode")._commands == {"T6": None}
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle AB12 unplugged, its lanes are out of AFC; T6 stay "
                     "its own")]


class TestAfcBoxTurtleUSBHotswapHeldTools:
    def test_claimed_keeps_none(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path)
        unit.claimed = True
        unit.held = {"lane8": {"map": "T4"}}
        assert unit.hotswap_held_tools() == set()

    def test_every_saved_tool_of_an_unplugged_slot(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path)
        unit.held = {"lane8": {"map": "T4,T5"}, "lane9": {"map": ["T7", "NONE"]},
                     "lane10": {"material": "PLA"}}
        assert unit.hotswap_held_tools() == {"T4", "T5", "T7"}


class TestAfcBoxTurtleUSBReleaseCb:
    def test_waits_while_flashing(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path)
        unit.claimed = True
        unit.link.connected = False
        unit.flash["state"] = "running"
        assert unit._release_cb(200.0) == 200.0 + unit.release_grace
        assert unit.claimed is True

    def test_lanes_go_out_and_keep_their_tools(self, tmp_path):
        unit, (a, b) = claimed_slot(tmp_path)
        gcode = unit.printer.lookup_object("gcode")
        assert unit._release_cb(200.0) == unit.reactor.NEVER
        assert unit.claimed is False and unit.pool is True
        assert unit.lanes == {} and unit.afc.lanes == {} and unit.afc.tool_cmds == {}
        assert gcode._commands == {"T6": None, "T0": None}
        assert a.unassigned is True and a.map == []
        assert unit.held == {"lane8": {"map": "T6", "material": "PLA"},
                             "lane9": {"map": "T0", "material": "PLA"}}
        assert unit.hotswap_held_tools() == {"T6", "T0"}
        unit.afc.save_vars.assert_called_once_with()
        data = {"Turtle_1": {}}
        unit._handle_save_vars(data)
        assert data == {"Turtle_1": unit.held} and data["Turtle_1"] is not unit.held
        assert unit.logger.messages[-1] == (
            "info", "Turtle_1: BoxTurtle AB12 unplugged, its lanes are out of AFC; "
                    "T6, T0 stay its own")

    def test_board_back(self, tmp_path):
        unit, _ = claimed_slot(tmp_path)
        unit.link.connected = True
        assert unit._release_cb(200.0) == unit.reactor.NEVER
        assert unit.claimed is True

    def test_waits_through_a_print(self, tmp_path):
        unit, _ = claimed_slot(tmp_path)
        unit.afc.function.is_printing.return_value = True
        assert unit._release_cb(200.0) == 210.0
        assert unit.claimed is True

    def test_a_loaded_lane_keeps_them_in(self, tmp_path):
        unit, (a, _) = claimed_slot(tmp_path)
        a.tool_loaded = True
        unit.logger.messages.clear()
        assert unit._release_cb(200.0) == 210.0
        assert unit._release_cb(210.0) == 220.0
        assert unit.claimed is True
        assert unit.logger.messages == [
            ("info", "Turtle_1: BoxTurtle unplugged, but lane8 is loaded, so its lanes stay in AFC "
                     "while it is")]
        a.tool_loaded = False
        assert unit._release_cb(220.0) == unit.reactor.NEVER
        assert unit.claimed is False

    def test_comes_back_with_the_same_tools(self, tmp_path):
        unit, (a, b) = claimed_slot(tmp_path)
        unit._release_cb(200.0)
        unit.link.connected = True
        with patch.object(afcBoxTurtleUSB, "system_Test", return_value=True):
            unit._claim(gcmd=GCMD)
        assert (a.map, b.map) == (["T6"], ["T0"])

    def test_an_unclaimed_slot_stops(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        unit._release_told = True
        assert unit.claimed is False
        assert unit._release_cb(200.0) == unit.reactor.NEVER
        assert unit._release_told is False
        assert unit.held == {}


class TestAfcBoxTurtleUSBCmdAfcTurtleForget:
    def test_refused_while_plugged_in(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12")
        unit.link.connected = True
        gcmd = MagicMock()
        gcmd.error = ValueError
        with pytest.raises(ValueError, match="Turtle_1: unplug its BoxTurtle first"):
            unit.cmd_AFC_TURTLE_FORGET(gcmd)
        assert unit.board == "AB12"

    def test_refused_while_its_lanes_are_in(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12",
                               records={"lane8": {"tool_loaded": True}})
        gcmd = MagicMock()
        gcmd.error = ValueError
        with pytest.raises(ValueError, match="its lanes are still in AFC"):
            unit.cmd_AFC_TURTLE_FORGET(gcmd)

    def test_frees_the_slot_and_its_tools(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8", "lane9"), board="AB12",
                               records={"lane8": {"map": "T10"}, "lane9": {"map": "T9"}})
        gcmd = MagicMock()
        unit.cmd_AFC_TURTLE_FORGET(gcmd)
        assert unit.board is None and unit.held == {}
        assert unit.hotswap_held_tools() == set()
        with open(f"{unit.afc.VarFile}.turtle") as f:
            assert json.load(f) == {}
        unit.afc.save_vars.assert_called_once_with()
        gcmd.respond_info.assert_called_once_with(
            "Turtle_1: forgot BoxTurtle AB12; T9, T10 are free now; the next BoxTurtle no unit "
            "knows takes this unit")

    def test_forget_frees_an_unplugged_unit(self, tmp_path):
        unit = plain_unit(tmp_path, board="AB12")
        unit.link.connected = False
        gcmd = MagicMock()
        unit.cmd_AFC_TURTLE_FORGET(gcmd)
        assert unit.board is None
        with open(f"{unit.afc.VarFile}.turtle") as f:
            assert json.load(f) == {}
        gcmd.respond_info.assert_called_once_with(
            "Turtle_1: forgot BoxTurtle AB12; the next BoxTurtle no unit knows takes this unit")

    def test_no_board_and_odd_tool_names(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8", "lane9"),
                               records={"lane8": {"map": "Tx"}, "lane9": {"map": "T3"}})
        assert unit.board is None
        gcmd = MagicMock()
        unit.cmd_AFC_TURTLE_FORGET(gcmd)
        gcmd.respond_info.assert_called_once_with(
            "Turtle_1: forgot BoxTurtle (none); T3, Tx are free now; the next BoxTurtle no unit "
            "knows takes this unit")


class TestPortSerial:
    @pytest.mark.parametrize("port, serial", [
        (port_of("AB12"), "AB12"), ("/dev/ttyACM0", None), (None, None),
        ("/dev/serial/by-id/usb-AFC_BoxTurtle_-if00", None),
        ("/dev/serial/by-id/usb-AFC_BoxTurtle_AB12-if01", None)])
    def test_port_serial(self, port, serial):
        assert proto_mod.port_serial(port) == serial


class TestBoardFile:
    def test_next_to_var_file(self, tmp_path):
        assert proto_mod.board_file(str(tmp_path / "AFC.var")) == str(tmp_path / "AFC.var.turtle")

    def test_expands_home(self):
        assert proto_mod.board_file("~/printer_data/config/AFC/AFC.var") == os.path.expanduser(
            "~/printer_data/config/AFC/AFC.var.turtle")


class TestRestoreLane:
    def _lane(self):
        return SimpleNamespace(spool_id=None, filament_id="", material="", color="",
                               weight=0.0, bed_temp=None, extruder_temp=None, need_purge=False,
                               runout_lane="lane9", loaded_to_hub=False, td1_data={},
                               multi_color=[], color_mode="")

    def test_no_record_changes_nothing(self):
        lane = self._lane()
        before = dict(vars(lane))
        lanes_mod.restore_lane(lane, {}, MagicMock(spoolman=None), gcmd=GCMD)
        assert vars(lane) == before

    def test_a_spoolman_spool_is_looked_up(self):
        lane = self._lane()
        afc = MagicMock(spoolman="http://spoolman")
        lanes_mod.restore_lane(lane, {"spool_id": 7, "filament_id": "GFA00", "material": "PETG"},
                               afc, gcmd=GCMD)
        afc.spool.set_spoolID.assert_called_once_with(lane, 7, save_vars=False, gcmd=GCMD)
        assert (lane.spool_id, lane.filament_id, lane.material) == (7, "GFA00", "")

    def test_spoolman_without_a_spool_restores_the_fields(self):
        lane = self._lane()
        afc = MagicMock(spoolman="http://spoolman")
        lanes_mod.restore_lane(lane, {"material": "PLA"}, afc, gcmd=GCMD)
        afc.spool.set_spoolID.assert_not_called()
        assert lane.material == "PLA" and lane.filament_id == ""

    def test_a_spool_without_spoolman_restores_the_fields(self):
        lane = self._lane()
        afc = MagicMock(spoolman=None)
        lanes_mod.restore_lane(lane, {"spool_id": 7, "material": "ABS", "density": 1.04,
                                "need_purge": True}, afc, gcmd=GCMD)
        afc.spool.set_spoolID.assert_not_called()
        assert (lane.spool_id, lane.material, lane.filament_density) == (7, "ABS", 1.04)
        assert lane.need_purge is True

    @pytest.mark.parametrize("rec, colors, mode", [
        ({"multi_color_hexes": ["FF0000", "00FF00"], "color_mode": "gradient"},
         ["FF0000", "00FF00"], "gradient"),
        ({"multi_color_hexes": None, "color_mode": None}, [], ""),
        ({"color": "#FF0000"}, [], "")])
    def test_the_colors_of_a_multi_color_spool(self, rec, colors, mode):
        lane = self._lane()
        lanes_mod.restore_lane(lane, rec, MagicMock(spoolman=None), gcmd=GCMD)
        assert (lane.multi_color, lane.color_mode) == (colors, mode)

    @pytest.mark.parametrize("value, want", [
        ("", None), ("NONE", None), (215.0, 215.0), ("215", 215.0), (0, 0), ("hot", 0),
        ([1], 0)])
    def test_numbers_are_cleaned_like_prep(self, value, want):
        lane = self._lane()
        lanes_mod.restore_lane(lane, {"extruder_temp": value}, MagicMock(spoolman=None), gcmd=GCMD)
        assert lane.extruder_temp == want
        assert type(lane.extruder_temp) is type(want)

    @pytest.mark.parametrize("value, want", [("NONE", None), ("", None), ("lane2", "lane2")])
    def test_runout_lane(self, value, want):
        lane = self._lane()
        lanes_mod.restore_lane(lane, {"runout_lane": value}, MagicMock(spoolman=None), gcmd=GCMD)
        assert lane.runout_lane == want

    def test_hub_and_td1(self):
        lane = self._lane()
        lanes_mod.restore_lane(lane, {"loaded_to_hub": True, "td1_data": {"td": 1.2}},
                         MagicMock(spoolman=None), gcmd=GCMD)
        assert lane.loaded_to_hub is True and lane.td1_data == {"td": 1.2}
        assert lane.runout_lane == "lane9"


class TestAfcBoxTurtleUSBPool:
    def test_an_unclaimed_slot_is_a_pool(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        assert unit.pool is True
        unit.claimed = True
        assert unit.pool is False

    def test_a_unit_without_hotswap_never_is(self):
        unit = make_unit()
        unit.claimed = False
        assert unit.pool is False


class TestAfcBoxTurtleUSBArriving:
    @staticmethod
    def _slot(tmp_path):
        """:return afcBoxTurtleUSB: a hot swap slot with its board up and its lanes out of AFC"""
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        unit.link = FakeLink(unit.reactor)
        assert (unit.hotswap, unit.link.connected) == (True, True)
        assert (unit.claimed, unit._claiming) == (False, False)
        return unit

    def test_a_slot_with_its_board_up_and_its_lanes_out_is_arriving(self, tmp_path):
        assert self._slot(tmp_path).arriving is True

    def test_it_still_is_while_its_lanes_are_brought_in(self, tmp_path):
        unit = self._slot(tmp_path)
        unit.claimed = True
        unit._claiming = True
        assert unit.arriving is True

    def test_a_slot_whose_lanes_are_in_is_not(self, tmp_path):
        unit = self._slot(tmp_path)
        unit.claimed = True
        assert unit.arriving is False

    def test_a_slot_with_no_board_is_not(self, tmp_path):
        unit = self._slot(tmp_path)
        unit.link.connected = False
        assert unit.arriving is False

    def test_a_unit_without_hotswap_never_is(self):
        unit = make_unit()
        unit.link = FakeLink(unit.reactor)
        unit.claimed = False
        assert unit.hotswap is False
        assert unit.arriving is False


class TestAfcBoxTurtleUSBAllLanes:
    def test_a_slot_has_its_lanes_out_of_afc_too(self, tmp_path):
        unit, (a, b) = hotswap_unit(tmp_path, lanes=("lane8", "lane9"))
        assert unit.lanes == {}
        assert unit.all_lanes() == [a, b]

    def test_a_unit_without_hotswap_has_its_lanes(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.slot_lanes = [MagicMock()]
        assert unit.all_lanes() == [lane]


def slot_up(tmp_path, port, board=None, records=None):
    unit, _ = hotswap_unit(tmp_path, lanes=("lane8",), board=board, records=records)
    unit.link = FakeLink(unit.reactor)
    unit.link.port = port
    assert unit.handle_link_up({"fw": "fw1"}) is True
    return unit


class TestAfcBoxTurtleUSBSavedBoards:
    def _unit(self, tmp_path, text=None):
        unit, _ = hotswap_unit(tmp_path)
        if text is not None:
            with open(f"{unit.afc.VarFile}.turtle", "w") as f:
                f.write(text)
        return unit

    def test_no_file(self, tmp_path):
        assert self._unit(tmp_path)._saved_boards() == {}

    def test_not_json(self, tmp_path):
        assert self._unit(tmp_path, "{")._saved_boards() == {}

    def test_not_a_dict(self, tmp_path):
        assert self._unit(tmp_path, '["AB12"]')._saved_boards() == {}

    def test_only_serials_are_kept(self, tmp_path):
        unit = self._unit(tmp_path, '{"Turtle_1": "AB12", "Turtle_2": 5}')
        assert unit._saved_boards() == {"Turtle_1": "AB12"}


class TestAfcBoxTurtleUSBSaveBoard:
    def test_none_frees_only_this_slot(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, board="AB12")
        hotswap_unit(tmp_path, name="Turtle_2", printer=unit.printer, board="CD34")
        unit._save_board(None)
        assert unit.board is None
        with open(f"{unit.afc.VarFile}.turtle") as f:
            assert json.load(f) == {"Turtle_2": "CD34"}
        assert not os.path.exists(f"{unit.afc.VarFile}.turtle.tmp")

    def test_cannot_save(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path)
        unit.afc.VarFile = str(tmp_path / "gone" / "AFC.var")
        unit.logger.messages.clear()
        unit._save_board("AB12")
        assert unit.board == "AB12"
        path = f"{unit.afc.VarFile}.turtle"
        reason = f"[Errno 2] No such file or directory: '{path}.tmp'"
        assert unit.logger.messages == [
            ("warning", f"Turtle_1: cannot save its BoxTurtle in {path}: {reason}")]


class TestAfcBoxTurtleUSBTurtles:
    def test_every_usb_unit_in_config_order(self, tmp_path):
        one, _ = hotswap_unit(tmp_path)
        two, _ = hotswap_unit(tmp_path, name="Turtle_2", printer=one.printer)
        one.printer._objects["AFC_BoxTurtleUSB Other"] = object()
        assert one._turtles() == [one, two]
        assert two._turtles() == [one, two]

    def test_itself_when_none_is_registered(self):
        unit = make_unit()
        assert unit.printer.lookup_objects("AFC_BoxTurtleUSB") == []
        assert unit._turtles() == [unit]


class TestAfcBoxTurtleUSBTellSpare:
    def test_each_spare_board_is_told_once(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, board="A1")
        ports = [port_of("A1"), "/dev/ttyACM0", port_of("C3"), port_of("C3")]
        unit._tell_spare(unit._turtles(), ports)
        unit._tell_spare(unit._turtles(), ports)
        assert unit.spare_told == {"C3"}
        assert unit.logger.messages == [
            ("warning", "BoxTurtle C3 is plugged in, but every BoxTurtle unit is kept for its own "
                        "board; AFC_TURTLE_FORGET UNIT=<unit> frees an unplugged one (Turtle_1) "
                        "for it")]

    def test_an_unplugged_unit_is_named_for_a_spare_board(self, tmp_path):
        unit = plain_unit(tmp_path, board="A1")
        unit.link.connected = False
        unit.logger.messages.clear()
        unit._tell_spare(unit._turtles(), [port_of("C3")])
        assert unit.logger.messages == [
            ("warning", "BoxTurtle C3 is plugged in, but every BoxTurtle unit is kept for its own "
                        "board; AFC_TURTLE_FORGET UNIT=<unit> frees an unplugged one (Turtle_1) "
                        "for it")]

    def test_only_unplugged_units_kept_for_a_board_are_named(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, board="A1")
        hotswap_unit(tmp_path, name="Turtle_2", printer=unit.printer)
        plugged, _ = hotswap_unit(tmp_path, name="Turtle_3", printer=unit.printer, board="B2")
        plugged.link.connected = True
        unit.logger.messages.clear()
        unit._tell_spare(unit._turtles(), [port_of("C3")])
        assert unit.logger.messages == [
            ("warning", "BoxTurtle C3 is plugged in, but every BoxTurtle unit is kept for its own "
                        "board; AFC_TURTLE_FORGET UNIT=<unit> frees an unplugged one (Turtle_1) "
                        "for it")]


def plain_unit(tmp_path, values=None, board=None):
    unit, _ = hotswap_unit(tmp_path, values=dict({"hotswap": False}, **(values or {})),
                           board=board)
    unit.link = FakeLink(unit.reactor)
    return unit


class TestAfcBoxTurtleUSBKeepsBoard:
    """A unit on serial_port: auto keeps the first board it takes, hot swap or not."""

    @pytest.mark.parametrize("values, keeps", [
        ({}, True),
        ({"serial_uid": "C3"}, False),
        ({"serial_port": "/dev/ttyACM0"}, False),
        ({"hotswap": True}, True),
        ({"hotswap": True, "serial_uid": "C3"}, True),
    ])
    def test_which_units_keep_a_board(self, values, keeps):
        assert make_unit(values).keeps_board is keeps


class TestAfcBoxTurtleUSBClaimCb:
    def test_a_claimed_slot_stops(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path)
        unit.link = FakeLink(unit.reactor)
        unit.claimed = True
        assert unit._claim_cb(5.0) == unit.reactor.NEVER
        assert unit.reactor.callbacks == []

    def test_an_unplugged_board_stops(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path)
        assert unit.claimed is False and unit.link.connected is False
        assert unit._claim_cb(5.0) == unit.reactor.NEVER
        assert unit.reactor.callbacks == []

    def test_the_claim_waits_for_prep(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        unit.link = FakeLink(unit.reactor)
        unit.afc.prep_done = False
        assert unit._claim_cb(5.0) == 6.0
        unit.afc.prep_done = True
        with patch.object(unit, "_claim") as claim:
            assert unit._claim_cb(6.0) == unit.reactor.NEVER
            unit.reactor.run_callbacks()
        claim.assert_called_once_with(gcmd="callback")


def mapped_slot(tmp_path, records):
    unit, lanes = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12", records=records)
    unit.link = FakeLink(unit.reactor)
    unit.afc.function.TcmdAssign.side_effect = tcmd_assign(unit.afc)
    return unit, lanes


class TestAfcBoxTurtleUSBMapLanes:
    def test_saved_tools_come_back_with_their_current_one(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        unit._map_lanes({"lane8": {"map": "T4,T5", "current_map": "T5"}})
        assert (a.map, a.current_map) == (["T4", "T5"], "T5")
        assert unit.afc.tool_cmds == {"T4": "lane8", "T5": "lane8"}
        assert unit.logger.messages == []

    def test_a_current_tool_not_kept_falls_back_to_the_first(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        unit._map_lanes({"lane8": {"map": "T4", "current_map": "T9"}})
        assert (a.map, a.current_map) == (["T4"], "T4")

    def test_a_tool_kept_for_an_unplugged_unit(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        unit.printer._objects["AFC_BridgeBox Chain_1"] = OtherHotSwapUnit({"T4"})
        unit._map_lanes({"lane8": {"map": "T4"}})
        assert (a.map, a.current_map) == (["T0"], "T0")
        assert unit.logger.messages == [
            ("warning", "lane8: saved T4 is held by an unplugged unit -- not restored"),
            ("warning", "lane8 is on T0 now")]

    def test_a_tool_another_lane_has(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        unit.afc.lanes["lane1"] = MagicMock(map=["T4"], _map=[])
        unit.afc.tool_cmds["T4"] = "lane1"
        unit._map_lanes({"lane8": {"map": "T4"}})
        assert a.map == ["T0"]
        assert unit.logger.messages == [
            ("warning", "lane8: saved T4 is held by lane1 -- not restored"),
            ("warning", "lane8 is on T0 now")]

    def test_a_macro_keeps_its_tool_even_with_force_assign(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        unit.afc.gcode.ready_gcode_handlers = {"T4": lambda gcmd: None}
        unit.afc.force_assign_map = True
        unit.afc.function.is_printing.return_value = True
        unit._map_lanes({"lane8": {"map": "T4"}})
        assert a.map == ["T0"]
        assert unit.logger.messages == [
            ("warning", "lane8: saved T4 is held by a macro -- not restored"),
            ("warning", "lane8 is on T0 now")]

    def test_saved_with_no_tool(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        unit._map_lanes({"lane8": {"map": "NONE"}})
        assert a.map == ["NONE"]
        assert unit.afc.tool_cmds == {}
        assert unit.logger.messages == []

    def test_no_record_takes_the_lowest_free_tool_quietly(self, tmp_path):
        unit, (a, b) = slot_in_afc(tmp_path, lanes=("lane8", "lane9"))
        unit._map_lanes({"lane8": {"material": "PLA"}})
        assert (a.map, b.map) == (["T0"], ["T1"])
        assert unit.afc.tool_cmds == {"T0": "lane8", "T1": "lane9"}
        assert unit.logger.messages == []

    def test_no_free_tool(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        unit.printer._objects["AFC_BridgeBox Chain_1"] = OtherHotSwapUnit(
            {f"T{n}" for n in range(99)})
        unit._map_lanes({})
        assert a.map == ["NONE"]
        assert unit.afc.tool_cmds == {}
        assert unit.logger.messages == [
            ("warning", "lane8 has no T# -- T0-T98 are all held; use SET_MAP")]

    def test_a_stand_in_left_without_a_tool_takes_the_next_one(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        stand_in = waiting_stand_in(unit, ["T4"])
        unit._map_lanes({"lane8": {"map": "T4"}})
        assert a.map == ["T4"]
        assert unit.afc.tool_cmds["T4"] == "lane8"
        assert (stand_in.map, stand_in.current_map) == (["T0"], "T0")
        assert unit.afc.tool_cmds["T0"] == "extruder4"
        assert unit.logger.messages == [
            ("debug", "Turtle_1: lane8 takes back its saved T4 from extruder4, which waits for "
                      "its own pool lanes")]

    def test_a_stand_in_with_a_tool_left_keeps_it(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        stand_in = waiting_stand_in(unit, ["T4", "T7"])
        unit._map_lanes({"lane8": {"map": "T4"}})
        assert a.map == ["T4"]
        assert stand_in.map == ["T7"]

    def test_a_stand_in_gets_none_when_every_tool_is_held(self, tmp_path):
        unit, (a,) = slot_in_afc(tmp_path)
        stand_in = waiting_stand_in(unit, ["T4"])
        unit.printer._objects["AFC_BridgeBox Chain_1"] = OtherHotSwapUnit(
            {f"T{n}" for n in range(99) if n != 4})
        unit._map_lanes({"lane8": {"map": "T4"}})
        assert a.map == ["T4"]
        assert stand_in.map == ["NONE"]
        assert unit.afc.tool_cmds == {"T4": "lane8"}


class TestAfcBoxTurtleUSBSetMap:
    def test_assigns_through_afc(self):
        unit = make_unit()
        lane = make_lane(unit)
        lane._map = ["T1"]
        unit.afc.function.TcmdAssign = MagicMock()
        unit._set_map(lane, ["T3"], "T3")
        assert (lane.map, lane._map, lane.current_map) == (["T3"], [], "T3")
        unit.afc.function.TcmdAssign.assert_called_once_with(lane)

    def test_a_tool_already_registered_as_afcs_is_only_recorded(self):
        unit = make_unit()
        lane = make_lane(unit)
        unit.afc.function.TcmdAssign = MagicMock()
        unit.afc.cmd_CHANGE_TOOL = MagicMock()
        unit.afc.gcode.ready_gcode_handlers = {"T3": unit.afc.cmd_CHANGE_TOOL}
        unit.afc.tool_cmds = {}
        unit._set_map(lane, ["T3"], "")
        assert (lane.map, lane._map, lane.current_map) == (["T3"], [], "T3")
        assert unit.afc.tool_cmds == {"T3": "lane8"}
        unit.afc.function.TcmdAssign.assert_not_called()


class TestAfcBoxTurtleUSBHandleSaveVars:
    def test_a_claimed_slot_adds_nothing(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",), board="AB12",
                               records={"lane8": {"map": "T6", "tool_loaded": True}})
        unit.held = {"lane8": {"map": "T6"}}
        data = {}
        unit._handle_save_vars(data)
        assert data == {}

    def test_nothing_held_adds_nothing(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        assert unit.claimed is False and unit.held == {}
        data = {}
        unit._handle_save_vars(data)
        assert data == {}

    def test_save_hook_leaves_live_lanes(self, tmp_path):
        unit, _ = claimed_slot(tmp_path)
        data = {"Turtle_1": {"lane8": {"map": "T6"}}}
        unit._handle_save_vars(data)
        assert data == {"Turtle_1": {"lane8": {"map": "T6"}}}

    def test_held_records_are_added(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        unit.held = {"lane8": {"map": "T6"}}
        data = {"Turtle_1": {}}
        unit._handle_save_vars(data)
        assert data == {"Turtle_1": {"lane8": {"map": "T6"}}}
        assert data["Turtle_1"] is not unit.held

    def test_records_already_there_are_kept(self, tmp_path):
        unit, _ = hotswap_unit(tmp_path, lanes=("lane8",))
        unit.held = {"lane8": {"map": "T6"}}
        data = {"Turtle_1": {"lane8": {"map": "T1"}}}
        unit._handle_save_vars(data)
        assert data == {"Turtle_1": {"lane8": {"map": "T1"}}}
