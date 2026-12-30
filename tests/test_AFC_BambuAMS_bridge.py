"""Unit tests for extras/AFC_BambuAMS_bridge.py."""

from __future__ import annotations

import json
import logging
import logging.handlers
from pathlib import Path
import queue
import socket
import sys
import threading
import time
import types
from typing import Any, Callable, Dict, Iterator, List, Optional, Sequence, Tuple
from unittest.mock import MagicMock, patch

import pytest

from extras import AFC_BambuAMS_bridge as bridge_mod
from extras.AFC_BambuAMS_bridge import (
    _queued_cmd_name,
    _CHMB_STATE_RE,
    _DBG_AMSTIME_RE,
    _RFID_FOREIGN_TAG_RE,
    _SCAN_END_RE,
    _SerialTimeout,
    _STATE_SWITCH_DONE_RE,
    _STEP,
    ask_bridge,
    attach_wifi,
    BambuBridge,
    bridge_candidates,
    FaultGuard,
    LinkKeyError,
    SILENCE_LOG_S,
    parse_bridge_line,
    probe_bridge,
    store_link_key,
    TcpPort,
    split_tcp_key,
    usb_port,
    WifiLink,
)
from tests.bambu_helpers import (
    BambuLogger,
    bridge_sent,
    FakeReactor,
    FakeSerial,
    FakeSocket,
    fault_lines,
    LogLine,
    make_bambu_bridge,
    make_bambu_unit,
    make_printer,
    make_tcp_port,
    patch_module_time,
    unstarted_bridge_threads,
)


@pytest.fixture
def bambu_bridge(monkeypatch: pytest.MonkeyPatch) -> BambuBridge:
    """:return BambuBridge: a connected bridge from make_bambu_bridge"""
    return make_bambu_bridge(monkeypatch)


def feed_amsdbg(bridge: BambuBridge, text: str, addr: int = 0x0700, unit: int = -1) -> None:
    """Hand the bridge one narration frame, as the reader thread does; unit -1 is tied to none."""
    bridge.handle_line(json.dumps({"evt": "amsdbg", "addr": addr, "unit": unit, "text": text}))


def ams_echo(text: str) -> LogLine:
    """
    :param text: a narration line
    :return LogLine: the line handle_line writes to AFC.log for it
    """
    return ("debug", f"AMS: {text}")


def clocked_tcp_socket(monkeypatch: pytest.MonkeyPatch,
                       script: Sequence[bytes] = (),
                       sock_cls: type = FakeSocket) -> FakeSocket:
    """A fake socket whose empty reads advance the clock the bridge module reads."""
    reactor = FakeReactor()
    patch_module_time(monkeypatch, reactor)
    return sock_cls(script, clock=reactor)


def tcp_port_on(sock: FakeSocket, *, key: Optional[str] = None,
                write_timeout: float = 0.5) -> TcpPort:
    """A TcpPort through its real ``__init__``, connected to ``sock``."""
    def _connect(address: Tuple[str, int],
                 timeout: Optional[float] = None) -> FakeSocket:
        """:return FakeSocket: ``sock``, whatever the address"""
        return sock

    with patch.object(bridge_mod.socket, "create_connection", _connect):
        return TcpPort("test", 8888, timeout=0.1, write_timeout=write_timeout,
                       connect_timeout=0.5, key=key)


class StalledTcpSocket(FakeSocket):
    """A socket the far end never drains: every send times out."""

    def send(self, data: bytes) -> int:
        """Let 0.1 s pass on the clock, then time out."""
        if self.clock is not None:
            self.clock.advance(0.1)
        raise socket.timeout()


class LoopbackBoard:
    """The board's end of a real loopback TCP link, on a port the OS picks."""

    def __init__(self) -> None:
        """Listen on 127.0.0.1."""
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(1)
        self.server.settimeout(5.0)
        self.port: int = self.server.getsockname()[1]
        self.conn: Optional[socket.socket] = None

    def connect(self, write_timeout: float = 0.5) -> TcpPort:
        """Open a keyless TcpPort to this board and accept it."""
        port = TcpPort("127.0.0.1", self.port, timeout=0.05,
                       write_timeout=write_timeout)
        self.conn, _peer = self.server.accept()
        return port

    @staticmethod
    def fill(port: TcpPort) -> _SerialTimeout:
        """Write until the kernel's buffers are full and a write times out."""
        deadline = time.monotonic() + 10.0
        with pytest.raises(_SerialTimeout) as exc:
            while time.monotonic() < deadline:
                port.write(b"x" * 65536)
        return exc.value

    def close(self) -> None:
        """Close the accepted connection and the listener."""
        for sock in (self.conn, self.server):
            if sock is not None:
                sock.close()


@pytest.fixture
def loopback_board() -> Iterator[LoopbackBoard]:
    """:return LoopbackBoard: a listening board end, closed afterwards"""
    board = LoopbackBoard()
    yield board
    board.close()


#: What handle_line logs when the first status frame of a connection asks the bridge who it is.
REQUEST_INFO_LOG: LogLine = ("debug",
                             'BridgeBox: request_info -> sent {"cmd":"info"}')


class TestQueuedCmdName:
    def test_the_command_of_a_queued_line(self):
        assert _queued_cmd_name(b'{"cmd": "assist", "slot": 0}\n') == "assist"

    def test_a_non_text_command_is_named_as_text(self):
        assert _queued_cmd_name(b'{"cmd":7}') == "7"


class TestParseBridgeLine:
    def test_valid_object(self):
        assert parse_bridge_line('{"evt":"info","fw":"0.1.0"}') == {
            "evt": "info", "fw": "0.1.0"}

    def test_blank_is_none(self):
        assert parse_bridge_line("   ") is None
        assert parse_bridge_line("") is None

    def test_invalid_json_is_none(self):
        assert parse_bridge_line("{not json") is None

    def test_non_object_is_none(self):
        assert parse_bridge_line("[1,2,3]") is None
        assert parse_bridge_line('"a string"') is None

    def test_a_tx_line_parses_as_a_capture_line(self):
        # Every field the capture tooling reads off a sniff line survives.
        line = ('{"evt":"tx","us":10322878545,"n":13,'
                '"hex":"3DC50DF10400077F03000211BC"}\r\n')
        assert parse_bridge_line(line) == {
            "evt": "tx", "us": 10322878545, "n": 13,
            "hex": "3DC50DF10400077F03000211BC"}

    def test_the_length_field_is_the_REAL_length(self):
        # The ring keeps at most 32 bytes but records the true length, so a parsed line still says
        # "44 bytes, 32 kept".
        kept = "AB" * 32
        obj = parse_bridge_line(f'{{"evt":"tx","us":1,"n":44,"hex":"{kept}"}}')
        assert obj == {"evt": "tx", "us": 1, "n": 44, "hex": kept}
        assert len(bytes.fromhex(obj["hex"])) == 32


class TestRoutineInfo:
    def test_routine_info_is_a_console_line_with_debug_on(self):
        logger = BambuLogger()
        bridge_mod.routine_info(logger, "step")
        assert logger.messages == [("info", "step")]

    def test_routine_info_goes_to_afc_log_with_debug_off(self):
        logger = BambuLogger()
        logger.print_debug_console = False
        bridge_mod.routine_info(logger, "step")
        assert logger.messages == [("debug", "step")]


class _Guarded(FaultGuard):
    """An owner of a FaultGuard."""

    def __init__(self) -> None:
        self.name = "chain1"
        self.logger = BambuLogger()
        self._faults: Dict[str, str] = {}


class TestFaultGuardGuarded:
    def test_a_step_gets_its_arguments_and_its_answer_is_passed_on(self):
        owner = _Guarded()
        assert owner._guarded("adding", lambda a, b: a + b, 2, 3) == 5
        assert owner.logger.messages == []

    def test_a_fault_is_logged_and_the_next_step_runs(self):
        owner = _Guarded()
        assert owner._guarded("dividing", divmod, 1, 0) is None
        assert owner._guarded("dividing", divmod, 7, 2) == (3, 1)
        assert [kind for kind, _line in owner.logger.messages] == ["warning", "debug"]


class TestFaultGuardLogFault:
    @staticmethod
    def _fail(owner: _Guarded, what: str, text: str) -> None:
        """Log a RuntimeError with ``text`` as a fault of ``what``."""
        try:
            raise RuntimeError(text)
        except RuntimeError as e:
            owner._log_fault(what, e)

    def test_a_fault_is_logged_once_while_it_stays_the_same(self):
        owner = _Guarded()
        for what, text in (("one", "a"), ("one", "a"), ("two", "a"), ("one", "b"), ("one", "a")):
            self._fail(owner, what, text)
        faults = ["chain1: one failed (RuntimeError: a)", "chain1: two failed (RuntimeError: a)",
                  "chain1: one failed (RuntimeError: b)", "chain1: one failed (RuntimeError: a)"]
        assert owner.logger.messages == [line for fault in faults for line in fault_lines(fault)]
        assert [line for line, _trace in owner.logger.tracebacks] == faults
        assert "RuntimeError: a" in owner.logger.tracebacks[0][1]


class TestStep:
    @pytest.mark.parametrize("line", [
        "[AMS_RFID] STEP4,read success",
        "[AMS_RFID]STEP:read success",
        "[AMS_DEV] STEP:read success",
        "[AMS_DEV]STEP2: read success",
        "[AMS_SWITCH] STEP: read success",
    ])
    def test_step_helper_tolerates_every_punctuation_seen(self, line):
        match = _STEP("read success").search(line)
        assert match is not None
        assert match.group(0) == line

    def test_step_helper_does_not_match_a_different_event(self):
        rx = _STEP("read success")
        assert rx.search("[AMS_DEV] STEP:odom search, odo 1.856") is None
        assert rx.search("[AMS_RFID] STEP3,search 1 card") is None


class TestSplitTcpKey:
    @pytest.mark.parametrize("raw", [None, "", "   "])
    def test_nothing_set_is_no_key_and_no_store(self, raw):
        assert split_tcp_key(raw) == (None, False)

    def test_a_plain_key_is_used_as_is(self):
        assert split_tcp_key("3f9a0c71d2e84b6a") == ("3f9a0c71d2e84b6a", False)

    def test_a_trailing_store_flag_is_split_off(self):
        assert split_tcp_key("3f9a0c71d2e84b6a -store") == (
            "3f9a0c71d2e84b6a", True)

    def test_extra_spacing_around_the_flag_is_tolerated(self):
        assert split_tcp_key("  abc123   -store  ") == ("abc123", True)

    def test_the_flag_alone_is_no_key(self):
        # Nothing to store: the link stays as if no key were set.
        assert split_tcp_key("-store") == (None, True)

    def test_store_only_counts_as_the_last_word(self):
        assert split_tcp_key("-store abc123") == ("-store abc123", False)


class TestTcpPortParse:
    @pytest.mark.parametrize("spec, want", [
        ("tcp://192.168.1.50:8888", ("192.168.1.50", 8888)),
        ("TCP://bridgebox.local:9000", ("bridgebox.local", 9000)),
        ("tcp://192.168.1.50", ("192.168.1.50", 8888)),
        ("tcp://192.168.1.50:8888/", ("192.168.1.50", 8888)),
        ("192.168.1.50:8888", ("192.168.1.50", 8888)),
        ("tcp://[fe80::1]:8888", ("fe80::1", 8888)),
        ("tcp://[fe80::1]", ("fe80::1", 8888)),
        ("tcp://fe80::1:2:3", ("fe80::1:2:3", 8888)),
    ])
    def test_parse_accepts_the_forms_people_will_write(self, spec, want):
        assert TcpPort.parse(spec) == want

    @pytest.mark.parametrize("spec, message", [
        ("tcp://", "no host in bridge address 'tcp://'"),
        ("tcp://:8888", "no host in bridge address 'tcp://:8888'"),
        ("tcp://host:nope", "bad port in bridge address 'tcp://host:nope'"),
    ])
    def test_parse_rejects_nonsense(self, spec, message):
        with pytest.raises(ValueError) as exc:
            TcpPort.parse(spec)
        assert str(exc.value) == message


class TestTcpPortInit:
    def test_connect_failure_raises_so_the_reader_backs_off(self):
        # The reader's reconnect loop relies on the factory raising while the bridge is absent.
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.bind(("127.0.0.1", 0))
        host, port = srv.getsockname()
        srv.close()
        with pytest.raises(OSError):
            TcpPort(host, port, connect_timeout=1.0)

    def test_the_socket_is_set_up_for_the_bridge(self, monkeypatch):
        port = make_tcp_port(monkeypatch=monkeypatch)
        assert port.name == "tcp://test:8888"
        assert (port._timeout, port._write_timeout) == (0.1, 0.5)
        # The handshake's own 0.2 s poll is put back to the read timeout.
        assert port._sock.timeout == 0.1
        assert port._sock.options == [
            (socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1),
            (socket.IPPROTO_TCP, socket.TCP_NODELAY, 1),
            (socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, 20),
            (socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 5),
            (socket.IPPROTO_TCP, socket.TCP_KEEPCNT, 3)]
        assert port._pushback == b""


class TestTcpPortAuthenticate:
    NONCE = "000102030405060708090a0b0c0d0e0f"
    OTHER_NONCE = "0f0e0d0c0b0a09080706050403020100"
    OK = b'{"evt":"auth","ok":1}\n'

    @staticmethod
    def _challenge(nonce: str) -> bytes:
        """:return bytes: the board's challenge line for ``nonce``"""
        return f'{{"evt":"auth","nonce":"{nonce}"}}\n'.encode()

    # Known answers: HMAC-SHA512 of the nonce bytes, first 32 bytes in hex, computed outside Python
    # with openssl dgst -sha512 -mac HMAC.
    ANSWER_HUNTER2 = (b'{"cmd":"auth","mac":"8a61ee1259a6fa07c57a5c98107858ef'
                      b'609ba3bbd3fb2513f93c17299b222a0f"}\n')
    ANSWER_WRONG = (b'{"cmd":"auth","mac":"c914d5412fdb8db3adad0a830b9d1d80'
                    b'8715953b2959969d5edc017f39170e97"}\n')
    ANSWER_K = (b'{"cmd":"auth","mac":"1f8fe778e9b9e5f27dceddaea1537818'
                b'33f20d9786a215889b97812e1ced7aca"}\n')
    ANSWER_K_OTHER = (b'{"cmd":"auth","mac":"9f54865a90f40521b1d8f377d5482afd'
                      b'b724c871b6947b869c66b131057efccc"}\n')

    def test_a_correct_key_authenticates(self, monkeypatch):
        port = make_tcp_port([self._challenge(self.NONCE), self.OK],
                             key="hunter2", monkeypatch=monkeypatch)
        assert port._sock.sent == self.ANSWER_HUNTER2
        assert port._sock.timeout == 0.1
        assert port._pushback == b""

    def test_THE_POINT_a_wrong_key_is_refused(self, monkeypatch):
        # A LinkKeyError, so a WiFi link can tell a key mismatch from a board that is not there.
        sock = clocked_tcp_socket(monkeypatch, [
            self._challenge(self.NONCE), b'{"evt":"auth","ok":0}\n'])
        with pytest.raises(LinkKeyError) as exc:
            tcp_port_on(sock, key="wrong")
        assert str(exc.value) == "tcp://test:8888: the BridgeBox rejected the link key"
        assert sock.sent == self.ANSWER_WRONG
        assert sock.timeout == 0.1

    def test_a_keyed_board_with_no_configured_key_is_an_error(self, monkeypatch):
        # Fails loudly rather than hanging on a link that never comes up.
        sock = clocked_tcp_socket(monkeypatch, [self._challenge(self.NONCE)])
        with pytest.raises(LinkKeyError) as exc:
            tcp_port_on(sock)
        assert str(exc.value) == (
            "tcp://test:8888: the BridgeBox asked for a link key and none is configured -- set "
            "tcp_key to match the board")
        assert sock.sent == b""

    def test_an_open_board_still_works_with_no_key(self, monkeypatch):
        # Silence means an unkeyed board.
        reactor = FakeReactor()
        port = make_tcp_port(key=None, monkeypatch=monkeypatch, reactor=reactor)
        assert port._sock.sent == b""
        assert reactor.now == pytest.approx(100.2)

    def test_an_open_board_works_even_when_a_key_IS_configured(self, monkeypatch):
        # Config updated before the board is keyed.
        reactor = FakeReactor()
        port = make_tcp_port(key="hunter2", monkeypatch=monkeypatch,
                             reactor=reactor)
        assert port._sock.sent == b""
        assert reactor.now == pytest.approx(102.0)
        assert port._pushback == b""

    def test_answering_a_challenge_marks_the_port_challenged(self, monkeypatch):
        # The board holds this key: -store has nothing to write on this link.
        port = make_tcp_port([self._challenge(self.NONCE), self.OK],
                             key="hunter2", monkeypatch=monkeypatch)
        assert port.challenged is True

    def test_an_open_board_leaves_the_port_unchallenged(self, monkeypatch):
        port = make_tcp_port(key="hunter2", monkeypatch=monkeypatch)
        assert port.challenged is False

    def test_the_key_itself_never_goes_on_the_wire(self, monkeypatch):
        port = make_tcp_port([self._challenge(self.NONCE), self.OK],
                             key="hunter2", monkeypatch=monkeypatch)
        assert b"hunter2" not in port._sock.sent
        assert port._sock.sent == self.ANSWER_HUNTER2

    def test_a_closed_socket_mid_handshake_raises(self, monkeypatch):
        sock = clocked_tcp_socket(monkeypatch, [b""])
        with pytest.raises(OSError) as exc:
            tcp_port_on(sock, key="hunter2")
        assert str(exc.value) == "tcp://test:8888: closed during authentication"
        assert sock.sent == b""

    def test_a_close_while_waiting_for_the_verdict_raises(self, monkeypatch):
        sock = clocked_tcp_socket(monkeypatch, [self._challenge(self.NONCE), b""])
        with pytest.raises(OSError) as exc:
            tcp_port_on(sock, key="hunter2")
        assert str(exc.value) == "tcp://test:8888: closed during authentication"
        assert sock.sent == self.ANSWER_HUNTER2

    def test_a_frame_arriving_instead_of_a_challenge_is_not_eaten(self, monkeypatch):
        # An open board already talking: what the handshake over-read must come back out of read().
        frame = b'{"evt":"status","online":true}\n'
        port = make_tcp_port([frame], key="hunter2", monkeypatch=monkeypatch)
        assert port._sock.sent == b""
        assert port._pushback == frame
        assert port.read(4096) == frame
        assert port._pushback == b""

    @pytest.mark.parametrize("frame", [
        b'{"evt":"auth","ok":1}\n',
        f'{{"evt":"hello","nonce":"{NONCE}"}}\n'.encode(),
    ], ids=["auth without a nonce", "a nonce without auth"])
    def test_a_challenge_needs_both_auth_and_a_nonce(self, monkeypatch, frame):
        # Either word alone is a frame, not a challenge: nothing is answered.
        port = make_tcp_port([frame], key="hunter2", monkeypatch=monkeypatch)
        assert port._sock.sent == b""
        assert port._pushback == frame
        assert port.read(4096) == frame

    def test_the_response_is_bound_to_THIS_nonce(self, monkeypatch):
        # Replay protection.
        first = make_tcp_port([self._challenge(self.NONCE), self.OK],
                              key="k", monkeypatch=monkeypatch)
        second = make_tcp_port([self._challenge(self.OTHER_NONCE), self.OK],
                               key="k", monkeypatch=monkeypatch)
        assert first._sock.sent == self.ANSWER_K
        assert second._sock.sent == self.ANSWER_K_OTHER
        assert first._sock.sent != second._sock.sent

    def test_a_slow_reply_to_the_answer_is_waited_for(self, monkeypatch):
        class SlowReplySocket(FakeSocket):
            """Answers the challenge, then times out once before the verdict."""

            def __init__(self, script: Sequence[bytes], clock: FakeReactor) -> None:
                super().__init__(script, clock=clock)
                self.stalls = 1

            def recv(self, size: int) -> bytes:
                if (self.sent
                    and self.stalls):
                    self.stalls -= 1
                    self.clock.advance(self.timeout or 0.0)
                    raise socket.timeout()
                return super().recv(size)

        sock = clocked_tcp_socket(monkeypatch, [self._challenge(self.NONCE), self.OK],
                                  sock_cls=SlowReplySocket)
        port = tcp_port_on(sock, key="hunter2")
        assert sock.stalls == 0
        assert port.challenged is True
        assert sock.sent == self.ANSWER_HUNTER2


class TestTcpPortRead:
    def test_read_returns_what_was_sent(self, monkeypatch):
        port = make_tcp_port(monkeypatch=monkeypatch)
        port._sock.inbox.append(b'{"evt":"ack"}\n')
        assert port.read(64) == b'{"evt":"ack"}\n'
        assert port._sock.inbox == []

    def test_read_returns_empty_on_timeout_not_an_error(self, monkeypatch):
        # A bridge with nothing to say must not look like a broken one.
        reactor = FakeReactor()
        port = make_tcp_port(monkeypatch=monkeypatch, reactor=reactor)
        assert reactor.now == pytest.approx(100.2)
        assert port.read(64) == b""
        assert reactor.now == pytest.approx(100.3)

    def test_read_raises_at_end_of_stream(self, monkeypatch):
        # The reconnect trigger: b"" here would spin the reader on a dead bridge.
        port = make_tcp_port(monkeypatch=monkeypatch)
        port._sock.inbox.append(b"")
        with pytest.raises(OSError) as exc:
            port.read(64)
        assert str(exc.value) == "tcp://test:8888: the BridgeBox closed the connection"

    def test_read_raises_at_a_real_end_of_stream(self, loopback_board):
        # The kernel's own end of stream, after the board closes its end.
        port = loopback_board.connect()
        loopback_board.conn.close()
        deadline = time.monotonic() + 3.0
        with pytest.raises(OSError) as exc:
            while time.monotonic() < deadline:
                port.read(64)
        assert str(exc.value) == (
            f"tcp://127.0.0.1:{loopback_board.port}: the BridgeBox closed the connection")
        port.close()


class TestTcpPortWrite:
    class _ZeroSendSocket(FakeSocket):
        """A socket that reports sending nothing: the far end is gone."""

        def send(self, data: bytes) -> int:
            """:return int: 0, no bytes taken"""
            return 0

    def test_write_delivers_whole_lines(self, monkeypatch):
        port = make_tcp_port(monkeypatch=monkeypatch)
        assert port.write(b'{"cmd":"prime","slot":2}\n') == 25
        assert port._sock.sent == b'{"cmd":"prime","slot":2}\n'

    def test_write_raises_serial_timeout_when_the_far_end_stops_reading(
            self, monkeypatch):
        # The same exception a stalled Pico raises, so the writer reads it as "busy", not as a
        # broken link.
        sock = clocked_tcp_socket(monkeypatch, sock_cls=StalledTcpSocket)
        port = tcp_port_on(sock, write_timeout=0.2)
        with pytest.raises(_SerialTimeout) as exc:
            port.write(b"x" * 64)
        assert str(exc.value) == "tcp://test:8888: Write timeout"
        assert sock.sent == b""

    def test_a_real_far_end_that_stops_reading_times_the_write_out(
            self, loopback_board):
        # Accepted and never read from.
        port = loopback_board.connect(write_timeout=0.2)
        exc = loopback_board.fill(port)
        assert str(exc) == f"tcp://127.0.0.1:{loopback_board.port}: Write timeout"
        port.close()

    def test_a_send_of_nothing_is_a_closed_connection(self, monkeypatch):
        sock = clocked_tcp_socket(monkeypatch, sock_cls=self._ZeroSendSocket)
        port = tcp_port_on(sock)
        with pytest.raises(OSError) as exc:
            port.write(b"x")
        assert str(exc.value) == "tcp://test:8888: the BridgeBox closed the connection"


class TestTcpPortClose:
    def test_close_is_idempotent(self, monkeypatch):
        port = make_tcp_port(monkeypatch=monkeypatch)
        port.close()
        port.close()
        assert port._sock.closed is True

    def test_closing_a_real_socket_twice_is_idempotent(self, loopback_board):
        port = loopback_board.connect()
        port.close()
        port.close()
        assert port._sock.fileno() == -1
        # The board sees the link end.
        loopback_board.conn.settimeout(3.0)
        assert loopback_board.conn.recv(16) == b""


class TestBambuBridgeInit:
    def test_a_freshly_constructed_bridge_has_a_name(self, monkeypatch):
        # Narration renders "<name>: ...".
        reactor = FakeReactor()
        patch_module_time(monkeypatch, reactor)
        bridge = BambuBridge(FakeSerial, reactor, BambuLogger())
        assert bridge.name == "bridge"
        assert bridge.logger.messages == []

    def test_the_constructor_runs_and_seeds_its_records(self, monkeypatch):
        reactor = FakeReactor(now=250.0)
        patch_module_time(monkeypatch, reactor)
        logger = BambuLogger()
        bridge = BambuBridge(FakeSerial, reactor, logger)
        assert (bridge.reactor, bridge.logger) == (reactor, logger)
        assert (bridge._serial, bridge._thread, bridge._wthread) == (None, None, None)
        assert bridge._run is False
        # Stamped "never connected" at construction, on module time.
        assert bridge._down_t == 250.0
        assert bridge.down_since() == 250.0
        assert bridge.last_finish(0) == (0, False, "")
        assert bridge.last_fault(0) == (0, "", 0.0)
        assert bridge.last_err_code(0) == (None, 0.0)
        assert bridge.latest_status() is None
        assert bridge._wq.qsize() == 0
        assert logger.messages == []

    def test_a_new_bridge_is_not_held(self, monkeypatch):
        reactor = FakeReactor()
        patch_module_time(monkeypatch, reactor)
        bridge = BambuBridge(FakeSerial, reactor, BambuLogger())
        assert bridge._held_until == 0.0
        assert bridge.held() is False
        assert bridge.logger.messages == []


class TestBambuBridgeAddListener:
    def test_a_callback_is_added_once(self, bambu_bridge):
        def cb(frame: dict) -> None:
            """A status listener."""
        bambu_bridge.add_listener(cb)
        bambu_bridge.add_listener(cb)
        assert bambu_bridge._listeners == [cb]


class TestBambuBridgeRemoveListener:
    def test_an_added_callback_is_removed(self, bambu_bridge):
        def cb(frame: dict) -> None:
            """A status listener."""
        bambu_bridge.add_listener(cb)
        bambu_bridge.remove_listener(cb)
        assert bambu_bridge._listeners == []

    def test_one_never_added_is_ignored(self, bambu_bridge):
        def cb(frame: dict) -> None:
            """A status listener."""

        def other(frame: dict) -> None:
            """Another one, never added."""
        bambu_bridge.add_listener(cb)
        bambu_bridge.remove_listener(other)
        assert bambu_bridge._listeners == [cb]


class TestBambuBridgeConsumeReboot:
    def test_no_restart_heard(self, bambu_bridge):
        assert bambu_bridge.consume_reboot() is False
        assert bambu_bridge._fw_rebooted is False

    def test_a_restart_is_taken_once(self, bambu_bridge):
        bambu_bridge._fw_rebooted = True
        assert bambu_bridge.consume_reboot() is True
        assert bambu_bridge._fw_rebooted is False
        assert bambu_bridge.consume_reboot() is False


class TestBambuBridgeReplayReconnectListeners:
    def test_each_callback_runs_again_on_the_reactor(self, monkeypatch):
        reactor = FakeReactor()
        bridge = make_bambu_bridge(monkeypatch, reactor=reactor)
        ran: List[str] = []
        bridge.add_reconnect_listener(lambda: ran.append("a"))
        bridge.add_reconnect_listener(lambda: ran.append("b"))
        bridge.replay_reconnect_listeners()
        assert ran == []
        assert len(reactor.async_callbacks) == 2
        for callback in reactor.async_callbacks:
            callback(reactor.now)
        assert ran == ["a", "b"]


class TestBambuBridgeAddReconnectListener:
    def test_a_callback_is_added_once(self, bambu_bridge):
        def cb() -> None:
            """A reconnect listener."""
        bambu_bridge.add_reconnect_listener(cb)
        bambu_bridge.add_reconnect_listener(cb)
        assert bambu_bridge._reconnect_cbs == [cb]


class TestBambuBridgeRemoveReconnectListener:
    def test_an_added_callback_is_removed(self, bambu_bridge):
        def cb() -> None:
            """A reconnect listener."""
        bambu_bridge.add_reconnect_listener(cb)
        bambu_bridge.remove_reconnect_listener(cb)
        assert bambu_bridge._reconnect_cbs == []

    def test_one_never_added_is_ignored(self, bambu_bridge):
        def cb() -> None:
            """A reconnect listener."""

        def other() -> None:
            """Another one, never added."""
        bambu_bridge.add_reconnect_listener(cb)
        bambu_bridge.remove_reconnect_listener(other)
        assert bambu_bridge._reconnect_cbs == [cb]


class TestBambuBridgeRequestInfo:
    def test_sends_the_info_command(self, bambu_bridge):
        bambu_bridge.request_info()
        assert bridge_sent(bambu_bridge) == [{"cmd": "info"}]
        assert bambu_bridge.logger.messages == [
            ("debug", 'BridgeBox: request_info -> sent {"cmd":"info"}')]


class TestBambuBridgeStart:
    class _TimedPort:
        """A serial port the reader blocks on: queued chunks, else a short wait."""

        def __init__(self, chunks: Sequence[bytes] = ()) -> None:
            """:param chunks: what reads hand back, in order"""
            self.chunks: List[bytes] = list(chunks)
            self.written: List[bytes] = []
            self.closed = False
            self.fail_read: Optional[BaseException] = None

        def read(self, size: int = 1) -> bytes:
            """:return bytes: the next chunk, or b"" after a 10 ms wait"""
            if self.fail_read is not None:
                raise self.fail_read
            if self.chunks:
                return self.chunks.pop(0)
            time.sleep(0.01)
            return b""

        def write(self, data: bytes) -> int:
            """:return int: bytes written"""
            self.written.append(bytes(data))
            return len(data)

        def close(self) -> None:
            """Mark the port closed."""
            self.closed = True

    @staticmethod
    def _stop(bridge: BambuBridge) -> None:
        """Stop both threads and wait for them to leave their loops."""
        bridge._run = False
        bridge.stop()
        for thread in (bridge._thread, bridge._wthread):
            if thread is not None:
                thread.join(timeout=5.0)

    @staticmethod
    def _wait_for(check: Callable[[], bool], seconds: float = 5.0) -> bool:
        """:return bool: whether ``check`` came true within ``seconds``"""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if check():
                return True
            time.sleep(0.01)
        return check()

    def test_bridge_runs_end_to_end_over_tcp(self):
        # Real threads on a loopback TcpPort.
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.bind(("127.0.0.1", 0))
        srv.listen(1)
        srv.settimeout(5.0)
        host, port = srv.getsockname()
        logger = BambuLogger()
        bridge = BambuBridge(lambda: TcpPort(host, port, timeout=0.05),
                             FakeReactor(), logger)
        conn = None
        try:
            bridge.start()
            assert bridge.is_connected() is True
            assert bridge.down_since() is None
            assert bridge._thread.is_alive() and bridge._wthread.is_alive()
            conn, _peer = srv.accept()
            conn.settimeout(5.0)
            bridge.send({"cmd": "status"})
            got = b""
            while b"\n" not in got:
                got += conn.recv(256)
            assert got == b'{"cmd": "status"}\n'
            conn.sendall(b"rp2040 boot banner\n")
            conn.sendall(b'{"evt":"ack","cmd":"stat')
            time.sleep(0.1)
            conn.sendall(b'us","slot":-1}\n')
            assert self._wait_for(lambda: bool(logger.messages))
            assert logger.messages == [
                ("debug", "BridgeBox: bridge ack status (slot -1)")]
            assert logger.file_only == []
        finally:
            self._stop(bridge)
            for sock in (conn, srv):
                if sock is not None:
                    sock.close()

    @staticmethod
    def _gone() -> Any:
        """:raises OSError: the port is not there"""
        error_str = "no such port"
        raise OSError(error_str)

    def test_a_failed_first_connect_is_retried_by_the_reader(self, monkeypatch):
        reactor = FakeReactor()
        patch_module_time(monkeypatch, reactor)
        port = self._TimedPort([b'{"evt":"ack","cmd":"late","slot":0}\n'])
        outcomes: List[Any] = [OSError("no bridge yet"),
                               OSError("no bridge yet"), port]

        def factory() -> Any:
            """:return Any: the next scripted port, or raise the next error"""
            nxt = outcomes.pop(0)
            if isinstance(nxt, BaseException):
                raise nxt
            return nxt

        logger = BambuLogger()
        bridge = BambuBridge(factory, reactor, logger)
        try:
            bridge.start(may_be_late=True)
            assert self._wait_for(lambda: len(logger.messages) == 3)
            # start's own attempt, the reader's failed one, then its success.
            assert outcomes == []
            assert bridge._serial is port
            # One failed reader attempt, then its 0.5 s backoff on the clock.
            assert reactor.now == pytest.approx(100.5)
            assert logger.messages == [
                ("info", "BridgeBox: the BridgeBox is not there yet (no bridge yet). It connects "
                         "by itself once it is plugged in and has power."),
                ("debug", "BridgeBox: bridge reconnected"),
                ("debug", "BridgeBox: bridge ack late (slot 0)")]
        finally:
            self._stop(bridge)

    def test_a_missing_usb_port_is_warned_of_and_looked_for(self, monkeypatch):
        unstarted_bridge_threads(monkeypatch)
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge._serial_factory = self._gone
        bridge.start()
        assert bridge._serial is None
        assert bridge._run is True
        assert (bridge._thread.started, bridge._wthread.started) == (True, True)
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: the BridgeBox is not there yet (no such port). It connects by "
                        "itself once it is plugged in and has power.")]

    def test_a_successful_start_clears_the_never_connected_stamp(self, monkeypatch):
        # _down_t is stamped at construction.
        reactor = FakeReactor()
        patch_module_time(monkeypatch, reactor)
        port = self._TimedPort()
        release = threading.Event()
        calls: List[int] = []

        def factory() -> Any:
            """:return Any: the port once; later calls wait, then fail"""
            calls.append(1)
            if len(calls) == 1:
                return port
            release.wait(timeout=5.0)
            error_str = "bridge gone"
            raise OSError(error_str)

        logger = BambuLogger()
        bridge = BambuBridge(factory, reactor, logger)
        assert bridge._down_t == 100.0
        reactor.advance(200.0)
        try:
            bridge.start()
            assert bridge._down_t is None
            assert bridge.down_since() is None
            assert bridge._connected_t == 300.0
            reactor.advance(10.0)
            port.fail_read = OSError("bridge closed the connection")
            # Close is the last thing _drop_port does: the stamp is set by then.
            assert self._wait_for(lambda: port.closed)
            assert bridge.is_connected() is False
            assert bridge.down_since() == 310.0
            assert logger.messages == [
                ("warning", "BridgeBox: read failed: bridge closed the connection; reconnecting"),
                ("debug", "BridgeBox: read")]
        finally:
            release.set()
            self._stop(bridge)

    def test_a_wifi_bridge_is_not_warned_of_when_nothing_opens(self, monkeypatch):
        unstarted_bridge_threads(monkeypatch)
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge._serial_factory = self._gone
        bridge.use_wifi(WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL,
                                 usb_path="/dev/nonexistent-ttyACM9"))
        bridge.start()
        assert bridge._serial is None
        assert bridge._thread.started is True
        assert bridge.logger.messages == wifi_said(
            ("warning", "connection: wifi needs the BridgeBox on this "
                        "printer's USB once, to learn its WiFi address")) + [
            ("info", "BridgeBox: the BridgeBox is not there yet (no such port). It connects by "
                     "itself once it is plugged in and has power.")]


class TestBambuBridgeWriter:
    class _StalledPort:
        """Takes the bytes, then times out: a CDC the Pico stopped reading."""

        _write_timeout = 0.5

        def __init__(self) -> None:
            """Start with nothing written."""
            self.written: List[bytes] = []
            self.closed = False

        def write(self, data: bytes) -> int:
            """Record ``data``, then time out as pyserial does."""
            self.written.append(bytes(data))
            error_str = "Write timeout"
            raise _SerialTimeout(error_str)

        def close(self) -> None:
            """Mark the port closed."""
            self.closed = True

    class _StalledTcpStylePort(_StalledPort):
        """TcpPort's spelling of the same budget."""

        write_timeout = None
        _write_timeout = 0.5

    @staticmethod
    def _run_writer(bridge: BambuBridge) -> None:
        """Run the real writer loop on this thread until its queue is empty."""
        real_get = bridge._wq.get

        def get(block: bool = True, timeout: Optional[float] = None) -> Any:
            """:return Any: the next item; ends the loop once drained"""
            if bridge._wq.qsize() == 0:
                bridge._run = False
                raise queue.Empty
            return real_get(block, timeout)

        bridge._wq.get = get
        bridge._run = True
        bridge._writer()

    def test_the_command_and_the_timeout_are_named(self, bambu_bridge):
        port = self._StalledPort()
        bambu_bridge._serial = port
        bambu_bridge.send({"cmd": "chain"})
        self._run_writer(bambu_bridge)
        assert port.written == [b'{"cmd": "chain"}\n']
        line = ("BridgeBox: bridge busy, write of 'chain' timed out after "
                "0.5 s (may still be delivered)")
        assert bambu_bridge.logger.messages == [("debug", line)]
        # AFC.log only: it nearly always lands late.
        assert bambu_bridge.logger.file_only == [line]
        # A timeout keeps the port, and still stamps and counts.
        assert bambu_bridge._serial is port and port.closed is False
        assert bambu_bridge._write_drop_t == 100.0
        assert bambu_bridge._write_timeouts == 1
        assert bambu_bridge.writes_dropped_since(100.0) is True
        assert bambu_bridge.writes_dropped_since(100.5) is False
        assert bambu_bridge.writes_dropped_since(None) is False

    def test_a_timeout_is_stamped_on_the_reactors_clock(self, bambu_bridge):
        # Its readers compare it with a time they took from the reactor.
        bambu_bridge.reactor = FakeReactor(now=500.0)
        bambu_bridge._serial = self._StalledPort()
        bambu_bridge.send({"cmd": "chain"})
        self._run_writer(bambu_bridge)
        assert bambu_bridge.writes_dropped_since(500.0) is True
        assert bambu_bridge.writes_dropped_since(500.5) is False

    def test_a_write_that_timed_out_does_not_stop_the_next_one(self, bambu_bridge):
        port = self._StalledPort()
        bambu_bridge._serial = port
        bambu_bridge.send({"cmd": "chain"})
        bambu_bridge.send({"cmd": "stop"})
        self._run_writer(bambu_bridge)
        assert port.written == [b'{"cmd": "chain"}\n', b'{"cmd": "stop"}\n']
        assert bambu_bridge._write_timeouts == 2

    def test_the_tcp_transport_is_named_too(self, bambu_bridge):
        bambu_bridge._serial = self._StalledTcpStylePort()
        bambu_bridge.send({"cmd": "info"})
        self._run_writer(bambu_bridge)
        assert bambu_bridge.logger.messages == [
            ("debug", "BridgeBox: bridge busy, write of 'info' timed out after "
                      "0.5 s (may still be delivered)")]

    def test_a_timed_out_tcp_write_is_named_and_keeps_the_link(self, bambu_bridge):
        # A real TcpPort whose far end stopped reading.
        sock = StalledTcpSocket(clock=bambu_bridge.reactor)
        port = tcp_port_on(sock, write_timeout=0.2)
        bambu_bridge._serial = port
        bambu_bridge.send({"cmd": "chain"})
        self._run_writer(bambu_bridge)
        assert bambu_bridge.logger.messages == [
            ("debug", "BridgeBox: bridge busy, write of 'chain' timed out after "
                      "0.2 s (may still be delivered)")]
        assert bambu_bridge._serial is port
        assert sock.closed is False

    def test_a_real_socket_that_stopped_draining_keeps_the_link(self, loopback_board):
        # Built without make_bambu_bridge.
        port = loopback_board.connect(write_timeout=0.2)
        loopback_board.fill(port)
        bridge = BambuBridge(lambda: port, FakeReactor(), BambuLogger())
        bridge._serial = port
        bridge.send({"cmd": "chain"})
        self._run_writer(bridge)
        line = ("BridgeBox: bridge busy, write of 'chain' timed out after "
                "0.2 s (may still be delivered)")
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]
        assert bridge._serial is port
        assert port._sock.fileno() != -1
        assert bridge._write_timeouts == 1
        port.close()

    def test_a_failed_write_drops_the_port(self, bambu_bridge):
        port = FakeSerial(fail_write=OSError("[Errno 5] Input/output error"))
        bambu_bridge._serial = port
        bambu_bridge.send({"cmd": "chain"})
        self._run_writer(bambu_bridge)
        assert bambu_bridge.logger.messages == [
            ("warning", "BridgeBox: write failed: [Errno 5] Input/output error; reconnecting"),
            ("debug", "BridgeBox: write")]
        assert bambu_bridge._serial is None
        assert port.closed is True
        assert bambu_bridge.down_since() == 100.0
        assert bambu_bridge._write_timeouts == 0

    def test_an_item_for_a_dropped_port_is_discarded(self, bambu_bridge):
        bambu_bridge._serial = None
        bambu_bridge._wq.put_nowait(b'{"cmd": "chain"}\n')
        self._run_writer(bambu_bridge)
        assert bambu_bridge._wq.qsize() == 0
        assert bambu_bridge.logger.messages == []

    def test_a_thread_name_that_cannot_be_set_does_not_stop_it(self, bambu_bridge,
                                                                monkeypatch):
        def no_ffi() -> Any:
            """:raises OSError: chelper is not built"""
            error_str = "no chelper"
            raise OSError(error_str)

        monkeypatch.setattr(bridge_mod.chelper, "get_ffi", no_ffi)
        bambu_bridge.send({"cmd": "chain"})
        self._run_writer(bambu_bridge)
        assert bambu_bridge._serial.written == [b'{"cmd": "chain"}\n']

    def test_the_thread_is_named_for_klipper(self, bambu_bridge, monkeypatch):
        named: List[bytes] = []
        ffi_lib = types.SimpleNamespace(set_thread_name=named.append)
        monkeypatch.setattr(bridge_mod.chelper, "get_ffi", lambda: (None, ffi_lib))
        self._run_writer(bambu_bridge)
        assert named == [threading.current_thread().name.encode("utf-8")]

    def test_a_deep_queue_is_paced(self, bambu_bridge):
        # Ten queued: only the write that leaves nine behind is followed by a pause.
        for i in range(10):
            bambu_bridge.send({"cmd": "status", "n": i})
        start = bambu_bridge.reactor.now
        self._run_writer(bambu_bridge)
        assert len(bambu_bridge._serial.written) == 10
        assert bambu_bridge.reactor.now == pytest.approx(start + 0.02)

    def test_a_firmware_transfer_is_never_paced(self, bambu_bridge):
        bambu_bridge._fw_raw = True
        for i in range(10):
            bambu_bridge.send({"cmd": "fwdata", "n": i})
        start = bambu_bridge.reactor.now
        self._run_writer(bambu_bridge)
        assert len(bambu_bridge._serial.written) == 10
        assert bambu_bridge.reactor.now == start


class TestBambuBridgeDrainWrites:
    def test_an_empty_queue_returns_at_once(self, monkeypatch):
        reactor = FakeReactor()
        bridge = make_bambu_bridge(monkeypatch, reactor=reactor)
        assert bridge._drain_writes() is True
        assert reactor.pauses == []

    def test_a_queue_the_writer_empties_returns_true(self, monkeypatch):
        reactor = FakeReactor()
        bridge = make_bambu_bridge(monkeypatch, reactor=reactor)
        bridge._wq.put(b"x")
        start = reactor.now

        def _writer_sends(waketime: float) -> float:
            """
            :param waketime: when to wake
            :return float: the time after the pause
            """
            bridge._wq.get_nowait()
            reactor.now = waketime
            return waketime

        monkeypatch.setattr(reactor, "pause", _writer_sends)
        assert bridge._drain_writes() is True
        assert reactor.now == pytest.approx(start + 0.005)
        assert bridge.logger.messages == []

    def test_a_queue_that_never_drains_times_out_on_the_reactor_clock(self, monkeypatch):
        reactor = FakeReactor()
        bridge = make_bambu_bridge(monkeypatch, reactor=reactor)
        bridge._wq.put(b"x")
        start = reactor.now
        assert bridge._drain_writes(timeout=0.012) is False
        assert reactor.pauses == pytest.approx([start + 0.005, start + 0.010, start + 0.015])
        assert bridge.logger.messages == []


class TestBambuBridgeStop:
    class _GonePort(FakeSerial):
        """A port whose close throws: the device is already gone."""

        close_calls = 0

        def close(self) -> None:
            """Count the attempt, then refuse to close."""
            self.close_calls += 1
            error_str = "already gone"
            raise OSError(error_str)

    def test_stop_closes_the_port(self, bambu_bridge):
        port = bambu_bridge._serial
        bambu_bridge._run = True
        bambu_bridge.stop()
        assert bambu_bridge._run is False
        assert port.closed is True
        assert bambu_bridge.logger.messages == []

    def test_stop_survives_a_close_that_throws(self, bambu_bridge):
        port = self._GonePort()
        bambu_bridge._serial = port
        bambu_bridge._run = True
        bambu_bridge.stop()
        assert bambu_bridge._run is False
        assert port.close_calls == 1
        assert bambu_bridge.logger.messages == [
            ("debug", "BridgeBox: could not close its port: already gone")]
        assert "OSError: already gone" in bambu_bridge.logger.tracebacks[0][1]

    def test_stop_with_no_port_is_a_noop(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge._run = True
        bridge.stop()
        assert bridge._run is False
        assert bridge._serial is None
        assert bridge.logger.messages == []


class TestBambuBridgeHold:
    """The AMS updater borrows the bridge: the link is let go, or taken back."""

    def test_a_hold_lets_go_of_the_link_for_that_long(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        bridge.send({"cmd": "status"})
        bridge.reactor.advance(5.0)
        bridge.hold(30.0)
        # 105 s now, plus the 30 s asked for.
        assert bridge._held_until == 135.0
        assert (bridge._serial, port.closed) == (None, True)
        assert bridge._connected_t is None
        assert (bridge._down_t, bridge._down_epoch) == (105.0, 1)
        # The write still queued for the link goes with it.
        assert bridge_sent(bridge) == []
        assert bridge.logger.messages == []

    @pytest.mark.parametrize("seconds", [0, -1.0])
    def test_zero_or_less_takes_the_link_back(self, monkeypatch, seconds):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.hold(30.0)
        bridge.reactor.advance(40.0)
        # The hold ran out and the reader opened the link again.
        port = bridge._serial = FakeSerial()
        bridge._down_t = None
        bridge._mark_connected()
        bridge.hold(seconds)
        # Cleared, not stamped "now", and the open link is kept.
        assert bridge._held_until == 0.0
        assert (bridge._serial, port.closed) == (port, False)
        assert (bridge._connected_t, bridge._down_t, bridge._down_epoch) == (
            140.0, None, 1)
        assert bridge.logger.messages == []


class TestBambuBridgeHeld:
    def test_held_until_the_hold_runs_out(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.hold(30.0)
        assert bridge.held() is True
        bridge.reactor.advance(29.5)
        assert bridge.held() is True
        bridge.reactor.advance(0.5)               # 130.0, the hold's end
        assert bridge.held() is False
        # Reading it changes nothing.
        assert bridge._held_until == 130.0
        assert bridge.logger.messages == []

    def test_a_hold_taken_back_early_is_not_held(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.hold(30.0)
        bridge.reactor.advance(5.0)
        bridge.hold(0)
        assert bridge.held() is False
        assert bridge._held_until == 0.0
        assert bridge.logger.messages == []


class TestBambuBridgeLastErrCode:
    def test_never_reported_is_none(self, bambu_bridge):
        # None means never heard, which is not the same as healthy.
        assert bambu_bridge.last_err_code(0) == (None, 0.0)
        assert bambu_bridge.logger.messages == []

    def test_reports_the_level_and_its_time(self, bambu_bridge):
        bambu_bridge.reactor.advance(55.5)
        feed_amsdbg(bambu_bridge, "[AMS_LINK]err_code: 0 -> 23", addr=0x1800, unit=4)
        assert bambu_bridge.last_err_code(4) == (23, 155.5)
        # The hex form, back to healthy: zero, not None.
        bambu_bridge.reactor.advance(4.5)
        feed_amsdbg(bambu_bridge, "[AMS_LINK]err_code:0x16->0x00", addr=0x1800, unit=4)
        assert bambu_bridge.last_err_code(4) == (0, 160.0)
        assert bambu_bridge.logger.messages == [
            ams_echo("[AMS_LINK]err_code: 0 -> 23"),
            ams_echo("[AMS_LINK]err_code:0x16->0x00")]

    def test_a_unit_reads_only_its_own_code(self, bambu_bridge):
        # The HT's code is not the AMS 2's, and one that no unit was named for is nobody's.
        bambu_bridge.reactor.advance(5.0)
        feed_amsdbg(bambu_bridge, "[AMS_LINK]err_code:0x00->0x80", addr=0x1800, unit=4)
        feed_amsdbg(bambu_bridge, "[AMS_LINK]err_code: 0 -> 23", addr=0x0700)
        assert bambu_bridge.last_err_code(4) == (128, 105.0)
        assert bambu_bridge.last_err_code(0) == (None, 0.0)


class TestBambuBridgeLastScanEnd:
    HT_MEAS = "[HT-MEAS] fire0 capu1 tun1 dst1 act1 arm0 htm0000 on0 off306 pres0"
    # An AMS 1's measurement in one batch, verbatim.
    AMS1_ODOM = ("[AMS_DEV] STEP,second detected [AMS_DEV] STEP:odom C:0.449,"
                 "R:0.071,P:63%, od:1.004 [AMS_DEV] STEP:odom save tray:1, "
                 "R:0.071481 [AMS_DEV] STEP:odom calib success exit 0,dis:0.832")

    @pytest.mark.parametrize("addr", [None, 0, 0x0700])
    def test_none_before_a_unit_said_so(self, bambu_bridge, addr):
        assert bambu_bridge.last_scan_end(addr) is None

    @pytest.mark.parametrize("line,rst", [
        ("[AMS_DEV] STEP:odom calib success exit 0,dis:0.989", 0),
        ("[AMS_RFID]STEP7:cali end", 0),
        ("[AMS_RFID] STEP4,odom calib sucess", 0),
        ("[AMS_RFID] STEP4,Calibration rst:0", 0),
        ("[AMS_RFID] STEP4,Calibration rst:4", 4),
    ], ids=["ams1", "ams2", "ht-measured", "ht", "ht-failed"])
    def test_the_unit_that_said_it(self, bambu_bridge, line, rst):
        bambu_bridge.reactor.advance(77.0)
        feed_amsdbg(bambu_bridge, line, addr=0x1800)
        assert bambu_bridge.last_scan_end(0x1800) == {"t": 177.0, "rst": rst}
        assert bambu_bridge.last_scan_end(0x0700) is None

    def test_the_newest_line_counts(self, bambu_bridge):
        # An AMS HT says two lines, some seconds apart.
        feed_amsdbg(bambu_bridge, "[AMS_RFID] STEP4,odom calib sucess", addr=0x1800)
        bambu_bridge.reactor.advance(6.0)
        feed_amsdbg(bambu_bridge, "[AMS_RFID] STEP4,Calibration rst:1", addr=0x1800)
        assert bambu_bridge.last_scan_end(0x1800) == {"t": 106.0, "rst": 1}

    def test_a_batch_with_the_measurement(self, monkeypatch):
        # A diagnostic of the bridge stops at the file.
        bridge = make_bambu_bridge(monkeypatch, name="u")
        feed_amsdbg(bridge, self.HT_MEAS, addr=0x1800, unit=1)
        bridge.reactor.advance(5.0)
        feed_amsdbg(bridge, self.AMS1_ODOM, addr=0x0700, unit=1)
        assert bridge.last_scan_end(0x0700) == {"t": 105.0, "rst": 0}
        assert bridge.last_cap_measure(0x0700) == {
            "pct": 63, "pct_raw": 63, "radius_m": 0.071, "circumference_m": 0.449,
            "tray": None, "restored": False, "save_tray": 1,
            "save_radius_m": 0.071481, "t": 105.0}
        diag = f"BridgeBox: bridge diag {self.HT_MEAS}"
        assert bridge.logger.messages == [
            ("debug", diag),
            ("debug", "u: AMS finished measuring the spool"),
            ("debug", "u: AMS measured the spool: about 63% left "
                      "(spool radius 71 mm)"),
            ("debug", "u: AMS stored a new measurement for bay 2"),
            ("debug", "u: AMS: spool turned a full revolution "
                      "(measuring)"),
            ams_echo(self.AMS1_ODOM)]
        assert bridge.logger.file_only == [
            diag,
            "u: AMS finished measuring the spool",
            "u: AMS measured the spool: about 63% left (spool "
            "radius 71 mm)",
            "u: AMS stored a new measurement for bay 2",
            "u: AMS: spool turned a full revolution (measuring)",
            ams_echo(self.AMS1_ODOM)[1]]

    def test_an_ams_line_with_a_diagnostic_after_it_counts(self, monkeypatch):
        # Only a line that begins with the diagnostic is the bridge's own.
        bridge = make_bambu_bridge(monkeypatch, name="u")
        line = "[AMS_DEV] STEP:odom calib success exit 0 [HT-MEAS]"
        feed_amsdbg(bridge, line, addr=0x0700, unit=1)
        assert bridge.last_scan_end(0x0700) == {"t": 100.0, "rst": 0}
        assert bridge.logger.messages == [
            ("debug", "u: AMS finished measuring the spool"),
            ams_echo(line)]


def _scan_frame(*units: Tuple[bool, int]) -> Dict[str, Any]:
    """
    :param units: whether each unit of the chain is online, and its state byte
    :return dict: the status frame of the chain
    """
    return {"evt": "status", "units": [{"n": n, "online": online, "ustate": state}
                                       for n, (online, state) in enumerate(units)]}


class TestBambuBridgeNoteScanState:
    @staticmethod
    def _at(bridge: BambuBridge, now: float, *units: Tuple[bool, int]) -> tuple:
        """:return tuple: when the last scan began and ended, after a frame at ``now``"""
        bridge.reactor.now = now
        bridge._note_scan_state(_scan_frame(*units))
        return bridge._scan_seen

    def test_a_scan_from_its_first_frame_to_its_last(self, bambu_bridge):
        assert self._at(bambu_bridge, 10.0, (True, 0)) == (None, None)
        assert self._at(bambu_bridge, 11.0, (True, 3)) == (11.0, None)
        assert self._at(bambu_bridge, 12.0, (True, 3)) == (11.0, None)
        assert self._at(bambu_bridge, 50.0, (True, 0)) == (11.0, 50.0)
        assert self._at(bambu_bridge, 51.0, (True, 0)) == (11.0, 50.0)
        assert self._at(bambu_bridge, 60.0, (True, 3)) == (60.0, None)

    def test_any_unit_of_the_chain_counts(self, bambu_bridge):
        assert self._at(bambu_bridge, 10.0, (True, 0), (True, 3)) == (10.0, None)
        # The other one takes over in the next frame.
        assert self._at(bambu_bridge, 11.0, (True, 3), (True, 0)) == (10.0, None)
        assert self._at(bambu_bridge, 12.0, (True, 9), (True, 2)) == (10.0, 12.0)

    def test_an_unplugged_unit_does_not(self, bambu_bridge):
        assert self._at(bambu_bridge, 10.0, (False, 3)) == (None, None)

    def test_a_frame_without_units_ends_it(self, bambu_bridge):
        self._at(bambu_bridge, 10.0, (True, 3))
        bambu_bridge.reactor.now = 12.0
        bambu_bridge._note_scan_state({"evt": "status"})
        assert bambu_bridge._scan_seen == (10.0, 12.0)


class TestBambuBridgeScanRunning:
    @pytest.mark.parametrize("seen, now, running", [
        ((None, None), 100.0, False),
        ((10.0, None), 189.0, True),
        ((10.0, None), 190.0, False),
        ((10.0, 50.0), 53.9, True),
        ((10.0, 50.0), 54.0, False),
    ], ids=["none", "scanning", "stuck", "just-over", "over"])
    def test_until_the_unit_is_done(self, bambu_bridge, seen, now, running):
        bambu_bridge._scan_seen = seen
        assert bambu_bridge.scan_running(now) is running

    @pytest.mark.parametrize("seen", [(None, None), (10.0, None), (10.0, 50.0)],
                             ids=["never-seen", "stuck", "over"])
    def test_until_the_measuring_window_is_closed(self, bambu_bridge, seen):
        bambu_bridge._scan_seen = seen
        bambu_bridge._window_t = 200.0
        assert bambu_bridge.scan_running(203.9) is True
        assert bambu_bridge.scan_running(204.0) is False


class TestBambuBridgeScanSeenSince:
    @pytest.mark.parametrize("seen, window_t, saw", [
        ((None, None), None, False),
        ((10.0, None), None, True),
        ((10.0, 19.0), None, False),
        ((10.0, 20.0), None, True),
        ((None, None), 19.9, False),
        ((None, None), 20.0, True),
    ], ids=["none", "scanning", "before", "ended-since", "window-before", "window-since"])
    def test_a_scan_at_or_after_a_time(self, bambu_bridge, seen, window_t, saw):
        bambu_bridge._scan_seen, bambu_bridge._window_t = seen, window_t
        assert bambu_bridge.scan_seen_since(20.0) is saw


class TestBambuBridgeBusTaken:
    def test_a_free_bus(self, bambu_bridge):
        assert bambu_bridge.bus_taken("BambuAMS_1", 10.0) is False

    def test_a_running_scan_takes_it_from_its_owner_too(self, bambu_bridge):
        bambu_bridge.try_claim_bus("BambuAMS_1", 9.0)
        bambu_bridge._scan_seen = (9.5, None)
        assert bambu_bridge.bus_taken("BambuAMS_1", 10.0) is True

    def test_another_owners_claim(self, bambu_bridge):
        bambu_bridge.try_claim_bus("BambuAMS_1", 10.0)
        assert bambu_bridge.bus_taken("BambuAMS_1", 11.0) is False
        # One short of the most a claim holds, and at it.
        assert bambu_bridge.bus_taken("BambuAMS_2", 129.0) is True
        assert bambu_bridge.bus_taken("BambuAMS_2", 130.0) is False


class TestBambuBridgeTryClaimBus:
    def test_a_free_bus_is_taken(self, bambu_bridge):
        assert bambu_bridge.try_claim_bus("BambuAMS_1", 10.0) is True
        assert (bambu_bridge._bus_owner, bambu_bridge._bus_claim_t) == ("BambuAMS_1", 10.0)

    def test_a_taken_one_keeps_its_owner(self, bambu_bridge):
        bambu_bridge.try_claim_bus("BambuAMS_1", 10.0)
        assert bambu_bridge.try_claim_bus("BambuAMS_2", 20.0) is False
        assert (bambu_bridge._bus_owner, bambu_bridge._bus_claim_t) == ("BambuAMS_1", 10.0)

    def test_its_owner_claims_it_again(self, bambu_bridge):
        bambu_bridge.try_claim_bus("BambuAMS_1", 10.0)
        assert bambu_bridge.try_claim_bus("BambuAMS_1", 30.0) is True
        assert (bambu_bridge._bus_owner, bambu_bridge._bus_claim_t) == ("BambuAMS_1", 30.0)


class TestBambuBridgeReleaseBus:
    def test_holder_releases(self, bambu_bridge):
        bambu_bridge.try_claim_bus("BambuAMS_1", 10.0)
        bambu_bridge.release_bus("BambuAMS_1")
        assert bambu_bridge._bus_owner is None
        assert bambu_bridge.logger.messages == []

    def test_non_holder_cannot_release(self, bambu_bridge):
        bambu_bridge.try_claim_bus("BambuAMS_1", 10.0)
        bambu_bridge.release_bus("BambuAMS_2")
        assert bambu_bridge._bus_owner == "BambuAMS_1"
        assert bambu_bridge.logger.messages == []

    def test_release_with_no_claim_is_safe(self, bambu_bridge):
        bambu_bridge.release_bus("BambuAMS_1")
        assert bambu_bridge._bus_owner is None
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeBusOwner:
    def test_none_before_any_claim(self, bambu_bridge):
        assert bambu_bridge.bus_owner() is None
        assert bambu_bridge.logger.messages == []

    def test_reports_the_holder(self, bambu_bridge):
        bambu_bridge.try_claim_bus("BambuAMS_1", 10.0)
        assert bambu_bridge.bus_owner() == "BambuAMS_1"
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeLastFault:
    TIMEOUT_SAID = ("info", "bridge: AMS: TIMEOUT -- the unit gave up "
                            "on the move")

    def test_ams1_state_6_is_a_fault(self, bambu_bridge):
        # The AMS 1 gives up in state, not words.
        line = "[AMS_COMMON]state:6,tray_now:255,tray_exit:6"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_ams1_en0_mode7_is_a_fault(self, bambu_bridge):
        line = "[AMS_LINK]en:0,mode:7,idx:255,ref:0"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_the_states_of_a_healthy_load_are_not(self, bambu_bridge):
        # Counted across a load that reached the toolhead: state:4 and state:0 only.
        lines = ["[AMS_COMMON]state:4,tray_now:255,tray_exit:6",
                 "[AMS_COMMON]state:0,tray_now:255,tray_exit:6",
                 "[AMS_DEV] STEP:odom search, odo 0.516"]
        for line in lines:
            feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_fault(0) == (0, "", 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(x) for x in lines]

    @pytest.mark.parametrize("line, said", [
        ("[AMS_SWITCH]feed finish -1, stall, len_det:1.0 m", []),
        ("[AMS_LED]TIMEOUT error 2", [TIMEOUT_SAID]),
    ])
    def test_the_other_two_dialects_still_fire(self, bambu_bridge, line, said):
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == said + [ams_echo(line)]

    def test_a_chain_mates_stall_does_not_move_this_unit(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish -1, stall"
        feed_amsdbg(bambu_bridge, line, addr=0x0700, unit=1)
        assert bambu_bridge.last_fault(0) == (0, "", 0.0)
        assert bambu_bridge.last_fault(1) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_this_units_stall_moves_it_with_its_own_words(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish -1, stall"
        feed_amsdbg(bambu_bridge, line, addr=0x0700, unit=0)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_an_unattributed_stall_counts_for_every_unit(self, bambu_bridge):
        # Unit -1 is the firmware unable to tell.
        line = "[AMS_LED]TIMEOUT error 2"
        feed_amsdbg(bambu_bridge, line, addr=0x0700, unit=-1)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.last_fault(1) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [self.TIMEOUT_SAID, ams_echo(line)]

    def test_a_later_own_stall_outranks_an_older_unattributed_one(self, bambu_bridge):
        timeout = "[AMS_LED]TIMEOUT error 2"
        stall = "[AMS_SWITCH]feed finish -1, stall"
        feed_amsdbg(bambu_bridge, timeout, addr=0x0700, unit=-1)
        feed_amsdbg(bambu_bridge, stall, addr=0x0700, unit=0)
        assert bambu_bridge.last_fault(0) == (2, stall, 0.0)
        assert bambu_bridge.last_fault(1) == (1, timeout, 0.0)
        assert bambu_bridge.logger.messages == [
            self.TIMEOUT_SAID, ams_echo(timeout), ams_echo(stall)]

    def test_stall_is_captured(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish -1, stall, len_det:3.711 m"
        feed_amsdbg(bambu_bridge, line)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_bdc_stall_is_captured(self, bambu_bridge):
        line = "[AMS_SWITCH]pull err, bdc stall, mode:1, tray_sw"
        feed_amsdbg(bambu_bridge, line)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_rocker_stall_with_tray_cnt_is_not_a_fault(self, monkeypatch, bambu_bridge):
        # tray_cnt is the unit's own retry counter: a retry it already handled.
        benign = ["[AMS_SWITCH]switch_feed rocker stall, tray_cnt:0,0,",
                  "[AMS_SWITCH]odometer_cali rocker stall, tray_cnt:0,1,0,0",
                  "[AMS_SWITCH]feed_with_rfid rocker stall, tray_cnt:0,2,3,0"]
        for line in benign:
            feed_amsdbg(bambu_bridge, line)
        assert bambu_bridge.last_fault(0) == (0, "", 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(x) for x in benign]
        other = make_bambu_bridge(monkeypatch)
        line = "[AMS_SWITCH]switch_feed rocker stall, mode:1"
        feed_amsdbg(other, line)
        assert other.last_fault(0) == (1, line, 0.0)
        assert other.logger.messages == [ams_echo(line)]

    @pytest.mark.parametrize("line", [
        "[AMS_SWITCH]feed finish -1, tray_cnt:0,1",
        "[AMS_SWITCH]pull err, bdc stall, tray_cnt:0,1",
    ], ids=["finish -1", "bdc stall"])
    def test_tray_cnt_excuses_only_a_rocker_stall(self, bambu_bridge, line):
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_finish_minus_one_without_a_stall_is_a_fault(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish -1, len_det:1.0 m"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_motor_current_is_parsed(self, bambu_bridge):
        line = "[AMS_SWITCH]feed to dw ok, len_det:0.050 m, bldc_i:1.600A"
        feed_amsdbg(bambu_bridge, line)
        assert bambu_bridge.last_fault(0) == (0, "", 1.6)
        assert bambu_bridge.logger.messages == [
            ("debug", "bridge: AMS: filament reached the hub after "
                     "0.05 m"),
            ams_echo(line)]

    def test_ams2_timeout_error_is_captured(self, bambu_bridge):
        # A boxed AMS 2 reports a jam as "TIMEOUT error N", never "stall".
        line = ("[AMS_LED]TIMEOUT error 2 [AMS_LED]TIMEOUT error 3 "
                "[AMS_LED]TRAY 3 in five [AMS_LINK]err_code: 0 -> 23")
        feed_amsdbg(bambu_bridge, line)
        assert bambu_bridge.last_fault(0) == (1, line, 0.0)
        assert bambu_bridge.logger.messages == [self.TIMEOUT_SAID, ams_echo(line)]

    def test_assist_err_is_not_a_fault(self, bambu_bridge):
        # assist_err cycles around every successful feed.
        line = "[AMS_LINK]assist_err: 0 -> 65536"
        feed_amsdbg(bambu_bridge, line)
        assert bambu_bridge.last_fault(0) == (0, "", 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_err_code_is_not_a_fault(self, bambu_bridge):
        # err_code 0x16 shows up hundreds of times in normal operation.
        line = "[AMS_LINK]err_code:0x00->0x16"
        feed_amsdbg(bambu_bridge, line)
        assert bambu_bridge.last_fault(0) == (0, "", 0.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]


class TestBambuBridgeSetNarrationLog:
    LOGGERS = ("AFC_BambuAMS_file", "AFC_BambuAMS_file_ttyACM1")

    @pytest.fixture(autouse=True)
    def _fresh_narration_loggers(self) -> Any:
        """Strip the process-wide narration loggers before and after."""
        def clear() -> None:
            """Close and remove every handler on the narration loggers."""
            for name in self.LOGGERS:
                lg = logging.getLogger(name)
                for handler in list(lg.handlers):
                    handler.close()
                    lg.removeHandler(handler)

        clear()
        yield
        clear()

    @staticmethod
    def _file_lines(path: Any, name: str = "AFC_BambuAMS_file") -> List[str]:
        """Flush the narration logger and read its file back."""
        for handler in logging.getLogger(name).handlers:
            handler.flush()
        out = []
        for line in path.read_text().splitlines():
            stamp, _sep, rest = line.partition(" ")
            assert len(stamp) == 8 and stamp[2] == stamp[5] == ":"
            out.append(rest)
        return out

    @staticmethod
    def _rotating(name: str = "AFC_BambuAMS_file") -> List[Any]:
        """:return list: the logger's RotatingFileHandlers"""
        return [h for h in logging.getLogger(name).handlers
                if isinstance(h, logging.handlers.RotatingFileHandler)]

    def test_it_writes_narration_to_its_own_file(self, bambu_bridge, tmp_path):
        assert bambu_bridge.set_narration_log(str(tmp_path)) is True
        assert bambu_bridge._nar_lg is logging.getLogger("AFC_BambuAMS_file")
        line = "[AMS_SWITCH]feed finish 0, dw_len:3.508 m"
        feed_amsdbg(bambu_bridge, line, addr=0x1800)
        assert self._file_lines(tmp_path / "AFC_BambuAMS.log") == [
            "0x1800 u? [AMS_SWITCH]feed finish 0, dw_len:3.508 m"]
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_it_does_not_propagate_into_afc_log(self, bambu_bridge, tmp_path):
        lg = logging.getLogger("AFC_BambuAMS_file")
        lg.propagate = True
        lg.setLevel(logging.NOTSET)
        bambu_bridge.set_narration_log(str(tmp_path))
        assert lg.propagate is False
        assert lg.level == logging.DEBUG
        assert bambu_bridge.logger.messages == []

    def test_rotation_defaults_to_10mb_with_one_backup(self, bambu_bridge, tmp_path):
        bambu_bridge.set_narration_log(str(tmp_path))
        handlers = self._rotating()
        assert len(handlers) == 1
        assert handlers[0].maxBytes == 10 * 1024 * 1024
        assert handlers[0].backupCount == 1
        assert handlers[0].baseFilename == str(tmp_path / "AFC_BambuAMS.log")
        assert bambu_bridge.logger.messages == []

    def test_it_rotates_and_keeps_exactly_one_backup(self, bambu_bridge, tmp_path):
        # At maxBytes the live file rolls to .log.1 and a fresh one starts.
        bambu_bridge.set_narration_log(str(tmp_path), max_bytes=200)
        lines = [f"[AMS_SWITCH]line {i} padding padding padding" for i in range(60)]
        for line in lines:
            feed_amsdbg(bambu_bridge, line)
        for handler in self._rotating():
            handler.flush()
        assert (tmp_path / "AFC_BambuAMS.log").stat().st_size <= 400
        assert sorted(tmp_path.glob("AFC_BambuAMS.log*")) == [
            tmp_path / "AFC_BambuAMS.log", tmp_path / "AFC_BambuAMS.log.1"]
        assert (tmp_path / "AFC_BambuAMS.log.1").stat().st_size <= 400
        # The last line written is in the live file.
        assert self._file_lines(tmp_path / "AFC_BambuAMS.log")[-1] == (
            "0x0700 u? [AMS_SWITCH]line 59 padding padding padding")
        assert bambu_bridge.logger.messages == [ams_echo(line) for line in lines]

    def test_an_unwritable_directory_is_reported_not_raised(self, bambu_bridge):
        assert bambu_bridge.set_narration_log("/nonexistent-dir-xyz") is False
        assert bambu_bridge._nar_lg is None
        assert self._rotating() == []
        assert bambu_bridge.logger.messages == [
            ("warning", "BridgeBox: could not open AFC_BambuAMS.log: [Errno 2] "
                        "No such file or directory: "
                        "'/nonexistent-dir-xyz/AFC_BambuAMS.log'")]

    def test_setup_is_idempotent(self, bambu_bridge, tmp_path):
        first, second = tmp_path / "a", tmp_path / "b"
        first.mkdir()
        second.mkdir()
        bambu_bridge.set_narration_log(str(first))
        assert bambu_bridge.set_narration_log(str(second)) is True
        handlers = self._rotating()
        assert [h.baseFilename for h in handlers] == [str(first / "AFC_BambuAMS.log")]
        assert list(second.iterdir()) == []
        assert bambu_bridge.logger.messages == []

    def test_a_preexisting_unrelated_handler_does_not_defeat_setup(
            self, bambu_bridge, tmp_path):
        # getLogger() is process-global.
        lg = logging.getLogger("AFC_BambuAMS_file")
        null = logging.NullHandler()
        lg.addHandler(null)
        assert bambu_bridge.set_narration_log(str(tmp_path)) is True
        # By membership, not position.
        assert null in lg.handlers
        assert len(self._rotating()) == 1
        line = "[AMS_SWITCH]feed finish 0, dw_len:3.5 m"
        feed_amsdbg(bambu_bridge, line)
        assert self._file_lines(tmp_path / "AFC_BambuAMS.log") == [
            "0x0700 u? [AMS_SWITCH]feed finish 0, dw_len:3.5 m"]
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_second_bridge_on_one_master_shares_the_handler(
            self, monkeypatch, bambu_bridge, tmp_path):
        other = make_bambu_bridge(monkeypatch)
        assert bambu_bridge.set_narration_log(str(tmp_path)) is True
        assert other.set_narration_log(str(tmp_path)) is True
        assert len(self._rotating()) == 1
        assert other._nar_lg is bambu_bridge._nar_lg
        assert bambu_bridge.logger.messages == []
        assert other.logger.messages == []

    def test_no_tag_keeps_the_original_filename(self, bambu_bridge, tmp_path):
        # A single-Pico printer is unchanged.
        assert bambu_bridge.set_narration_log(str(tmp_path)) is True
        assert [h.baseFilename for h in self._rotating()] == [
            str(tmp_path / "AFC_BambuAMS.log")]
        assert self._rotating("AFC_BambuAMS_file_ttyACM1") == []
        assert bambu_bridge.logger.messages == []

    def test_a_tagged_master_writes_its_own_file(self, bambu_bridge, tmp_path):
        assert bambu_bridge.set_narration_log(str(tmp_path), "ttyACM1") is True
        assert bambu_bridge._nar_lg is logging.getLogger("AFC_BambuAMS_file_ttyACM1")
        feed_amsdbg(bambu_bridge, "[AMS_DEV] STEP:odom reset tray 0", addr=0x0700)
        assert self._file_lines(tmp_path / "AFC_BambuAMS_ttyACM1.log",
                                "AFC_BambuAMS_file_ttyACM1") == [
            "0x0700 u? [AMS_DEV] STEP:odom reset tray 0"]
        assert not (tmp_path / "AFC_BambuAMS.log").exists()
        assert bambu_bridge.logger.messages == [
            ams_echo("[AMS_DEV] STEP:odom reset tray 0")]

    def test_two_masters_do_not_share_a_file(self, monkeypatch, tmp_path):
        one = make_bambu_bridge(monkeypatch)
        two = make_bambu_bridge(monkeypatch)
        one.set_narration_log(str(tmp_path))
        two.set_narration_log(str(tmp_path), "ttyACM1")
        feed_amsdbg(one, "bus one speaking", addr=0x0700)
        feed_amsdbg(two, "bus two speaking", addr=0x0700)
        assert self._file_lines(tmp_path / "AFC_BambuAMS.log") == [
            "0x0700 u? bus one speaking"]
        assert self._file_lines(tmp_path / "AFC_BambuAMS_ttyACM1.log",
                                "AFC_BambuAMS_file_ttyACM1") == [
            "0x0700 u? bus two speaking"]
        assert one.logger.messages == [ams_echo("bus one speaking")]
        assert two.logger.messages == [ams_echo("bus two speaking")]


class TestBambuBridgeNarrateToFile:
    def test_writes_the_line_with_its_address_and_unit(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge._narrate_to_file("[AMS_PMSM]mode:0->2", 0x0700, 1)
        assert bridge._nar_lg.messages == [("debug", "0x0700 u1 [AMS_PMSM]mode:0->2")]
        assert bridge.logger.messages == []

    def test_two_units_on_one_address_are_told_apart(self, monkeypatch):
        # Both boxed AMSs answer at 0x0700.
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge._narrate_to_file("[AMS_DEV] STEP:rfid pull 1", 0x0700, 0)
        bridge._narrate_to_file("[AMS_DEV] STEP:rfid pull 1", 0x0700, 1)
        assert bridge._nar_lg.messages == [
            ("debug", "0x0700 u0 [AMS_DEV] STEP:rfid pull 1"),
            ("debug", "0x0700 u1 [AMS_DEV] STEP:rfid pull 1")]
        assert bridge.logger.messages == []

    def test_an_unattributed_line_says_so_rather_than_guessing(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge._narrate_to_file("[AMS_PMSM]mode:0->2", 0x0700, None)
        assert bridge._nar_lg.messages == [("debug", "0x0700 u? [AMS_PMSM]mode:0->2")]
        assert bridge.logger.messages == []

    def test_an_unknown_address_is_dashes(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge._narrate_to_file("hello", None)
        assert bridge._nar_lg.messages == [("debug", "0x---- u? hello")]
        assert bridge.logger.messages == []

    def test_no_log_configured_is_a_noop(self, bambu_bridge):
        assert bambu_bridge._nar_lg is None
        bambu_bridge._narrate_to_file("hello", 0x0700)
        assert bambu_bridge._nar_lg is None
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeVerbose:
    def test_debug_on_the_console(self, bambu_bridge):
        bambu_bridge.logger.print_debug_console = True
        assert bambu_bridge._verbose() is True

    def test_debug_off_the_console(self, bambu_bridge):
        bambu_bridge.logger.print_debug_console = False
        assert bambu_bridge._verbose() is False


class TestBambuBridgeLastBuffPos:
    E_IN = "[AMS_SWITCH]e_in tray:0,buff_pos:-0.34,i:0.566A,len:1.670m"

    def test_e_in_still_yields_its_buffer_reading(self, bambu_bridge):
        # e_in no longer completes a move, but its buff_pos is still read.
        assert bambu_bridge.last_buff_pos() is None
        feed_amsdbg(bambu_bridge, self.E_IN, addr=0x0700)
        assert bambu_bridge.last_buff_pos() == -0.34
        assert bambu_bridge.last_finish(0) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(self.E_IN)]

    def test_the_recovered_position_becomes_the_current_one(self, bambu_bridge):
        line = "[AMS_SWITCH]BUFF,pos:0.10->0.74, det:28mm, i:0.521A"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_buff_pos() == 0.74
        assert bambu_bridge.logger.messages == [ams_echo(line)]


class TestBambuBridgeLastBuffRefill:
    def test_nothing_reported_yet_is_none(self, bambu_bridge):
        assert bambu_bridge.last_buff_refill() is None
        assert bambu_bridge.last_buff_pos() is None
        assert bambu_bridge.logger.messages == []

    def test_a_refill_records_sag_recovery_and_distance(self, bambu_bridge):
        line = "[AMS_SWITCH]BUFF,pos:0.09->0.74, det:6mm,  i:0.583A"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_buff_refill() == (0.09, 0.74, 6.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_the_unspaced_form_is_read(self, bambu_bridge):
        line = "[AMS_SWITCH]BUFF,pos:0.09->0.74,det:12mm"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_buff_refill() == (0.09, 0.74, 12.0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_refill_without_det_still_records_the_positions(self, bambu_bridge):
        line = "[AMS_SWITCH]BUFF,pos:0.10->0.74"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_buff_refill() == (0.10, 0.74, None)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_the_distance_varies_while_the_setpoint_does_not(self, bambu_bridge):
        # A unit refilling to a fixed setpoint on demand, which is what makes it usable for ramming.
        lines = ["[AMS_SWITCH]BUFF,pos:0.09->0.74, det:6mm,  i:0.583A",
                 "[AMS_SWITCH]BUFF,pos:0.10->0.73, det:24mm, i:0.740A",
                 "[AMS_SWITCH]BUFF,pos:0.10->0.74, det:28mm, i:0.521A"]
        seen = []
        for line in lines:
            feed_amsdbg(bambu_bridge, line, addr=0x0700)
            seen.append(bambu_bridge.last_buff_refill())
        assert seen == [(0.09, 0.74, 6.0), (0.10, 0.73, 24.0), (0.10, 0.74, 28.0)]
        assert bambu_bridge.logger.messages == [ams_echo(x) for x in lines]

    def test_none_before_any_refill(self, bambu_bridge):
        assert bambu_bridge.last_buff_refill() is None
        assert bambu_bridge.logger.messages == []

    def test_reports_the_tuple(self, bambu_bridge):
        bambu_bridge._buff_refill = (0.31, 0.62, 18.0)
        assert bambu_bridge.last_buff_refill() == (0.31, 0.62, 18.0)
        assert bambu_bridge.logger.messages == []

    def test_each_refill_is_counted_even_when_it_repeats(self, bambu_bridge):
        # Two identical lines are two refills, so a caller can tell a new one from the last.
        line = "[AMS_SWITCH]BUFF,pos:0.10->0.73,det:20mm"
        assert bambu_bridge.buff_refill_seq() == 0
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.buff_refill_seq() == 2
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]buff_pos:0.55", addr=0x0700)
        assert bambu_bridge.buff_refill_seq() == 2


class TestBambuBridgeBuffRefillSeq:
    def test_none_heard(self, bambu_bridge):
        assert bambu_bridge.buff_refill_seq() == 0

    def test_the_count_heard(self, bambu_bridge):
        bambu_bridge._buff_refill_seq = 3
        assert bambu_bridge.buff_refill_seq() == 3


class TestBambuBridgeNoteDry:
    REFUSED = "[AMS_CHMB]err, filament hub load!"
    SETTINGS = "[AMS_CHMB]rotate:1, 0, pw_lim:100, cool_down:0, 0, dur:480, tmpr:55"

    def test_a_refusal_is_recorded_for_its_unit(self, bambu_bridge):
        bambu_bridge._note_dry(self.REFUSED, 1)
        assert bambu_bridge._dry_err_u == {1: "filament hub load!"}
        assert bambu_bridge._dry_cfg_u == {}

    @pytest.mark.parametrize("clear", [
        "[AMS_CHMB]set state CTC_STATE_HEATING",
        "[AMS_CHMB]set state CTC_STATE_SELF_CHECK, from off, ref:55",
        "[AMS_CHMB]dry_mode:1, check ok!",
        "dry_mode:1, ams-ht shell ok!",
    ])
    def test_heating_clears_that_units_refusal(self, bambu_bridge, clear):
        bambu_bridge._note_dry(self.REFUSED, 1)
        bambu_bridge._note_dry(self.REFUSED, 2)
        bambu_bridge._note_dry(clear, 1)
        assert bambu_bridge._dry_err_u == {2: "filament hub load!"}

    def test_shell_ok_clears_the_hts_open_lid_note(self, bambu_bridge):
        bambu_bridge._note_dry("[AMS_CHMB]err, ams-ht shell open!", 4)
        assert bambu_bridge._dry_err_u == {4: "ams-ht shell open!"}
        bambu_bridge._note_dry("dry_mode:1, ams-ht shell ok!", 4)
        assert bambu_bridge._dry_err_u == {}

    def test_the_settings_are_recorded_by_unit(self, bambu_bridge):
        bambu_bridge._note_dry(self.SETTINGS, 0)
        assert bambu_bridge._dry_cfg_u == {0: {"rotate": 1, "dur": 480, "tmpr": 55}}
        assert bambu_bridge._dry_err_u == {}

    @pytest.mark.parametrize("pair, rotate", [("1, 0", 1), ("0, 1", 1), ("0, 0", 0)])
    def test_either_rotate_flag_means_rotating(self, bambu_bridge, pair, rotate):
        bambu_bridge._note_dry(
            f"[AMS_CHMB]rotate:{pair}, pw_lim:80, cool_down:0, 45, dur:240, tmpr:45", 4)
        assert bambu_bridge._dry_cfg_u == {4: {"rotate": rotate, "dur": 240, "tmpr": 45}}

    def test_any_other_line_records_nothing(self, bambu_bridge):
        bambu_bridge._note_dry("[AMS_PMSM]mode:0->2", 0)
        assert (bambu_bridge._dry_err_u, bambu_bridge._dry_cfg_u) == ({}, {})
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeNoteUartdiag:
    LABEL = "AFC_BridgeBox chain1"

    @staticmethod
    def report(why: str, edges: Any = 5000, frames: int = 100) -> dict:
        return {"evt": "uartdiag", "why": why, "edges": edges, "frames": frames}

    @staticmethod
    def logged(obj: dict) -> LogLine:
        return ("debug", f"BridgeBox: bridge uartdiag {obj}")

    def test_frames_with_nothing_said_says_nothing(self, bambu_bridge):
        obj = self.report("frames")
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [self.logged(obj)]
        assert bambu_bridge._diag_prev == ("frames", 5000, 100)
        assert bambu_bridge._bus_said is None

    def test_frames_after_a_verdict_says_the_bus_is_back(self, bambu_bridge):
        bambu_bridge._bus_said = "no_signal"
        obj = self.report("frames", frames=103)
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [
            self.logged(obj),
            ("info", "BridgeBox: the AMS bus is talking again")]
        assert bambu_bridge._bus_said is None

    def test_the_chain_label_names_it(self, bambu_bridge):
        bambu_bridge.wifi = types.SimpleNamespace(label=self.LABEL)
        bambu_bridge._bus_said = "deaf"
        obj = self.report("frames")
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [
            self.logged(obj),
            ("info", f"{self.LABEL}: the AMS bus is talking again")]

    @pytest.mark.parametrize("why", ["silent", "base"])
    def test_only_still_gives_a_verdict(self, bambu_bridge, why):
        bambu_bridge._diag_prev = ("silent", 5000, 100)
        obj = self.report(why)
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [self.logged(obj)]
        assert bambu_bridge._diag_prev == (why, 5000, 100)
        assert bambu_bridge._bus_said is None

    def test_still_with_no_earlier_report_gives_none(self, bambu_bridge):
        obj = self.report("still")
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [self.logged(obj)]
        assert bambu_bridge._diag_prev == ("still", 5000, 100)
        assert bambu_bridge._bus_said is None

    def test_still_after_a_base_report_gives_none(self, bambu_bridge):
        bambu_bridge._diag_prev = ("base", 5000, 100)
        obj = self.report("still")
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [self.logged(obj)]
        assert bambu_bridge._bus_said is None

    def test_a_board_without_the_edge_counter_gives_none(self, bambu_bridge):
        bambu_bridge._diag_prev = ("silent", -1, 100)
        obj = self.report("still", edges=-1)
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [self.logged(obj)]
        assert bambu_bridge._bus_said is None

    def test_frames_that_moved_give_none(self, bambu_bridge):
        bambu_bridge._diag_prev = ("silent", 5000, 99)
        obj = self.report("still")
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [self.logged(obj)]
        assert bambu_bridge._bus_said is None

    @pytest.mark.parametrize("prev_why", ["silent", "still"])
    def test_edges_standing_still_is_no_signal(self, bambu_bridge, prev_why):
        bambu_bridge._diag_prev = (prev_why, 5000, 100)
        obj = self.report("still")
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [
            self.logged(obj),
            ("warning", "BridgeBox: no signal on the AMS bus. Check the bus "
                        "cable to the BridgeBox and that the AMS has power.")]
        assert bambu_bridge._bus_said == "no_signal"
        assert bambu_bridge._diag_prev == ("still", 5000, 100)

    def test_edges_moving_without_frames_asks_for_rst(self, bambu_bridge):
        bambu_bridge.wifi = types.SimpleNamespace(label=self.LABEL)
        bambu_bridge._diag_prev = ("silent", 4000, 100)
        obj = self.report("still")
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [
            self.logged(obj),
            ("warning", f"{self.LABEL}: the BridgeBox hears the AMS bus but "
                        f"no message gets through. Press RST on the "
                        f"BridgeBox; it reconnects by itself.")]
        assert bambu_bridge._bus_said == "deaf"

    def test_the_same_verdict_is_said_once(self, bambu_bridge):
        bambu_bridge._diag_prev = ("still", 5000, 100)
        bambu_bridge._bus_said = "no_signal"
        obj = self.report("still")
        bambu_bridge._note_uartdiag(obj)
        assert bambu_bridge.logger.messages == [self.logged(obj)]
        assert bambu_bridge._bus_said == "no_signal"

    def test_a_new_verdict_replaces_the_old(self, bambu_bridge):
        bambu_bridge._diag_prev = ("still", 4000, 100)
        bambu_bridge._bus_said = "no_signal"
        bambu_bridge._note_uartdiag(self.report("still"))
        assert bambu_bridge._bus_said == "deaf"
        assert bambu_bridge.logger.messages[-1][0] == "warning"


class TestBambuBridgeLastDryCfg:
    def test_never_echoed_is_none(self, bambu_bridge):
        assert bambu_bridge.last_dry_cfg(0) is None

    def test_returns_a_copy(self, bambu_bridge):
        bambu_bridge._note_dry(TestBambuBridgeNoteDry.SETTINGS, 0)
        got = bambu_bridge.last_dry_cfg(0)
        assert got == {"rotate": 1, "dur": 480, "tmpr": 55}
        got["dur"] = 999
        assert bambu_bridge._dry_cfg_u[0]["dur"] == 480


class TestBambuBridgeAttachSaveTray:
    SAVE = "odom save tray:2, R:0.0765"

    @staticmethod
    def _record(radius: float) -> Dict[str, Any]:
        """:return dict: a measurement record with the given radius and no saved tray"""
        return {"radius_m": radius, "save_tray": None, "save_radius_m": None}

    def test_a_matching_radius_takes_the_saved_tray(self, bambu_bridge):
        # The saved radius is compared at the measurement's 1 mm precision.
        bambu_bridge._cap_measure[0x0700] = self._record(0.0762)
        bambu_bridge._attach_save_tray(self.SAVE, 0x0700)
        assert bambu_bridge._cap_measure[0x0700] == {
            "radius_m": 0.0762, "save_tray": 2, "save_radius_m": 0.0765}

    def test_a_different_radius_is_another_spool(self, bambu_bridge):
        bambu_bridge._cap_measure[0x0700] = self._record(0.0771)
        bambu_bridge._attach_save_tray(self.SAVE, 0x0700)
        assert bambu_bridge._cap_measure[0x0700] == self._record(0.0771)

    def test_no_record_for_the_address(self, bambu_bridge):
        bambu_bridge._cap_measure[0x1800] = self._record(0.0765)
        bambu_bridge._attach_save_tray(self.SAVE, 0x0700)
        assert bambu_bridge._cap_measure == {0x1800: self._record(0.0765)}

    def test_any_other_line_leaves_the_record_alone(self, bambu_bridge):
        bambu_bridge._cap_measure[0x0700] = self._record(0.0765)
        bambu_bridge._attach_save_tray("[AMS_RFID]STEP:odom calib success", 0x0700)
        assert bambu_bridge._cap_measure[0x0700] == self._record(0.0765)


class TestBambuBridgeNoteCapMeasure:
    #: (label, narration, tray, circumference, radius, shown percent, raw percent, restored)
    CAP_LINES = [
        ("HT live", "[AMS_RFID] STEP4,odom C:0.531,R:0.084,P:107%,od:1.132",
         None, 0.531, 0.084, 100, 107, False),
        ("AMS 1 live", "[AMS_DEV] STEP:odom C:0.480, R:0.076, P:78%, od:0.988",
         None, 0.480, 0.076, 78, 78, False),
        ("AMS 2 restore", "[AMS_RFID]STEP:odom load from flash 2,R:0.072,P:65",
         2, None, 0.072, 65, 65, True),
        ("HT restore", "[AMS_RFID] STEP:odom load from flash 0,R:0.088,P:119",
         0, None, 0.088, 100, 119, True),
    ]
    BATCH = ("[AMS_RFID]STEP:odom detect #2, odo:0.609 "
             "[AMS_RFID]STEP:odom C:0.588,R:0.094,P:142%,N:2,od:0.609 "
             "[AMS_RFID]STEP:odom save tray:1, R:0.093643 "
             "[AMS_PMSM]mode:2->0")

    @staticmethod
    def _record(pct: int, pct_raw: int, radius: float, restored: bool, *,
                circ: Optional[float] = None, tray: Optional[int] = None,
                t: float = 99.0, save_tray: Optional[int] = None,
                save_radius: Optional[float] = None) -> Dict[str, Any]:
        """:return dict: the measurement record expected for these fields"""
        return {"pct": pct, "pct_raw": pct_raw, "radius_m": radius,
                "circumference_m": circ, "tray": tray, "restored": restored,
                "save_tray": save_tray, "save_radius_m": save_radius, "t": t}

    @pytest.mark.parametrize("label, text, tray, circ, radius, pct, raw, restored",
                             CAP_LINES, ids=[c[0] for c in CAP_LINES])
    def test_capacity_narration_parses_every_dialect(
            self, bambu_bridge, label, text, tray, circ, radius, pct, raw, restored):
        bambu_bridge._note_cap_measure(text, 0x0700, 99.0)
        rec = bambu_bridge._cap_measure[0x0700]
        assert rec == self._record(pct, raw, radius, restored, circ=circ, tray=tray)
        assert bambu_bridge.logger.messages == []

    def test_capacity_circumference_agrees_with_radius(self, bambu_bridge):
        # C = 2*pi*R on every live reading.
        for _label, text, _tray, circ, _radius, _pct, _raw, _restored in self.CAP_LINES:
            if circ is None:
                continue
            bambu_bridge._note_cap_measure(text, 0x0700, 99.0)
            rec = bambu_bridge._cap_measure[0x0700]
            assert abs(rec["circumference_m"] - 6.2832 * rec["radius_m"]) < 0.005
        assert bambu_bridge.logger.messages == []

    @pytest.mark.parametrize("noise", [
        "[AMS_DEV] STEP:odom search, odo 1.856",
        "[AMS_DEV] STEP:odom reset tray 0",
        "[AMS_RFID] STEP,odom load tray 3 info invailed",
        "[AMS_RFID] STEP,odom save R nan, exit",
    ])
    def test_capacity_pattern_ignores_unrelated_odom_chatter(self, bambu_bridge, noise):
        bambu_bridge._note_cap_measure(noise, 0x0700, 99.0)
        assert bambu_bridge._cap_measure == {}
        assert bambu_bridge.logger.messages == []

    @pytest.mark.parametrize("line", [
        "[AMS_DEV] STEP:odom r:0, dt0.442, R:0.073, P:70%, od:0.741",
        "[AMS_DEV] STEP:odom r:1, dt0.887, R:0.071, P:65%",
        "[AMS_DEV] STEP:odom r:1, dt0.895, R:0.077, P:54%",
    ])
    def test_the_load_time_search_lines_are_NOT_a_measurement(self, bambu_bridge, line):
        # The mid-load radius search does not converge.
        bambu_bridge._note_cap_measure(line, 0x0700, 99.0)
        assert bambu_bridge._cap_measure == {}
        assert bambu_bridge.logger.messages == []

    def test_the_calibrated_line_from_the_same_session_does_parse(self, bambu_bridge):
        bambu_bridge._note_cap_measure(
            "[AMS_DEV] STEP,second detected [AMS_DEV] STEP:odom "
            "C:0.469,R:0.075,P:73%, od:0.724", 0x0700, 99.0)
        assert bambu_bridge._cap_measure[0x0700] == self._record(73, 73, 0.075, False, circ=0.469)
        assert bambu_bridge.logger.messages == []

    @pytest.mark.parametrize("line, pct, raw", [
        ("[AMS_RFID] STEP4,odom C:0.531,R:0.084,P:107%,od:1.132", 100, 107),
        ("[AMS_DEV] STEP:odom C:0.480, R:0.076, P:78%, od:0.988", 78, 78),
        ("[AMS_RFID]STEP:odom load from flash 2,R:0.072,P:65", 65, 65),
    ], ids=["HT", "AMS 1", "AMS 2"])
    def test_capacity_line_parses_on_all_three_units(self, bambu_bridge, line, pct, raw):
        # Clamped for a 0-100 display.
        bambu_bridge._note_cap_measure(line, 0x0700, 99.0)
        rec = bambu_bridge._cap_measure[0x0700]
        assert (rec["pct"], rec["pct_raw"]) == (pct, raw)
        assert bambu_bridge.logger.messages == []

    def test_the_colonless_ht_form_is_a_restore(self, bambu_bridge):
        bambu_bridge._note_cap_measure(
            "[AMS_RFID] STEP,odom r0, dt0.444, R0.075, 82%, od0.751", 0x1800, 99.0)
        assert bambu_bridge._cap_measure == {
            0x1800: self._record(82, 82, 0.075, True, tray=0)}
        assert bambu_bridge.logger.messages == []

    def test_a_live_measurement_is_recorded_with_its_time(self, bambu_bridge):
        bambu_bridge._note_cap_measure("odom C:1.234, R:0.084, P:78%", 0x0700, 99.0)
        assert bambu_bridge._cap_measure == {
            0x0700: self._record(78, 78, 0.084, False, circ=1.234)}
        assert bambu_bridge.logger.messages == []

    def test_a_plain_line_records_nothing(self, bambu_bridge):
        bambu_bridge._note_cap_measure("[AMS_PMSM]mode:0->2", 0x0700, 99.0)
        assert bambu_bridge._cap_measure == {}
        assert bambu_bridge.logger.messages == []

    def test_the_tray_is_taken_from_the_same_batch(self, bambu_bridge):
        # The save line keeps its own precision.
        bambu_bridge._note_cap_measure(self.BATCH, 0x0700, 99.0)
        assert bambu_bridge._cap_measure[0x0700] == self._record(
            100, 142, 0.094, False, circ=0.588, save_tray=1, save_radius=0.093643)
        assert bambu_bridge.logger.messages == []

    def test_a_later_batch_still_labels_the_reading(self, bambu_bridge):
        bambu_bridge._note_cap_measure("odom C:0.588,R:0.094,P:142%", 0x0700, 99.0)
        bambu_bridge._note_cap_measure("[AMS_RFID]STEP:odom save tray:2, R:0.093643",
                                       0x0700, 99.2)
        assert bambu_bridge._cap_measure[0x0700] == self._record(
            100, 142, 0.094, False, circ=0.588, save_tray=2, save_radius=0.093643)
        assert bambu_bridge.logger.messages == []

    def test_a_save_from_another_cycle_cannot_relabel_it(self, bambu_bridge):
        # Matched on radius, not recency: a leftover save describes a different spool.
        bambu_bridge._note_cap_measure("odom C:0.588,R:0.094,P:142%", 0x0700, 99.0)
        bambu_bridge._note_cap_measure("odom save tray:3, R:0.071200", 0x0700, 99.2)
        assert bambu_bridge._cap_measure[0x0700] == self._record(
            100, 142, 0.094, False, circ=0.588)
        assert bambu_bridge.logger.messages == []

    def test_a_save_alone_records_no_measurement(self, bambu_bridge):
        bambu_bridge._note_cap_measure("odom save tray:1, R:0.093643", 0x0700, 99.0)
        assert bambu_bridge._cap_measure == {}
        assert bambu_bridge.logger.messages == []

    def test_an_unlabelled_measurement_says_so(self, bambu_bridge):
        bambu_bridge._note_cap_measure("odom C:1.234, R:0.084, P:78%", 0x0700, 99.0)
        assert bambu_bridge._cap_measure[0x0700]["save_tray"] is None
        assert bambu_bridge._cap_measure[0x0700]["save_radius_m"] is None
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeLastCapMeasure:
    def test_no_address_is_none(self, bambu_bridge):
        bambu_bridge._note_cap_measure("odom C:1.234, R:0.084, P:78%", 0x0700, 99.0)
        assert bambu_bridge.last_cap_measure(None) is None
        assert bambu_bridge.logger.messages == []

    def test_never_measured_is_none(self, bambu_bridge):
        assert bambu_bridge.last_cap_measure(0x0700) is None
        assert bambu_bridge.logger.messages == []

    def test_returns_a_copy(self, bambu_bridge):
        bambu_bridge._note_cap_measure("odom C:1.234, R:0.084, P:78%", 0x0700, 99.0)
        got = bambu_bridge.last_cap_measure(0x0700)
        assert (got["pct"], got["radius_m"], got["t"]) == (78, 0.084, 99.0)
        got["pct"] = 1
        assert bambu_bridge._cap_measure[0x0700]["pct"] == 78
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeClearDryError:
    def test_clears_that_unit_only(self, bambu_bridge):
        bambu_bridge._note_dry("[AMS_CHMB]err, filament hub load!", 1)
        bambu_bridge._note_dry("[AMS_CHMB]err, ams-ht shell open!", 4)
        bambu_bridge.clear_dry_error(1)
        assert bambu_bridge._dry_err_u == {4: "ams-ht shell open!"}

    def test_clearing_an_unset_unit_is_safe(self, bambu_bridge):
        bambu_bridge.clear_dry_error(3)
        assert bambu_bridge._dry_err_u == {}


class TestBambuBridgeLastDryError:
    HUB = "[AMS_CHMB]err, filament hub load!"
    REFUSED = ("info", "bridge: AMS refused the drying command: "
                       "filament hub load!. An AMS will not dry with filament out "
                       "in the hub -- reel the lane back to its bay first "
                       "(LANE_UNLOAD).")
    LID = ("info", "bridge: AMS HT lid is open -- drying continues, "
                   "but the chamber cannot hold temperature until the shell is "
                   "closed.")

    def test_nothing_refused_yet_is_none(self, bambu_bridge):
        assert bambu_bridge.last_dry_error(2) is None
        assert bambu_bridge.logger.messages == []

    def test_the_refusal_is_recorded_in_the_units_own_words(self, bambu_bridge):
        # The echo before it proves the command arrived: the unit declined.
        line = ("[AMS_LINK]ret:1,mode:1,temp:55,time:480 "
                "[AMS_CHMB]err, filament hub load! "
                "[AMS_CHMB]update dry_mode:1, ams_state:0")
        feed_amsdbg(bambu_bridge, line, addr=0x1800, unit=2)
        assert bambu_bridge.last_dry_error(2) == "filament hub load!"
        assert bambu_bridge.logger.messages == [self.REFUSED, ams_echo(line)]

    def test_it_is_recorded_against_the_unit_that_said_it(self, bambu_bridge):
        # The address names only the unit class.
        feed_amsdbg(bambu_bridge, self.HUB, addr=0x1800, unit=2)
        assert bambu_bridge.last_dry_error(0) is None
        assert bambu_bridge.last_dry_error(2) == "filament hub load!"
        assert bambu_bridge.logger.messages == [self.REFUSED, ams_echo(self.HUB)]

    def test_heating_clears_it(self, bambu_bridge):
        heating = "[AMS_CHMB]set state CTC_STATE_HEATING"
        feed_amsdbg(bambu_bridge, self.HUB, addr=0x1800, unit=2)
        feed_amsdbg(bambu_bridge, heating, addr=0x1800, unit=2)
        assert bambu_bridge.last_dry_error(2) is None
        assert bambu_bridge.logger.messages == [
            self.REFUSED, ams_echo(self.HUB),
            ("debug", "bridge: AMS drying: self-check passed, now "
                      "heating"),
            ams_echo(heating)]

    def test_a_self_check_clears_it_too(self, bambu_bridge):
        check = "[AMS_CHMB]set state CTC_STATE_SELF_CHECK, from off, ref:55"
        feed_amsdbg(bambu_bridge, self.HUB, addr=0x1800, unit=2)
        feed_amsdbg(bambu_bridge, check, addr=0x1800, unit=2)
        assert bambu_bridge.last_dry_error(2) is None
        assert bambu_bridge.logger.messages == [
            self.REFUSED, ams_echo(self.HUB),
            ("debug", "bridge: AMS drying: self-check started, "
                      "target 55C"),
            ams_echo(check)]

    def test_the_lid_closing_clears_it(self, bambu_bridge):
        opened, closed = "[AMS_CHMB]err, ams-ht shell open!", "[AMS_CHMB]ams-ht shell ok!"
        feed_amsdbg(bambu_bridge, opened, addr=0x1800, unit=2)
        assert bambu_bridge.last_dry_error(2) == "ams-ht shell open!"
        feed_amsdbg(bambu_bridge, closed, addr=0x1800, unit=2)
        assert bambu_bridge.last_dry_error(2) is None
        assert bambu_bridge.logger.messages == [
            self.LID, ams_echo(opened), ams_echo(closed)]

    def test_an_accepted_start_clears_it(self, bambu_bridge):
        # "dry_mode:1, check ok!" announces an accepted start in both dialects.
        opened, accepted = "[AMS_CHMB]err, ams-ht shell open!", "[AMS_CHMB]dry_mode:1, check ok!"
        feed_amsdbg(bambu_bridge, opened, addr=0x1800, unit=2)
        feed_amsdbg(bambu_bridge, accepted, addr=0x1800, unit=2)
        assert bambu_bridge.last_dry_error(2) is None
        assert bambu_bridge.logger.messages == [
            self.LID, ams_echo(opened), ams_echo(accepted)]

    def test_a_repeat_is_still_recorded(self, bambu_bridge):
        # The unit repeats the refusal on every retry.
        feed_amsdbg(bambu_bridge, self.HUB, addr=0x1800, unit=2)
        bambu_bridge.clear_dry_error(2)
        feed_amsdbg(bambu_bridge, self.HUB, addr=0x1800, unit=2)
        assert bambu_bridge.last_dry_error(2) == "filament hub load!"
        assert bambu_bridge.logger.messages == [self.REFUSED, ams_echo(self.HUB)]

    def test_an_unattributed_line_is_ignored(self, bambu_bridge):
        # Guessing an owner would put one unit's refusal on another's card.
        feed_amsdbg(bambu_bridge, self.HUB, addr=0x1800)
        assert bambu_bridge._dry_err_u == {}
        assert bambu_bridge.last_dry_error(2) is None
        assert bambu_bridge.logger.messages == [self.REFUSED, ams_echo(self.HUB)]


class TestBambuBridgeFinishSucceeded:
    @pytest.mark.parametrize("line, stored, ok", [
        # No stall at all.
        ("[AMS_SWITCH]feed finish, buff_pos:1.28, bldc_i:1.595A", None, True),
        # The HT's normal end of load: 18 mm short of a 3619 mm path.
        ("[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m, tube_len:3.619 m",
         None, True),
        # The unload that really came up short: 336 mm out.
        ("[AMS_SWITCH]feed finish -1, stall, len_det:3.283 m, tube_len:3.619 m",
         None, False),
        # Either side of the 100 mm arrival tolerance.
        ("[AMS_SWITCH]feed finish -1, stall, len_det:3.520 m, tube_len:3.619 m",
         None, True),
        ("[AMS_SWITCH]feed finish -1, stall, len_det:3.518 m, tube_len:3.619 m",
         None, False),
        # Either word alone opens the judgement.
        ("[AMS_SWITCH]feed finish -1, len_det:3.601 m, tube_len:3.619 m", None, True),
        ("[AMS_SWITCH]feed finish -1, len_det:1.000 m, tube_len:3.619 m", None, False),
        ("[AMS_SWITCH]pull err, bdc stall, len_det:1.000 m, tube_len:3.619 m",
         None, False),
        # A clean completion sharing the line wins.
        ("[AMS_SWITCH]feed finish -1, stall, len_det:1.000 m [AMS_SWITCH]feed "
         "finish, buff_pos:1.28", None, True),
        # Nothing travelled to judge.
        ("[AMS_SWITCH]feed finish -1, stall", 3619.0, False),
        # The unit's stored measurement when the line omits it.
        ("[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m", 3619.0, True),
        ("[AMS_SWITCH]feed finish -1, stall, len_det:1.000 m", 3619.0, False),
        # An AMS that has not learned its path yet.
        ("[AMS_SWITCH]feed finish -1, stall, len_det:2.602 m, tube_len:0.000 m",
         None, False),
        # Nothing to judge against: the stall stands.
        ("[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m", None, False),
    ])
    def test_the_verdict_is_how_far_it_got(self, bambu_bridge, line, stored, ok):
        if stored is not None:
            bambu_bridge._tube_by_addr[0x1800] = stored
        assert bambu_bridge._finish_succeeded(line, 0x1800) is ok
        assert bambu_bridge.logger.messages == []

    def test_tolerance_is_clear_of_both_measured_cases(self, bambu_bridge):
        # A normal end of load stalls 18 mm short.
        normal = "[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m, tube_len:3.619 m"
        short = "[AMS_SWITCH]feed finish -1, stall, len_det:3.283 m, tube_len:3.619 m"
        assert bambu_bridge._finish_succeeded(normal, 0x1800) is True
        assert bambu_bridge._finish_succeeded(short, 0x1800) is False
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeTraceFstate:
    def test_a_change_is_logged_with_the_buffer(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge._trace_fstate({"fstate": 3, "buff": 54})
        assert bridge._nar_lg.messages == [("debug", "HOST-- fstate - -> 3 (buff=54)")]
        assert bridge._fstate_last == 3
        assert bridge.logger.messages == []

    def test_the_same_value_again_is_not_logged(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge._trace_fstate({"fstate": 3, "buff": 54})
        bridge._trace_fstate({"fstate": 3, "buff": 60})
        assert bridge._nar_lg.messages == [("debug", "HOST-- fstate - -> 3 (buff=54)")]
        assert bridge.logger.messages == []

    def test_a_transition_names_both_states(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge._trace_fstate({"fstate": 3, "buff": 54})
        bridge._trace_fstate({"fstate": 0, "buff": 58})
        assert bridge._nar_lg.messages == [
            ("debug", "HOST-- fstate - -> 3 (buff=54)"),
            ("debug", "HOST-- fstate 3 -> 0 (buff=58)")]
        assert bridge._fstate_last == 0
        assert bridge.logger.messages == []

    def test_no_log_configured_is_a_noop(self, bambu_bridge):
        bambu_bridge._trace_fstate({"fstate": 3})
        assert bambu_bridge._fstate_last is bridge_mod._UNSET
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeNameUnit:
    def test_sets_the_narration_name(self, bambu_bridge):
        bambu_bridge.name_unit(2, "Bambu_AMS_3")
        assert bambu_bridge._unit_names == {2: "Bambu_AMS_3"}


class TestBambuBridgeSpeaker:
    def test_a_named_unit(self, bambu_bridge):
        bambu_bridge.name_unit(1, "AMS_2")
        assert bambu_bridge._speaker(1) == "AMS_2"

    def test_an_unnamed_unit_is_the_bridge(self, bambu_bridge):
        assert bambu_bridge._speaker(3) == "bridge"

    def test_no_unit_is_the_active_one(self, bambu_bridge):
        bambu_bridge.name_unit(1, "AMS_2")
        bambu_bridge.set_active_unit(1)
        assert bambu_bridge._speaker(None) == "AMS_2"

    def test_no_unit_and_none_active_is_the_bridge(self, bambu_bridge):
        bambu_bridge.name_unit(1, "AMS_2")
        assert bambu_bridge._speaker(None) == "bridge"


class TestBambuBridgeSetActiveUnit:
    def test_a_unit(self, bambu_bridge):
        bambu_bridge.set_active_unit(2)
        assert bambu_bridge._active_unit == 2

    def test_none_clears_it(self, bambu_bridge):
        bambu_bridge.set_active_unit(2)
        bambu_bridge.set_active_unit(None)
        assert bambu_bridge._active_unit is None


class TestBambuBridgeDwLen:
    @staticmethod
    def _heard(bridge: BambuBridge) -> None:
        """Unit 0 reported 1.2 m twice at 0x0700, unit 1 reported 2.4 m five times at 0x0701."""
        bridge._dw_by_unit = {0: 1200.0, 1: 2400.0}
        bridge._dw_n_by_unit = {0: 2, 1: 5}
        bridge._dw_addr_by_unit = {0: 0x0700, 1: 0x0701}

    def test_a_unit_asked_for(self, bambu_bridge):
        self._heard(bambu_bridge)
        assert bambu_bridge.dw_len(0) == (1200.0, 2, 0x0700)

    def test_a_unit_that_never_reported(self, bambu_bridge):
        self._heard(bambu_bridge)
        assert bambu_bridge.dw_len(3) == (None, 0, 0)

    def test_nothing_heard(self, bambu_bridge):
        assert bambu_bridge.dw_len(0) == (None, 0, 0)


class TestBambuBridgeTubeLen:
    """The unit self-calibrates its filament path and narrates the result."""

    @staticmethod
    def _adopted(addr: str, mm: int) -> LogLine:
        """
        :param addr: the device address as the console line prints it
        :param mm: the measured length
        :return LogLine: the one-time console line for a first measurement
        """
        return ("debug", f"bridge: AMS {addr} reports its measured "
                        f"filament path as {mm}mm -- using it to size move "
                        f"timeouts instead of the configured estimate")

    @staticmethod
    def _learned(mm: int) -> LogLine:
        """
        :param mm: the measured length
        :return LogLine: the console line for a bare "new tube_len" report
        """
        return ("debug", f"bridge: AMS learned the bay-to-hub path "
                        f"length: {mm} mm")

    def test_the_new_tube_len_form_is_read(self, bambu_bridge):
        # "new tube_len" here against the HT's "old tube_len".
        line = "[AMS_SWITCH]new tube_len:3503 mm, list:3500,3507,0 mm, err:7 mm"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 0) == 3503.0
        assert bambu_bridge.logger.messages == [
            ("debug", "bridge: AMS measured the PTFE path at 3503mm "
                     "(+/-7mm)"),
            self._learned(3503),
            self._adopted("0x0700", 3503),
            ams_echo(line)]

    def test_address_keying_still_works_with_no_active_unit(self, bambu_bridge):
        line = "[AMS_SWITCH]new tube_len:3532 mm, list:3534,3531,0 mm"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 0) == 3532.0
        assert bambu_bridge._tube_by_unit == {}
        assert bambu_bridge.logger.messages == [
            self._learned(3532), self._adopted("0x0700", 3532), ams_echo(line)]

    def test_two_units_on_one_address_do_not_collide(self, bambu_bridge):
        first = "[AMS_SWITCH]new tube_len:3000 mm, list:3000,3000,0 mm"
        second = "[AMS_SWITCH]new tube_len:3532 mm, list:3534,3531,0 mm"
        bambu_bridge.set_active_unit(1)
        feed_amsdbg(bambu_bridge, first, addr=0x0700)
        bambu_bridge.set_active_unit(2)
        feed_amsdbg(bambu_bridge, second, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 1) == 3000.0
        assert bambu_bridge.tube_len(0x0700, 2) == 3532.0
        # The address keeps whichever spoke last.
        assert bambu_bridge._tube_by_addr == {0x0700: 3532.0}
        assert bambu_bridge.logger.messages == [
            self._learned(3000), self._adopted("0x0700", 3000), ams_echo(first),
            self._learned(3532), ams_echo(second)]

    def test_clearing_the_active_unit_stops_attributing(self, bambu_bridge):
        first = "[AMS_SWITCH]new tube_len:3532 mm, list:3534,3531,0 mm"
        second = "[AMS_SWITCH]new tube_len:9999 mm, list:9999,9999,0 mm"
        bambu_bridge.set_active_unit(2)
        feed_amsdbg(bambu_bridge, first, addr=0x0700)
        bambu_bridge.set_active_unit(None)
        feed_amsdbg(bambu_bridge, second, addr=0x0700)
        assert bambu_bridge._active_unit is None
        assert bambu_bridge._tube_by_unit == {2: 3532.0}
        assert bambu_bridge.tube_len(0x0700, 2) == 3532.0
        assert bambu_bridge._tube_by_addr == {0x0700: 9999.0}
        assert bambu_bridge.logger.messages == [
            self._learned(3532), self._adopted("0x0700", 3532), ams_echo(first),
            self._learned(9999), ams_echo(second)]

    def test_a_length_is_kept_for_the_unit_the_line_names(self, bambu_bridge):
        line = "[AMS_SWITCH]new tube_len:3532 mm, list:3534,3531,0 mm"
        bambu_bridge.set_active_unit(2)
        feed_amsdbg(bambu_bridge, line, addr=0x0700, unit=1)
        assert bambu_bridge._tube_by_unit == {1: 3532.0}
        assert bambu_bridge._tube_by_addr == {0x0700: 3532.0}

    def test_an_uncalibrated_zero_is_still_dropped(self, bambu_bridge):
        line = "[AMS_SWITCH]old tube_len:0 mm, list:3534,0,0 mm"
        bambu_bridge.set_active_unit(2)
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 2) is None
        assert bambu_bridge._tube_by_unit == {}
        assert bambu_bridge._tube_by_addr == {}
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_unit_that_never_measured_reads_nothing(self, bambu_bridge):
        # No falling back to the address.
        line = "[AMS_SWITCH]new tube_len:3532 mm, list:3534,3531,0 mm"
        bambu_bridge.set_active_unit(2)
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 2) == 3532.0
        assert bambu_bridge.tube_len(0x0700, 1) is None      # NOT 3532
        assert bambu_bridge.logger.messages == [
            self._learned(3532), self._adopted("0x0700", 3532), ams_echo(line)]

    def test_the_address_fallback_still_works_before_any_attribution(
            self, bambu_bridge):
        # Single-unit bus, or anything that never set an active unit.
        line = "[AMS_SWITCH]new tube_len:3532 mm, list:3534,3531,0 mm"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 1) == 3532.0
        assert bambu_bridge.tube_len(0x0700, 0) == 3532.0
        assert bambu_bridge.logger.messages == [
            self._learned(3532), self._adopted("0x0700", 3532), ams_echo(line)]

    def test_each_unit_keeps_its_own_once_both_have_measured(self, bambu_bridge):
        first = "[AMS_SWITCH]new tube_len:2900 mm, list:2900,2900,0 mm"
        second = "[AMS_SWITCH]new tube_len:3532 mm, list:3534,3531,0 mm"
        bambu_bridge.set_active_unit(1)
        feed_amsdbg(bambu_bridge, first, addr=0x0700)
        bambu_bridge.reactor.advance(1.1)
        bambu_bridge.set_active_unit(2)
        feed_amsdbg(bambu_bridge, second, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 1) == 2900.0
        assert bambu_bridge.tube_len(0x0700, 2) == 3532.0
        # Past the console floor the second report is said too, but the address is not new, so the
        # one-time adoption line is not repeated.
        assert bambu_bridge.logger.messages == [
            self._learned(2900), self._adopted("0x0700", 2900), ams_echo(first),
            self._learned(3532), ams_echo(second)]

    def test_an_unmeasured_unit_keeps_its_configured_value(self, bambu_bridge):
        # None is the correct answer.
        line = "[AMS_SWITCH]new tube_len:3532 mm, list:3534,3531,0 mm"
        bambu_bridge.set_active_unit(2)
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.tube_len(0x1800, 0) is None
        assert bambu_bridge.logger.messages == [
            self._learned(3532), self._adopted("0x0700", 3532), ams_echo(line)]

    def test_the_mm_form_is_captured(self, bambu_bridge):
        line = "[AMS_SWITCH]new tube_len:3481 mm, list:3491,3472,0 mm, err:19 mm"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 0) == 3481.0
        assert bambu_bridge.logger.messages == [
            ("debug", "bridge: AMS measured the PTFE path at 3481mm "
                     "(+/-19mm)"),
            self._learned(3481),
            self._adopted("0x0700", 3481),
            ams_echo(line)]

    def test_the_metre_form_is_captured_and_converted(self, bambu_bridge):
        # This form appears on a STALL line, which is exactly when knowing the calibrated length
        # matters most.
        line = ("[AMS_SWITCH]feed finish -1, stall, len_det:3.711 m, "
                "tube_len:2.186 m")
        feed_amsdbg(bambu_bridge, line, addr=0x1800)
        assert bambu_bridge.tube_len(0x1800, 0) == 2186.0
        assert bambu_bridge.logger.messages == [
            ("info", "bridge: AMS: the filament STALLED after 3.71 m "
                     "of a 2.19 m path -- check for a jam between the bay and "
                     "the toolhead"),
            self._adopted("0x1800", 2186),
            ams_echo(line)]

    def test_zero_is_not_adopted(self, bambu_bridge):
        # The unit reports 0 until it has enough samples.
        line = "[AMS_SWITCH]new tube_len:0 mm, list:3491,0,0 mm, err:3491 mm"
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 0) is None
        assert bambu_bridge._tube_by_addr == {}
        assert bambu_bridge.logger.messages == [
            ("debug", "bridge: AMS measured the PTFE path at 0mm "
                     "(+/-3491mm)"),
            self._learned(0),
            ams_echo(line)]

    def test_zero_in_metres_is_not_adopted(self, bambu_bridge):
        line = ("[AMS_SWITCH]feed finish -1, stall, len_det:3.711 m, "
                "tube_len:0.000 m")
        feed_amsdbg(bambu_bridge, line, addr=0x1800)
        assert bambu_bridge.tube_len(0x1800, 0) is None
        assert bambu_bridge._tube_by_addr == {}
        assert bambu_bridge.logger.messages == [
            ("info", "bridge: AMS: the filament STALLED after 3.71 m "
                     "of a 0.00 m path -- check for a jam between the bay and "
                     "the toolhead"),
            ams_echo(line)]

    def test_two_units_do_not_share_a_measurement(self, bambu_bridge):
        # The exact cross-unit attribution bug the chamber telemetry already had.
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]new tube_len:3481 mm", addr=0x0700)
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]new tube_len:1693 mm", addr=0x1800)
        assert bambu_bridge.tube_len(0x0700, 0) == 3481.0
        assert bambu_bridge.tube_len(0x1800, 0) == 1693.0
        assert bambu_bridge.logger.messages == [
            self._learned(3481), self._adopted("0x0700", 3481),
            ams_echo("[AMS_SWITCH]new tube_len:3481 mm"),
            self._learned(1693), self._adopted("0x1800", 1693),
            ams_echo("[AMS_SWITCH]new tube_len:1693 mm")]

    def test_a_later_measurement_replaces_the_earlier_one(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]new tube_len:3481 mm", addr=0x0700)
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]new tube_len:3502 mm", addr=0x0700)
        assert bambu_bridge.tube_len(0x0700, 0) == 3502.0
        assert bambu_bridge.logger.messages == [
            self._learned(3481), self._adopted("0x0700", 3481),
            ams_echo("[AMS_SWITCH]new tube_len:3481 mm"),
            self._learned(3502), ams_echo("[AMS_SWITCH]new tube_len:3502 mm")]

    def test_an_unknown_unit_reports_nothing(self, bambu_bridge):
        assert bambu_bridge.tube_len(0x0700, 0) is None
        assert bambu_bridge.tube_len(None, 0) is None
        assert bambu_bridge.logger.messages == []

    def test_a_matching_line_does_not_block_later_parsing(self, monkeypatch):
        # Built as production builds it, with no name assigned.
        reactor = FakeReactor()
        patch_module_time(monkeypatch, reactor)
        logger = BambuLogger()
        bridge = BambuBridge(FakeSerial, reactor, logger)
        line = "[AMS_SWITCH]new tube_len:3481 mm, list:3491,3472,0 mm, err:19 mm"
        feed_amsdbg(bridge, line, addr=0x0700)
        assert bridge.tube_len(0x0700, 0) == 3481.0
        assert logger.messages == [
            ("debug", "bridge: AMS measured the PTFE path at 3481mm "
                     "(+/-19mm)"),
            self._learned(3481),
            self._adopted("0x0700", 3481),
            ams_echo(line)]


class TestBambuBridgeLastFinish:
    """
    _wait_move returns the instant the finish sequence bumps, so what counts as a finish decides
    where AFC thinks the filament is.
    """

    ODOM_RESET = "[AMS_DEV] STEP:odom reset tray 0"
    TRAY_GONE = "[AMS_DEV] STEP:odom tray_id error 255"
    STATE_SWITCH = "[AMS_IDLE]set ams state switch"
    NO_TRAY = ("bridge: AMS: asked to move with NO TRAY SELECTED -- "
               "the unit rejected the command")
    HT_PATH = ("debug", "bridge: AMS 0x1800 reports its measured "
                       "filament path as 3619mm -- using it to size move "
                       "timeouts instead of the configured estimate")

    @staticmethod
    def _say(bridge: BambuBridge, text: str,
             addr: Optional[int] = 0x0700) -> Tuple[int, bool, str]:
        """
        :param bridge: the bridge
        :param text: the AMS's narration
        :param addr: the device address the frame names
        :return tuple: last_finish() afterwards
        """
        feed_amsdbg(bridge, text, addr=addr)
        return bridge.last_finish(0)

    @staticmethod
    def _stalled(got: str, path: str) -> LogLine:
        """
        :param got: len_det as the console prints it
        :param path: tube_len as the console prints it
        :return LogLine: the console line for a stalled feed
        """
        return ("info", f"bridge: AMS: the filament STALLED after "
                        f"{got} m of a {path} m path -- check for a jam "
                        f"between the bay and the toolhead")

    # What counts as a completion

    def test_a_real_feed_completion_counts(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish, buff_pos:1.29, bldc_i:1.593A"
        assert self._say(bambu_bridge, line, 0x1800) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_the_ams2_form_with_an_index_counts(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish 0, dw_len:3.508 m"
        assert self._say(bambu_bridge, line, 0x1800) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_pull_completion_counts(self, bambu_bridge):
        line = "[AMS_SWITCH]pull finish 0, tray_sw:0, len_det:0.265 m"
        assert self._say(bambu_bridge, line, 0x1800) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_state_machine_switch_does_NOT_count(self, bambu_bridge):
        # Emitted ~10 times in the seconds before the feed completes.
        line = ("[AMS_SWITCH]AMS_CTRL_state_switch finish, sucessful, "
                "err_code:0x00")
        for _ in range(10):
            self._say(bambu_bridge, line, 0x1800)
        assert bambu_bridge.last_finish(0) == (0, False, "")
        # Routine, so AFC.log only, and the repeats are deduped.
        assert bambu_bridge.logger.messages == [ams_echo(line)]
        assert bambu_bridge.logger.file_only == [ams_echo(line)[1]]

    def test_the_follower_dropping_does_NOT_count(self, bambu_bridge):
        line = ("[AMS_COMMON]mode: 4 -> 0 [AMS_SWITCH]assist finish 0, ref:0 "
                "[AMS_LED]other to idle 0")
        assert self._say(bambu_bridge, line, 0x1800) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_preload_completion_still_counts(self, bambu_bridge):
        line = "[AMS_PRELOAD]preload finish"
        assert self._say(bambu_bridge, line, 0x1800) == (1, True, line)
        assert bambu_bridge.logger.messages == [
            ("debug", "bridge: AMS staged the spool at its feeder"),
            ams_echo(line)]

    def test_a_real_finish_in_a_blob_of_noise_still_counts(self, bambu_bridge):
        # Narration arrives as several bracketed segments per line, so the completion routinely
        # shares a line with the noise above.
        line = ("[AMS_SWITCH]feed finish, buff_pos:1.29 [AMS_IDLE]set "
                "ams_state:2 --> 0 [AMS_SWITCH]AMS_CTRL_state_switch finish, "
                "sucessful, err_code:0x00")
        assert self._say(bambu_bridge, line, 0x1800) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_stalled_completion_is_still_reported_but_not_ok(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish -1, stall"
        assert self._say(bambu_bridge, line, 0x1800) == (1, False, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    # A stall is judged by how far it got

    def test_a_clean_finish_is_ok(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish, buff_pos:1.28, bldc_i:1.595A"
        assert self._say(bambu_bridge, line, 0x1800) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_the_ht_end_of_load_stall_is_ok(self, bambu_bridge):
        # Verbatim: 18 mm short of a 3619 mm path.
        line = ("[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m, "
                "tube_len:3.619 m")
        assert self._say(bambu_bridge, line, 0x1800) == (1, True, line)
        assert bambu_bridge.logger.messages == [
            self._stalled("3.60", "3.62"), self.HT_PATH, ams_echo(line)]

    def test_a_genuinely_short_stall_is_not_ok(self, bambu_bridge):
        # Verbatim shape of the unload that really did come up short.
        line = ("[AMS_SWITCH]feed finish -1, stall, len_det:3.283 m, "
                "tube_len:3.619 m")
        assert self._say(bambu_bridge, line, 0x1800) == (1, False, line)
        assert bambu_bridge.logger.messages == [
            self._stalled("3.28", "3.62"), self.HT_PATH, ams_echo(line)]

    def test_a_stall_at_the_very_start_is_not_ok(self, bambu_bridge):
        line = ("[AMS_SWITCH]feed finish -1, stall, len_det:0.050 m, "
                "tube_len:3.619 m")
        assert self._say(bambu_bridge, line, 0x1800) == (1, False, line)
        assert bambu_bridge.logger.messages == [
            self._stalled("0.05", "3.62"), self.HT_PATH, ams_echo(line)]

    def test_the_stored_measurement_is_used_when_the_line_omits_it(
            self, bambu_bridge):
        # A stall line without tube_len must still be judged against the right distance rather than
        # defaulting to failure.
        measured = "[AMS_SWITCH]old tube_len:3619 mm, list:3617,3645,0 mm"
        arrived = "[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m"
        short = "[AMS_SWITCH]feed finish -1, stall, len_det:1.000 m"
        assert self._say(bambu_bridge, measured, 0x1800) == (0, False, "")
        assert self._say(bambu_bridge, arrived, 0x1800) == (1, True, arrived)
        assert self._say(bambu_bridge, short, 0x1800) == (2, False, short)
        assert bambu_bridge.logger.messages == [
            self.HT_PATH, ams_echo(measured), ams_echo(arrived), ams_echo(short)]

    def test_a_stall_with_nothing_to_judge_against_stays_a_failure(
            self, bambu_bridge):
        # No len_det, no measurement: the safe reading is that it failed.
        line = "[AMS_SWITCH]feed finish -1, stall"
        assert self._say(bambu_bridge, line, 0x1800) == (1, False, line)
        assert bambu_bridge.tube_len(0x1800, 0) is None
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_clean_finish_sharing_the_line_wins(self, bambu_bridge):
        # Exactly what the HT emitted.
        line = ("[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m, "
                "tube_len:3.619 m [AMS_RFID] STEP,odom reset tray 0 "
                "[AMS_SWITCH]feed finish, buff_pos:1.28, bldc_i:1.600A")
        assert self._say(bambu_bridge, line, 0x1800) == (1, True, line)
        assert bambu_bridge.logger.messages == [
            self._stalled("3.60", "3.62"), self.HT_PATH, ams_echo(line)]

    def test_the_minus_one_form_alone_does_not_read_as_clean(self, bambu_bridge):
        # The clean-finish pattern must not match "feed finish -1".
        line = ("[AMS_SWITCH]feed finish -1, stall, len_det:0.100 m, "
                "tube_len:3.619 m")
        assert self._say(bambu_bridge, line, 0x1800) == (1, False, line)
        assert bambu_bridge.logger.messages == [
            self._stalled("0.10", "3.62"), self.HT_PATH, ams_echo(line)]

    def test_a_stalled_completion_still_bumps_the_sequence(self, bambu_bridge):
        # Whatever the verdict, the caller must learn the move ended, or it waits out the deadline
        # it was meant to be spared.
        line = "[AMS_SWITCH]feed finish -1, stall"
        self._say(bambu_bridge, "[AMS_SWITCH]feed finish, buff_pos:1.28", 0x1800)
        assert self._say(bambu_bridge, line, 0x1800) == (2, False, line)
        assert bambu_bridge.logger.messages == [
            ams_echo("[AMS_SWITCH]feed finish, buff_pos:1.28"), ams_echo(line)]

    # The [AMS_DEV] dialect's odometer completions

    def test_an_odom_reset_completes_a_feed(self, bambu_bridge):
        assert self._say(bambu_bridge, self.ODOM_RESET) == (1, True, self.ODOM_RESET)
        assert bambu_bridge._tray_gone == set()
        assert bambu_bridge.logger.messages == [ams_echo(self.ODOM_RESET)]
        assert bambu_bridge.logger.file_only == [ams_echo(self.ODOM_RESET)[1]]

    def test_the_tray_going_away_completes_a_retract(self, bambu_bridge):
        self._say(bambu_bridge, self.ODOM_RESET)     # engaged
        assert self._say(bambu_bridge, self.TRAY_GONE) == (2, True, self.TRAY_GONE)
        assert bambu_bridge._tray_gone == {None}
        assert bambu_bridge.logger.messages == [
            ams_echo(self.ODOM_RESET), ("debug", self.NO_TRAY),
            ams_echo(self.TRAY_GONE)]
        assert bambu_bridge.logger.file_only == [
            ams_echo(self.ODOM_RESET)[1], self.NO_TRAY,
            ams_echo(self.TRAY_GONE)[1]]

    def test_the_repeat_does_NOT_keep_completing(self, bambu_bridge):
        # Repeated at ~2 Hz.
        self._say(bambu_bridge, self.ODOM_RESET)
        self._say(bambu_bridge, self.TRAY_GONE)
        for _ in range(20):
            bambu_bridge.reactor.advance(0.5)
            self._say(bambu_bridge, self.STATE_SWITCH)
            self._say(bambu_bridge, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (2, True, self.TRAY_GONE)
        assert bambu_bridge.logger.messages == (
            [ams_echo(self.ODOM_RESET), ("debug", self.NO_TRAY),
             ams_echo(self.TRAY_GONE)]
            + [ams_echo(self.STATE_SWITCH), ("debug", self.NO_TRAY),
               ams_echo(self.TRAY_GONE)] * 20)
        assert bambu_bridge.logger.file_only == (
            [ams_echo(self.ODOM_RESET)[1], self.NO_TRAY,
             ams_echo(self.TRAY_GONE)[1]]
            + [ams_echo(self.STATE_SWITCH)[1], self.NO_TRAY,
               ams_echo(self.TRAY_GONE)[1]] * 20)

    def test_a_new_tray_re_arms_the_edge(self, bambu_bridge):
        # Load, unload, load, unload must give four completions, not two.
        for line in (self.ODOM_RESET, self.TRAY_GONE) * 2:
            self._say(bambu_bridge, line)
        assert bambu_bridge.last_finish(0) == (4, True, self.TRAY_GONE)
        assert bambu_bridge.logger.messages == [
            ams_echo(self.ODOM_RESET), ("debug", self.NO_TRAY),
            ams_echo(self.TRAY_GONE)] * 2

    def test_the_interleaved_state_lines_do_not_re_arm_it(self, bambu_bridge):
        # The churn alternates with "set ams state switch".
        self._say(bambu_bridge, self.TRAY_GONE)
        self._say(bambu_bridge, self.STATE_SWITCH)
        self._say(bambu_bridge, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (1, True, self.TRAY_GONE)
        assert bambu_bridge.logger.messages == [
            ("debug", self.NO_TRAY), ams_echo(self.TRAY_GONE),
            ams_echo(self.STATE_SWITCH), ("debug", self.NO_TRAY),
            ams_echo(self.TRAY_GONE)]

    def test_a_real_finish_line_also_re_arms_the_edge(self, bambu_bridge):
        # An HT-dialect completion means a tray is engaged again just as much as an odom reset does.
        finish = "[AMS_SWITCH]feed finish, buff_pos:1.28"
        self._say(bambu_bridge, self.TRAY_GONE)
        assert self._say(bambu_bridge, finish, 0x1800) == (2, True, finish)
        assert bambu_bridge._tray_gone == set()
        assert self._say(bambu_bridge, self.TRAY_GONE) == (3, True, self.TRAY_GONE)
        assert bambu_bridge.logger.messages == [
            ("debug", self.NO_TRAY), ams_echo(self.TRAY_GONE), ams_echo(finish),
            ("debug", self.NO_TRAY), ams_echo(self.TRAY_GONE)]

    def test_the_ht_blob_is_still_judged_as_a_finish_not_an_odom_reset(
            self, bambu_bridge):
        # The HT emits odom reset INSIDE its finish blob.
        line = ("[AMS_SWITCH]feed finish -1, stall, len_det:1.000 m, "
                "tube_len:3.619 m [AMS_RFID] STEP,odom reset tray 0")
        assert self._say(bambu_bridge, line, 0x1800) == (1, False, line)
        assert bambu_bridge.logger.messages == [
            self._stalled("1.00", "3.62"), self.HT_PATH, ams_echo(line)]

    def test_ordinary_dev_narration_is_not_a_completion(self, bambu_bridge):
        lines = ["[AMS_DEV] STEP2:feed tray 0 to switch",
                 "[AMS_IDLE]set ams state assist, mode:4",
                 "[AMS_DEV] STEP3:start,read all card"]
        for line in lines:
            self._say(bambu_bridge, line)
        assert bambu_bridge.last_finish(0) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(x) for x in lines]

    # The AMS 2 Pro's own words

    def test_pull_sucess_completes_an_unload(self, bambu_bridge):
        # The unit does NOT say "finish" on the way out.
        line = "[AMS_SWITCH]pull sucess,cond match,... bdc_i:0.464A;spd:-20.1cm/s"
        assert self._say(bambu_bridge, line) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_the_spaced_spelling_also_completes(self, bambu_bridge):
        line = "[AMS_SWITCH]pull sucess, cond match"
        assert self._say(bambu_bridge, line) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_the_state_machine_sucessful_still_does_NOT_complete(
            self, bambu_bridge):
        # Shares the misspelling and occurs 242 times in one night's log.
        line = ("[AMS_SWITCH]AMS_CTRL_state_switch finish, sucessful, "
                "err_code:0x80")
        for _ in range(5):
            self._say(bambu_bridge, line)
        assert bambu_bridge.last_finish(0) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_the_feed_completion_form_is_covered(self, bambu_bridge):
        line = ("[AMS_SWITCH]feed finish 0, mode:4, dw_len:3.508 m, idx_set:3, "
                "idx_ref:3")
        assert self._say(bambu_bridge, line) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_e_in_does_NOT_complete_a_move(self, bambu_bridge):
        # In both captures an err_code change follows within a second, so it may be an error report.
        line = "[AMS_SWITCH]e_in tray:0,buff_pos:-0.34,i:0.566A,len:1.670m"
        assert self._say(bambu_bridge, line) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_refill_is_not_mistaken_for_a_motion_completion(self, bambu_bridge):
        # It happens continuously during a print.
        line = "[AMS_SWITCH]BUFF,pos:0.10->0.74, det:28mm"
        for _ in range(10):
            self._say(bambu_bridge, line)
        assert bambu_bridge.last_finish(0) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    # Tray_now:255 is not a completion

    def test_the_state_line_does_NOT_complete_a_retract(self, bambu_bridge):
        line = "[AMS_COMMON]state:2,tray_now:255,tray_exit:1"
        assert self._say(bambu_bridge, line) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_it_does_not_complete_while_following_either(self, bambu_bridge):
        # The verbatim lines that disproved the reading: loaded and following.
        lines = ["[AMS_COMMON]state:4,tray_now:255,tray_exit:1",
                 "[AMS_SWITCH]tray:0, bldc slip, dw_pos:-0.000 m"]
        for line in lines:
            self._say(bambu_bridge, line)
        assert bambu_bridge.last_finish(0) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(x) for x in lines]

    def test_the_odometer_form_still_completes_one(self, bambu_bridge):
        # A boxed AMS's own marker is unaffected and still works.
        assert self._say(bambu_bridge, self.TRAY_GONE) == (1, True, self.TRAY_GONE)
        assert bambu_bridge.logger.messages == [
            ("debug", self.NO_TRAY), ams_echo(self.TRAY_GONE)]

    # Unaddressed narration

    def test_feed_finish_marks_success(self, bambu_bridge):
        line = "[AMS_SWITCH]feed finish,buff_pos:1.36"
        assert self._say(bambu_bridge, line, None) == (1, True, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_stall_marks_failure(self, bambu_bridge):
        # "-1" and "stall" say the move did not do what it was asked.
        line = "[AMS_SWITCH]feed finish -1, stall, len_det:1.156 m"
        assert self._say(bambu_bridge, line, None) == (1, False, line)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_sequence_increments_so_waiters_see_a_fresh_event(self, bambu_bridge):
        preload = "[AMS_PRELOAD]preload finish, sw_sta:1"
        feed = "[AMS_SWITCH]feed finish,buff_pos:1.2"
        assert self._say(bambu_bridge, preload, None) == (1, True, preload)
        assert self._say(bambu_bridge, feed, None) == (2, True, feed)
        assert bambu_bridge.logger.messages == [
            ("debug", "bridge: AMS staged the spool at its feeder"),
            ams_echo(preload), ams_echo(feed)]

    def test_non_finish_narration_leaves_it_alone(self, bambu_bridge):
        line = "[AMS_PMSM]mode:0->2"
        assert self._say(bambu_bridge, line, None) == (0, False, "")
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_suppressed_line_still_reaches_the_parsers(self, bambu_bridge):
        # The dedupe hides a byte-identical repeat from the log and nothing else.
        pull = "[AMS_SWITCH]pull sucess, mode change, mode:4"
        assert self._say(bambu_bridge, pull) == (1, True, pull)
        assert self._say(bambu_bridge, pull) == (2, True, pull)
        assert bambu_bridge.logger.messages == [ams_echo(pull)]

    # Several units on one bridge

    PULL = "[AMS_SWITCH]pull finish 0, tray_sw:0, len_det:0.265 m"
    PRELOAD = "[AMS_SWITCH]preload finish 0"

    @staticmethod
    def _from(bridge: BambuBridge, unit: int, *lines: str) -> None:
        """
        :param bridge: the bridge
        :param unit: the chain index the frames name, -1 when the bridge could not tell
        :param lines: what that boxed unit narrates
        """
        for line in lines:
            feed_amsdbg(bridge, line, addr=0x0700, unit=unit)

    def test_a_chain_mates_finish_is_not_this_units(self, bambu_bridge):
        self._from(bambu_bridge, 1, self.PRELOAD)
        assert bambu_bridge.last_finish(0) == (0, False, "")
        assert bambu_bridge.last_finish(1) == (1, True, self.PRELOAD)

    def test_a_chain_mates_finish_does_not_hide_this_units(self, bambu_bridge):
        self._from(bambu_bridge, 0, self.PULL)
        self._from(bambu_bridge, 1, self.PRELOAD)
        assert bambu_bridge.last_finish(0) == (1, True, self.PULL)
        assert bambu_bridge.last_finish(1) == (2, True, self.PRELOAD)

    def test_no_unit_asked_for_is_the_newest_of_any(self, bambu_bridge):
        self._from(bambu_bridge, 1, self.PRELOAD)
        self._from(bambu_bridge, 0, self.PULL)
        assert bambu_bridge.last_finish(0) == (2, True, self.PULL)

    def test_a_finish_of_no_known_unit_counts_for_every_unit(self, bambu_bridge):
        self._from(bambu_bridge, 0, self.PULL)
        self._from(bambu_bridge, -1, self.PRELOAD)
        assert bambu_bridge.last_finish(0) == (2, True, self.PRELOAD)
        assert bambu_bridge.last_finish(1) == (2, True, self.PRELOAD)

    def test_a_later_finish_of_the_unit_outranks_one_of_no_known_unit(self,
                                                                     bambu_bridge):
        self._from(bambu_bridge, -1, self.PRELOAD)
        self._from(bambu_bridge, 0, self.PULL)
        assert bambu_bridge.last_finish(0) == (2, True, self.PULL)
        assert bambu_bridge.last_finish(1) == (1, True, self.PRELOAD)

    def test_an_idle_chain_mate_does_not_hide_the_end_of_an_unload(self,
                                                                  bambu_bridge):
        # An idle unit says it has no tray about twice a second.
        self._from(bambu_bridge, 1, self.TRAY_GONE)
        self._from(bambu_bridge, 0, self.ODOM_RESET)
        self._from(bambu_bridge, 1, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (2, True, self.ODOM_RESET)
        self._from(bambu_bridge, 0, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (3, True, self.TRAY_GONE)

    def test_a_chain_mates_new_tray_does_not_make_a_repeat_new(self, bambu_bridge):
        self._from(bambu_bridge, 0, self.TRAY_GONE)
        self._from(bambu_bridge, 1, self.ODOM_RESET)
        self._from(bambu_bridge, 0, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (1, True, self.TRAY_GONE)

    def test_a_no_tray_line_of_no_known_unit_counts_once(self, bambu_bridge):
        self._from(bambu_bridge, -1, self.TRAY_GONE, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (1, True, self.TRAY_GONE)

    def test_a_no_tray_line_of_no_known_unit_is_taken_for_an_idle_units(
            self, bambu_bridge):
        self._from(bambu_bridge, 1, self.TRAY_GONE)
        self._from(bambu_bridge, -1, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (0, False, "")

    def test_a_new_tray_re_arms_a_no_tray_line_of_no_known_unit(self, bambu_bridge):
        self._from(bambu_bridge, -1, self.TRAY_GONE)
        self._from(bambu_bridge, 0, self.ODOM_RESET)
        self._from(bambu_bridge, -1, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (3, True, self.TRAY_GONE)

    def test_a_new_tray_of_no_known_unit_re_arms_every_unit(self, bambu_bridge):
        self._from(bambu_bridge, 0, self.TRAY_GONE)
        self._from(bambu_bridge, -1, self.ODOM_RESET)
        self._from(bambu_bridge, 0, self.TRAY_GONE)
        assert bambu_bridge.last_finish(0) == (3, True, self.TRAY_GONE)


class TestBambuBridgeChip:
    def test_none_before_the_info_frame(self, bambu_bridge):
        assert bambu_bridge.chip() is None

    def test_the_chip_it_named(self, bambu_bridge):
        bambu_bridge._info = {"evt": "info", "chip": "ESP32S3"}
        assert bambu_bridge.chip() == "ESP32S3"


class TestBambuBridgeLastSwitchFinish:
    def test_none_heard(self, bambu_bridge):
        assert bambu_bridge.last_switch_finish(0) == (0, "")

    SRL = "[AMS_SWITCH]SRL_state_switch finish, sucessful, err_code:0x00"
    CTRL = "[AMS_SWITCH]AMS_CTRL_state_switch finish, sucessful, err_code:0x00"

    def test_the_last_one_heard(self, bambu_bridge):
        for line in (self.SRL, self.SRL, self.CTRL):
            feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.last_switch_finish(0) == (3, self.CTRL)

    def test_a_failed_one_does_not_count(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]AMS_CTRL_state_switch finish, "
                                  "sucessful, err_code:0x80", addr=0x0700)
        assert bambu_bridge.last_switch_finish(0) == (0, "")

    def test_units_are_kept_apart(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, self.SRL, addr=0x0700, unit=1)
        assert bambu_bridge.last_switch_finish(0) == (0, "")
        feed_amsdbg(bambu_bridge, self.CTRL, addr=0x0700, unit=0)
        assert bambu_bridge.last_switch_finish(0) == (2, self.CTRL)
        assert bambu_bridge.last_switch_finish(1) == (1, self.SRL)
        assert bambu_bridge.last_switch_finish(0) == (2, self.CTRL)

    def test_one_of_no_known_unit_counts_for_every_unit(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, self.SRL, addr=0x0700, unit=0)
        feed_amsdbg(bambu_bridge, self.CTRL, addr=0x0700, unit=-1)
        assert bambu_bridge.last_switch_finish(0) == (2, self.CTRL)
        assert bambu_bridge.last_switch_finish(1) == (2, self.CTRL)


class TestBambuBridgeLastTrayRelease:
    """``tray_now`` -> 255 is the AMS 2's real unload completion."""

    @staticmethod
    def _narrate(bridge: BambuBridge, text: str, unit: Optional[int] = 0) -> None:
        """
        :param bridge: the bridge
        :param text: the AMS's narration, from 0x0700
        :param unit: the chain index the frame names; None leaves it out
        """
        feed_amsdbg(bridge, text, addr=0x0700, unit=unit)

    def test_the_release_edge_is_reported_with_the_tray_it_left(
            self, bambu_bridge):
        # Loaded on tray 1, exactly as the unit says it while unloading.
        loaded = "[AMS_COMMON]state:0,tray_now:1,tray_exit:7"
        # The release, verbatim from 14:22:32.
        release = ("[AMS_TRAY]tray[1] sw_sta update, 3 -> 1, u_in_out:2982,2509 "
                   "[AMS_COMMON]state:2,tray_now:255,tray_exit:7")
        self._narrate(bambu_bridge, loaded)
        assert bambu_bridge.last_tray_release(0) == (0, None)
        self._narrate(bambu_bridge, release)
        assert bambu_bridge.last_tray_release(0) == (1, 1)
        assert bambu_bridge.logger.messages == [ams_echo(loaded), ams_echo(release)]

    def test_the_resting_level_is_not_an_edge(self, bambu_bridge):
        # state:0,tray_now:255 is where the unit rests (120 hits in a day).
        line = "[AMS_COMMON]state:0,tray_now:255,tray_exit:7"
        for _ in range(5):
            self._narrate(bambu_bridge, line)
        assert bambu_bridge.last_tray_release(0) == (0, None)
        assert bambu_bridge._tray_now_by_unit == {0: 255}
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_one_line_carrying_the_whole_transition_still_counts(
            self, bambu_bridge):
        # A frame can hold several [AMS_COMMON] segments.
        line = ("[AMS_COMMON]state:0,tray_now:0,tray_exit:7 "
                "[AMS_COMMON]state:2,tray_now:255,tray_exit:7")
        self._narrate(bambu_bridge, line)
        assert bambu_bridge.last_tray_release(0) == (1, 0)
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_each_unload_advances_the_sequence_once(self, bambu_bridge):
        release = "[AMS_COMMON]state:2,tray_now:255,tray_exit:7"
        expected: List[LogLine] = []
        for tray in (1, 0, 1):
            loaded = f"[AMS_COMMON]state:0,tray_now:{tray},tray_exit:7"
            self._narrate(bambu_bridge, loaded)
            self._narrate(bambu_bridge, release)
            expected += [ams_echo(loaded), ams_echo(release)]
        assert bambu_bridge.last_tray_release(0) == (3, 1)
        assert bambu_bridge.logger.messages == expected

    def test_units_are_kept_apart(self, bambu_bridge):
        # Both boxed units answer on 0x0700, so only the narration's own unit index separates them.
        lines = [("[AMS_COMMON]state:0,tray_now:1,tray_exit:7", 0),
                 ("[AMS_COMMON]state:0,tray_now:3,tray_exit:7", 1),
                 ("[AMS_COMMON]state:2,tray_now:255,tray_exit:7", 1)]
        for text, unit in lines:
            self._narrate(bambu_bridge, text, unit=unit)
        assert bambu_bridge.last_tray_release(0) == (0, None)   # untouched
        assert bambu_bridge.last_tray_release(1) == (1, 3)
        assert bambu_bridge._tray_now_by_unit == {0: 1, 1: 255}
        assert bambu_bridge.logger.messages == [ams_echo(t) for t, _u in lines]

    def test_unattributed_narration_is_dropped_not_applied_broadly(
            self, bambu_bridge):
        # This ends a move.
        lines = ["[AMS_COMMON]state:0,tray_now:1", "[AMS_COMMON]state:2,tray_now:255"]
        for line in lines:
            self._narrate(bambu_bridge, line, unit=-1)
        assert bambu_bridge.last_tray_release(0) == (0, None)
        assert bambu_bridge._tray_now_by_unit == {}
        assert bambu_bridge.logger.messages == [ams_echo(x) for x in lines]

    def test_a_spool_insert_still_produces_an_edge(self, bambu_bridge):
        # Verbatim from 19:19:02: an insert, not an unload.
        loaded = "[AMS_COMMON]state:0,tray_now:2,tray_exit:5"
        insert = ("[AMS_TRAY]tray[2] sw_sta update, 3 -> 1, u_in_out:3074,2508 "
                  "[AMS_COMMON]state:3,tray_now:255,tray_exit:5")
        self._narrate(bambu_bridge, loaded)
        self._narrate(bambu_bridge, insert)
        assert bambu_bridge.last_tray_release(0) == (1, 2)
        assert bambu_bridge.logger.messages == [ams_echo(loaded), ams_echo(insert)]


class TestBambuBridgeNarratesTray:
    def test_a_unit_is_known_once_it_says_its_tray(self, bambu_bridge):
        assert bambu_bridge.narrates_tray(1) is False
        line = "[AMS_COMMON]state:0,tray_now:1,tray_exit:7"
        feed_amsdbg(bambu_bridge, line, addr=0x0700, unit=1)
        assert bambu_bridge.narrates_tray(1) is True
        assert bambu_bridge.logger.messages == [ams_echo(line)]

    def test_a_chain_mate_is_not_taken_for_it(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, "[AMS_COMMON]state:0,tray_now:1,tray_exit:7",
                    addr=0x0700, unit=1)
        assert bambu_bridge.narrates_tray(0) is False

    def test_a_unit_whose_narration_names_no_tray(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, "[AMS_DEV] odom tray_id error 255", addr=0x0700,
                    unit=0)
        assert bambu_bridge.narrates_tray(0) is False

    def test_no_unit_named(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, "[AMS_COMMON]state:0,tray_now:1,tray_exit:7",
                    addr=0x0700, unit=0)
        assert bambu_bridge.narrates_tray(None) is False


class TestBambuBridgeKeepSaid:
    def test_a_line_is_kept_with_its_unit_and_time(self, bambu_bridge):
        bambu_bridge._keep_said("pull tray 2 from switch", 1, 104.5)
        assert list(bambu_bridge._said) == [
            [104.5, 1, "pull tray 2 from switch", 1]]

    def test_a_repeat_folds_into_its_entry(self, bambu_bridge):
        bambu_bridge._keep_said("odom tray_id error 255", 0, 104.5)
        bambu_bridge._keep_said("odom tray_id error 255", 0, 105.0)
        bambu_bridge._keep_said("odom tray_id error 255", 0, 105.5)
        assert list(bambu_bridge._said) == [
            [105.5, 0, "odom tray_id error 255", 3]]

    def test_the_same_line_from_another_unit_is_its_own_entry(
            self, bambu_bridge):
        bambu_bridge._keep_said("odom tray_id error 255", 0, 104.5)
        bambu_bridge._keep_said("odom tray_id error 255", 1, 105.0)
        assert list(bambu_bridge._said) == [
            [104.5, 0, "odom tray_id error 255", 1],
            [105.0, 1, "odom tray_id error 255", 1]]

    def test_another_line_from_the_same_unit_is_its_own_entry(
            self, bambu_bridge):
        bambu_bridge._keep_said("pull tray 2 from switch", 0, 104.5)
        bambu_bridge._keep_said("odom tray_id error 255", 0, 105.0)
        assert list(bambu_bridge._said) == [
            [104.5, 0, "pull tray 2 from switch", 1],
            [105.0, 0, "odom tray_id error 255", 1]]

    def test_only_the_newest_lines_are_kept(self, bambu_bridge):
        # NARRATION_KEPT (24) of them.
        for i in range(26):
            bambu_bridge._keep_said(f"line {i}", 0, 100.0 + i)
        assert [entry[2] for entry in bambu_bridge._said] == [
            f"line {i}" for i in range(2, 26)]


class TestBambuBridgeSaidSince:
    @staticmethod
    def _bridge(bambu_bridge: BambuBridge) -> BambuBridge:
        """
        :param bambu_bridge: a bridge
        :return BambuBridge: it, having heard unit 0, unit 1 and a line with no unit named
        """
        bambu_bridge._keep_said("early", 0, 100.0)
        bambu_bridge._keep_said("mate", 1, 110.0)
        bambu_bridge._keep_said("unnamed", None, 111.0)
        bambu_bridge._keep_said("late", 0, 112.0)
        bambu_bridge._keep_said("late", 0, 113.0)
        return bambu_bridge

    def test_a_units_lines_from_a_time_on(self, bambu_bridge):
        # With those that no unit was named for.
        bridge = self._bridge(bambu_bridge)
        assert bridge.said_since(110.0, 0) == [("unnamed", 1), ("late", 2)]
        assert bridge.said_since(110.0, 1) == [("mate", 1), ("unnamed", 1)]
        assert bridge.said_since(100.0, 0) == [("early", 1), ("unnamed", 1), ("late", 2)]

    def test_a_line_is_dated_by_when_it_was_last_heard(self, bambu_bridge):
        bridge = self._bridge(bambu_bridge)
        assert bridge.said_since(113.0, 0) == [("late", 2)]
        assert bridge.said_since(113.1, 0) == []

    def test_another_units_lines_are_left_out(self, bambu_bridge):
        bridge = self._bridge(bambu_bridge)
        assert bridge.said_since(0.0, 0) == [("early", 1), ("unnamed", 1),
                                                  ("late", 2)]
        assert bridge.said_since(0.0, 1) == [("mate", 1), ("unnamed", 1)]

    def test_nothing_heard(self, bambu_bridge):
        assert bambu_bridge.said_since(0.0, 0) == []


class TestBambuBridgeFswitchSeq:
    def test_none_heard(self, bambu_bridge):
        assert bambu_bridge.fswitch_seq() == 0

    def test_the_count_heard(self, bambu_bridge):
        bambu_bridge._fswitch_seq = 3
        assert bambu_bridge.fswitch_seq() == 3


class TestBambuBridgeMotionUnit:
    def test_no_motion_report_yet_is_none(self, bambu_bridge):
        assert bambu_bridge.motion_unit() is None
        assert bambu_bridge.logger.messages == []

    def test_a_motion_report_names_its_unit_until_the_next_status_frame(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"status","units":[{"n":0},{"n":1}]}')
        assert bridge.motion_unit() is None
        bridge.handle_line('{"evt":"mot","u":1,"m":1,"ph":1}')
        assert bridge._mot_unit == 1
        assert bridge.motion_unit() == 1
        bridge.handle_line('{"evt":"status","units":[{"n":0},{"n":1}]}')
        assert bridge._mot_unit is None
        assert bridge.motion_unit() is None
        assert bridge.logger.messages == [REQUEST_INFO_LOG]


class TestBambuBridgeMotionEntry:
    def test_another_units_entry_is_left_alone(self):
        entry = {"n": 0, "odom": 100, "buff": 20}
        report = {"u": 1, "odom": 1490, "buff": 81}
        assert BambuBridge._motion_entry(entry, report) is entry
        assert entry == {"n": 0, "odom": 100, "buff": 20}

    def test_the_units_own_reading_and_odometer_are_folded_in(self):
        entry = {"n": 1, "odom": 5, "buff": 20}
        out = BambuBridge._motion_entry(entry, {"u": 1, "odom": 1490,
                                                "buff": 81})
        assert out == {"n": 1, "odom": 1490, "buff": 81}
        assert entry == {"n": 1, "odom": 5, "buff": 20}     # not edited in place

    def test_a_report_with_no_odometer_keeps_the_entrys(self):
        out = BambuBridge._motion_entry({"n": 1, "odom": 5, "buff": 20},
                                        {"u": 1, "buff": 81})
        assert out == {"n": 1, "odom": 5, "buff": 81}

    def test_a_report_with_no_reading_keeps_the_entrys(self):
        out = BambuBridge._motion_entry({"n": 1, "odom": 5, "buff": 20},
                                        {"u": 1, "odom": 1490})
        assert out == {"n": 1, "odom": 1490, "buff": 20}

    def test_an_entry_with_no_reading_of_its_own_is_given_none(self):
        # The report then carries the bus-wide value, which may be another unit's buffer.
        out = BambuBridge._motion_entry({"n": 1, "odom": 5},
                                        {"u": 1, "odom": 1490, "buff": 81})
        assert out == {"n": 1, "odom": 1490}


class TestBambuBridgeMergeMotion:
    def test_a_report_before_any_status_frame_is_dropped(self, bambu_bridge):
        bambu_bridge._merge_motion({"evt": "mot", "u": 0, "buff": 81})
        assert bambu_bridge._latest is None
        assert bambu_bridge._mot_unit is None
        assert bambu_bridge.logger.messages == []

    def test_the_report_is_folded_into_the_frame_and_its_unit(self,
                                                              bambu_bridge):
        frame = {"evt": "status", "buff": 20, "buffn": 7,
                 "units": [{"n": 0, "odom": 100, "buff": 20},
                           {"n": 1, "odom": 5, "buff": 60}]}
        bambu_bridge._latest = frame
        bambu_bridge._merge_motion({"evt": "mot", "u": 1, "buff": 81,
                                    "buffn": 9, "odom": 1490})
        assert bambu_bridge._latest == {
            "evt": "status", "buff": 81, "buffn": 9,
            "units": [{"n": 0, "odom": 100, "buff": 20},
                      {"n": 1, "odom": 1490, "buff": 81}]}
        assert bambu_bridge._latest is not frame
        assert frame["units"][1] == {"n": 1, "odom": 5, "buff": 60}
        assert bambu_bridge._mot_unit == 1
        assert bambu_bridge.logger.messages == []

    def test_a_report_with_no_reading_leaves_the_frames_own(self,
                                                            bambu_bridge):
        bambu_bridge._latest = {"evt": "status", "buff": 20, "buffn": 7,
                                "units": [{"n": 0, "odom": 100}]}
        bambu_bridge._merge_motion({"evt": "mot", "u": 0, "odom": 130})
        assert bambu_bridge._latest == {
            "evt": "status", "buff": 20, "buffn": 7,
            "units": [{"n": 0, "odom": 130}]}
        assert bambu_bridge._mot_unit == 0
        assert bambu_bridge.logger.messages == []


class TestBambuBridgeLastAssistDone:
    def test_none_heard(self, bambu_bridge):
        assert bambu_bridge.last_assist_done(0) == 0

    def test_a_units_own_line_counts_for_it_alone(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]assist finish 12", unit=1)
        assert [bambu_bridge.last_assist_done(unit) for unit in (0, 1)] == [0, 1]
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]assist finish 13", unit=0)
        assert [bambu_bridge.last_assist_done(unit) for unit in (0, 1)] == [2, 1]

    def test_a_line_tied_to_no_unit_counts_for_all(self, bambu_bridge):
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]assist finish 12", unit=1)
        feed_amsdbg(bambu_bridge, "[AMS_SWITCH]assist finish 13")
        assert [bambu_bridge.last_assist_done(unit) for unit in (0, 1)] == [2, 2]


class TestBambuBridgeLatestStatus:
    def test_latest_status_is_a_copy(self, monkeypatch):
        seen: List[dict] = []
        bridge = make_bambu_bridge(monkeypatch, listener=seen.append)
        assert bridge.latest_status() is None
        bridge.handle_line('{"evt":"status","online":true,"slots":[]}')
        snap = bridge.latest_status()
        assert snap == {"evt": "status", "online": True, "slots": []}
        snap["online"] = False
        assert bridge.latest_status()["online"] is True   # cache untouched
        # The listeners get the frame itself, on the reactor.
        assert seen == []
        bridge.reactor.run_callbacks()
        assert seen == [{"evt": "status", "online": True, "slots": []}]
        # The first status frame of a connection asks for the board's info.
        assert bridge.logger.messages == [
            ("debug", 'BridgeBox: request_info -> sent {"cmd":"info"}')]


class TestBambuBridgeHeardS:
    STATUS = '{"evt":"status","units":[{"n":0,"odom":5}]}'
    MOTION = '{"evt":"mot","u":0,"odom":11}'

    @pytest.mark.parametrize("report", [STATUS, MOTION], ids=["status frames", "motion reports"])
    def test_it_stands_still_while_the_bridge_is_silent(self, monkeypatch, report):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(self.STATUS)
        began = bridge.heard_s()
        heard = []
        for after, comes in ((0.5, True), (0.6, False), (0.1, False), (3.0, False), (0.0, True),
                             (0.2, False)):
            bridge.reactor.advance(after)
            if comes:
                bridge.handle_line(report)
            heard.append(bridge.heard_s() - began)
        # 0.7s of the 3.7s without a report count.
        assert heard == pytest.approx([0.5, 1.1, 1.2, 1.2, 1.2, 1.4])

    def test_what_says_nothing_of_the_units_does_not_count(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(self.STATUS)
        bridge.reactor.advance(3.0)
        silent = bridge.heard_s()
        bridge.handle_line('{"evt":"raw","rx":"00"}')
        bridge.reactor.advance(0.3)
        assert bridge.heard_s() == silent


class TestBambuBridgeWriteRaw:
    class _TimedPort(FakeSerial):
        """Records the write timeout that each write ran with."""

        def __init__(self) -> None:
            super().__init__()
            self.timeouts_seen: List[float] = []

        def write(self, data: bytes) -> int:
            self.timeouts_seen.append(self._write_timeout)
            return super().write(data)

    @staticmethod
    def _running(monkeypatch: pytest.MonkeyPatch, port: FakeSerial) -> BambuBridge:
        """:return BambuBridge: a started bridge on ``port``, without its threads"""
        bridge = make_bambu_bridge(monkeypatch)
        bridge._serial, bridge._run = port, True
        return bridge

    def test_no_port_writes_nothing(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        assert bridge.write_raw(b"image") is False
        assert bridge.logger.messages == []

    def test_queued_writes_that_do_not_drain_stop_it(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        monkeypatch.setattr(bridge, "_drain_writes", lambda: False)
        assert bridge.write_raw(b"image") is False
        assert bridge._serial.written == []
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: queued writes did not drain; not starting the image")]

    def test_written_with_the_long_timeout(self, monkeypatch):
        port = self._TimedPort()
        bridge = self._running(monkeypatch, port)
        assert bridge.write_raw(b"abc") is True
        assert (port.written, port.timeouts_seen) == ([b"abc"], [5.0])
        assert port._write_timeout == 0.5
        assert bridge.logger.messages == []

    def test_a_busy_bridge_stops_the_transfer(self, monkeypatch):
        port = FakeSerial(fail_write=_SerialTimeout("write timeout"))
        bridge = self._running(monkeypatch, port)
        assert bridge.write_raw(b"abc") is False
        assert bridge._serial is port
        assert port._write_timeout == 0.5
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: busy mid-transfer: write timeout")]

    def test_a_failed_write_drops_the_port(self, monkeypatch):
        port = FakeSerial(fail_write=OSError("unplugged"))
        bridge = self._running(monkeypatch, port)
        assert bridge.write_raw(b"abc") is False
        assert bridge._serial is None
        assert port.closed is True
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: firmware write failed: unplugged; reconnecting"),
            ("debug", "BridgeBox: firmware write")]


class TestBambuBridgeSend:
    def test_queues_the_json_line(self, bambu_bridge):
        # send() runs on the reactor and only queues.
        bambu_bridge.send({"cmd": "select", "slot": 2})
        assert bambu_bridge._serial.written == []
        assert bambu_bridge._wq.get_nowait() == b'{"cmd": "select", "slot": 2}\n'
        assert bambu_bridge._wq.empty()
        assert bambu_bridge.logger.messages == []

    @pytest.mark.parametrize("cmd", ["capscan", "cali", "reid", "scan"])
    def test_scan_and_measure_traffic_lands_in_the_log(self, bambu_bridge, cmd):
        # What we asked the unit and what it answered, in full and off the console.
        bambu_bridge.send({"cmd": cmd, "unit": 0, "slot": 1})
        bambu_bridge.handle_line(json.dumps({"evt": cmd, "unit": 0, "slot": 1}))
        sent = f'BridgeBox: sent {{"cmd": "{cmd}", "slot": 1, "unit": 0}}'
        answer = f'BridgeBox: bridge answered {{"evt": "{cmd}", "slot": 1, "unit": 0}}'
        assert bambu_bridge.logger.messages == [("debug", sent), ("debug", answer)]
        assert bambu_bridge.logger.file_only == [sent, answer]

    def test_a_filament_switchs_answer_lands_in_the_log(self, bambu_bridge):
        bambu_bridge.handle_line('{"evt":"fswitch","seen":true,"route":2}')
        answer = 'BridgeBox: bridge answered {"evt": "fswitch", "route": 2, "seen": true}'
        assert bambu_bridge.logger.messages == [("debug", answer)]
        assert bambu_bridge.logger.file_only == [answer]

    def test_send_without_serial_is_noop(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge.send({"cmd": "stop"})                # no raise, nothing queued
        assert bridge._wq.empty()
        # Never connected yet: the start, not an outage, so no warning
        assert bridge.logger.messages == [
            ("info", "BridgeBox: the link is down -- dropped stop, and anything else sent until it "
                     "is back")]

    def test_first_dropped_command_says_so_once_per_outage(self, bambu_bridge):
        # Silence was the bug.
        bambu_bridge._drop_port()
        assert bambu_bridge._down_epoch == 1
        for _ in range(5):
            bambu_bridge.send({"cmd": "status"})
        assert bambu_bridge.logger.messages == [
            ("warning", "BridgeBox: the link is down -- dropped status, and anything else sent "
                        "until it is back")]
        # Back, then gone again: a NEW outage speaks again.
        bambu_bridge._serial = bambu_bridge._serial_factory()
        bambu_bridge._drop_port()
        assert bambu_bridge._down_epoch == 2
        bambu_bridge.send({"cmd": "feed"})
        assert bambu_bridge._wq.empty()
        assert bambu_bridge.logger.messages == [
            ("warning", "BridgeBox: the link is down -- dropped status, and anything else sent "
                        "until it is back"),
            ("warning", "BridgeBox: the link is down -- dropped feed, and anything else sent until "
                        "it is back")]

    def test_a_held_link_drops_a_send_without_a_word(self, bambu_bridge):
        # The updater has the bridge, so a send going nowhere is expected.
        bambu_bridge.hold(30.0)
        bambu_bridge.send({"cmd": "status"})
        assert bambu_bridge._wq.empty()
        assert bambu_bridge.logger.messages == []
        # The outage is left unmarked...
        assert (bambu_bridge._down_epoch, bambu_bridge._drop_logged_epoch) == (1, -1)
        # ...so once the hold is over, a send to the still-closed link says so.
        bambu_bridge.reactor.advance(30.0)
        bambu_bridge.send({"cmd": "feed"})
        assert bambu_bridge._wq.empty()
        assert bambu_bridge._drop_logged_epoch == 1
        assert bambu_bridge.logger.messages == [
            ("warning", "BridgeBox: the link is down -- dropped feed, and anything else sent until "
                        "it is back")]

    def test_a_board_that_restarts_as_asked_drops_a_send_without_a_word(self, bambu_bridge):
        # The restart itself is in the log, so a send going nowhere is expected.
        bambu_bridge._restart_began()
        bambu_bridge._drop_port()
        bambu_bridge.logger.messages.clear()
        bambu_bridge.reactor.advance(29.9)
        bambu_bridge.send({"cmd": "status"})
        assert bambu_bridge._wq.empty()
        assert bambu_bridge.logger.messages == []
        # One that stays away is worth a warning.
        bambu_bridge.reactor.advance(0.1)
        bambu_bridge.send({"cmd": "feed"})
        assert bambu_bridge._wq.empty()
        assert bambu_bridge.logger.messages == [
            ("warning", "BridgeBox: the link is down -- dropped feed, and anything else sent until "
                        "it is back")]

    def test_a_hold_alone_does_not_drop_a_send_on_an_open_port(self, bambu_bridge):
        # A hold landing while the reader opens a port: until the reader drops it, sends go out.
        bambu_bridge.hold(30.0)
        bambu_bridge._serial = FakeSerial()
        bambu_bridge.send({"cmd": "status"})
        assert bridge_sent(bambu_bridge) == [{"cmd": "status"}]
        assert bambu_bridge._drop_logged_epoch == -1
        assert bambu_bridge.logger.messages == []

    def test_a_firmware_transfer_drops_other_commands(self, bambu_bridge):
        bambu_bridge._fw_raw = True
        bambu_bridge.send({"cmd": "status"})
        assert bambu_bridge._wq.empty()
        assert bambu_bridge.logger.messages == [
            ("debug", "BridgeBox: dropped status during a firmware transfer")]

    def test_a_firmware_transfer_passes_firmware_commands(self, bambu_bridge):
        bambu_bridge._fw_raw = True
        bambu_bridge.send({"cmd": "fwend", "crc": 1})
        assert bridge_sent(bambu_bridge) == [{"cmd": "fwend", "crc": 1}]
        assert bambu_bridge.logger.messages == []

    def test_a_restart_command_expects_the_reset(self, bambu_bridge):
        bambu_bridge.send({"cmd": "reset"})
        assert bambu_bridge._expect_reset is True
        assert bridge_sent(bambu_bridge) == [{"cmd": "reset"}]

    def test_another_command_expects_no_reset(self, bambu_bridge):
        bambu_bridge.send({"cmd": "status"})
        assert bambu_bridge._expect_reset is False

    def test_a_full_queue_drops_the_command(self, bambu_bridge):
        while not bambu_bridge._wq.full():
            bambu_bridge._wq.put_nowait(b"x")
        bambu_bridge.send({"cmd": "status"})
        assert bambu_bridge._wq.qsize() == 512
        assert bambu_bridge.logger.messages == [
            ("warning", "BridgeBox: write queue full, dropped status")]


class TestBambuBridgeNoteChamber:
    LINE = ("[AMS_CHMB]s:2|rf:55,0|vt:44.0|ap:35.3|hts:34,31,00|pw:100"
            "|ad:2|wd:0000|fa:98|t:70")
    LINE_SAID = ("debug", "BambuAMS_1: drying -- chamber 44.0C, ad 2, "
                          "humidity 34%, target 55C")

    @pytest.fixture
    def unit_bridge(self, monkeypatch: pytest.MonkeyPatch) -> BambuBridge:
        """:return BambuBridge: a bridge speaking for BambuAMS_1"""
        return make_bambu_bridge(monkeypatch, name="BambuAMS_1")

    def test_chamber_telemetry_updates_the_units_record(self, unit_bridge):
        unit_bridge._note_chamber("[AMS_CHMB]s:2, rf:55, cd:55, vt:23.1, ap:22.0", 2, 100.0)
        assert unit_bridge._chmb_by_unit == {
            2: {"temp": 23.1, "seen": 100.0, "state": 2, "target": 55.0}}
        assert unit_bridge._last_chmb_t == 100.0
        assert unit_bridge.logger.messages == [
            ("debug", "BambuAMS_1: drying -- chamber 23.1C, target 55C")]

    def test_humidity_comes_from_ht_not_the_suffix_on_vt(self, unit_bridge):
        # A real AMS HT line.
        unit_bridge._note_chamber("[AMS_CHMB]s:2|rf:55|vt:22.4,00|ap:22.3|ht:60,22|pw:000|ad:2|t:7",
                                  2, 100.0)
        assert unit_bridge._chmb_by_unit == {
            2: {"temp": 22.4, "seen": 100.0, "state": 2, "target": 55.0,
                "humidity": 60, "ad_n": 2}}
        assert unit_bridge.logger.messages == [
            ("debug", "BambuAMS_1: drying -- chamber 22.4C, ad 2, "
                     "humidity 60%, target 55C")]

    def test_humidity_tracks_the_chamber_over_a_cycle(self, unit_bridge):
        # From a real cycle.
        seen: List[int] = []
        for t, vt, ht in ((7, 22.4, 60), (67, 33.2, 55),
                          (127, 55.6, 40), (178, 52.7, 31)):
            unit_bridge._note_chamber(f"[AMS_CHMB]s:2|rf:55|vt:{vt},00|ap:30.0|ht:{ht},22|t:{t}", 2,
                                      100.0 + t)
            seen.append(unit_bridge._chmb_by_unit[2]["humidity"])
        assert seen == [60, 55, 40, 31]
        # The console line is once a minute: the fourth is 51 s after the third.
        assert unit_bridge.logger.messages == [
            ("debug", "BambuAMS_1: drying -- chamber 22.4C, humidity "
                     "60%, target 55C"),
            ("debug", "BambuAMS_1: drying -- chamber 33.2C, humidity "
                     "55%, target 55C"),
            ("debug", "BambuAMS_1: drying -- chamber 55.6C, humidity "
                     "40%, target 55C")]

    def test_the_hts_spelling_is_read_too(self, unit_bridge):
        # Same field under a firmware that appends a third value.
        unit_bridge._note_chamber("[AMS_CHMB]s:2, rf:55, cd:55, vt:23.1, ap:23.0, hts:46,23,0 "
                                  "pw:100", 2, 100.0)
        assert unit_bridge._chmb_by_unit == {
            2: {"temp": 23.1, "seen": 100.0, "state": 2, "target": 55.0,
                "humidity": 46}}
        assert unit_bridge.logger.messages == [
            ("debug", "BambuAMS_1: drying -- chamber 23.1C, humidity "
                     "46%, target 55C")]

    def test_a_line_without_humidity_records_none(self, unit_bridge):
        # Not every model reports it.
        unit_bridge._note_chamber("[AMS_CHMB]s:2|rf:55,0|vt:44.0|ap:35.3|pw:100|ad:2", 2, 100.0)
        assert unit_bridge._chmb_by_unit == {
            2: {"temp": 44.0, "seen": 100.0, "state": 2, "target": 55.0,
                "ad_n": 2}}
        assert unit_bridge.logger.messages == [
            ("debug", "BambuAMS_1: drying -- chamber 44.0C, ad 2, "
                     "target 55C")]

    def test_unparseable_chamber_numbers_leave_the_record_alone(self, unit_bridge):
        unit_bridge._note_chamber("[AMS_CHMB]s:x, rf:y|vt:z", 2, 100.0)
        assert unit_bridge._chmb_by_unit == {}
        assert unit_bridge._last_chmb_t == 0.0
        assert unit_bridge.logger.messages == []

    def test_unit_keyed_record_is_stored(self, unit_bridge):
        unit_bridge._note_chamber(self.LINE, 2, 100.0)
        assert unit_bridge._chmb_by_unit == {
            2: {"temp": 44.0, "seen": 100.0, "state": 2, "target": 55.0,
                "humidity": 34, "ad_n": 2}}
        assert unit_bridge.logger.messages == [self.LINE_SAID]

    def test_two_units_do_not_overwrite_each_other(self, unit_bridge):
        other = self.LINE.replace("vt:44.0", "vt:22.5").replace("rf:55", "rf:65")
        unit_bridge._note_chamber(self.LINE, 2, 100.0)
        unit_bridge._note_chamber(other, 0, 101.0)
        assert unit_bridge._chmb_by_unit == {
            2: {"temp": 44.0, "seen": 100.0, "state": 2, "target": 55.0,
                "humidity": 34, "ad_n": 2},
            0: {"temp": 22.5, "seen": 101.0, "state": 2, "target": 65.0,
                "humidity": 34, "ad_n": 2}}
        # One drying line a minute, whichever unit is speaking.
        assert unit_bridge.logger.messages == [self.LINE_SAID]

    def test_an_unattributed_line_stores_nothing(self, unit_bridge):
        # Unit -1 (None here) is an ambiguous stray.
        unit_bridge._note_chamber(self.LINE, None, 100.0)
        assert unit_bridge._chmb_by_unit == {}
        assert unit_bridge.logger.messages == [self.LINE_SAID]

    def test_a_self_check_reading_goes_to_the_log(self, bambu_bridge):
        bambu_bridge._note_chamber("[AMS_CHMB] res:12.5, i_avr:0.81", None, 100.0)
        assert bambu_bridge.logger.messages == [
            ("debug", "bridge: selfcheck | res:12.5, i_avr:0.81")]

    def test_a_chamber_line_without_a_reading_is_not_a_self_check(self, bambu_bridge):
        bambu_bridge._note_chamber("[AMS_CHMB] fan on", None, 100.0)
        assert bambu_bridge.logger.messages == []

    def test_the_heaters_counts_and_voltage_are_kept(self, unit_bridge):
        unit_bridge._note_chamber("[AMS_CHMB]s:2|rf:55|vt:48.5 ad:1203,3.1", 1, 100.0)
        assert unit_bridge._chmb_by_unit == {
            1: {"temp": 48.5, "seen": 100.0, "state": 2, "target": 55.0, "ad_n": 1203,
                "ad_v": 3.1}}
        assert unit_bridge.logger.messages == [
            ("debug", "BambuAMS_1: drying -- chamber 48.5C, ad 1203/3.1, target 55C")]


class TestBambuBridgeNotePathLen:

    def test_a_path_length_is_kept_for_the_active_unit(self, bambu_bridge):
        bambu_bridge.set_active_unit(1)
        bambu_bridge._note_path_len("[AMS_SWITCH]dw_len:1.25 m", 0x0700, None)
        bambu_bridge._note_path_len("[AMS_SWITCH]dw_len:1.50 m", 0x0700, None)
        assert bambu_bridge.dw_len(1) == (1500.0, 2, 0x0700)

    def test_a_path_length_is_kept_for_the_unit_the_line_names(self, bambu_bridge):
        bambu_bridge.set_active_unit(1)
        bambu_bridge._note_path_len("[AMS_SWITCH]dw_len:1.25 m", 0x0700, 2)
        assert bambu_bridge.dw_len(1) == (None, 0, 0)
        assert bambu_bridge.dw_len(2) == (1250.0, 1, 0x0700)

    def test_a_path_length_with_no_active_unit_is_not_kept(self, bambu_bridge):
        bambu_bridge._note_path_len("[AMS_SWITCH]dw_len:1.25 m", 0x0700, None)
        assert bambu_bridge._dw_by_unit == {}

    def test_a_zero_path_length_is_not_kept(self, bambu_bridge):
        bambu_bridge.set_active_unit(1)
        bambu_bridge._note_path_len("[AMS_SWITCH]dw_len:0.00 m", 0x0700, None)
        assert bambu_bridge._dw_by_unit == {}


class TestBambuBridgeSayInWords:
    AUTH = "[AMS_DEV] STEP:card auth success!"
    AUTH_SAID = ("debug", "BambuAMS_1: AMS: tag authenticated")
    #: A line that still reaches the console: the unit raising an error.
    RAISED = "[AMS_SWITCH]err_code:0x00 -> 0x12"
    RAISED_SAID = ("info", "BambuAMS_1: AMS raised error 0x12")
    NO_TRAY = "[AMS_RFID]STEP3,odom tray_id error 0"
    NO_TRAY_SAID = ("BambuAMS_1: AMS: asked to move with NO TRAY "
                    "SELECTED -- the unit rejected the command")

    @pytest.fixture
    def unit_bridge(self, monkeypatch: pytest.MonkeyPatch) -> BambuBridge:
        """:return BambuBridge: a bridge speaking for BambuAMS_1"""
        return make_bambu_bridge(monkeypatch, name="BambuAMS_1")

    def test_a_matched_line_is_rendered_in_english(self, unit_bridge):
        unit_bridge._say_in_words(self.RAISED, None, 100.0)
        assert unit_bridge.logger.messages == [self.RAISED_SAID]
        assert unit_bridge._last_human == self.RAISED_SAID[1]
        assert unit_bridge._last_human_t == 100.0

    def test_a_routine_step_goes_to_the_log_only(self, unit_bridge):
        # The steps of a normal load or scan are AFC.log material.
        unit_bridge._say_in_words(self.AUTH, None, 100.0)
        assert unit_bridge.logger.messages == [self.AUTH_SAID]
        assert unit_bridge.logger.file_only == [self.AUTH_SAID[1]]
        assert unit_bridge._last_human is None

    def test_every_dialect_renders_the_SAME_message(self, monkeypatch):
        # One event, one sentence, whichever unit said it.
        for line in (self.AUTH, "[AMS_RFID]STEP:card auth success!",
                     "[AMS_RFID] STEP3,auth card successful"):
            bridge = make_bambu_bridge(monkeypatch, name="BambuAMS_1")
            bridge._say_in_words(line, None, 100.0)
            assert bridge.logger.messages == [self.AUTH_SAID], line

    @pytest.mark.parametrize("said, lines", [
        ("AMS: tag authenticated",
         ["[AMS_RFID] STEP3,auth card successful",
          "[AMS_RFID]STEP:card auth success!",
          "[AMS_DEV] STEP:card auth success!"]),
        # The HT misspells it.
        ("AMS finished measuring the spool",
         ["[AMS_RFID] STEP4,odom calib sucess",
          "[AMS_RFID]STEP:odom calib success",
          "[AMS_DEV] STEP:odom calib success exit 0,dis:0.989"]),
    ], ids=["tag authenticated", "calibration done"])
    def test_a_rule_fires_on_every_dialect(self, monkeypatch, said, lines):
        # Whatever is said for one unit must be said for all three (HT, AMS 2, AMS 1 forms in that
        # order).
        for line in lines:
            bridge = make_bambu_bridge(monkeypatch, name="BambuAMS_1")
            bridge._say_in_words(line, None, 100.0)
            assert bridge.logger.messages == [
                ("debug", f"BambuAMS_1: {said}")], line

    def test_the_same_line_twice_is_said_once(self, unit_bridge):
        unit_bridge._say_in_words(self.RAISED, None, 100.0)
        unit_bridge._say_in_words(self.RAISED, None, 200.0)
        assert unit_bridge.logger.messages == [self.RAISED_SAID]
        assert unit_bridge._last_human_t == 100.0

    def test_a_burst_is_rate_limited_to_one_a_second(self, unit_bridge):
        cleared = "[AMS_SWITCH]err_code:0x12 -> 0x00"
        unit_bridge._say_in_words(self.RAISED, None, 100.0)
        unit_bridge._say_in_words(cleared, None, 100.2)
        assert unit_bridge.logger.messages == [self.RAISED_SAID]
        # Held back, not remembered: a second later the same line is said.
        unit_bridge._say_in_words(cleared, None, 101.2)
        assert unit_bridge.logger.messages == [
            self.RAISED_SAID,
            ("info", "BambuAMS_1: AMS cleared its error")]

    def test_an_unmatched_line_says_nothing(self, unit_bridge):
        unit_bridge._say_in_words("[AMS_FOO] something unremarkable", None, 100.0)
        assert unit_bridge.logger.messages == []
        assert unit_bridge._last_human is None

    def test_the_no_tray_refusal_stays_off_the_console(self, unit_bridge):
        # A clean unload ends with the unit refusing the next command.
        unit_bridge._say_in_words(self.NO_TRAY, None, 100.0)
        assert unit_bridge.logger.file_only == [self.NO_TRAY_SAID]
        assert unit_bridge.logger.messages == [("debug", self.NO_TRAY_SAID)]

    def test_the_no_tray_refusal_is_still_written_to_the_log(self, unit_bridge):
        unit_bridge._say_in_words(self.NO_TRAY, None, 100.0)
        unit_bridge._say_in_words(self.NO_TRAY, None, 100.1)
        # AFC.log takes every one: it is ahead of the dedupe and the floor.
        assert unit_bridge.logger.messages == [("debug", self.NO_TRAY_SAID)] * 2
        assert unit_bridge.logger.file_only == [self.NO_TRAY_SAID] * 2

    def test_a_log_only_line_does_not_spend_the_console_budget(self, unit_bridge):
        # A line kept off the console spends neither the rate limit nor the dedupe, or it would
        # silence the real message after it.
        unit_bridge._say_in_words(self.NO_TRAY, None, 100.0)
        unit_bridge._say_in_words(self.RAISED, None, 100.2)
        assert unit_bridge.logger.messages == [
            ("debug", self.NO_TRAY_SAID), self.RAISED_SAID]
        assert unit_bridge._last_human_t == 100.2

    def test_a_shell_open_err_is_the_lid_and_not_a_refusal(self, unit_bridge):
        # Watched live: this landed six seconds into a cycle that kept heating.
        unit_bridge._say_in_words("j [AMS_CHMB]finish! [AMS_CHMB]set state CTC_STATE_HEATING, from "
                                  "selfcheck [AMS_CHMB]err, ams-ht shell open!", None, 100.0)
        assert unit_bridge.logger.messages == [
            ("info", "BambuAMS_1: AMS HT lid is open -- drying "
                     "continues, but the chamber cannot hold temperature until "
                     "the shell is closed."),
            ("debug", "BambuAMS_1: AMS drying: self-check passed, "
                      "now heating")]

    def test_other_err_lines_still_render_as_refusals(self, unit_bridge):
        unit_bridge._say_in_words("[AMS_CHMB]err, filament hub load!", None, 100.0)
        assert unit_bridge.logger.messages == [
            ("info", "BambuAMS_1: AMS refused the drying command: "
                     "filament hub load!. An AMS will not dry with filament out "
                     "in the hub -- reel the lane back to its bay first "
                     "(LANE_UNLOAD).")]

    @staticmethod
    def _said(monkeypatch: pytest.MonkeyPatch, *lines: str) -> List[LogLine]:
        """What the console narration says for each line, two seconds apart."""
        bridge = make_bambu_bridge(monkeypatch)
        for i, text in enumerate(lines):
            bridge._say_in_words(text, None, 100.0 + 2.0 * i)
        return bridge.logger.messages

    @pytest.mark.parametrize("line,sentence", [
        ("[AMS_DEV] STEP,first detected", "AMS: spool detected"),
        ("[AMS_DEV] STEP:card auth success!", "AMS: tag authenticated"),
        ("[RF] tray0: info write to flash",
         "AMS: tag for bay 1 cached in the unit's flash (a later read "
         "returns it even after a swap)"),
    ])
    def test_every_real_ams1_line_narrates(self, monkeypatch, line, sentence):
        # An AMS 1 says [AMS_DEV] and puts a space after the bracket.
        assert self._said(monkeypatch, line) == [
            ("debug", f"bridge: {sentence}")]

    def test_flash_cache_line_names_the_bay_one_based(self, monkeypatch):
        assert self._said(monkeypatch, "[RF] tray0: info write to flash",
                          "[RF] tray3: info write to flash") == [
            ("debug", "bridge: AMS: tag for bay 1 cached in the "
                     "unit's flash (a later read returns it even after a "
                     "swap)"),
            ("debug", "bridge: AMS: tag for bay 4 cached in the "
                     "unit's flash (a later read returns it even after a "
                     "swap)")]

    def test_the_ams2_rules_still_work(self, monkeypatch):
        # The [AMS_DEV] rules sit ahead of the [AMS_RFID] ones and must not shadow them.
        assert self._said(monkeypatch, "[AMS_RFID]STEP:card auth success!") == [
            ("debug", "bridge: AMS: tag authenticated")]

    @pytest.mark.parametrize("line", [
        "[AMS_DEV] STEP:read success,valid",
        "[AMS_DEV] STEP:feed with rfid success",
        "[AMS_RFID] STEP3,read success ,goto Cali",
        "[AMS_RFID] STEP3,feed with rfid success",
    ])
    def test_a_mid_cycle_read_claim_is_not_narrated(self, monkeypatch, line):
        # An HT says these on an attempt that then fails and retries.
        assert self._said(monkeypatch, line) == []

    @pytest.mark.parametrize("line", [
        "[AMS_DEV] STEP:card auth success!",
        "[AMS_RFID]STEP:card auth success!",
        "[AMS_RFID] STEP3,auth card successful",
    ])
    def test_the_authentication_is_narrated_in_every_dialect(
            self, monkeypatch, line):
        assert self._said(monkeypatch, line) == [
            ("debug", "bridge: AMS: tag authenticated")]

    def test_a_measurement_reads_as_a_sentence(self, monkeypatch):
        assert self._said(
            monkeypatch,
            "[AMS_RFID]STEP:odom C:0.478,R:0.076,P:79%, od:0.491") == [
            ("debug", "bridge: AMS measured the spool: about 79% "
                     "left (spool radius 76 mm)")]

    def test_the_stored_flash_value_is_surfaced(self, monkeypatch):
        # The only place the unit says what it remembers, at power-up.
        assert self._said(
            monkeypatch,
            "[AMS_RFID] STEP,odom load from flash 0,R:0.075,P:75") == [
            ("debug", "bridge: AMS: bay 1 remembers about 75% left "
                     "from its last measurement")]

    def test_a_stall_names_both_distances(self, monkeypatch):
        assert self._said(
            monkeypatch,
            "[AMS_SWITCH]feed finish -1, stall, len_det:1.620 m, "
            "tube_len:3.506 m") == [
            ("info", "bridge: AMS: the filament STALLED after "
                     "1.62 m of a 3.51 m path -- check for a jam between the "
                     "bay and the toolhead")]

    def test_an_error_code_is_named_not_dumped(self, monkeypatch):
        assert self._said(monkeypatch, "[AMS_LINK]err_code:0x00->0x23",
                          "[AMS_LINK]err_code:0x23->0x00") == [
            ("info", "bridge: AMS raised error 0x23"),
            ("info", "bridge: AMS cleared its error")]

    def test_the_assist_timeout_code_is_left_to_the_unit(self, monkeypatch):
        # 0x17 follows "assist finish stall!", which the unit words itself.
        assert self._said(monkeypatch, "[AMS_LINK]err_code:0x00->0x17",
                          "[AMS_LINK]err_code:0x17->0x00") == []

    def test_a_feed_names_its_bay(self, monkeypatch):
        assert self._said(
            monkeypatch,
            "[AMS_SWITCH]feed tray:2, cnt:0,0,4,1, feed2sw:0,0,2,1") == [
            ("debug", "bridge: AMS: feeding from bay 3")]

    def test_an_assist_stop_stays_in_the_log(self, monkeypatch):
        assert self._said(
            monkeypatch,
            "[AMS_SWITCH]timeout, assist finish stall! pos:0.10->0.63") == [
            ("debug", "bridge: AMS stopped its assist (buffer 0.10 "
                      "-> 0.63)")]

    def test_a_sentence_names_the_unit_that_spoke(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.name_unit(1, "Bambu_AMS_2")
        bridge._say_in_words("[AMS_SWITCH]feed tray:2, cnt:0", 1, 100.0)
        bridge._say_in_words("[AMS_DEV] STEP,first detected", 0, 102.0)
        assert bridge.logger.messages == [
            ("debug", "Bambu_AMS_2: AMS: feeding from bay 3"),
            ("debug", "bridge: AMS: spool detected")]

    def test_the_commanded_unit_speaks_for_unattributed_lines(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.name_unit(1, "Bambu_AMS_2")
        bridge.set_active_unit(1)
        bridge._say_in_words("[AMS_SWITCH]feed tray:2, cnt:0", None, 100.0)
        assert bridge.logger.messages == [
            ("debug", "Bambu_AMS_2: AMS: feeding from bay 3")]

    def test_bays_are_one_based_for_humans(self, monkeypatch):
        # The wire counts from 0.
        assert self._said(monkeypatch,
                          "[AMS_RFID]STEP:odom save tray:1, R:0.0765",
                          "[AMS_IDLE]tray 0 out,clear magic_num") == [
            ("debug", "bridge: AMS stored a new measurement for "
                     "bay 2"),
            ("debug", "bridge: AMS: bay 1 is now empty")]


class TestBambuBridgeLogNarration:
    LINE = "[AMS_SWITCH]switch_feed timeout"

    def _heard(self, bridge: BambuBridge) -> None:
        """The line twice at once, then again after a minute."""
        bridge._log_narration(self.LINE, 100.0)
        bridge._log_narration(self.LINE, 101.0)
        bridge._log_narration(self.LINE, 160.0)

    def test_a_repeated_line_is_logged_once_a_minute(self, bambu_bridge):
        self._heard(bambu_bridge)
        assert bambu_bridge.logger.file_only == [
            f"AMS: {self.LINE}", f"AMS: (x3 repeated) {self.LINE}"]
        assert bambu_bridge.logger.messages == [
            ("debug", line) for line in bambu_bridge.logger.file_only]

    def test_nothing_is_logged_with_debug_off(self, monkeypatch):
        bridge = _quiet_bridge(monkeypatch)
        self._heard(bridge)
        assert bridge.logger.messages == []


class TestBambuBridgeHeardSince:
    @pytest.mark.parametrize("heard, since, want", [
        (50.0, 40.0, True), (50.0, 50.0, True), (50.0, 60.0, False),
        (None, 40.0, False), (50.0, None, False)])
    def test_a_stamp_against_a_time(self, heard, since, want):
        assert BambuBridge._heard_since(heard, since) is want


class TestBambuBridgeRfidForeignTagSince:
    """
    A chip whose keys are not Bambu's answers anticollision, so its UID is readable, and then fails
    authentication.
    """

    def test_it_is_credited_to_the_unit_that_said_it(self, bambu_bridge):
        line = "[AMS_RFID]STEP:auth fail:-4"
        t0 = bambu_bridge.reactor.monotonic()
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.rfid_foreign_tag_since(t0, addr=0x0700) is True
        assert bambu_bridge.rfid_foreign_tag_since(t0, addr=0x1800) is False
        assert bambu_bridge.rfid_foreign_tag_since(None, addr=0x0700) is False
        # A window opened after the refusal does not see it.
        assert bambu_bridge.rfid_foreign_tag_since(t0 + 1.0, addr=0x0700) is False
        assert bambu_bridge.logger.messages == [
            ("debug", "bridge: AMS could not authenticate the tag -- "
                     "third-party spool, or the tag is unreadable"),
            ams_echo(line)]

    def test_the_hts_refusal_is_credited_to_the_ht(self, bambu_bridge):
        # Verbatim from printer 1's HT (0x1800, u4).
        line = ("[AMS_RFID] STEP3,select card successful, stop "
                "[AMS_PMSM]mode:2->0 [AMS_RFID] STEP3,auth fail -4")
        t0 = bambu_bridge.reactor.monotonic()
        feed_amsdbg(bambu_bridge, line, addr=0x1800)
        assert bambu_bridge.rfid_foreign_tag_since(t0, addr=0x1800) is True
        assert bambu_bridge.rfid_foreign_tag_since(t0, addr=0x0700) is False
        assert bambu_bridge.logger.messages == [ams_echo(line)]


class TestBambuBridgeGaveUpSince:
    def test_it_is_stamped_per_device_and_answered_by_time(self, bambu_bridge):
        # "AMS_CTRL_state_switch finish, fail" says the unit's own retry budget is spent.
        line = "[AMS_SWITCH]AMS_CTRL_state_switch finish, fail, retry:5"
        now = bambu_bridge.reactor.monotonic()
        assert bambu_bridge.gave_up_since(now, addr=0x0700) is False
        feed_amsdbg(bambu_bridge, line, addr=0x0700)
        assert bambu_bridge.gave_up_since(0.0, addr=0x0700) is True
        assert bambu_bridge.gave_up_since(0.0, addr=0x1800) is False
        assert bambu_bridge.gave_up_since(None, addr=0x0700) is False
        # A feed attempt started after the announcement must not inherit it, or the re-home retry
        # would abort at once.
        assert bambu_bridge.gave_up_since(now + 1.0, addr=0x0700) is False
        assert bambu_bridge.logger.messages == [
            ("info", f"BridgeBox: the AMS reported it has STOPPED "
                     f"retrying ({line})"),
            ams_echo(line)]
        assert bambu_bridge.logger.file_only == [ams_echo(line)[1]]


class TestBambuBridgeNoTraySince:
    def test_no_window(self, bambu_bridge):
        bambu_bridge._no_tray_by_addr[0x0700] = 50.0
        assert bambu_bridge.no_tray_since(None, addr=0x0700) is False

    def test_a_rejection_in_the_window(self, bambu_bridge):
        bambu_bridge._no_tray_by_addr[0x0700] = 50.0
        assert bambu_bridge.no_tray_since(50.0, addr=0x0700) is True

    def test_a_rejection_before_the_window(self, bambu_bridge):
        bambu_bridge._no_tray_by_addr[0x0700] = 50.0
        assert bambu_bridge.no_tray_since(50.5, addr=0x0700) is False

    def test_another_units_rejection(self, bambu_bridge):
        bambu_bridge._no_tray_by_addr[0x0700] = 50.0
        assert bambu_bridge.no_tray_since(10.0, addr=0x1800) is False

    def test_none_heard(self, bambu_bridge):
        assert bambu_bridge.no_tray_since(10.0, addr=0x0700) is False


class TestBambuBridgeTraySwitches:
    """
    The bay switch narration an AMS 2 gives when a spool runs out: the inlet clears while the outlet
    still holds the tail (printer 1, 2026-09-30).
    """

    LINE = ("j [AMS_TRAY]tray[2] sw_sta update, 3 -> 2, u_in_out:2459,3278 "
            "[AMS_COMMON]state:4,tray_now:255,tray_exit:14")

    def test_the_new_state_is_recorded_per_unit_and_bay(self, bambu_bridge):
        assert bambu_bridge.tray_switches(0x0700, 0, 2) is None
        bambu_bridge.reactor.advance(5.0)
        feed_amsdbg(bambu_bridge, self.LINE, addr=0x0700, unit=0)
        assert bambu_bridge.tray_switches(0x0700, 0, 2) == (2, 105.0)
        assert bambu_bridge.tray_switches(0x0700, 1, 2) is None
        assert bambu_bridge.tray_switches(0x0700, 0, 1) is None
        assert bambu_bridge.tray_switches(None, 0, 2) is None
        assert bambu_bridge.tray_switches(0x0700, None, 2) is None
        assert bambu_bridge.logger.messages == [ams_echo(self.LINE)]

    def test_a_line_with_no_unit_is_not_recorded(self, bambu_bridge):
        # Two units of one model share an address, so the bay could be either.
        feed_amsdbg(bambu_bridge, self.LINE, addr=0x0700)
        assert bambu_bridge.tray_switches(0x0700, 0, 2) is None
        assert bambu_bridge._tray_sw == {}
        assert bambu_bridge.logger.messages == [ams_echo(self.LINE)]


# What the console says once when the BridgeBox answers "unknown command".
UNKNOWN_COMMAND = ("BridgeBox: the BridgeBox does not know a command this AFC sent, as one on "
                   "older firmware answers. Update it with AFC_BAMBU_FLASH: see "
                   "BRIDGE_FLASH_HOWTO.md.")


class TestBambuBridgeWritesDroppedSince:
    def test_no_window(self, bambu_bridge):
        bambu_bridge._write_drop_t = 50.0
        assert bambu_bridge.writes_dropped_since(None) is False

    def test_none_dropped(self, bambu_bridge):
        assert bambu_bridge.writes_dropped_since(10.0) is False

    def test_a_drop_in_the_window(self, bambu_bridge):
        bambu_bridge._write_drop_t = 50.0
        assert bambu_bridge.writes_dropped_since(50.0) is True

    def test_a_drop_before_the_window(self, bambu_bridge):
        bambu_bridge._write_drop_t = 50.0
        assert bambu_bridge.writes_dropped_since(50.5) is False


@pytest.fixture
def narration_file(tmp_path: Path) -> Iterator[Callable[[], List[str]]]:
    """The real narration file, AFC_BambuAMS.log under ``tmp_path``."""
    lg = logging.getLogger("AFC_BambuAMS_file")

    def _clear() -> None:
        """Close and detach every handler on the narration logger."""
        for handler in list(lg.handlers):
            handler.close()
            lg.removeHandler(handler)

    def _lines() -> List[str]:
        """:return List[str]: the file's lines, timestamps dropped"""
        for handler in lg.handlers:
            handler.flush()
        path = tmp_path / "AFC_BambuAMS.log"
        text = path.read_text() if path.exists() else ""
        return [line.split(" ", 1)[1] for line in text.splitlines()]

    _clear()
    yield _lines
    _clear()


def _quiet_bridge(monkeypatch: pytest.MonkeyPatch, **kwargs: Any) -> BambuBridge:
    """:return BambuBridge: a bridge whose logger has AFC's debug off"""
    bridge = make_bambu_bridge(monkeypatch, **kwargs)
    bridge.logger.print_debug_console = False
    return bridge


class TestBambuBridgeHandleLine:

    def test_unknown_event_is_surfaced_file_only(self, monkeypatch):
        # Silence would make "the command never landed" and "the reply never came" look the same, so
        # an event nothing consumes is logged.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"nonsense","x":1}')
        line = "BridgeBox: unhandled bridge event {'evt': 'nonsense', 'x': 1}"
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]

    def test_routine_command_echoes_are_not_surfaced(self, monkeypatch):
        # These arrive on every prep.
        bridge = make_bambu_bridge(monkeypatch)
        for frame in ({"evt": "mcaddr", "unit": 0, "addr": 0x0700}, {"evt": "armms", "ms": 40},
                      {"evt": "htuid", "uid": "AA", "n": 1}, {"evt": "bind", "uid": "AA", "idx": 0},
                      {"evt": "prime", "state": "start", "unit": 0, "slot": 1}):
            bridge.handle_line(json.dumps(frame))
        assert bridge.logger.messages == []

    def test_garbage_line_is_ignored(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line("not json at all")
        bridge.handle_line("")
        assert bridge.logger.messages == []
        assert bridge.latest_status() is None

    def test_junk_ignored(self, monkeypatch):
        seen: List[dict] = []
        bridge = make_bambu_bridge(monkeypatch, listener=seen.append)
        bridge.handle_line("not json")
        bridge.handle_line("")
        bridge.handle_line("[1, 2]")              # JSON, but not an object
        bridge.reactor.run_callbacks()
        assert bridge.latest_status() is None
        assert seen == []
        assert bridge.logger.messages == []

    @pytest.mark.parametrize("frame", [
        {"evt": "info", "link": "wifi"},
        {"evt": "wifi", "link": 3},
        {"evt": "linkkey", "saved": 1},
    ])
    def test_wifi_frames_reach_the_link(self, monkeypatch, frame):
        bridge = make_bambu_bridge(monkeypatch)
        seen: List[dict] = []
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        bridge.use_wifi(link)
        monkeypatch.setattr(link, "on_frame", seen.append)
        bridge.handle_line(json.dumps(frame))
        assert seen == [frame]

    def test_other_frames_do_not(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        seen: List[dict] = []
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        bridge.use_wifi(link)
        monkeypatch.setattr(link, "on_frame", seen.append)
        bridge.handle_line(json.dumps({"evt": "fw", "state": "sha_ok"}))
        assert seen == []

    def test_a_bridge_with_no_link_is_unchanged(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(json.dumps({"evt": "linkkey", "saved": 1}))
        assert bridge.wifi is None


class TestBambuBridgeOnStatus:

    def test_a_status_frame_says_whether_a_unit_scans(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(json.dumps(_scan_frame((True, 3))))
        assert bridge.scan_running(100.0) is True
        bridge.reactor.now = 140.0
        bridge.handle_line(json.dumps(_scan_frame((True, 0))))
        assert bridge._scan_seen == (100.0, 140.0)

    def test_the_first_frame_is_recorded(self, monkeypatch, tmp_path,
                                         narration_file):
        # A unit that comes up in a mode and never leaves it is the finding, so the opening value is
        # not swallowed as "no change".
        bridge = make_bambu_bridge(monkeypatch)
        bridge.set_narration_log(str(tmp_path))
        bridge.handle_line('{"evt":"status","fstate":4,"buff":59}')
        assert narration_file() == ["HOST-- fstate - -> 4 (buff=59)"]
        assert bridge.logger.messages == [REQUEST_INFO_LOG]

    def test_a_change_is_recorded_with_both_ends(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge.handle_line('{"evt":"status","fstate":0}')
        bridge.handle_line('{"evt":"status","fstate":2}')
        assert bridge._nar_lg.messages == [
            ("debug", "HOST-- fstate - -> 0 (buff=None)"),
            ("debug", "HOST-- fstate 0 -> 2 (buff=None)")]
        assert bridge._fstate_last == 2
        assert bridge.logger.messages == [REQUEST_INFO_LOG]

    def test_repeats_are_not_recorded(self, monkeypatch):
        # Several frames a second.
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        for _ in range(20):
            bridge.handle_line('{"evt":"status","fstate":4}')
        assert bridge._nar_lg.messages == [
            ("debug", "HOST-- fstate - -> 4 (buff=None)")]
        assert bridge.logger.messages == [REQUEST_INFO_LOG]

    def test_the_buffer_reading_rides_along(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge.handle_line('{"evt":"status","fstate":2,"buff":97}')
        assert bridge._nar_lg.messages == [
            ("debug", "HOST-- fstate - -> 2 (buff=97)")]
        assert bridge.logger.messages == [REQUEST_INFO_LOG]

    def test_no_narration_log_configured_is_a_noop(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"status","fstate":2}')
        assert bridge._fstate_last is bridge_mod._UNSET
        assert bridge.latest_status() == {"evt": "status", "fstate": 2}
        assert bridge.logger.messages == [REQUEST_INFO_LOG]

    def test_status_listeners_still_run(self, monkeypatch):
        # The trace sits in the status path.
        seen: List[dict] = []
        bridge = make_bambu_bridge(monkeypatch, narration=True,
                                   listener=seen.append)
        bridge.handle_line('{"evt":"status","fstate":2}')
        bridge.reactor.run_callbacks()
        assert seen == [{"evt": "status", "fstate": 2}]
        assert bridge._nar_lg.messages == [
            ("debug", "HOST-- fstate - -> 2 (buff=None)")]
        assert bridge.logger.messages == [REQUEST_INFO_LOG]

    def test_status_caches_and_hops_to_reactor(self, monkeypatch):
        seen: List[dict] = []
        bridge = make_bambu_bridge(monkeypatch, listener=seen.append)
        frame = {"evt": "status", "online": True, "slots": [{"i": 0}]}
        bridge.handle_line(json.dumps(frame))
        assert bridge.latest_status() == frame     # cached synchronously
        assert seen == []                          # not before the hop
        bridge.reactor.run_callbacks()
        assert seen == [frame]                     # delivered on the reactor
        # The first frame of a connection asks the bridge who it is.
        assert bridge_sent(bridge) == [{"cmd": "info"}]
        assert bridge.logger.messages == [REQUEST_INFO_LOG]

    def test_info_is_asked_once_per_connection(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"status","online":true}')
        bridge.handle_line('{"evt":"status","online":true}')
        assert bridge_sent(bridge) == [{"cmd": "info"}]
        assert bridge.logger.messages == [REQUEST_INFO_LOG]
        assert bridge._info_asked is True

    def test_info_is_asked_again_once_an_applied_update_has_had_time_to_start(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"status","online":true}')
        bridge.handle_line('{"evt":"fw","state":"applying"}')
        bridge.handle_line('{"evt":"status","online":true}')
        assert bridge_sent(bridge) == [{"cmd": "info"}]
        bridge.reactor.advance(bridge.INFO_AFTER_APPLY_S)
        bridge.handle_line('{"evt":"status","online":true}')
        bridge.handle_line('{"evt":"status","online":true}')
        assert bridge_sent(bridge) == [{"cmd": "info"}]

    def test_all_listeners_get_status(self, monkeypatch):
        seen: List[dict] = []
        bridge = make_bambu_bridge(monkeypatch, listener=seen.append)
        a: List[dict] = []
        b: List[dict] = []
        bridge.add_listener(a.append)
        bridge.add_listener(b.append)
        frame = {"evt": "status", "online": True, "slots": []}
        bridge.handle_line(json.dumps(frame))
        bridge.reactor.run_callbacks()
        assert (seen, a, b) == ([frame], [frame], [frame])
        assert bridge.logger.messages == [REQUEST_INFO_LOG]


class TestBambuBridgeOnInsertSkip:

    def test_an_insert_that_was_not_scanned_comes_with_the_next_frame(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        skip = {"evt": "insskip", "unit": 1, "slot": 2}
        bridge.handle_line(json.dumps(skip))
        bridge.handle_line(json.dumps(dict(skip, slot=3)))
        assert bridge.logger.file_only == [
            f"BridgeBox: a new spool was not scanned: {frame}"
            for frame in (skip, dict(skip, slot=3))]
        bridge.handle_line(json.dumps(_scan_frame((True, 0))))
        assert bridge.latest_status()["insskip"] == [(1, 2), (1, 3)]
        bridge.handle_line(json.dumps(_scan_frame((True, 0))))
        assert "insskip" not in bridge.latest_status()


class TestBambuBridgeOnReply:

    def test_reply_is_cached_for_the_probe(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"reply","hex":"3D05AA"}')
        assert bridge._last_raw_reply == "3D05AA"
        bridge.handle_line('{"evt":"raw","rx":"3D0700"}')
        assert bridge._last_raw_reply == "3D0700"
        assert bridge.logger.messages == []


class TestBambuBridgeOnRawReply:

    def test_a_raw_frame_and_its_window_are_written(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        bridge.send({"cmd": "raw", "hex": "3DC50B", "us": 100000})
        bridge.handle_line(json.dumps({"evt": "raw", "tx": 3, "rx": "3DC50B3DC00B"}))
        assert bridge._nar_lg.messages == [
            ("debug", '0x---- u? {"evt":"tx","dir":"raw","hex":"3DC50B"}'),
            ("debug", '0x---- u? {"evt":"tx","dir":"rawrx","hex":"3DC50B3DC00B"}')]
        assert bridge.logger.messages == []


class TestBambuBridgeOnError:

    def test_error_event_warns(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"error","msg":"bus down"}')
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: error: bus down")]

    def test_unknown_command_right_after_connect_stays_in_the_file(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.reactor.now += BambuBridge.STALE_ERROR_S - 0.5
        bridge.handle_line('{"evt":"error","msg":"unknown command"}')
        line = ("BridgeBox: bridge error 0.50s after connect, from a line "
                "sent before it (ignored): unknown command")
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]

    def test_unknown_command_later_warns(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.reactor.now += BambuBridge.STALE_ERROR_S
        bridge.handle_line('{"evt":"error","msg":"unknown command"}')
        assert bridge.logger.messages == [("warning", UNKNOWN_COMMAND)]

    def test_unknown_command_never_connected_warns(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge.handle_line('{"evt":"error","msg":"unknown command"}')
        assert bridge.logger.messages == [("warning", UNKNOWN_COMMAND)]

    def test_error_line_logs(self, monkeypatch):
        seen: List[dict] = []
        bridge = make_bambu_bridge(monkeypatch, listener=seen.append)
        bridge.handle_line('{"evt":"error","msg":"feed refused"}')
        bridge.reactor.run_callbacks()
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: error: feed refused")]
        assert seen == []


class TestBambuBridgeOnTransfer:

    @pytest.mark.parametrize("state", ["crc_bad", "stalled", "refused", "busy"])
    def test_a_failed_firmware_transfer_warns(self, bambu_bridge, state):
        bambu_bridge.handle_line(json.dumps({"evt": "fw", "state": state, "detail": "x"}))
        assert bambu_bridge._last_fw == (state, "x")
        assert bambu_bridge.logger.messages == [
            ("warning", f"BridgeBox: firmware transfer {state}: x")]

    def test_a_checksum_report_is_spelled_out(self, bambu_bridge):
        bambu_bridge.handle_line(json.dumps({
            "evt": "fw", "state": "crc_bad", "got": 1024, "len": 2048, "crc": 3735928559,
            "want": 305419896, "head": "e9", "tail": "00"}))
        detail = ("1024/2048 bytes, computed 0xDEADBEEF, expected 0x12345678, head e9, "
                  "tail 00")
        assert bambu_bridge._last_fw == ("crc_bad", detail)
        assert bambu_bridge.logger.messages == [
            ("warning", f"BridgeBox: firmware transfer crc_bad: {detail}")]

    def test_a_progress_report_says_how_far(self, bambu_bridge):
        bambu_bridge.handle_line(json.dumps({"evt": "fw", "state": "rx", "got": 512,
                                             "len": 2048}))
        assert bambu_bridge._last_fw == ("rx", "512/2048 bytes")
        assert bambu_bridge.logger.messages == [
            ("debug", "BridgeBox: firmware transfer rx: 512/2048 bytes")]

    def test_a_firmware_report_with_nothing_to_add(self, bambu_bridge):
        bambu_bridge.handle_line(json.dumps({"evt": "fw", "state": "sha_ok"}))
        assert bambu_bridge._last_fw == ("sha_ok", "")
        assert bambu_bridge.logger.messages == [("debug", "BridgeBox: firmware transfer sha_ok")]


class TestBambuBridgeOnIdsave:

    def test_identities_wiped(self, bambu_bridge):
        bambu_bridge.handle_line(json.dumps({"evt": "idsave", "state": "wiped", "n": 0}))
        assert bambu_bridge._last_idsave == ("wiped", 0)
        assert bambu_bridge.logger.messages == [
            ("info", "BridgeBox: its stored unit identities are erased; its next power-up takes "
                     "the units in the order they answer, until PREP stores them again")]

    def test_identities_written(self, bambu_bridge):
        bambu_bridge.handle_line(json.dumps({"evt": "idsave", "state": "written", "n": 3}))
        assert bambu_bridge._last_idsave == ("written", 3)
        assert bambu_bridge.logger.messages == [
            ("info", "BridgeBox: it stored 3 unit identities for its next restart")]

    def test_identities_not_stored(self, bambu_bridge):
        bambu_bridge.handle_line(json.dumps({"evt": "idsave", "state": "failed", "n": 3}))
        assert bambu_bridge._last_idsave == ("failed", 3)
        assert bambu_bridge.logger.messages == [
            ("warning", "BridgeBox: it could NOT store the unit identities; the units keep their "
                        "order of answering at a restart")]

    def test_identities_already_stored(self, bambu_bridge):
        bambu_bridge.handle_line(json.dumps({"evt": "idsave", "state": "match", "n": 2}))
        assert bambu_bridge._last_idsave == ("match", 2)
        assert bambu_bridge.logger.messages == [
            ("debug", "BridgeBox: bridge identities already stored (2 units)")]


class TestBambuBridgeOnAck:

    def test_ack_is_logged(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"ack","cmd":"dry","slot":55}')
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge ack dry (slot 55)")]
        # Not a routine ack, so it may reach the console.
        assert bridge.logger.file_only == []

    def test_a_routine_ack_is_file_only(self, monkeypatch):
        # The follower's cadence acks repeat for the length of a print.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"ack","cmd":"assist","slot":1}')
        line = "BridgeBox: bridge ack assist (slot 1)"
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]

    def test_ack_logged_to_afc_log_and_not_dispatched(self, monkeypatch):
        # Acks are the record of what the bridge was asked to do.
        seen: List[dict] = []
        bridge = make_bambu_bridge(monkeypatch, listener=seen.append)
        bridge.handle_line('{"evt":"ack","cmd":"feed","slot":0}')
        bridge.reactor.run_callbacks()
        assert seen == []
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge ack feed (slot 0)")]
        assert bridge.logger.file_only == []

    def test_a_routine_ack_is_not_logged(self, monkeypatch):
        bridge = _quiet_bridge(monkeypatch)
        bridge.handle_line(json.dumps({"evt": "ack", "cmd": "assist", "slot": 0}))
        assert bridge.logger.messages == []

    def test_a_feed_ack_is_still_logged(self, monkeypatch):
        bridge = _quiet_bridge(monkeypatch)
        bridge.handle_line(json.dumps({"evt": "ack", "cmd": "feed", "slot": 0}))
        assert bridge.logger.messages == [("debug", "BridgeBox: bridge ack feed (slot 0)")]


class TestBambuBridgeOnLinkkey:

    def test_a_stored_key_is_reported(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"linkkey","saved":1,"len":9}')
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: link key stored on the bridge; it is asked "
                     "for from the next connection")]

    def test_a_key_already_stored_is_file_only(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"linkkey","saved":0,"len":9}')
        line = "BridgeBox: link key already stored on the bridge"
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]

    def test_a_failed_write_is_a_warning(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"linkkey","saved":-1,"len":9}')
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: it did not store the link key {'evt': 'linkkey', "
                        "'saved': -1, 'len': 9}")]


class TestBambuBridgeOnMcaddr:

    def test_it_is_still_a_known_event_and_not_logged_as_unhandled(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"mcaddr","unit":0,"addr":6144}')
        assert bridge.mcaddr_ack(0) == 6144
        assert bridge.logger.messages == []


class TestBambuBridgeOnSlow:

    def test_a_slow_pass_is_logged_to_file_only(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"slow","ms":1460,"rr_ms":1402,"rr_n":31,'
                           '"rr_max_us":32000,"capped":30,"capscan":0}')
        line = ("BridgeBox: bridge loop held 1460 ms (bus reads 1402 ms over "
                "31, longest 32000 us, capped 30, capscans 0)")
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]

    def test_a_slow_loop_with_debug_off_is_not_logged(self, monkeypatch):
        bridge = _quiet_bridge(monkeypatch)
        bridge.handle_line(json.dumps({"evt": "slow", "ms": 40}))
        assert bridge.logger.messages == []


class TestBambuBridgeOnSniff:

    @pytest.mark.parametrize("fields, said", [
        ({"us": 7, "sq": 4, "ov": 10, "rf": 2}, " sq=4 ov=10 rf=2 us=7"),
        ({"us": 7, "n": 2}, " us=7"),
    ])
    def test_sniff_frames_are_file_only(self, monkeypatch, fields, said):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(json.dumps(dict(fields, evt="sniff", hex="3DC5")))
        assert bridge.logger.messages == [("debug", f"SNIFF 3DC5{said}")]
        assert bridge.logger.file_only == [f"SNIFF 3DC5{said}"]


class TestBambuBridgeOnSniffMode:

    def test_sniff_mode_is_surfaced(self, monkeypatch):
        # On the console: a listen-only bridge still answers status polls, so nothing else tells it
        # from units that have gone quiet.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"sniff_mode","on":true}')
        bridge.handle_line('{"evt":"sniff_mode","on":false}')
        assert bridge.logger.messages == [
            ("info", "bridge: BridgeBox sniff mode ON -- it only listens and is NOT driving the "
                     "bus"),
            ("info", "bridge: BridgeBox sniff mode OFF -- it drives the bus again")]


class TestBambuBridgeOnWifi:

    def test_a_wifi_frame_has_the_uptime_read_again(self, monkeypatch):
        # A board says its WiFi state when it starts.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"status","online":true}')
        bridge.handle_line('{"evt":"wifi","link":3,"ip":"192.168.4.80"}')
        assert bridge_sent(bridge) == [{"cmd": "info"}]
        bridge.handle_line('{"evt":"status","online":true}')
        assert bridge_sent(bridge) == [{"cmd": "info"}]

    @pytest.mark.parametrize("frame, said", [
        ({"evt": "wifi", "cleared": 1, "by": "button"},
         "bridge: bridge WiFi wiped, cleared=1 by=button"),
        ({"evt": "wifi", "cleared": 0},
         "bridge: bridge WiFi wiped, cleared=0 by=command"),
        ({"evt": "wifi", "link": 3, "ip": "192.168.4.80", "assoc": 1,
          "tries": 2},
         "bridge: bridge WiFi link=3 ip=192.168.4.80 assoc=1 "
         "tries=2"),
    ])
    def test_wifi_frames_are_logged(self, monkeypatch, frame, said):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(json.dumps(frame))
        assert bridge.logger.messages == [("debug", said)]


class TestBambuBridgeOnInfo:

    @staticmethod
    def _info(up: int) -> str:
        """:return str: an info reply carrying uptime ``up`` ms"""
        return json.dumps({"evt": "info", "chip": "ESP32S3", "fw": "AFC-2.90",
                           "up": up})

    def test_a_reply_goes_to_the_log_only(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(self._info(1492))
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: info REPLY chip=ESP32S3 fw=AFC-2.90 up=1492")]
        assert bridge._fw_rebooted is False

    def test_uptime_going_backwards_says_the_bridge_restarted(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(self._info(11054371))
        bridge.logger.messages.clear()
        bridge.handle_line(self._info(1492))
        assert bridge._fw_rebooted is True
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: info REPLY chip=ESP32S3 fw=AFC-2.90 up=1492"),
            ("debug", "BridgeBox: bridge REBOOTED (uptime 11054371 -> 1492 "
                      "ms); units on the wire lost their master"),
            ("info", "BridgeBox: the BridgeBox restarted; reconnecting its "
                     "AMS units")]

    def test_a_restart_it_was_told_of_with_the_port_open_names_the_version(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(self._info(11054371))
        bridge._expect_reset = True
        bridge.logger.messages.clear()
        bridge.handle_line(self._info(1492))
        assert bridge._fw_rebooted is True
        assert bridge._expect_reset is False
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: info REPLY chip=ESP32S3 fw=AFC-2.90 up=1492"),
            ("info", "BridgeBox: the BridgeBox restarted on AFC-2.90")]

    @pytest.mark.parametrize("asked", [False, True])
    def test_a_restart_with_the_port_open_runs_the_reconnect_listeners(self, monkeypatch, asked):
        bridge = make_bambu_bridge(monkeypatch)
        calls: List[int] = []
        bridge.add_reconnect_listener(lambda: calls.append(1))
        bridge.handle_line(self._info(11054371))
        bridge._expect_reset = asked
        bridge.handle_line(self._info(1492))
        bridge.handle_line(self._info(3492))
        bridge.reactor.run_callbacks()
        assert calls == [1]

    @pytest.mark.parametrize("late, runs", [(False, 1), (True, 2)])
    def test_a_restart_that_closed_the_port_is_seen_by_the_units(self, monkeypatch, late, runs):
        # The reconnect runs the listeners, which look for a restart a moment later. Only an
        # answer that comes after that has to run them again.
        bridge = make_bambu_bridge(monkeypatch)
        calls: List[int] = []
        bridge.add_reconnect_listener(lambda: calls.append(1))
        bridge.handle_line(self._info(11054371))
        bridge._drop_port()
        bridge._serial = FakeSerial()
        bridge._announce_link()
        if late:
            assert bridge.consume_reboot() is False
        bridge.handle_line(self._info(1492))
        bridge.reactor.run_callbacks()
        assert calls == [1] * runs
        assert bridge.consume_reboot() is True


class TestBambuBridgeOnFswitch:
    ANSWER = {"evt": "fswitch", "seen": True, "on": True, "route": 2, "flag": 6,
              "val": [1370, 928, 3281, 2433, 5471, 5379]}

    def test_an_answer_is_folded_into_the_frame(self, bambu_bridge):
        frame = {"evt": "status", "units": [], "fs": {"on": True, "route": 2, "flag": 2}}
        bambu_bridge._latest = frame
        bambu_bridge._fswitch_seq = 4
        bambu_bridge.handle_line(json.dumps(self.ANSWER))
        assert bambu_bridge.latest_status() == {"evt": "status", "units": [], "fs": self.ANSWER}
        assert frame["fs"] == {"on": True, "route": 2, "flag": 2}
        assert bambu_bridge.fswitch_seq() == 5

    @pytest.mark.parametrize("frame", [None, {"evt": "status", "units": []}],
                             ids=["before any status frame", "no switch was ever seen"])
    def test_an_answer_that_is_only_counted(self, bambu_bridge, frame):
        bambu_bridge._latest = frame
        bambu_bridge._on_fswitch(dict(self.ANSWER, seen=frame is None))
        assert bambu_bridge._latest == frame
        assert bambu_bridge.fswitch_seq() == 1


class TestBambuBridgeOnChain:

    def test_capmask_is_the_measure_readback(self, monkeypatch):
        # The capen ack names only the unit, so this is the only way to see the value the firmware
        # kept.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA","capmask":18}')
        assert bridge._chain_capmask == 18
        assert bridge.logger.messages == []

    def test_no_capmask_is_unknown_not_zero(self, monkeypatch):
        # "No unit measures" and "this build cannot tell" must differ.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA","htmask":5}')
        assert bridge._chain_capmask is None
        assert bridge.logger.messages == []

    def test_an_all_off_capmask_is_a_real_answer(self, monkeypatch):
        # Zero is the default, so it has to be told apart from absent.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA","capmask":0}')
        assert bridge._chain_capmask == 0
        assert bridge.logger.messages == []

    def test_the_capacity_window_verdict_rides_along(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA","capn":3,"capdiag":9,'
                           '"capwhy":2,"capwhyu":1,"capwhys":3,"tags":"3A"}')
        assert (bridge._chain_capn, bridge._chain_capdiag,
                bridge._chain_capwhy, bridge._chain_capwhy_unit,
                bridge._chain_capwhy_slot) == (3, 9, 2, 1, 3)
        assert bridge._chain_tags == "3A"
        # Absent is "not said", kept apart from 0.
        bridge.handle_line('{"evt":"chain","uids":"AA"}')
        assert (bridge._chain_capn, bridge._chain_capwhy,
                bridge._chain_capwhy_unit,
                bridge._chain_capwhy_slot) == (0, None, None, None)
        assert bridge.logger.messages == []

    def test_a_reply_is_stored_under_the_same_lock(self, monkeypatch):
        # The handler takes the bridge's lock to store a reply, so a snapshot holding it can never
        # see a store in progress.
        bridge = make_bambu_bridge(monkeypatch)
        line = '{"evt":"chain","uids":"CC","a2mask":1,"a2asks":"4"}'
        with bridge._lock:
            t = threading.Thread(target=bridge.handle_line, args=(line,))
            t.start()
            t.join(0.1)
            assert t.is_alive()                   # blocked on the lock
            assert bridge._chain_uids == []
        t.join(5)
        assert bridge.chain_snapshot() == {"uids": ["CC"], "htmask": 0, "a2mask": 1,
                                           "a2asks": [4]}
        assert bridge.logger.messages == []

    def test_chain_caches_uids(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line(
            '{"evt":"chain","ndisc":3,"nexp":3,"uids":'
            '"AAAA00000000000000000001,BBBB00000000000000000002,'
            '0123456789ABCDEF00003331"}')
        assert bridge.chain_uids() == [
            "AAAA00000000000000000001", "BBBB00000000000000000002",
            "0123456789ABCDEF00003331"]
        assert bridge.logger.messages == []

    def test_chain_empty_uids(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA"}')
        bridge.handle_line('{"evt":"chain","uids":""}')
        assert bridge.chain_uids() == []
        assert bridge.logger.messages == []


class TestBambuBridgeMotionReport:

    def test_motion_report_updates_the_cached_frame_only(self, monkeypatch):
        seen: List[dict] = []
        bridge = make_bambu_bridge(monkeypatch, listener=seen.append)
        frame = {"evt": "status", "buff": 40, "buffn": 7,
                 "units": [{"n": 0, "odom": 100}, {"n": 1, "odom": 5}]}
        bridge.handle_line(json.dumps(frame))
        bridge.reactor.run_callbacks()
        bridge.handle_line('{"evt":"mot","u":1,"m":1,"ph":1,"buff":81,'
                           '"buffn":9,"odom":1490}')
        bridge.reactor.run_callbacks()
        assert bridge.latest_status() == {
            "evt": "status", "buff": 81, "buffn": 9,
            "units": [{"n": 0, "odom": 100}, {"n": 1, "odom": 1490}]}
        assert seen == [frame]                     # no lane sync for it
        assert bridge.logger.messages == [REQUEST_INFO_LOG]

    def test_motion_report_before_any_status_is_dropped(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"mot","u":0,"buff":81,"odom":3}')
        assert bridge.latest_status() is None
        assert bridge.logger.messages == []


class TestBambuBridgeUartdiag:

    def test_uartdiag_is_read(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"uartdiag","why":"base","edges":7,'
                           '"frames":3}')
        assert bridge._diag_prev == ("base", 7, 3)
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge uartdiag {'evt': 'uartdiag', "
                      "'why': 'base', 'edges': 7, 'frames': 3}")]


class TestBambuBridgeOnNarration:
    # The bridge firmware's own diagnostics, as they appear on the narration channel.
    HT_MEAS = ("[HT-MEAS] fire0 capu1 tun1 dst1 act1 arm0 htm0000 on0 off306 "
               "pres0")
    BB_GATE = "[BB-GATE] u4 iv150 ht1 flw1 iv<1 m0010 f0000"
    CAP_OPEN = "[CAP] open u1 s2"
    # A line the AMS repeats, and the 10 s heartbeat it bundles into frames.
    SLOT_POLL = "[AMS_LINK]get_slot ams1 tray0 basic"
    HEARTBEAT = " [DBG] ams time: now=42044054ms diff=10005ms"

    def test_narration_is_kept_with_its_unit_and_time(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.reactor.advance(4.5)
        heard = bridge.reactor.monotonic()
        feed_amsdbg(bridge, " [AMS_DEV] odom tray_id error 255 ", addr=0x0700,
                  unit=1)
        bridge.reactor.advance(0.5)
        feed_amsdbg(bridge, " [AMS_DEV] odom tray_id error 255 ", addr=0x0700,
                  unit=1)
        assert list(bridge._said) == [
            [heard + 0.5, 1, "[AMS_DEV] odom tray_id error 255", 2]]

    def test_the_heartbeat_is_cut_from_a_kept_line(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_IDLE]set ams state switch" + self.HEARTBEAT,
                  addr=0x0700)
        assert [entry[1:] for entry in bridge._said] == [
            [None, "[AMS_IDLE]set ams state switch", 1]]

    def test_a_bare_heartbeat_is_not_kept(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, self.HEARTBEAT, addr=0x0700, unit=0)
        assert list(bridge._said) == []

    def test_the_bridges_own_diagnostics_are_not_kept(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, self.HT_MEAS, addr=0x1800, unit=0)
        feed_amsdbg(bridge, self.BB_GATE, addr=0x1800, unit=0)
        assert list(bridge._said) == []

    def test_the_board_says_that_its_measuring_window_is_open(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        for text in (self.BB_GATE, self.CAP_OPEN):
            feed_amsdbg(bridge, text, addr=0x1800, unit=0)
        assert bridge._window_t is None
        bridge.reactor.now = 130.0
        feed_amsdbg(bridge, self.HT_MEAS, addr=0x1800, unit=0)
        assert bridge._window_t == 130.0

    def test_pure_chatter_is_file_only(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, name="u")
        feed_amsdbg(bridge, "[AMS_CALL] ams0 select,select ams1")
        line = "AMS: [AMS_CALL] ams0 select,select ams1"
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]

    def test_raw_narration_stays_off_the_console(self, monkeypatch):
        # The console gets the sentences.
        bridge = make_bambu_bridge(monkeypatch, name="u")
        feed_amsdbg(bridge, "[AMS_SWITCH]feed finish -1, stall")
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_SWITCH]feed finish -1, stall")]
        assert bridge.logger.file_only == [
            "AMS: [AMS_SWITCH]feed finish -1, stall"]

    def test_repeated_lines_are_deduped_then_re_emitted_with_a_count(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, name="u")
        first = "AMS: [AMS_TRAY]tray[0] sw_sta update"
        feed_amsdbg(bridge, "[AMS_TRAY]tray[0] sw_sta update")
        feed_amsdbg(bridge, "[AMS_TRAY]tray[0] sw_sta update")
        assert bridge.logger.messages == [("debug", first)]
        bridge.reactor.advance(61.0)
        feed_amsdbg(bridge, "[AMS_TRAY]tray[0] sw_sta update")
        repeat = "AMS: (x3 repeated) [AMS_TRAY]tray[0] sw_sta update"
        assert bridge.logger.messages == [("debug", first), ("debug", repeat)]
        assert bridge.logger.file_only == [first, repeat]
        assert (bridge._last_dbg_n, bridge._last_dbg_t) == (3, 161.0)

    def test_a_valid_motor_current_is_cached(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, name="u")
        feed_amsdbg(bridge, "[AMS_SWITCH]feed bldc_i:0.319A")
        assert bridge.last_fault(0)[2] == pytest.approx(0.319)
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_SWITCH]feed bldc_i:0.319A")]

    def test_the_ten_second_heartbeat_line_is_dropped_entirely(
            self, monkeypatch):
        # Its timestamp defeats the dedupe, so it would log six lines a minute.
        bridge = make_bambu_bridge(monkeypatch, name="u")
        feed_amsdbg(bridge, "[DBG] ams time 12345")
        assert bridge.logger.messages == []
        assert bridge._last_dbg is None

    def test_the_address_is_recorded_for_attribution(
            self, monkeypatch, tmp_path, narration_file):
        bridge = make_bambu_bridge(monkeypatch)
        assert bridge.set_narration_log(str(tmp_path)) is True
        feed_amsdbg(bridge, "[AMS_SWITCH]pull finish 0", addr=0x1800)
        assert narration_file() == ["0x1800 u? [AMS_SWITCH]pull finish 0"]
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_SWITCH]pull finish 0")]

    def test_repeats_are_kept_verbatim(self, monkeypatch, tmp_path,
                                       narration_file):
        # The console dedupes.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.set_narration_log(str(tmp_path))
        for _ in range(5):
            feed_amsdbg(bridge, "[AMS_IDLE]set ams state assist, mode:4",
                      addr=0x700, unit=1)
        assert narration_file() == [
            "0x0700 u1 [AMS_IDLE]set ams state assist, mode:4"] * 5
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_IDLE]set ams state assist, mode:4")]

    def test_narration_without_a_log_is_a_safe_noop(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_SWITCH]feed finish 0")
        assert bridge._nar_lg is None
        # The rest of the frame was still handled.
        assert bridge.last_finish(0) == (1, True, "[AMS_SWITCH]feed finish 0")
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_SWITCH]feed finish 0")]

    def test_a_stall_line_that_consults_the_measurement_returns(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_SWITCH]old tube_len:3619 mm", addr=0x1800)
        # Would hang, not fail, if the lock were taken twice.
        feed_amsdbg(bridge, "[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m",
                  addr=0x1800)
        # 3601 mm is within 100 mm of the 3619 mm path: arrived.
        assert bridge.last_finish(0) == (
            1, True, "[AMS_SWITCH]feed finish -1, stall, len_det:3.601 m")
        assert bridge.logger.messages == [
            ("debug", "bridge: AMS 0x1800 reports its measured "
                     "filament path as 3619mm -- using it to size move "
                     "timeouts instead of the configured estimate"),
            ("debug", "AMS: [AMS_SWITCH]old tube_len:3619 mm"),
            ("debug", "AMS: [AMS_SWITCH]feed finish -1, stall, "
                      "len_det:3.601 m")]

    def test_the_lock_is_free_afterwards(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_SWITCH]feed finish -1, stall, len_det:1.0 m",
                  addr=0x1800)
        assert bridge._lock.locked() is False
        assert bridge.tube_len(0x1800, 0) is None    # takes the lock again
        # No path length to judge against, so the stall stands.
        assert bridge.last_finish(0)[:2] == (1, False)
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_SWITCH]feed finish -1, stall, len_det:1.0 m")]

    def test_it_is_said_in_english_on_the_console(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_CHMB]err, filament hub load!", addr=0x1800,
                  unit=2)
        assert bridge.logger.messages == [
            ("info", "bridge: AMS refused the drying command: "
                     "filament hub load!. An AMS will not dry with filament "
                     "out in the hub -- reel the lane back to its bay first "
                     "(LANE_UNLOAD)."),
            ("debug", "AMS: [AMS_CHMB]err, filament hub load!")]
        assert bridge.last_dry_error(2) == "filament hub load!"

    def test_the_fail_form_is_recognised(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        text = ("[AMS_SWITCH]AMS_CTRL_state_switch finish, fail, retry:5, "
                "feed_ret:0, err_code:0x12")
        feed_amsdbg(bridge, text, addr=0x1800)
        assert bridge._gave_up_by_addr == {0x1800: 100.0}
        assert bridge.logger.messages == [
            ("info", "BridgeBox: the AMS reported it has STOPPED "
                     "retrying ([AMS_SWITCH]AMS_CTRL_state_switch finish, "
                     "fail, retry:5, feed_ret:0, err_code:0x12)"),
            ("debug", f"AMS: {text}")]

    def test_a_long_give_up_line_is_cut_to_ninety_characters(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        text = ("  [AMS_SWITCH]AMS_CTRL_state_switch finish, fail, retry:5, "
                "feed_ret:0, err_code:0x12, bldc_i:0.080A  ")
        feed_amsdbg(bridge, text, addr=0x1800)
        # Stripped first, then the first 90 characters.
        assert bridge.logger.messages == [
            ("info", "BridgeBox: the AMS reported it has STOPPED "
                     "retrying ([AMS_SWITCH]AMS_CTRL_state_switch finish, "
                     "fail, retry:5, feed_ret:0, err_code:0x12, bldc_i)"),
            ("debug", f"AMS: {text}")]

    def test_the_success_form_is_not(self, monkeypatch):
        # Same sentence shape, opposite meaning, and Bambu's own spelling.
        bridge = make_bambu_bridge(monkeypatch)
        text = ("[AMS_SWITCH]AMS_CTRL_state_switch finish, sucessful, "
                "err_code:0x00")
        feed_amsdbg(bridge, text, addr=0x1800)
        assert bridge._gave_up_by_addr == {}
        # It is the retract's completion instead.
        assert bridge.last_switch_finish(0) == (1, text)
        assert bridge.logger.messages == [("debug", f"AMS: {text}")]

    @pytest.mark.parametrize("text,logged", [
        ("[AMS_SWITCH]tray:2, bldc slip, dw_pos:-0.037 m", []),
        ("[AMS_LINK]err_code:0x00->0x16", []),
        ("[AMS_SWITCH]switch_feed rocker stall, tray_cnt:0,0,", []),
        ("[AMS_SWITCH]feed finish -1, stall, len_det:3.711 m", []),
        ("[AMS_RFID]STEP:odom calib success exit 0,dis:0.688",
         [("debug", "bridge: AMS finished measuring the spool")]),
    ])
    def test_ordinary_stall_chatter_is_not(self, monkeypatch, text, logged):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, text, addr=0x0700)
        assert bridge._gave_up_by_addr == {}
        assert bridge.logger.messages == logged + [("debug", f"AMS: {text}")]

    @pytest.mark.parametrize("which", ["HT_MEAS", "BB_GATE", "CAP_OPEN"])
    def test_it_is_file_only(self, monkeypatch, which):
        text = getattr(self, which)
        bridge = make_bambu_bridge(monkeypatch, narration=True, name="u")
        feed_amsdbg(bridge, text, addr=0x1800, unit=1)
        assert bridge._nar_lg.messages == [("debug", f"0x1800 u1 {text}")]
        assert bridge.logger.messages == [
            ("debug", f"BridgeBox: bridge diag {text}")]
        assert bridge.logger.file_only == [f"BridgeBox: bridge diag {text}"]

    def test_it_does_not_break_the_repeat_collapsing_around_it(
            self, monkeypatch):
        # Its counter changes every second.
        bridge = make_bambu_bridge(monkeypatch, name="u")
        line = "+ [AMS_DEV] STEP:odom card in RF,delay check"
        feed_amsdbg(bridge, line, addr=0x0700, unit=1)
        feed_amsdbg(bridge, self.HT_MEAS, addr=0x1800, unit=1)
        feed_amsdbg(bridge, line, addr=0x0700, unit=1)
        assert bridge.logger.messages == [
            ("debug", f"AMS: {line}"),
            ("debug", f"BridgeBox: bridge diag {self.HT_MEAS}")]
        assert (bridge._last_dbg, bridge._last_dbg_n) == (line, 2)

    def test_it_is_never_evidence(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, name="u")
        before = {k: dict(v) for k, v in vars(bridge).items()
                  if isinstance(v, dict)}
        for text in (self.HT_MEAS, self.BB_GATE, self.CAP_OPEN):
            feed_amsdbg(bridge, text, addr=6144, unit=1)
        after = {k: dict(v) for k, v in vars(bridge).items()
                 if isinstance(v, dict)}
        assert after == before, "a firmware diagnostic reached a parser"
        assert bridge.last_scan_end(0x1800) is None
        assert bridge.last_cap_measure(0x1800) is None
        assert bridge._last_dbg is None
        assert bridge.logger.messages == [
            ("debug", f"BridgeBox: bridge diag {text}")
            for text in (self.HT_MEAS, self.BB_GATE, self.CAP_OPEN)]

    def test_first_line_logged(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_RFID] STEP3,feed with rfid fail!")
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_RFID] STEP3,feed with rfid fail!")]
        assert bridge.logger.file_only == ["AMS: [AMS_RFID] STEP3,feed with rfid fail!"]

    def test_immediate_repeat_suppressed(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_RFID] STEP3,feed with rfid fail!")
        feed_amsdbg(bridge, "[AMS_RFID] STEP3,feed with rfid fail!")
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_RFID] STEP3,feed with rfid fail!")]
        assert bridge._last_dbg_n == 2

    def test_repeat_resurfaces_with_a_count(self, monkeypatch):
        # A loop stuck for a minute must reappear, or the fault reads as silence.
        bridge = make_bambu_bridge(monkeypatch)
        for _ in range(6):
            feed_amsdbg(bridge, "[AMS_RFID] STEP3,feed with rfid fail!")
        bridge.reactor.advance(61.0)
        feed_amsdbg(bridge, "[AMS_RFID] STEP3,feed with rfid fail!")
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_RFID] STEP3,feed with rfid fail!"),
            ("debug", "AMS: (x7 repeated) [AMS_RFID] STEP3,feed with rfid "
                      "fail!")]

    def test_a_different_line_resets_the_counter(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_PMSM]mode:0->2")
        feed_amsdbg(bridge, "[AMS_PMSM]mode:0->2")
        feed_amsdbg(bridge, "[AMS_PMSM]mode:2->0")
        assert bridge.logger.messages == [
            ("debug", "AMS: [AMS_PMSM]mode:0->2"),
            ("debug", "AMS: [AMS_PMSM]mode:2->0")]
        assert (bridge._last_dbg, bridge._last_dbg_n) == (
            "[AMS_PMSM]mode:2->0", 1)

    def test_a_heartbeat_only_frame_reaches_nobody(self, monkeypatch):
        # The drain reply opens with a stray framing byte, so a heartbeat-only frame strips to ","
        # and would print a bare comma every 10 s.
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, ", [DBG] ams time: now=49107885ms diff=10004ms",
                  addr=1792)
        assert bridge.logger.messages == []
        assert bridge._last_dbg is None

    def test_a_bundled_heartbeat_does_not_reset_the_repeat_run(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, self.SLOT_POLL, addr=1792)
        # The same sentence carrying the heartbeat is a repeat, not a new run.
        feed_amsdbg(bridge, self.SLOT_POLL + self.HEARTBEAT, addr=1792)
        feed_amsdbg(bridge, self.SLOT_POLL, addr=1792)
        assert (bridge._last_dbg, bridge._last_dbg_n) == (self.SLOT_POLL, 3)
        assert bridge.logger.messages == [("debug", f"AMS: {self.SLOT_POLL}")]

    def test_the_first_adoption_is_announced_once(self, monkeypatch):
        # Worth one console line, since it resizes every move timeout, but not one per load.
        bridge = make_bambu_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_SWITCH]new tube_len:3481 mm", addr=0x0700)
        # An AFC.log line, so the console's 1 s floor does not hold it back.
        feed_amsdbg(bridge, "[AMS_SWITCH]new tube_len:3502 mm", addr=0x0700)
        bridge.reactor.advance(5.0)
        feed_amsdbg(bridge, "[AMS_SWITCH]new tube_len:3497 mm", addr=0x0700)
        assert bridge.logger.messages == [
            ("debug", "bridge: AMS learned the bay-to-hub path "
                     "length: 3481 mm"),
            ("debug", "bridge: AMS 0x0700 reports its measured "
                     "filament path as 3481mm -- using it to size move "
                     "timeouts instead of the configured estimate"),
            ("debug", "AMS: [AMS_SWITCH]new tube_len:3481 mm"),
            ("debug", "bridge: AMS learned the bay-to-hub path "
                     "length: 3502 mm"),
            ("debug", "AMS: [AMS_SWITCH]new tube_len:3502 mm"),
            ("debug", "bridge: AMS learned the bay-to-hub path "
                     "length: 3497 mm"),
            ("debug", "AMS: [AMS_SWITCH]new tube_len:3497 mm")]
        assert bridge.tube_len(0x0700, 0) == 3497.0

    def test_a_matching_line_actually_reaches_the_console(self, monkeypatch):
        # No name given: the bridge speaks as "bridge", its own default.
        reactor = FakeReactor()
        patch_module_time(monkeypatch, reactor)
        logger = BambuLogger()
        bridge = BambuBridge(FakeSerial, reactor, logger)
        feed_amsdbg(bridge, "[AMS_CHMB]set state CTC_STATE_HEATING")
        assert logger.messages == [
            ("debug", "bridge: AMS drying: self-check passed, "
                     "now heating"),
            ("debug", "AMS: [AMS_CHMB]set state CTC_STATE_HEATING")]

    def test_a_raw_ams_line_is_not_logged(self, monkeypatch):
        bridge = _quiet_bridge(monkeypatch, narration=True)
        feed_amsdbg(bridge, "[AMS_PMSM]mode:0->2", addr=0x0700, unit=1)
        assert bridge.logger.messages == []
        assert bridge._nar_lg.messages == []

    def test_a_raw_ams_line_is_logged_with_debug_on(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, narration=True)
        feed_amsdbg(bridge, "[AMS_PMSM]mode:0->2", addr=0x0700, unit=1)
        assert bridge._nar_lg.messages == [("debug", "0x0700 u1 [AMS_PMSM]mode:0->2")]

    def test_an_error_code_edge_stays_off_the_console(self, monkeypatch):
        bridge = _quiet_bridge(monkeypatch)
        feed_amsdbg(bridge, "[AMS_LINK]err_code:0x00->0x23", addr=0x0700)
        assert [m for m in bridge.logger.messages if m[0] == "info"] == []

    def test_a_stall_still_reaches_the_console(self, monkeypatch):
        bridge = _quiet_bridge(monkeypatch)
        feed_amsdbg(bridge, "feed finish -1, stall, len_det:0.40 m, tube_len:1.20 m",
                    addr=0x0700)
        assert [m for m in bridge.logger.messages if m[0] == "info"] == [
            ("info", "bridge: AMS: the filament STALLED after 0.40 m of a "
                     "1.20 m path -- check for a jam between the bay and the toolhead")]

    def test_a_firmware_diag_line_with_debug_off_is_not_logged(self, monkeypatch):
        bridge = _quiet_bridge(monkeypatch)
        feed_amsdbg(bridge, "[HT-MEAS] r=0.084", addr=0x1800)
        assert bridge.logger.messages == []


class TestBambuBridgeChainUids:
    def test_uids_are_split_and_uppercased(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"aabb, ccdd"}')
        assert bridge.chain_uids() == ["AABB", "CCDD"]
        assert bridge.logger.messages == []

    def test_empty_fields_are_kept_so_indices_do_not_shift(self, monkeypatch):
        # Dropping a blank would renumber every later unit on the wire.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA,,CC"}')
        assert bridge.chain_uids() == ["AA", "", "CC"]
        assert bridge.logger.messages == []

    def test_no_uids_is_an_empty_list(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        assert bridge.chain_uids() == []
        bridge.handle_line('{"evt":"chain","uids":""}')
        assert bridge.chain_uids() == []
        assert bridge.logger.messages == []

    def test_the_list_is_a_copy(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA"}')
        bridge.chain_uids().append("BB")
        assert bridge.chain_uids() == ["AA"]
        assert bridge.logger.messages == []


class TestBambuBridgeChainSnapshot:
    def test_before_any_reply(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        assert bridge.chain_snapshot() == {"uids": [], "htmask": 0, "a2mask": 0, "a2asks": []}
        assert bridge.logger.messages == []

    def test_only_a_chain_reply_replaces_it(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA","a2mask":1,'
                           '"a2asks":"3"}')
        first = bridge.chain_snapshot()
        assert first == {"uids": ["AA"], "htmask": 0, "a2mask": 1, "a2asks": [3]}
        bridge.handle_line("not json at all")
        bridge.handle_line('{"evt":"reply","hex":"3D05AA"}')
        assert bridge.chain_snapshot() == first
        bridge.handle_line('{"evt":"chain","uids":"BB"}')
        assert bridge.chain_snapshot() == {"uids": ["BB"], "htmask": 0, "a2mask": 0,
                                           "a2asks": []}
        assert first["uids"] == ["AA"]              # a copy, not the cache
        assert bridge.logger.messages == []

    @pytest.mark.parametrize("fields, want", [
        ('"a2mask":2,"a2asks":"4,17"', (2, [4, 17])),
        ('"a2mask":0,"a2asks":""', (0, [])),
        # They are the last reply's, not sticky.
        ('"htmask":0', (0, []))])
    def test_the_ams_2_answers_of_the_last_reply(self, monkeypatch, fields, want):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA","a2mask":1,"a2asks":"3"}')
        bridge.handle_line(f'{{"evt":"chain","uids":"AA,BB",{fields}}}')
        snap = bridge.chain_snapshot()
        assert (snap["a2mask"], snap["a2asks"]) == want
        assert bridge.logger.messages == []

    def test_a_snapshot_waits_for_a_reply_being_stored(self, monkeypatch):
        # Hold the lock as a store would.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA,BB","htmask":1,'
                           '"a2mask":2,"a2asks":"0,9"}')
        got: List[Dict[str, Any]] = []
        with bridge._lock:
            t = threading.Thread(
                target=lambda: got.append(bridge.chain_snapshot()))
            t.start()
            t.join(0.1)
            assert t.is_alive() and got == []      # blocked on the lock
            bridge._chain_uids = ["CC"]
            bridge._chain_htmask = 0
            bridge._chain_a2mask = 1
            bridge._chain_a2asks = [4]
        t.join(5)
        assert got == [{"uids": ["CC"], "htmask": 0, "a2mask": 1, "a2asks": [4]}]
        assert bridge.logger.messages == []


class TestBambuBridgeMcaddrAck:
    def test_unacknowledged_unit_is_none(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        assert bridge.mcaddr_ack(0) is None
        assert bridge.logger.messages == []

    def test_the_echo_is_recorded_per_unit(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"mcaddr","unit":0,"addr":6144}')
        bridge.handle_line('{"evt":"mcaddr","unit":1,"addr":1792}')
        assert bridge.mcaddr_ack(0) == 6144           # 0x1800, an HT
        assert bridge.mcaddr_ack(1) == 1792           # 0x0700, a boxed AMS
        assert bridge.mcaddr_ack(2) is None
        assert bridge.logger.messages == []

    def test_an_address_that_did_not_take_records_zero_not_none(
            self, monkeypatch):
        # The firmware refusing and the command never arriving are different faults.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"mcaddr","unit":0,"addr":0}')
        assert bridge.mcaddr_ack(0) == 0
        assert bridge.logger.messages == []

    def test_a_later_echo_replaces_the_earlier_one(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"mcaddr","unit":0,"addr":1792}')
        bridge.handle_line('{"evt":"mcaddr","unit":0,"addr":6144}')
        assert bridge.mcaddr_ack(0) == 6144
        assert bridge.logger.messages == []


class TestBambuBridgeChainDiag:
    def test_diagnostics_ride_along(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA","htmask":5,'
                           '"fw":"1.0.10.6","selid":2,"selsent":7,'
                           '"selack":6}')
        assert bridge.chain_diag() == (5, "1.0.10.6", (2, 7, 6))
        assert bridge.logger.messages == []

    def test_diag_defaults_before_any_chain_reply(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        assert bridge.chain_diag() == (0, "", (-1, 0, 0))
        assert bridge.logger.messages == []

    def test_the_info_reply_s_build_wins_over_the_chain_s(self, monkeypatch):
        # Right after a flash the chain reply still names the previous build.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.handle_line('{"evt":"chain","uids":"AA","fw":"1.0.10.6"}')
        bridge.handle_line('{"evt":"info","chip":"rp2040","fw":"1.0.11.0"}')
        assert bridge.chain_diag() == (0, "1.0.11.0", (-1, 0, 0))
        # An info reply that names no build leaves the chain's.
        bridge.handle_line('{"evt":"info","chip":"rp2040"}')
        assert bridge.chain_diag()[1] == "1.0.10.6"
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: info REPLY chip=rp2040 fw=1.0.11.0 up=None"),
            ("debug", "BridgeBox: info REPLY chip=rp2040 fw=None up=None")]


class TestBambuBridgeCheckQuiet:
    def test_silence_watchdog_reports_and_then_holds_its_tongue(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge._open_error = "no such port"
        # Never connected: unreachable since construction, at 100.0.
        bridge.reactor.advance(46.0)
        bridge._check_quiet()
        unreachable = ("warning", "BridgeBox: unreachable for 46s (no such port); commands are "
                                  "being dropped")
        assert bridge.logger.messages == [unreachable]
        assert bridge._silence_logged_t == 146.0
        bridge.reactor.advance(299.0)             # not again, not yet
        bridge._check_quiet()
        assert bridge.logger.messages == [unreachable]
        bridge.reactor.advance(1.0)               # one repeat interval on
        bridge._check_quiet()
        assert bridge.logger.messages == [
            unreachable,
            ("warning", "BridgeBox: unreachable for 346s (no such port); commands are being "
                        "dropped")]
        assert bridge._silence_logged_t == 446.0

    def test_an_open_link_saying_nothing_is_silent_not_unreachable(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge._last_frame_t = 100.0
        bridge.reactor.advance(46.0)
        bridge._check_quiet()
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: silent for 46s")]
        assert bridge._silence_logged_t == 146.0

    def test_a_quiet_healthy_link_says_nothing(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge._last_frame_t = 100.0              # a frame just arrived
        bridge.reactor.advance(44.0)
        bridge._check_quiet()
        assert bridge.logger.messages == []
        assert bridge._silence_logged_t is None

    def test_a_board_that_never_speaks_is_warned_of_once_an_interval(self, monkeypatch):
        # Each reconnect opens the port of a board that hangs, then drops it for its silence.
        bridge = make_bambu_bridge(monkeypatch)
        for _ in range(3):
            bridge.reactor.advance(30.0)
            assert bridge._drop_if_silent() is True
            bridge._serial = FakeSerial()
            bridge._mark_connected()
        drop = ("BridgeBox: silent for 30s on an open link -- dropping it to force a reconnect")
        assert bridge.logger.messages == [("warning", drop), ("debug", drop), ("debug", drop)]
        assert bridge._silence_logged_t == 130.0

    def test_a_link_that_has_never_spoken_is_not_timed(self, monkeypatch):
        # Open, but no frame yet: there is nothing to measure from.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.reactor.advance(1000.0)
        bridge._check_quiet()
        assert bridge.logger.messages == []
        assert bridge._silence_logged_t is None


class TestBambuBridgeMarkConnected:
    def test_no_store_key_sends_nothing(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge._mark_connected()
        assert bridge_sent(bridge) == []

    def test_a_store_key_is_written_over_usb(self, monkeypatch):
        # The USB console is not gated, so it goes on every connect.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.store_key = "abc123XYZ"
        bridge._mark_connected()
        assert bridge_sent(bridge) == [{"cmd": "linkkey", "key": "abc123XYZ"}]

    def test_a_store_key_is_written_to_an_open_tcp_board(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.store_key = "abc123XYZ"
        bridge._serial.challenged = False
        bridge._mark_connected()
        assert bridge_sent(bridge) == [{"cmd": "linkkey", "key": "abc123XYZ"}]

    @pytest.mark.parametrize("challenged, sent", [
        (True, []), (False, [{"cmd": "linkkey", "key": "abc123XYZ"}])])
    def test_a_board_that_challenged_is_not_sent_the_key(self, monkeypatch, challenged, sent):
        # It already proved it holds this key.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.store_key = "abc123XYZ"
        bridge._serial = make_tcp_port(monkeypatch=monkeypatch)
        bridge._serial.challenged = challenged
        bridge._mark_connected()
        assert bridge_sent(bridge) == sent

    def test_every_connection_asks_again(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.store_key = "abc123XYZ"
        bridge._mark_connected()
        bridge._mark_connected()
        assert bridge_sent(bridge) == [{"cmd": "linkkey", "key": "abc123XYZ"}] * 2
        assert bridge._info_asked is False

    def test_the_wifi_link_hears_of_each_connection(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        seen: List[Any] = []
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        bridge.use_wifi(link)
        monkeypatch.setattr(link, "on_connect", seen.append)
        bridge._mark_connected()
        assert seen == [bridge._serial]


class TestBambuBridgeDropIfSilent:
    DROP_LOG: LogLine = ("warning", "BridgeBox: silent for 30s on an open link -- dropping it to "
                                    "force a reconnect")

    @staticmethod
    def _spoke(bridge: BambuBridge) -> None:
        """A frame arrives now, as the reader stamps it."""
        bridge._last_frame_t = bridge.reactor.now
        bridge._spoke_since_connect = True

    @staticmethod
    def _reconnect(bridge: BambuBridge) -> FakeSerial:
        """The link comes back, as the reader opens it."""
        bridge._serial = FakeSerial()
        bridge._mark_connected()
        return bridge._serial

    def test_a_quiet_moment_is_not_a_drop(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        self._spoke(bridge)
        bridge.reactor.advance(5.0)
        assert bridge._drop_if_silent() is False
        assert (bridge._serial, port.closed) == (port, False)
        assert bridge.logger.messages == []

    def test_THE_ONE_THAT_BIT_long_silence_forces_a_reconnect(
            self, monkeypatch):
        # A bridge that vanishes without a FIN leaves read() timing out forever on a socket to
        # nothing.
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        self._spoke(bridge)
        bridge.reactor.advance(31.0)
        assert bridge._drop_if_silent() is True
        assert (bridge._serial, port.closed) == (None, True)
        assert (bridge.down_since(), bridge._down_epoch) == (131.0, 1)
        assert bridge.logger.messages == [self.DROP_LOG]

    def test_never_during_a_firmware_transfer(self, monkeypatch):
        # The board is silent while it counts image bytes.
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        self._spoke(bridge)
        bridge._fw_raw = True
        bridge.reactor.advance(90.0)
        assert bridge._drop_if_silent() is False
        assert (bridge._serial, port.closed) == (port, False)
        assert bridge.logger.messages == []

    def test_the_threshold_leaves_room_for_a_normal_poll_gap(self, monkeypatch):
        # The firmware streams status continuously.
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)
        bridge.reactor.advance(10.0)
        assert bridge._drop_if_silent() is False
        assert bridge.logger.messages == []
        bridge.reactor.advance(50.0)
        assert bridge._drop_if_silent() is True
        assert bridge.logger.messages == [self.DROP_LOG]

    def test_nothing_to_drop_when_already_disconnected(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)
        bridge._drop_port()
        bridge.reactor.advance(9999.0)
        assert bridge._drop_if_silent() is False
        # Still the one outage, stamped when the port went.
        assert (bridge.down_since(), bridge._down_epoch) == (100.0, 1)
        assert bridge.logger.messages == []

    def test_a_link_with_neither_a_frame_nor_an_open_stamp_is_kept(
            self, monkeypatch):
        # Nothing to measure from.
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge._serial = FakeSerial()
        bridge.reactor.advance(9999.0)
        assert bridge._drop_if_silent() is False
        assert bridge.logger.messages == []

    def test_an_open_link_that_never_spoke_is_dropped_on_its_own_age(
            self, monkeypatch):
        # No frame at all: the open stamp alone is what silence counts from.
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        assert (bridge._connected_t, bridge._last_frame_t) == (100.0, None)
        bridge.reactor.advance(29.0)
        assert bridge._drop_if_silent() is False
        assert bridge.logger.messages == []
        bridge.reactor.advance(1.0)
        assert bridge._drop_if_silent() is True
        assert (bridge._serial, port.closed) == (None, True)
        assert bridge.logger.messages == [self.DROP_LOG]

    def test_silence_counts_from_the_last_frame_without_an_open_stamp(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge._serial = FakeSerial()
        self._spoke(bridge)
        bridge.reactor.advance(29.0)
        assert bridge._drop_if_silent() is False
        bridge.reactor.advance(1.0)
        assert bridge._drop_if_silent() is True
        assert bridge.logger.messages == [self.DROP_LOG]

    def test_a_fresh_link_is_never_dropped_for_older_silence(self, monkeypatch):
        # Without the floor a reconnect after a long outage would inherit the old stamp and be
        # dropped on its first tick.
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)
        bridge.reactor.advance(90.0)              # a long outage
        port = self._reconnect(bridge)            # back up
        bridge.reactor.advance(1.0)
        assert bridge._drop_if_silent() is False
        assert (bridge._serial, port.closed) == (port, False)
        assert bridge.logger.messages == []

    def test_an_open_link_that_stays_quiet_is_still_dropped(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        self._spoke(bridge)
        bridge.reactor.advance(31.0)
        assert bridge._drop_if_silent() is True
        assert (bridge._serial, port.closed) == (None, True)
        assert bridge.logger.messages == [self.DROP_LOG]

    def test_a_quiet_link_is_dropped_on_its_own_age_after_a_reconnect(
            self, monkeypatch):
        # The floor delays the watchdog, it does not disable it.
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)
        bridge.reactor.advance(100.0)
        port = self._reconnect(bridge)            # opened at 200.0
        bridge.reactor.advance(29.0)
        assert bridge._drop_if_silent() is False
        assert bridge.logger.messages == []
        bridge.reactor.advance(2.0)
        assert bridge._drop_if_silent() is True
        assert (bridge._serial, port.closed) == (None, True)
        assert bridge.logger.messages == [self.DROP_LOG]

    def test_nothing_is_dropped_during_a_firmware_transfer(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        self._spoke(bridge)
        bridge._fw_raw = True
        bridge.reactor.advance(60.0)
        assert bridge._drop_if_silent() is False
        assert (bridge._serial, port.closed) == (port, False)
        # The same silence drops the link once the transfer is over.
        bridge._fw_raw = False
        assert bridge._drop_if_silent() is True
        assert bridge.logger.messages == [self.DROP_LOG]

    def test_a_reset_over_wifi_is_let_go_after_a_short_silence(
            self, monkeypatch):
        # A board on WiFi reboots without a FIN, so no read fails.
        bridge = make_bambu_bridge(monkeypatch)
        sock = FakeSocket()
        bridge._serial = tcp_port_on(sock)
        bridge._expect_reset = True               # {"cmd":"reset"} was sent
        self._spoke(bridge)
        bridge.reactor.advance(1.9)
        assert bridge._drop_if_silent() is False
        assert bridge.logger.messages == []
        bridge.reactor.advance(0.1)
        assert bridge._drop_if_silent() is True
        assert (bridge._serial, sock.closed) == (None, True)
        assert bridge._expect_reset is False
        assert bridge.restarting() is True
        assert bridge.logger.messages == [
            ("info", "BridgeBox: it restarts as asked; reconnecting")]

    def test_a_reset_over_usb_is_left_to_the_read_that_fails(
            self, monkeypatch):
        # USB drops the port on a reset, and the reader says so itself.
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        bridge._expect_reset = True
        self._spoke(bridge)
        bridge.reactor.advance(5.0)
        assert bridge._drop_if_silent() is False
        assert (bridge._serial, port.closed) == (port, False)
        assert bridge._expect_reset is True
        assert bridge.logger.messages == []

    def test_a_quiet_wifi_link_with_no_reset_keeps_the_long_wait(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        sock = FakeSocket()
        port = tcp_port_on(sock)
        bridge._serial = port
        self._spoke(bridge)
        bridge.reactor.advance(5.0)
        assert bridge._drop_if_silent() is False
        assert (bridge._serial, sock.closed) == (port, False)
        assert bridge.logger.messages == []

    def test_the_default_threshold_is_far_below_the_transport_timers(
            self, monkeypatch):
        # A unit pauses the print after link_loss_pause_s of silence.
        printer = make_printer(monkeypatch=monkeypatch)
        bridge = make_bambu_bridge(monkeypatch, printer=printer)
        unit = make_bambu_unit(printer=printer, bridge=bridge)
        assert unit.link_loss_pause_s == 5.0
        bridge._last_frame_t = bridge.reactor.now
        bridge.reactor.advance(2 * unit.link_loss_pause_s)
        assert bridge._drop_if_silent() is False
        bridge.reactor.advance(19.9)              # 29.9 s of silence
        assert bridge._drop_if_silent() is False
        bridge.reactor.advance(0.1)               # 30 s of silence
        assert bridge._drop_if_silent() is True
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: silent for 30s on an open link -- dropping it to force a "
                        "reconnect")]


class TestBambuBridgeIsConnected:
    def test_a_port_is_open(self, bambu_bridge):
        assert bambu_bridge.is_connected() is True

    def test_no_port(self, monkeypatch):
        assert make_bambu_bridge(monkeypatch, connected=False).is_connected() is False


class TestBambuBridgeLink:
    def test_no_port(self, monkeypatch):
        assert make_bambu_bridge(monkeypatch, connected=False).link() is None

    def test_a_serial_port_is_usb(self, bambu_bridge):
        assert bambu_bridge.link() == "usb"

    def test_a_tcp_port_is_wifi(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge._serial = make_tcp_port(monkeypatch=monkeypatch)
        assert bridge.link() == "wifi"


class TestBambuBridgeNoteFrameGap:
    @staticmethod
    def _bridge(monkeypatch: pytest.MonkeyPatch) -> BambuBridge:
        """A bridge connected at 100 s that last heard a frame at 105 s, after 3 timeouts."""
        bridge = make_bambu_bridge(monkeypatch)
        bridge._connected_t = 100.0
        bridge._last_frame_t = 105.0
        bridge._write_timeouts = 3
        bridge._gap_timeouts_seen = 1
        return bridge

    def test_a_long_gap_is_logged_with_its_timeouts(self, monkeypatch):
        bridge = self._bridge(monkeypatch)
        bridge._note_frame_gap(108.25)
        assert bridge._gap_timeouts_seen == 3
        line = "BridgeBox: bridge was silent 3.2 s; 2 write(s) timed out meanwhile"
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]

    def test_a_gap_within_the_limit_is_not(self, monkeypatch):
        bridge = self._bridge(monkeypatch)
        bridge._note_frame_gap(105.0 + SILENCE_LOG_S)
        assert bridge._gap_timeouts_seen == 3
        assert bridge.logger.messages == []

    def test_no_frame_yet(self, monkeypatch):
        bridge = self._bridge(monkeypatch)
        bridge._last_frame_t = None
        bridge._note_frame_gap(200.0)
        assert bridge._gap_timeouts_seen == 3
        assert bridge.logger.messages == []

    def test_a_frame_from_before_this_connection(self, monkeypatch):
        bridge = self._bridge(monkeypatch)
        bridge._last_frame_t = 99.0
        bridge._note_frame_gap(200.0)
        assert bridge.logger.messages == []

    def test_not_yet_connected(self, monkeypatch):
        bridge = self._bridge(monkeypatch)
        bridge._connected_t = None
        bridge._note_frame_gap(110.0)
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge was silent 5.0 s; 2 write(s) timed out meanwhile")]


class TestBambuBridgeSilentFor:
    @staticmethod
    def _spoke(bridge: BambuBridge) -> None:
        """A frame arrives now, as the reader stamps it."""
        bridge._last_frame_t = bridge.reactor.now
        bridge._spoke_since_connect = True

    @staticmethod
    def _reconnect(bridge: BambuBridge) -> None:
        """The link comes back, as the reader opens it."""
        bridge._serial = FakeSerial()
        bridge._mark_connected()

    def test_none_before_anything_has_ever_arrived(self, monkeypatch):
        # Opening a socket is not the bridge speaking.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.reactor.advance(10.0)
        assert bridge.silent_for() is None
        assert bridge.logger.messages == []

    def test_it_counts_from_the_last_frame(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge.reactor.advance(5.0)               # past the open's grace
        self._spoke(bridge)
        bridge.reactor.advance(3.0)
        assert bridge.silent_for() == 3.0
        assert bridge.logger.messages == []

    def test_a_reconnect_after_speaking_gets_the_grace(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)                       # this connection spoke
        bridge.reactor.advance(30.0)              # ... then the link died
        self._reconnect(bridge)                   # and came back
        bridge.reactor.advance(0.5)
        # Held down to the link's age, not the 30.5 s of real silence.
        assert bridge.silent_for() == 0.5
        assert bridge.logger.messages == []

    def test_the_grace_expires_and_the_real_silence_shows_through(
            self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)
        bridge.reactor.advance(30.0)
        self._reconnect(bridge)
        bridge.reactor.advance(2.5)               # the 2 s grace, and more
        # Not a reset: the clock underneath kept running.
        assert bridge.silent_for() == 32.5
        assert bridge.logger.messages == []

    def test_a_frame_older_than_the_link_is_not_held_up_by_the_grace(
            self, monkeypatch):
        # Inside the grace the smaller of the two counts wins.
        bridge = make_bambu_bridge(monkeypatch)
        bridge.reactor.advance(1.5)
        self._spoke(bridge)
        bridge.reactor.advance(0.25)
        assert bridge.silent_for() == 0.25
        assert bridge.logger.messages == []

    def test_a_mute_connection_earns_no_second_grace(self, monkeypatch):
        # The flapper: the first reconnect gets its grace.
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)
        bridge.reactor.advance(10.0)
        self._reconnect(bridge)                   # grace earned by the frame
        assert bridge.silent_for() == 0.0
        bridge.reactor.advance(1.0)               # says nothing, reconnects
        self._reconnect(bridge)
        assert bridge.silent_for() == 11.0
        assert bridge.logger.messages == []

    def test_speaking_again_re_earns_the_grace(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)
        bridge.reactor.advance(10.0)
        self._reconnect(bridge)
        self._spoke(bridge)                       # this one did speak
        bridge.reactor.advance(5.0)
        self._reconnect(bridge)
        bridge.reactor.advance(0.5)
        assert bridge.silent_for() == 0.5
        assert bridge.logger.messages == []

    def test_a_dropped_link_is_measured_plainly(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        self._spoke(bridge)
        bridge.reactor.advance(4.0)
        self._reconnect(bridge)
        bridge._drop_port()
        bridge.reactor.advance(1.0)
        assert bridge._connected_t is None
        assert bridge.silent_for() == 5.0
        assert bridge.logger.messages == []


class TestBambuBridgeDownSince:
    def test_down_since_and_is_connected_track_the_outage(self, monkeypatch):
        reactor = FakeReactor()
        patch_module_time(monkeypatch, reactor)
        unstarted_bridge_threads(monkeypatch)
        ports: List[TcpPort] = []

        def factory() -> TcpPort:
            """:return TcpPort: a TCP link once; then the bridge is gone"""
            if ports:
                bridge._run = False               # one retry is enough here
                error_str = "connection refused"
                raise OSError(error_str)
            ports.append(make_tcp_port())
            return ports[0]

        logger = BambuLogger()
        bridge = BambuBridge(factory, reactor, logger)
        bridge.start()
        assert bridge._thread.started
        assert bridge.is_connected() is True
        assert bridge.down_since() is None
        # The far end closes.
        ports[0]._sock.inbox.append(b"")
        bridge._thread.target()
        assert bridge.is_connected() is False
        assert bridge.down_since() == pytest.approx(100.2)
        assert ports[0]._sock.closed is True
        bridge.stop()                             # nothing open to close
        assert (bridge._run, bridge.down_since()) == (
            False, pytest.approx(100.2))
        assert logger.messages == [
            ("warning", "BridgeBox: read failed: tcp://test:8888: the BridgeBox closed the "
                        "connection; reconnecting"),
            ("debug", "BridgeBox: read")]

    def test_an_open_port_is_up_even_with_a_stale_outage_stamp(
            self, monkeypatch):
        # The port decides, not whatever outage stamp is left over.
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        assert bridge.down_since() == 100.0
        bridge._serial = FakeSerial()
        assert bridge._down_t == 100.0
        assert bridge.down_since() is None
        assert bridge.logger.messages == []


class TestBambuBridgeDropPort:
    def test_drop_port_clears_and_closes(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        bridge.reactor.advance(5.0)
        bridge._drop_port()
        assert (bridge._serial, port.closed) == (None, True)
        assert bridge._connected_t is None
        assert (bridge._down_t, bridge._down_epoch) == (105.0, 1)
        assert bridge.logger.messages == []

    def test_drop_port_survives_a_close_that_throws(self, monkeypatch):
        class _DeadPort(FakeSerial):
            """A port whose close fails: the device is already gone."""

            def close(self) -> None:
                """:raises OSError: always"""
                error_str = "gone"
                raise OSError(error_str)

        bridge = make_bambu_bridge(monkeypatch)
        bridge._serial = _DeadPort()
        bridge._drop_port()
        assert bridge._serial is None
        assert (bridge._down_t, bridge._down_epoch) == (100.0, 1)
        assert bridge.logger.messages == [("debug", "BridgeBox: could not close its port: gone")]

    def test_queued_writes_go_with_the_dropped_port(self, monkeypatch):
        # Anything still queued was for the dead link and goes with it.
        bridge = make_bambu_bridge(monkeypatch)
        port = bridge._serial
        bridge.send({"cmd": "stop"})
        bridge.send({"cmd": "status"})
        bridge._drop_port()
        assert bridge_sent(bridge) == []
        assert (bridge._serial, port.closed) == (None, True)
        assert bridge.logger.messages == []

    def test_a_second_outage_gets_its_own_stamp_and_epoch(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge._drop_port()
        assert (bridge._down_t, bridge._down_epoch) == (100.0, 1)
        bridge.reactor.advance(5.0)
        bridge._serial = FakeSerial()              # the link came back...
        bridge._drop_port()                        # ...and died again
        # A new outage, newly timed, so send() speaks again.
        assert (bridge._down_t, bridge._down_epoch) == (105.0, 2)
        assert bridge.logger.messages == []

    def test_dropping_again_while_down_keeps_the_outage(self, monkeypatch):
        # One outage, one stamp: a later drop with no port changes nothing.
        bridge = make_bambu_bridge(monkeypatch)
        bridge._drop_port()
        bridge.reactor.advance(5.0)
        bridge._drop_port()
        assert (bridge._down_t, bridge._down_epoch) == (100.0, 1)
        assert bridge.logger.messages == []

    def test_a_drop_before_any_outage_was_stamped_stamps_one(
            self, monkeypatch):
        # No port and no stamp: the stamp alone is enough to record one.
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge._down_t = None
        bridge.reactor.advance(5.0)
        bridge._drop_port()
        assert (bridge._down_t, bridge._down_epoch) == (105.0, 1)
        assert bridge.logger.messages == []


class TestBambuBridgePortFailed:
    @staticmethod
    def _running(monkeypatch: pytest.MonkeyPatch) -> BambuBridge:
        """:return BambuBridge: a started bridge on an open port, without its threads"""
        bridge = make_bambu_bridge(monkeypatch)
        bridge._run = True
        return bridge

    def test_the_port_is_dropped_with_what_failed(self, monkeypatch):
        bridge = self._running(monkeypatch)
        port = bridge._serial
        try:
            raise OSError("input/output error")
        except OSError as e:
            bridge._port_failed(port, "read", e)
        assert (bridge._serial, port.closed) == (None, True)
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: read failed: input/output error; reconnecting"),
            ("debug", "BridgeBox: read")]
        [(_, trace)] = bridge.logger.tracebacks
        assert trace.splitlines()[-1] == "OSError: input/output error"

    def test_a_port_that_was_let_go_already_is_none_of_its_business(self, monkeypatch):
        # The other thread dropped it first, and the reader has opened a new one.
        bridge = self._running(monkeypatch)
        bridge._port_failed(FakeSerial(), "write", OSError("bad file descriptor"))
        assert bridge.is_connected() is True
        assert bridge.logger.messages == []

    def test_a_restart_that_was_asked_for_is_no_failure(self, monkeypatch):
        bridge = self._running(monkeypatch)
        bridge._expect_reset = True
        assert bridge.restarting() is False
        bridge._port_failed(bridge._serial, "read", OSError("gone"))
        assert (bridge._serial, bridge._expect_reset) == (None, False)
        assert bridge.logger.messages == [
            ("info", "BridgeBox: it restarts as asked; reconnecting")]
        # The board has 30s to come back.
        bridge.reactor.advance(29.9)
        assert bridge.restarting() is True
        bridge.reactor.advance(0.1)
        assert bridge.restarting() is False

    @pytest.mark.parametrize("running, held", [(False, False), (True, True)])
    def test_nothing_is_said_of_a_port_closed_on_purpose(self, monkeypatch, running, held):
        bridge = self._running(monkeypatch)
        bridge._run = running
        if held:
            bridge._held_until = bridge.reactor.monotonic() + 30.0
        bridge._port_failed(bridge._serial, "read", OSError("closed"))
        assert bridge._serial is None
        assert bridge.logger.messages == []


class TestBambuBridgeReopen:
    @staticmethod
    def _closed(monkeypatch: pytest.MonkeyPatch,
                factory: Callable[[], Any]) -> BambuBridge:
        """:return BambuBridge: a started bridge whose port is closed, without its threads"""
        bridge = make_bambu_bridge(monkeypatch, connected=False)
        bridge._serial_factory, bridge._run = factory, True
        return bridge

    def test_an_open_port_starts_a_connection(self, monkeypatch):
        port = FakeSerial()
        bridge = self._closed(monkeypatch, lambda: port)
        bridge._backoff = 4.0
        bridge._reopen()
        assert bridge._serial is port
        assert (bridge._down_t, bridge._backoff) == (None, 0.5)

    def test_a_port_that_does_not_open_is_waited_for_longer_each_time(self, monkeypatch):
        def refuse() -> Any:
            """:raises OSError: always"""
            error_str = "could not open port"
            raise OSError(error_str)

        bridge = self._closed(monkeypatch, refuse)
        waits = []
        for _ in range(5):
            start = bridge.reactor.monotonic()
            bridge._reopen()
            waits.append(bridge.reactor.monotonic() - start)
        assert waits == [0.5, 1.0, 2.0, 4.0, 5.0]
        assert bridge._open_error == "could not open port"
        assert bridge.logger.messages == []

    def test_a_held_port_is_not_opened(self, monkeypatch):
        opened: List[int] = []
        bridge = self._closed(monkeypatch, lambda: opened.append(1))
        bridge._held_until = bridge.reactor.monotonic() + 30.0
        start = bridge.reactor.monotonic()
        bridge._reopen()
        assert (opened, bridge.reactor.monotonic() - start) == ([], 0.25)

    @pytest.mark.parametrize("stopped", [True, False])
    def test_a_stop_or_a_hold_while_it_opens_closes_it(self, monkeypatch, stopped):
        port = FakeSerial()

        def factory() -> FakeSerial:
            """:return FakeSerial: the port, let go before it is up"""
            if stopped:
                bridge._run = False
            else:
                bridge._held_until = bridge.reactor.monotonic() + 30.0
            return port

        bridge = self._closed(monkeypatch, factory)
        bridge._reopen()
        assert (bridge._serial, port.closed) == (None, True)
        assert bridge.logger.messages == []


class TestBambuBridgeAnnounceLink:
    @pytest.mark.parametrize("down_for, said", [
        (0.4, ("debug", "BridgeBox: bridge reconnected")),
        (3.0, ("debug", "BridgeBox: bridge reconnected after 3s down")),
        (BambuBridge.RECONNECT_SAY_S,
         ("info", f"BridgeBox: the BridgeBox link is back after "
                  f"{BambuBridge.RECONNECT_SAY_S:.0f}s")),
    ])
    def test_a_long_outage_is_said_on_the_console(self, monkeypatch, down_for, said):
        bridge = make_bambu_bridge(monkeypatch)
        calls: List[int] = []
        bridge.add_reconnect_listener(lambda: calls.append(1))
        bridge._down_t = bridge.reactor.monotonic() - down_for
        bridge._announce_link()
        bridge.reactor.run_callbacks()
        assert bridge.logger.messages == [said]
        assert (bridge._down_t, calls) == (None, [1])
        # Its uptime says whether the board restarted.
        assert bridge_sent(bridge) == [{"cmd": "info"}]


class TestBambuBridgeReader:
    HB = b'{"evt":"armms","ms":40}\n'

    class _ScriptedPort:
        """A port whose reads follow a script of (seconds_later, what)."""

        def __init__(self, bridge: BambuBridge,
                     steps: Sequence[Tuple[float, Any]] = ()) -> None:
            """
            :param bridge: the bridge reading it
            :param steps: the script
            """
            self.bridge = bridge
            self.steps: List[Tuple[float, Any]] = list(steps)
            self.closed = False

        def read(self, size: int = 1) -> bytes:
            """:return bytes: the next chunk, or b"" once the script is done"""
            while self.steps:
                dt, what = self.steps.pop(0)
                self.bridge.reactor.advance(dt)
                if isinstance(what, BaseException):
                    raise what
                if callable(what):
                    what(self.bridge)
                    continue
                return what
            self.bridge._run = False
            return b""

        def write(self, data: bytes) -> int:
            """:return int: bytes written"""
            return len(data)

        def close(self) -> None:
            """Mark the port closed."""
            self.closed = True

    class _GapSocket(FakeSocket):
        """A TCP socket whose script may hold read timeouts (None)."""

        def __init__(self, script: Sequence[Optional[bytes]],
                     clock: FakeReactor,
                     on_end: Callable[[], None]) -> None:
            """
            :param script: chunks and timeouts, in order
            :param clock: the clock a timeout advances
            :param on_end: run when the script is exhausted
            """
            super().__init__((), clock=clock)
            self.script: List[Optional[bytes]] = list(script)
            self.on_end = on_end

        def recv(self, size: int) -> bytes:
            """:return bytes: the next chunk; raises socket.timeout for None"""
            if (self.script
                and self.script[0] is not None):
                return self.script.pop(0)
            if self.script:
                self.script.pop(0)
            else:
                self.on_end()
            self.clock.advance(self.timeout or 0.0)
            raise socket.timeout()

    @staticmethod
    def _bridge(monkeypatch: pytest.MonkeyPatch,
                factory: Callable[[], Any],
                reactor: Optional[FakeReactor] = None) -> BambuBridge:
        """A bridge through its real ``__init__``, on module time."""
        reactor = reactor or FakeReactor()
        patch_module_time(monkeypatch, reactor)
        return BambuBridge(factory, reactor, BambuLogger())

    @staticmethod
    def _run(bridge: BambuBridge) -> None:
        """Run the reader loop on this thread until a script stops it."""
        bridge._run = True
        bridge._reader()

    @staticmethod
    def _two_timeouts(bridge: BambuBridge) -> None:
        """What the writer does for two timed-out writes."""
        bridge._write_timeouts += 2

    def test_lines_are_split_on_newlines_across_chunks(self, monkeypatch):
        ports: List[Any] = []
        bridge = self._bridge(monkeypatch, lambda: ports.pop(0))
        bridge._silence_logged_t = 50.0
        ports.append(self._ScriptedPort(bridge, [
            (0.0, b'{"evt":"ack","cmd":"a","slot":1}\n{"evt":"ac'),
            (0.0, b'k","cmd":"b","slot":2}\n')]))
        self._run(bridge)
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("debug", "BridgeBox: bridge ack a (slot 1)"),
            ("debug", "BridgeBox: bridge ack b (slot 2)")]
        # Each chunk is a frame: the link spoke at the clock's time.
        assert (bridge._last_frame_t, bridge._spoke_since_connect) == (
            100.0, True)
        assert bridge._silence_logged_t is None

    def test_a_line_it_cannot_handle_does_not_end_the_reader(self, monkeypatch):
        bridge = self._bridge(monkeypatch, lambda: self._ScriptedPort(bridge, [
            (0.0, b"one\ntwo\nthree\n")]))
        handled: List[str] = []

        def handle(line: str) -> None:
            """:raises ValueError: for the first two lines"""
            handled.append(line)
            if line != "three":
                error_str = "odd frame"
                raise ValueError(error_str)

        monkeypatch.setattr(bridge, "handle_line", handle)
        self._run(bridge)
        assert handled == ["one", "two", "three"]
        # Each kind of failure once.
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("debug", "BridgeBox: could not handle a line from the bridge: one")]
        (message, trace), = bridge.logger.tracebacks
        assert message == "BridgeBox: could not handle a line from the bridge: one"
        assert trace.endswith("ValueError: odd frame\n")

    def test_a_stop_while_the_port_opens_closes_the_new_port(self, monkeypatch):
        opened: List[Any] = []

        def factory() -> Any:
            """:return Any: a port that opens once the bridge was stopped"""
            bridge._run = False
            opened.append(self._ScriptedPort(bridge))
            return opened[-1]

        bridge = self._bridge(monkeypatch, factory)
        calls: List[int] = []
        bridge.add_reconnect_listener(lambda: calls.append(1))
        self._run(bridge)
        bridge.reactor.run_callbacks()
        assert [port.closed for port in opened] == [True]
        assert bridge._serial is None
        assert calls == []
        assert bridge.logger.messages == []

    def test_a_read_failing_after_a_stop_is_not_reported(self, monkeypatch):
        def stopped(target: BambuBridge) -> None:
            """What a stop on another thread does before it closes the port."""
            target._run = False

        port = self._ScriptedPort(None, [(0.0, stopped), (0.0, OSError("bad file descriptor"))])
        bridge = self._bridge(monkeypatch, lambda: port)
        port.bridge = bridge
        self._run(bridge)
        assert port.closed is True
        assert bridge.logger.messages == [("debug", "BridgeBox: bridge reconnected")]

    def test_a_read_error_drops_the_port_and_reconnects(self, monkeypatch):
        opened: List[Any] = []

        def factory() -> Any:
            """:return Any: a port that fails on read, then a quiet one"""
            if opened:
                port: Any = self._ScriptedPort(bridge)
            else:
                port = FakeSerial(fail_read=OSError("input/output error"))
            opened.append(port)
            return port

        bridge = self._bridge(monkeypatch, factory)
        self._run(bridge)
        assert len(opened) == 2
        assert opened[0].closed is True
        assert bridge._serial is opened[1]
        assert bridge._down_epoch == 1
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("warning", "BridgeBox: read failed: input/output error; reconnecting"),
            ("debug", "BridgeBox: read"),
            ("debug", "BridgeBox: bridge reconnected")]

    def test_a_requested_reset_is_not_reported_as_a_failure(self, monkeypatch):
        opened: List[Any] = []

        def factory() -> Any:
            """:return Any: a port that drops on read, then a quiet one"""
            if opened:
                port: Any = self._ScriptedPort(bridge)
            else:
                port = FakeSerial(fail_read=OSError("device disconnected"))
            opened.append(port)
            return port

        bridge = self._bridge(monkeypatch, factory)
        bridge._expect_reset = True               # {"cmd":"reset"} was sent
        self._run(bridge)
        assert bridge._expect_reset is False
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("info", "BridgeBox: it restarts as asked; reconnecting"),
            ("debug", "BridgeBox: bridge reconnected")]

    def test_reconnect_notifies_listeners_on_the_reactor(self, monkeypatch):
        # A reconnect usually means the Pico rebooted, so units re-push their config, on the reactor
        # rather than this thread.
        calls: List[int] = []
        bridge = self._bridge(monkeypatch, lambda: self._ScriptedPort(bridge))
        bridge.add_reconnect_listener(lambda: calls.append(1))
        bridge._silence_logged_t = 50.0
        bridge.reactor.advance(3.0)
        self._run(bridge)
        assert calls == []
        bridge.reactor.run_callbacks()
        assert calls == [1]
        # Only a frame ends a silence that was warned of.
        assert (bridge._down_t, bridge._silence_logged_t) == (None, 50.0)
        assert bridge._connected_t == 103.0
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected after 3s down")]

    def test_a_long_outage_coming_back_is_said_on_the_console(self, monkeypatch):
        # A short drop is AFC.log material.
        bridge = self._bridge(monkeypatch, lambda: self._ScriptedPort(bridge))
        bridge._silence_logged_t = 50.0
        bridge.reactor.advance(15.0)
        self._run(bridge)
        assert bridge.logger.messages == [
            ("info", "BridgeBox: the BridgeBox link is back after 15s")]

    def test_a_failing_factory_backs_off_instead_of_spinning(self, monkeypatch):
        tries: List[float] = []

        def factory() -> Any:
            """Fail every open; stop the loop after the sixth."""
            tries.append(bridge.reactor.now)
            if len(tries) == 6:
                bridge._run = False
            error_str = "no such port"
            raise OSError(error_str)

        bridge = self._bridge(monkeypatch, factory)
        self._run(bridge)
        # 0.5 s, doubling, capped at 5 s.
        assert tries == [100.0, 100.5, 101.5, 103.5, 107.5, 112.5]
        assert bridge.reactor.now == 117.5
        assert bridge.logger.messages == []

    def test_a_failing_reactor_schedule_is_swallowed(self, monkeypatch):
        class _ClosingReactor(FakeReactor):
            """A reactor that refuses callbacks: Klipper shutting down."""

            def __init__(self) -> None:
                """Count the refusals."""
                super().__init__()
                self.refused = 0

            def register_async_callback(self, callback: Callable[[float], Any],
                                        waketime: float = 0.0) -> None:
                """:raises RuntimeError: always"""
                self.refused += 1
                error_str = "reactor gone"
                raise RuntimeError(error_str)

        reactor = _ClosingReactor()
        bridge = self._bridge(monkeypatch, lambda: self._ScriptedPort(
            bridge, [(0.0, b'{"evt":"ack","cmd":"x","slot":0}\n')]),
            reactor=reactor)
        bridge.add_reconnect_listener(lambda: None)
        self._run(bridge)
        assert reactor.refused == 1               # it tried to schedule
        # ...and the reader carried on reading.
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("debug", "BridgeBox: bridge ack x (slot 0)")]

    def test_one_line_per_gap_with_the_timeouts_in_it(self, monkeypatch):
        # Written when the gap ends, so it carries the length.
        ports: List[Any] = []
        bridge = self._bridge(monkeypatch, lambda: ports.pop(0))
        ports.append(self._ScriptedPort(bridge, [
            (0.0, self.HB), (0.1, self.HB), (0.2, self.HB),
            (5.0, self._two_timeouts), (5.1, self.HB),   # a 10.1 s burst
            (0.1, self.HB), (0.1, self.HB),
            (2.4, self.HB),                              # under the threshold
            (3.0, self.HB)]))                            # a WiFi-sized gap
        self._run(bridge)
        want = ["BridgeBox: bridge was silent 10.1 s; 2 write(s) timed out "
                "meanwhile",
                "BridgeBox: bridge was silent 3.0 s; 0 write(s) timed out "
                "meanwhile"]
        assert bridge.logger.messages == (
            [("debug", "BridgeBox: bridge reconnected")]
            + [("debug", line) for line in want])
        assert bridge.logger.file_only == want
        assert bridge._gap_timeouts_seen == 2

    def test_a_port_with_no_open_stamp_still_reports_its_gaps(
            self, monkeypatch):
        # A port handed in without the reconnect path has no open stamp.
        opens: List[float] = []
        bridge = self._bridge(monkeypatch, lambda: opens.append(1.0))
        bridge._serial = self._ScriptedPort(bridge, [(0.0, self.HB),
                                                     (3.0, self.HB)])
        assert bridge._connected_t is None
        self._run(bridge)
        assert opens == []
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge was silent 3.0 s; 0 write(s) timed "
                      "out meanwhile")]
        assert bridge.logger.file_only == [
            "BridgeBox: bridge was silent 3.0 s; 0 write(s) timed out "
            "meanwhile"]

    def test_the_first_frame_of_a_connection_is_not_a_gap(self, monkeypatch):
        ports: List[Any] = []
        bridge = self._bridge(monkeypatch, lambda: ports.pop(0))
        ports.append(self._ScriptedPort(bridge, [(9.0, self.HB),
                                                 (0.1, self.HB)]))
        self._run(bridge)
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected")]

    def test_a_reconnect_starts_over(self, monkeypatch):
        # The first frame after a drop follows an outage, not a gap on this link, and the timeouts
        # from before the drop are written off.
        ports: List[Any] = []
        bridge = self._bridge(monkeypatch, lambda: ports.pop(0))
        ports.append(self._ScriptedPort(bridge, [
            (0.0, self.HB), (0.1, self.HB), (1.0, self._two_timeouts),
            (1.0, OSError("input/output error"))]))
        ports.append(self._ScriptedPort(bridge, [
            (6.0, self.HB),                      # first frame on the new link
            (0.1, self.HB), (4.0, self.HB)]))    # a gap on it, from zero
        self._run(bridge)
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("warning", "BridgeBox: read failed: input/output error; reconnecting"),
            ("debug", "BridgeBox: read"),
            ("debug", "BridgeBox: bridge reconnected"),
            ("debug", "BridgeBox: bridge was silent 4.0 s; 0 write(s) timed "
                      "out meanwhile")]

    def test_reader_reconnects_after_read_error(self, monkeypatch):
        unstarted_bridge_threads(monkeypatch)
        made: List[Any] = []

        def factory() -> Any:
            """:return Any: a port that errors once, then a quiet one"""
            steps = [] if made else [(0.0, RuntimeError("io error"))]
            made.append(self._ScriptedPort(bridge, steps))
            return made[-1]

        bridge = self._bridge(monkeypatch, factory)
        bridge.start()
        bridge._thread.target()
        bridge.stop()
        assert len(made) == 2                     # re-opened, did not die
        assert made[0].closed is True             # dropped the broken port
        assert made[1].closed is True             # and stop closed the new one
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: read failed: io error; reconnecting"),
            ("debug", "BridgeBox: read"),
            ("debug", "BridgeBox: bridge reconnected")]

    def test_the_watchdog_fires_from_the_READER_while_the_link_is_down(
            self, monkeypatch):
        # A disconnected reader never reaches the read path, so a watchdog called only from there
        # could never fire in the state it is for.
        unstarted_bridge_threads(monkeypatch)
        calls: List[int] = []

        def never() -> Any:
            """Fail every open; stop after start's and five of the reader's."""
            calls.append(1)
            if len(calls) == 6:
                bridge._run = False
            error_str = "nothing is listening"
            raise OSError(error_str)

        bridge = self._bridge(monkeypatch, never)
        bridge.start(may_be_late=True)
        # Unreachable since construction at 100.0.
        bridge.reactor.advance(40.25)
        bridge._thread.target()
        assert bridge.logger.messages == [
            ("info", "BridgeBox: the BridgeBox is not there yet (nothing is listening). It "
                     "connects by itself once it is plugged in and has power."),
            ("warning", "BridgeBox: unreachable for 48s (nothing is listening); commands are "
                        "being dropped")]
        assert bridge._silence_logged_t == 147.75

    def test_a_gap_on_a_tcp_link_is_logged_once_and_file_only(
            self, monkeypatch):
        # WiFi gaps are ordinary, so the line stays off the console and says each gap once, when it
        # ends.
        unstarted_bridge_threads(monkeypatch)
        reactor = FakeReactor()
        socks: List[FakeSocket] = []

        def factory() -> TcpPort:
            """:return TcpPort: the link, its handshake timing out (no key)"""
            sock = self._GapSocket(
                [None, self.HB, self.HB] + [None] * 30 + [self.HB],
                clock=reactor,
                on_end=lambda: setattr(bridge, "_run", False))
            socks.append(sock)
            with patch.object(bridge_mod.socket, "create_connection",
                              lambda address, timeout=None: sock):
                return TcpPort("test", 8888, timeout=0.1, connect_timeout=0.5)

        bridge = self._bridge(monkeypatch, factory, reactor=reactor)
        bridge.start()
        bridge._thread.target()
        line = ("BridgeBox: bridge was silent 3.0 s; 0 write(s) timed out "
                "meanwhile")
        assert bridge.logger.messages == [("debug", line)]
        assert bridge.logger.file_only == [line]
        assert len(socks) == 1                    # never dropped

    # The AMS updater holding the link

    @staticmethod
    def _updater_holds(bridge: BambuBridge) -> None:
        """The AMS updater's one-second hold, which closes the port under the read."""
        bridge.hold(1.0)

    @staticmethod
    def _hold_end_set(bridge: BambuBridge) -> None:
        """A one-second hold that has set its end but not yet dropped the port."""
        bridge._held_until = bridge.reactor.now + 1.0

    def _last_port(self, bridge: BambuBridge) -> Any:
        """
        :return Any: a quiet port, which ends the loop. Opened while held it ends the loop too, so
            a reader that does not wait stops instead of spinning.
        """
        if bridge.held():
            bridge._run = False
        return self._ScriptedPort(bridge)

    def test_a_held_link_is_not_reopened_until_the_hold_runs_out(
            self, monkeypatch):
        opens: List[float] = []

        def factory() -> Any:
            """:return Any: the last port, its open time noted"""
            opens.append(bridge.reactor.now)
            return self._last_port(bridge)

        bridge = self._bridge(monkeypatch, factory)
        bridge.hold(1.125)
        self._run(bridge)
        # Looked at every 0.25 s: 101.0 is still held, 101.25 is not.
        assert opens == [101.25]
        assert bridge._held_until == 101.125
        assert (bridge._connected_t, bridge._down_t) == (101.25, None)
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected after 1s down")]

    def test_a_hold_landing_while_the_port_opens_drops_the_new_port(
            self, monkeypatch):
        opened: List[Tuple[float, Any]] = []

        def factory() -> Any:
            """:return Any: a port the updater's hold lands on as it opens, then the last"""
            if opened:
                port: Any = self._last_port(bridge)
            else:
                # Not on the bridge yet, so the hold has no port to drop.
                bridge.hold(1.0)
                port = self._ScriptedPort(bridge, [
                    (0.0, b'{"evt":"ack","cmd":"a","slot":1}\n')])
            opened.append((bridge.reactor.now, port))
            return port

        bridge = self._bridge(monkeypatch, factory)
        calls: List[int] = []
        bridge.add_reconnect_listener(lambda: calls.append(1))
        self._run(bridge)
        (t1, first), (t2, second) = opened
        assert (t1, t2) == (100.0, 101.0)
        # Closed unread: its frame never reached handle_line.
        assert (first.closed, len(first.steps)) == (True, 1)
        assert bridge._serial is second
        assert (bridge._down_t, bridge._down_epoch, bridge._connected_t) == (
            None, 1, 101.0)
        # Only the port kept is a reconnect.
        bridge.reactor.run_callbacks()
        assert calls == [1]
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected after 1s down")]

    def test_a_read_failing_under_a_hold_is_not_reported(self, monkeypatch):
        opened: List[Any] = []

        def factory() -> Any:
            """:return Any: a port the updater's hold closes mid-read, then the last"""
            if opened:
                opened.append(self._last_port(bridge))
            else:
                opened.append(self._ScriptedPort(bridge, [
                    (0.0, self._updater_holds), (0.0, OSError("bad file descriptor"))]))
            return opened[-1]

        bridge = self._bridge(monkeypatch, factory)
        self._run(bridge)
        assert len(opened) == 2
        assert opened[0].closed is True
        assert bridge._serial is opened[1]
        assert bridge._down_epoch == 1
        # No "bridge read failed" warning.
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("debug", "BridgeBox: bridge reconnected after 1s down")]

    def test_a_read_error_while_held_drops_the_port_itself(self, monkeypatch):
        opened: List[Any] = []

        def factory() -> Any:
            """:return Any: a port that fails once a hold is set, then the last"""
            if opened:
                opened.append(self._last_port(bridge))
            else:
                opened.append(self._ScriptedPort(bridge, [
                    (0.0, self._hold_end_set), (0.0, OSError("input/output error"))]))
            return opened[-1]

        bridge = self._bridge(monkeypatch, factory)
        self._run(bridge)
        assert len(opened) == 2
        assert opened[0].closed is True
        assert bridge._serial is opened[1]
        assert (bridge._down_t, bridge._down_epoch) == (None, 1)
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("debug", "BridgeBox: bridge reconnected after 1s down")]

    def test_a_thread_name_that_cannot_be_set_does_not_stop_it(self, monkeypatch):
        def no_ffi() -> Any:
            """:raises OSError: chelper is not built"""
            error_str = "no chelper"
            raise OSError(error_str)

        monkeypatch.setattr(bridge_mod.chelper, "get_ffi", no_ffi)
        ports: List[Any] = []
        bridge = self._bridge(monkeypatch, lambda: ports.pop(0))
        ports.append(self._ScriptedPort(bridge, [(0.0, b'{"evt":"ack","cmd":"a","slot":1}\n')]))
        self._run(bridge)
        assert bridge.logger.messages == [
            ("debug", "BridgeBox: bridge reconnected"),
            ("debug", "BridgeBox: bridge ack a (slot 1)")]


# Module constants: _BRIDGE_EVENTS_KNOWN and the narration regexes


class TestChmbStateRe:
    # Verbatim drying telemetry, both separators.
    HT = ("[AMS_CHMB]s:2|rf:55,0|vt:44.0|ap:35.3|hts:34,31,00|pw:100|ad:2"
          "|wd:0000|fa:98|t:70")
    AMS2 = ("[AMS_CHMB]s:2|rf:65,0|vt:24.1|ap:22.0|hts:52,22,00|pw:100|ad:2"
            "|wd:0000|fa:99|t:40")
    COMMA = ("[AMS_CHMB]s:2, rf:55, cd:55, vt:23.1, ap:23.0, hts:46,23,0 "
             "pw:100, ad:2, wd:0,0,0,0, fa:102")

    @staticmethod
    def _fields(line: str) -> Tuple[Optional[str], ...]:
        """
        :param line: a telemetry line
        :return tuple: (state, target, chamber C, humidity %)
        """
        m = _CHMB_STATE_RE.search(line)
        assert m is not None, f"did not match: {line}"
        return m.group(1), m.group(2), m.group(3), m.group(4)

    def test_ams_ht_line(self):
        # hts:34,... is 34 %RH: not None and not the 00 after vt.
        assert self._fields(self.HT) == ("2", "55", "44.0", "34")

    def test_ams2_pro_line(self):
        assert self._fields(self.AMS2) == ("2", "65", "24.1", "52")

    def test_line_with_a_leading_prefix(self):
        # The drain interleaves other text ahead of the record.
        assert self._fields("R " + self.HT) == ("2", "55", "44.0", "34")

    def test_the_suffix_after_vt_is_not_humidity(self):
        # On a live HT that field is 00 every sample while the chamber goes from 22C to 55C.
        assert self._fields("[AMS_CHMB]s:2|rf:55|vt:29.8,38") == (
            "2", "55", "29.8", None)

    def test_humidity_comes_from_ht(self):
        assert self._fields(
            "[AMS_CHMB]s:2|rf:55|vt:22.4,00|ap:22.3|ht:60,22|t:7") == (
            "2", "55", "22.4", "60")

    def test_humidity_falls_as_the_chamber_heats(self):
        # The correlation that identified the field, from one real cycle.
        got = [self._fields(
            f"[AMS_CHMB]s:2|rf:55|vt:{vt},00|ap:30.0|ht:{ht},22|t:{t}")[3]
            for t, vt, ht in ((7, 22.4, 60), (67, 33.2, 55),
                              (127, 55.6, 40), (178, 52.7, 31))]
        assert got == ["60", "55", "40", "31"]

    @pytest.mark.parametrize("line", [
        "[AMS_CHMB]dry_mode:1, check ok! dur:480,tmpr:55,pre_check:1",
        "[AMS_CHMB]s:off->wind_res1",
        "[AMS_CHMB]finish!",
        "[AMS_CHMB]set state CTC_STATE_HEATING, from selfcheck",
    ])
    def test_non_telemetry_chatter_is_ignored(self, line):
        assert _CHMB_STATE_RE.search(line) is None

    def test_comma_separated_form(self):
        assert self._fields(self.COMMA) == ("2", "55", "23.1", "46")

    def test_comma_form_with_a_leading_framing_byte(self):
        # The drain reply is often prefixed by one stray rendered byte.
        assert self._fields("\\ " + self.COMMA) == ("2", "55", "23.1", "46")

    def test_cd_field_is_not_mistaken_for_the_chamber_probe(self):
        # cd sits between rf and vt and here equals the target.
        assert self._fields(self.COMMA)[2] == "23.1"

    def test_both_separators_still_parse(self):
        # Which form a unit emits follows the addressing, not the model.
        assert self._fields(self.HT)[1] == "55"
        assert self._fields(self.COMMA)[1] == "55"


class TestDbgAmstimeRe:
    LINE = "[AMS_LINK]get_slot ams1 tray0 basic"
    BEAT = " [DBG] ams time: now=42044054ms diff=10005ms"

    def test_the_heartbeat_segment_is_stripped(self):
        assert _DBG_AMSTIME_RE.sub("", self.LINE + self.BEAT).strip() == (
            "[AMS_LINK]get_slot ams1 tray0 basic")

    def test_a_heartbeat_riding_with_real_narration_keeps_the_narration(self):
        # The heartbeat may come first, too.
        assert _DBG_AMSTIME_RE.sub("", self.BEAT + " " + self.LINE).strip() == (
            "[AMS_LINK]get_slot ams1 tray0 basic")


class TestScanEndRe:
    @pytest.mark.parametrize("line", [
        "[AMS_DEV] STEP7:finish,cali tray",
        "[AMS_RFID]STEP7:ready to cali tray",
        "[AMS_RFID]STEP7:cali read tray 1",
        "[AMS_RFID] STEP4,tray capacity no en",
        "[AMS_RFID]STEP:tray pull over 880 mm, but no card detected",
    ])
    def test_lines_after_which_the_bridge_goes_on_measuring(self, line):
        assert _SCAN_END_RE.search(line) is None


class TestRFIDForeignTagRe:
    @pytest.mark.parametrize("line", [
        "[AMS_RFID]STEP:auth fail:-4",
        # The HT's spelling: a space and no colon.
        "[AMS_RFID] STEP3,auth fail -4",
    ])
    def test_the_refusal_is_recognised(self, line):
        assert _RFID_FOREIGN_TAG_RE.search(line) is not None

    @pytest.mark.parametrize("line", [
        "[AMS_RFID]STEP7:info_valid 0 or bbl:-1",
        "[AMS_RFID] STEP4,info_valid 0 or bbl:1",
    ])
    def test_info_valid_zero_is_not_foreign_evidence(self, line):
        # It shows on empty-bay cycles and mid-retry on HT reads that then succeed.
        assert _RFID_FOREIGN_TAG_RE.search(line) is None

    @pytest.mark.parametrize("line", [
        "[AMS_RFID] STEP3,save to flash ,card info valid",
        "[AMS_DEV] STEP:read success,valid",
        "[AMS_RFID]STEP0:checking",
        "[AMS_RFID]STEP:tray pull over 880 mm, but no card detected",
    ])
    def test_a_good_read_or_an_empty_bay_is_not_a_refusal(self, line):
        assert _RFID_FOREIGN_TAG_RE.search(line) is None


class TestStateSwitchDoneRe:
    @pytest.mark.parametrize("line", [
        # An AMS 2 unload and an AMS HT unload.
        "[AMS_SWITCH]SRL_state_switch finish, sucessful, err_code:0x00",
        "[AMS_SWITCH]AMS_CTRL_state_switch finish, sucessful, err_code:0x00",
    ])
    def test_the_regex_matches_a_real_completed_retract(self, line):
        assert _STATE_SWITCH_DONE_RE.search(line) is not None

    def test_a_nonzero_err_code_is_not_a_completion(self):
        # Pre-update firmware says this after a feed finish that already ended the wait.
        assert _STATE_SWITCH_DONE_RE.search(
            "[AMS_SWITCH]AMS_CTRL_state_switch finish, sucessful, "
            "err_code:0x25") is None


# WifiLink: a chain that keys itself and moves to WiFi

WIFI_LABEL = "chain2"
WIFI_KEY = "0123456789abcdef0123456789abcdef"
WIFI_ADDR = "tcp://192.168.4.80:8888"
#: The board's answer to a challenge it sent, refusing the key.
WIFI_REFUSED = (b'{"evt":"auth","nonce":"000102030405060708090a0b0c0d0e0f"}\n',
                b'{"evt":"auth","ok":0}\n')


def wifi_bridge(monkeypatch: pytest.MonkeyPatch, tmp_path: Path, *,
                usb: Optional[bool] = True, addr: Optional[str] = None,
                ssid: Optional[str] = None, password: str = ""
                ) -> Tuple[WifiLink, BambuBridge, List[str]]:
    """A WifiLink on a real, connected bridge (make_bambu_bridge)."""
    bridge = make_bambu_bridge(monkeypatch)
    saved: List[str] = []
    usb_path = None
    if usb is not None:
        usb_path = str(tmp_path / "ttyACM9")
    if usb:
        Path(usb_path).write_text("")
    link = WifiLink(WIFI_KEY, saved.append, WIFI_LABEL, usb_path=usb_path,
                    addr=addr, ssid=ssid, password=password)
    bridge.use_wifi(link)
    return link, bridge, saved


def wifi_tcp(monkeypatch: pytest.MonkeyPatch, script: Sequence[bytes] = (),
             error: Optional[BaseException] = None) -> List[Tuple[str, int]]:
    """Answer TcpPort's connects with a socket on the module clock."""
    connects: List[Tuple[str, int]] = []

    def _connect(address: Tuple[str, int],
                 timeout: Optional[float] = None) -> FakeSocket:
        """:return FakeSocket: the board's side, or raises ``error``"""
        connects.append(address)
        if error is not None:
            raise error
        return FakeSocket(script, clock=bridge_mod.time.reactor)

    monkeypatch.setattr(bridge_mod.socket, "create_connection", _connect)
    return connects


def wifi_said(*lines: Tuple[str, str]) -> List[LogLine]:
    """
    :param lines: (level, message) pairs, without the chain's label
    :return list: the log lines WifiLink._say writes for them
    """
    return [(level, f"{WIFI_LABEL}: {text}") for level, text in lines]


class TestWifiLinkInit:
    def test_a_new_link_is_off_wifi_with_nothing_in_flight(self):
        saved: List[str] = []
        link = WifiLink(WIFI_KEY, saved.append, WIFI_LABEL,
                        usb_path="/dev/ttyACM9", addr=WIFI_ADDR,
                        ssid="Shop", password="hunter22")
        assert (link.key, link.label, link.usb_path, link.addr) == (
            WIFI_KEY, WIFI_LABEL, "/dev/ttyACM9", WIFI_ADDR)
        assert (link.ssid, link._password) == ("Shop", "hunter22")
        assert link._save == saved.append
        assert link.on_wifi is False
        assert (link._bridge, link._usb_open) == (None, None)
        assert (link._failed_addr, link._retry_at) == (None, 0.0)
        assert (link._pending, link._said, link._creds_sent) == (
            None, None, False)
        assert (link._give_key, link._key_given) == (None, False)

    def test_the_network_defaults_to_none(self):
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        assert (link.usb_path, link.addr, link.ssid, link._password) == (
            None, None, None, "")

    def test_a_tcp_link_keeps_what_gives_its_board_a_key(self):
        def give(host: str, key: str) -> bool:
            """:return bool: never called"""
            return False

        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL, addr=WIFI_ADDR,
                        give_key=give)
        assert (link._give_key, link._key_given) == (give, False)


class TestWifiLinkAttach:
    def test_it_keeps_the_bridge_and_its_usb_opener(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        link.attach(bridge, FakeSerial)
        assert link._bridge is bridge
        assert link._usb_open is FakeSerial


class TestWifiLinkForget:
    @staticmethod
    def _busy(link: WifiLink) -> None:
        """Leave the link mid-setup: a failure, a write and a message."""
        link._failed_addr, link._retry_at = WIFI_ADDR, 160.0
        link._pending = ("move", WIFI_ADDR)
        link._said = "usb"
        link._creds_sent = True
        link._key_given = True

    def test_a_usb_link_forgets_its_address_and_starts_over(self, monkeypatch,
                                                            tmp_path):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path,
                                            addr=WIFI_ADDR)
        self._busy(link)
        link.forget("fedcba9876543210fedcba9876543210")
        assert link.key == "fedcba9876543210fedcba9876543210"
        assert link.addr is None
        assert (link._failed_addr, link._retry_at) == (None, 0.0)
        assert (link._pending, link._said, link._creds_sent) == (
            None, None, False)
        assert link._key_given is False

    def test_a_tcp_link_keeps_its_address(self, monkeypatch, tmp_path):
        # Its address is its serial_port: there is nothing to learn it from.
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                            addr=WIFI_ADDR)
        self._busy(link)
        link.forget("fedcba9876543210fedcba9876543210")
        assert link.addr == WIFI_ADDR
        assert (link._failed_addr, link._pending, link._said) == (
            None, None, None)


class TestWifiLinkSay:
    def test_a_state_is_said_once(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._say("setup", "first")
        link._say("setup", "again")
        assert bridge.logger.messages == wifi_said(("info", "first"))
        assert link._said == "setup"

    def test_a_new_state_is_said_and_a_warning_is_a_warning(self, monkeypatch,
                                                           tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._say("setup", "first")
        link._say("usb", "second", warning=True)
        link._say("setup", "third")
        assert bridge.logger.messages == wifi_said(
            ("info", "first"), ("warning", "second"), ("info", "third"))

    def test_with_no_bridge_nothing_is_said_or_remembered(self):
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        link._say("setup", "first")
        assert link._said is None


class TestWifiLinkOpen:
    WIFI_UP = ("info", f"BridgeBox connected over WiFi at {WIFI_ADDR}")

    def test_a_known_address_with_the_cable_out_opens_tcp(self, monkeypatch,
                                                          tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=False,
                                           addr=WIFI_ADDR)
        connects = wifi_tcp(monkeypatch)
        link._failed_addr = WIFI_ADDR
        port = link.open()
        assert isinstance(port, TcpPort)
        assert port.name == WIFI_ADDR
        assert connects == [("192.168.4.80", 8888)]
        assert link.on_wifi is True
        assert link._failed_addr is None
        assert bridge.logger.messages == wifi_said(self.WIFI_UP)

    def test_a_tcp_only_link_opens_tcp(self, monkeypatch, tmp_path):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                            addr=WIFI_ADDR)
        connects = wifi_tcp(monkeypatch)
        assert isinstance(link.open(), TcpPort)
        assert connects == [("192.168.4.80", 8888)]

    def test_a_connection_lets_the_key_be_given_over_usb_again(
            self, monkeypatch, tmp_path):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                            addr=WIFI_ADDR)
        wifi_tcp(monkeypatch)
        link._key_given = True
        assert isinstance(link.open(), TcpPort)
        assert link._key_given is False

    def test_a_refused_key_is_given_over_usb_and_the_next_open_connects(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        given: List[Tuple[str, str]] = []
        link._give_key = lambda host, key: given.append((host, key)) or True
        wifi_tcp(monkeypatch, WIFI_REFUSED)
        refused: List[BaseException] = []

        def _open() -> None:
            """Open as the reader thread does, keeping what it raised."""
            try:
                link.open()
            except LinkKeyError as err:
                refused.append(err)

        worker = threading.Thread(target=_open)
        worker.start()
        worker.join()
        assert len(refused) == 1
        assert given == [("192.168.4.80", WIFI_KEY)]
        assert link._key_given is True
        # The board checks the next connection against the key it was given.
        wifi_tcp(monkeypatch)
        assert isinstance(link.open(), TcpPort)
        assert link._key_given is False
        assert bridge.logger.messages == wifi_said(
            ("info", f"the BridgeBox at {WIFI_ADDR} held another printer's "
                     f"link key. It is on this printer's USB, so it now has "
                     f"this printer's key."),
            self.WIFI_UP)

    def test_a_failed_connect_keeps_the_key_as_given(self, monkeypatch,
                                                     tmp_path):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                            addr=WIFI_ADDR)
        wifi_tcp(monkeypatch, error=OSError("timed out"))
        link._key_given = True
        with pytest.raises(OSError):
            link.open()
        assert link._key_given is True

    def test_with_the_cable_in_tcp_is_tried_once_the_retry_is_due(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path,
                                           addr=WIFI_ADDR)
        connects = wifi_tcp(monkeypatch)
        link._retry_at = 160.0
        bridge.reactor.advance(60.0)                  # now 160.0, due
        assert isinstance(link.open(), TcpPort)
        assert connects == [("192.168.4.80", 8888)]
        assert link.on_wifi is True

    def test_inside_the_retry_window_the_cable_in_stays_on_usb(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path,
                                           addr=WIFI_ADDR)
        connects = wifi_tcp(monkeypatch)
        link.on_wifi = True
        link._retry_at = 160.0
        bridge.reactor.advance(59.0)                  # now 159.0
        assert isinstance(link.open(), FakeSerial)
        assert connects == []
        assert link.on_wifi is False
        assert bridge.logger.messages == []

    def test_a_failed_connect_with_the_cable_in_falls_back_to_usb(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path,
                                           addr=WIFI_ADDR)
        wifi_tcp(monkeypatch, error=OSError("timed out"))
        assert isinstance(link.open(), FakeSerial)
        assert link.on_wifi is False
        assert (link._failed_addr, link._retry_at) == (WIFI_ADDR, 160.0)
        assert bridge.logger.messages == wifi_said(
            ("warning", f"can't reach the BridgeBox on WiFi at {WIFI_ADDR} "
                        f"(timed out); staying on USB"))

    def test_a_failed_connect_with_the_cable_out_raises(self, monkeypatch,
                                                        tmp_path):
        # The reader backs off and opens again.
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=False,
                                           addr=WIFI_ADDR)
        connects = wifi_tcp(monkeypatch, error=OSError("timed out"))
        with pytest.raises(OSError) as exc:
            link.open()
        assert str(exc.value) == "timed out"
        with pytest.raises(OSError):
            link.open()
        assert connects == [("192.168.4.80", 8888)] * 2
        assert link._failed_addr == WIFI_ADDR

    def test_no_address_and_no_cable_says_usb_is_needed(self, monkeypatch,
                                                         tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=False)
        link._usb_open = lambda: (_ for _ in ()).throw(OSError("no port"))
        with pytest.raises(OSError):
            link.open()
        with pytest.raises(OSError):
            link.open()
        assert link.on_wifi is False
        assert bridge.logger.messages == wifi_said(
            ("warning", "connection: wifi needs the BridgeBox on this "
                        "printer's USB once, to learn its WiFi address"))

    def test_no_address_with_the_cable_in_opens_usb_quietly(self, monkeypatch,
                                                            tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        connects = wifi_tcp(monkeypatch)
        assert isinstance(link.open(), FakeSerial)
        assert connects == []
        assert bridge.logger.messages == []

    def test_a_chain_still_looking_for_its_board_opens_usb_quietly(
            self, monkeypatch, tmp_path):
        # serial_port: auto with no board yet: the chain's finder says what it found, so the link
        # does not claim the cable is out.
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None)
        link.usb_path = "auto:chain1"
        monkeypatch.setattr(bridge_mod, "_AUTO_FINDERS",
                            {"auto:chain1": lambda probe: None})
        assert isinstance(link.open(), FakeSerial)
        assert link.on_wifi is False
        assert bridge.logger.messages == []


class TestWifiLinkTcpFailed:
    def test_a_key_mismatch_with_the_cable_in_stays_on_usb(self, monkeypatch,
                                                           tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path,
                                           addr=WIFI_ADDR)
        link._tcp_failed(LinkKeyError("rejected"), True)
        assert (link._failed_addr, link._retry_at) == (None, 160.0)
        assert link._key_given is True
        assert bridge.logger.messages == wifi_said(
            ("warning", f"the BridgeBox at {WIFI_ADDR} holds another "
                        f"printer's link key; staying on USB, which gives "
                        f"it this printer's key"))

    def test_a_board_on_usb_gets_the_key_with_its_next_info_frame(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, addr=WIFI_ADDR)
        info = {"evt": "info", "link": "wifi", "wlink": 3, "ip": "192.168.4.80", "ssid": "Shop"}
        wifi_tcp(monkeypatch, WIFI_REFUSED)
        link.open()
        link.on_frame(info)
        assert bridge_sent(bridge) == [{"cmd": "linkkey", "key": WIFI_KEY}]
        link.on_frame({"evt": "linkkey", "saved": 1})
        # A board that refuses the key it was given is left on USB for the retry wait.
        link.open()
        link.on_frame(info)
        assert bridge_sent(bridge) == []
        assert link._failed_addr == WIFI_ADDR

    def test_a_key_mismatch_with_no_cable_says_how_to_rekey(self, monkeypatch,
                                                            tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path,
                                           addr=WIFI_ADDR)
        link._tcp_failed(LinkKeyError("rejected"), False)
        assert (link._failed_addr, link._retry_at) == (WIFI_ADDR, 160.0)
        assert bridge.logger.messages == wifi_said(
            ("warning", f"the BridgeBox at {WIFI_ADDR} holds another "
                        f"printer's link key. Plug it into this printer's "
                        f"USB to give it this printer's key, or run "
                        f"AFC_BRIDGEBOX_RESET_WIFI on the printer that set "
                        f"it up."))

    def test_a_key_mismatch_on_a_tcp_port_is_given_to_the_usb_handover(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        refused: List[bool] = []
        monkeypatch.setattr(link, "_key_refused", lambda: refused.append(True))
        link._tcp_failed(LinkKeyError("rejected"), False)
        assert (link._failed_addr, link._retry_at) == (WIFI_ADDR, 160.0)
        assert refused == [True]
        assert bridge.logger.messages == []

    def test_with_the_cable_in_it_stays_on_usb(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path,
                                           addr=WIFI_ADDR)
        link._tcp_failed(OSError("refused"), True)
        assert (link._failed_addr, link._retry_at) == (WIFI_ADDR, 160.0)
        assert bridge.logger.messages == wifi_said(
            ("warning", f"can't reach the BridgeBox on WiFi at {WIFI_ADDR} "
                        f"(refused); staying on USB"))

    def test_with_no_cable_it_says_to_finish_the_setup(self, monkeypatch,
                                                       tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        link._tcp_failed(OSError("refused"), False)
        assert (link._failed_addr, link._retry_at) == (WIFI_ADDR, 160.0)
        assert bridge.logger.messages == wifi_said(
            ("warning", f"can't reach the BridgeBox at {WIFI_ADDR} "
                        f"(refused). If it is new, finish its WiFi setup "
                        f"from its bb-bridge hotspot; Klipper keeps "
                        f"trying."))

    @pytest.mark.parametrize("usb_in, warned", [
        (True, "can't reach the BridgeBox on WiFi at {addr} (refused); staying on USB"),
        (False, "can't reach the BridgeBox at {addr} (refused). If it is new, finish its WiFi "
                "setup from its bb-bridge hotspot; Klipper keeps trying.")])
    def test_a_board_that_restarts_as_asked_is_only_starting(self, monkeypatch, tmp_path, usb_in,
                                                             warned):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=usb_in or None,
                                           addr=WIFI_ADDR)
        link._bridge = bridge
        bridge._restart_began()
        bridge.logger.messages.clear()
        link._tcp_failed(OSError("refused"), usb_in)
        assert (link._failed_addr, link._retry_at) == (WIFI_ADDR, 160.0)
        assert bridge.logger.messages == wifi_said(
            ("debug", f"no answer at {WIFI_ADDR} yet (refused), the BridgeBox is still starting"))
        # One that stays away is worth a warning.
        bridge.logger.messages.clear()
        bridge.reactor.advance(30.0)
        link._tcp_failed(OSError("refused"), usb_in)
        assert bridge.logger.messages == wifi_said(("warning", warned.format(addr=WIFI_ADDR)))

    def test_a_real_refused_key_reaches_it_as_a_key_mismatch(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        wifi_tcp(monkeypatch, WIFI_REFUSED)
        with pytest.raises(LinkKeyError):
            link.open()
        assert link._said == "key"


class TestWifiLinkKeyRefused:
    PLUG_IN = ("warning", f"the BridgeBox at {WIFI_ADDR} holds another "
                          f"printer's link key. Plug it into this printer's "
                          f"USB to give it this printer's key, or run "
                          f"AFC_BRIDGEBOX_RESET_WIFI on the printer that set "
                          f"it up.")
    GIVEN = ("info", f"the BridgeBox at {WIFI_ADDR} held another printer's "
                     f"link key. It is on this printer's USB, so it now has "
                     f"this printer's key.")

    @staticmethod
    def _giver(link: WifiLink, stored: bool) -> List[Tuple[str, str]]:
        """Give ``link`` a USB handover that answers ``stored``."""
        asked: List[Tuple[str, str]] = []

        def give(host: str, key: str) -> bool:
            """:return bool: ``stored``"""
            asked.append((host, key))
            return stored

        link._give_key = give
        return asked

    @staticmethod
    def _off_the_main_thread(link: WifiLink) -> None:
        """Run _key_refused as the bridge's reader thread does."""
        worker = threading.Thread(target=link._key_refused)
        worker.start()
        worker.join()

    def test_a_board_on_this_printers_usb_is_given_the_key(self, monkeypatch,
                                                           tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        asked = self._giver(link, True)
        self._off_the_main_thread(link)
        assert asked == [("192.168.4.80", WIFI_KEY)]
        assert link._key_given is True
        assert bridge.logger.messages == wifi_said(self.GIVEN)

    def test_a_board_not_found_on_usb_says_to_plug_it_in(self, monkeypatch,
                                                         tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        asked = self._giver(link, False)
        self._off_the_main_thread(link)
        assert asked == [("192.168.4.80", WIFI_KEY)]
        assert link._key_given is False
        assert bridge.logger.messages == wifi_said(self.PLUG_IN)

    def test_a_key_already_given_is_not_given_again(self, monkeypatch,
                                                    tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        asked = self._giver(link, True)
        link._key_given = True
        self._off_the_main_thread(link)
        assert asked == []
        assert link._key_given is True
        assert bridge.logger.messages == wifi_said(self.PLUG_IN)

    def test_the_main_thread_opens_no_port_and_says_nothing(self, monkeypatch,
                                                            tmp_path):
        # Tests run on the main thread, as Klipper's reactor does; the reader thread follows.
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        asked = self._giver(link, True)
        link._key_refused()
        assert asked == []
        assert (link._key_given, link._said) == (False, None)
        assert bridge.logger.messages == []

    def test_a_tcp_link_with_no_handover_says_to_plug_it_in(self, monkeypatch,
                                                            tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        link._key_refused()
        assert link._key_given is False
        assert bridge.logger.messages == wifi_said(self.PLUG_IN)

    def test_a_usb_link_never_asks_the_handover(self, monkeypatch, tmp_path):
        # Its cable gives it the key once it is back in.
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=False,
                                           addr=WIFI_ADDR)
        asked = self._giver(link, True)
        self._off_the_main_thread(link)
        assert asked == []
        assert link._key_given is False
        assert bridge.logger.messages == wifi_said(self.PLUG_IN)


class TestWifiLinkOnConnect:
    CLAIM = {"cmd": "linkkey", "key": WIFI_KEY}

    @staticmethod
    def _port(challenged: bool) -> FakeSerial:
        """:return FakeSerial: a port that did or did not answer a challenge"""
        port = FakeSerial()
        port.challenged = challenged
        return port

    def test_an_open_tcp_board_is_claimed(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        link.on_wifi = True
        link.on_connect(self._port(False))
        assert bridge_sent(bridge) == [self.CLAIM]
        assert link._pending == ("claim", WIFI_ADDR)

    def test_a_board_that_challenged_is_not_claimed(self, monkeypatch,
                                                    tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                           addr=WIFI_ADDR)
        link.on_wifi = True
        link.on_connect(self._port(True))
        assert bridge_sent(bridge) == []
        assert link._pending is None

    def test_a_usb_link_claims_nothing(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link.on_connect(self._port(False))
        assert bridge_sent(bridge) == []
        assert link._pending is None

    def test_with_no_bridge_nothing_is_sent(self):
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL, addr=WIFI_ADDR)
        link.on_wifi = True
        link.on_connect(self._port(False))
        assert link._pending is None

    def test_a_new_link_drops_a_write_the_last_one_never_answered(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._pending = ("move", WIFI_ADDR)
        link.on_connect(self._port(True))
        assert link._pending is None


class TestWifiLinkOnFrame:
    @staticmethod
    def _record(monkeypatch: pytest.MonkeyPatch, link: WifiLink
                ) -> List[Tuple[str, dict]]:
        """:return list: (handler, frame) for each frame on_frame hands on"""
        calls: List[Tuple[str, dict]] = []
        monkeypatch.setattr(link, "_key_stored",
                            lambda obj: calls.append(("key", obj)))
        monkeypatch.setattr(link, "_usb_wifi_state",
                            lambda obj: calls.append(("state", obj)))
        monkeypatch.setattr(link, "_cleared",
                            lambda obj: calls.append(("cleared", obj)))
        return calls

    def test_a_linkkey_reply_goes_to_the_key_handler(self, monkeypatch,
                                                     tmp_path):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        calls = self._record(monkeypatch, link)
        link.on_wifi = True
        link.on_frame({"evt": "linkkey", "saved": 1})
        assert calls == [("key", {"evt": "linkkey", "saved": 1})]

    def test_state_frames_are_followed_on_usb(self, monkeypatch, tmp_path):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        calls = self._record(monkeypatch, link)
        link.on_frame({"evt": "wifi", "link": 3})
        link.on_frame({"evt": "info", "link": "wifi"})
        link.on_frame({"evt": "wifi", "cleared": 0})
        assert calls == [("state", {"evt": "wifi", "link": 3}),
                         ("state", {"evt": "info", "link": "wifi"}),
                         ("state", {"evt": "wifi", "cleared": 0})]

    @pytest.mark.parametrize("usb, on_wifi", [
        (True, False),
        (True, True),
        (None, True),
    ])
    def test_a_wipe_goes_to_the_wipe_handler(self, monkeypatch, tmp_path,
                                             usb, on_wifi):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=usb,
                                            addr=WIFI_ADDR)
        calls = self._record(monkeypatch, link)
        link.on_wifi = on_wifi
        frame = {"evt": "wifi", "cleared": 1, "by": "button"}
        link.on_frame(frame)
        assert calls == [("cleared", frame)]

    def test_state_frames_on_wifi_are_ignored(self, monkeypatch, tmp_path):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        calls = self._record(monkeypatch, link)
        link.on_wifi = True
        link.on_frame({"evt": "wifi", "link": 3})
        assert calls == []

    def test_a_tcp_only_link_ignores_state_frames(self, monkeypatch,
                                                  tmp_path):
        link, _bridge, _saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                            addr=WIFI_ADDR)
        calls = self._record(monkeypatch, link)
        link.on_frame({"evt": "wifi", "link": 3})
        assert calls == []


class TestWifiLinkCleared:
    BUTTON = {"evt": "wifi", "cleared": 1, "by": "button"}

    def test_a_wipe_by_the_command_is_left_to_it(self, monkeypatch,
                                                 tmp_path):
        link, bridge, saved = wifi_bridge(monkeypatch, tmp_path,
                                          addr=WIFI_ADDR)
        link.on_wifi = True
        link._cleared({"evt": "wifi", "cleared": 1})
        bridge.reactor.run_callbacks()
        assert link.addr == WIFI_ADDR
        assert bridge.logger.messages == []
        assert bridge._serial is not None
        assert saved == []

    def test_the_usb_copy_of_a_wipe_is_skipped(self, monkeypatch, tmp_path):
        link, bridge, saved = wifi_bridge(monkeypatch, tmp_path,
                                          addr=WIFI_ADDR)
        link.on_wifi = True
        link._cleared(self.BUTTON)
        link.on_wifi = False
        link.addr = WIFI_ADDR
        link._cleared(self.BUTTON)
        bridge.reactor.run_callbacks()
        assert link.addr == WIFI_ADDR
        assert bridge.logger.messages == wifi_said(
            ("info", "the BridgeBox's BOOT button cleared its WiFi and key; "
                     "the link is on USB until its WiFi is set up again"))
        assert saved == [""]

    def test_with_no_bridge_it_is_ignored(self):
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL,
                        usb_path="/dev/ttyACM9", addr=WIFI_ADDR)
        link._cleared(self.BUTTON)
        assert link.addr == WIFI_ADDR

    def test_on_wifi_with_usb_in_it_forgets_and_reopens_on_usb(
            self, monkeypatch, tmp_path):
        link, bridge, saved = wifi_bridge(monkeypatch, tmp_path,
                                          addr=WIFI_ADDR, ssid="Shop")
        link.on_wifi = True
        link._creds_sent = True
        old = bridge._serial
        link._cleared(self.BUTTON)
        assert (link.key, link.addr, link._creds_sent) == (
            WIFI_KEY, None, False)
        assert bridge.logger.messages == wifi_said(
            ("info", "the BridgeBox's BOOT button cleared its WiFi and key; "
                     "the link is on USB until its WiFi is set up again"))
        assert bridge._serial is None
        assert old.closed is True
        assert saved == []                            # on the reactor
        bridge.reactor.run_callbacks()
        assert saved == [""]

    def test_on_usb_it_says_so_and_keeps_the_port(self, monkeypatch,
                                                  tmp_path):
        link, bridge, saved = wifi_bridge(monkeypatch, tmp_path)
        link._cleared(self.BUTTON)
        bridge.reactor.run_callbacks()
        assert link.addr is None
        assert bridge.logger.messages == wifi_said(
            ("info", "the BridgeBox's BOOT button cleared its WiFi and key; "
                     "the link is on USB until its WiFi is set up again"))
        assert bridge._serial is not None
        assert saved == []

    @pytest.mark.parametrize("usb", [False, None])
    def test_without_usb_the_address_is_kept(self, monkeypatch, tmp_path,
                                             usb):
        link, bridge, saved = wifi_bridge(monkeypatch, tmp_path, usb=usb,
                                          addr=WIFI_ADDR)
        link.on_wifi = True
        link._failed_addr, link._retry_at = WIFI_ADDR, 160.0
        old = bridge._serial
        link._cleared(self.BUTTON)
        bridge.reactor.run_callbacks()
        assert link.addr == WIFI_ADDR
        assert (link._failed_addr, link._retry_at) == (None, 0.0)
        assert bridge.logger.messages == wifi_said(
            ("warning", "the BridgeBox's BOOT button cleared its WiFi and "
                        "key. Set it up again from its bb-bridge hotspot; "
                        "Klipper keeps trying to reach it."))
        assert bridge._serial is None
        assert old.closed is True
        assert saved == []


class TestWifiLinkUsbWifiState:
    MOVE = {"cmd": "linkkey", "key": WIFI_KEY}
    SETUP = ("info", "the BridgeBox isn't on your WiFi yet. Join its "
                     "bb-bridge hotspot from a phone and choose your "
                     "network; it moves to WiFi by itself and stays on USB "
                     "until then.")

    @staticmethod
    def _info(**fields: Any) -> dict:
        """:return dict: an info frame from a WiFi board, with ``fields``"""
        frame = {"evt": "info", "link": "wifi", "ip": "0.0.0.0", "wlink": -1,
                 "portal": 0, "ssid": "Shop"}
        frame.update(fields)
        return frame

    def test_firmware_without_wifi_stays_on_usb(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state({"evt": "info", "link": "usb"})
        assert bridge.logger.messages == wifi_said(
            ("warning", "this BridgeBox's firmware has no WiFi, so it stays "
                        "on USB"))
        assert bridge_sent(bridge) == []

    def test_an_info_frame_in_setup_says_how_to_join(self, monkeypatch,
                                                     tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state(self._info(portal=1))
        assert bridge.logger.messages == wifi_said(self.SETUP)

    def test_an_info_frame_with_no_network_says_how_to_join(self, monkeypatch,
                                                            tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state(self._info(ssid=""))
        assert bridge.logger.messages == wifi_said(self.SETUP)

    def test_an_info_frame_still_joining_says_nothing(self, monkeypatch,
                                                      tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state(self._info(wlink=1))
        assert bridge.logger.messages == []
        assert bridge_sent(bridge) == []

    def test_a_wifi_frame_with_the_hotspot_up_says_how_to_join(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state({"evt": "wifi", "link": 1, "portal": 1})
        assert bridge.logger.messages == wifi_said(self.SETUP)

    def test_a_wifi_frame_while_joining_says_nothing(self, monkeypatch,
                                                     tmp_path):
        # A wifi frame names no network, so no network is not assumed.
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state({"evt": "wifi", "link": 1, "portal": 0})
        assert bridge.logger.messages == []

    def test_a_link_up_with_no_address_is_not_joined(self, monkeypatch,
                                                     tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state(self._info(wlink=3))
        link._usb_wifi_state({"evt": "wifi", "link": 3})
        assert bridge_sent(bridge) == []

    def test_a_board_joined_from_its_hotspot_waits_for_its_restart(
            self, monkeypatch, tmp_path):
        # The setup page is still showing the address.
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state({"evt": "wifi", "link": 3, "portal": 1,
                              "ip": "192.168.4.80"})
        link._usb_wifi_state(self._info(wlink=3, portal=1,
                                        ip="192.168.4.80"))
        assert bridge_sent(bridge) == []
        assert bridge.logger.messages == wifi_said(self.SETUP)

    def test_a_joined_board_is_sent_the_key_before_the_move(self, monkeypatch,
                                                            tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state(self._info(wlink=3, ip="192.168.4.80"))
        assert bridge_sent(bridge) == [self.MOVE]
        assert link._pending == ("move", WIFI_ADDR)
        assert link.addr is None
        assert bridge.logger.messages == []

    def test_a_wifi_frame_join_is_sent_the_key_too(self, monkeypatch,
                                                   tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state({"evt": "wifi", "link": 3,
                              "ip": "192.168.4.80"})
        assert bridge_sent(bridge) == [self.MOVE]
        assert link._pending == ("move", WIFI_ADDR)

    def test_an_info_frame_for_an_address_that_just_failed_waits(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._failed_addr, link._retry_at = WIFI_ADDR, 160.0
        bridge.reactor.advance(59.0)
        link._usb_wifi_state(self._info(wlink=3, ip="192.168.4.80"))
        assert bridge_sent(bridge) == []
        bridge.reactor.advance(1.0)                   # now 160.0, due
        link._usb_wifi_state(self._info(wlink=3, ip="192.168.4.80"))
        assert bridge_sent(bridge) == [self.MOVE]

    def test_a_wifi_frame_for_a_failed_address_does_not_wait(
            self, monkeypatch, tmp_path):
        # A wifi frame is the board joining again, so the old failure says nothing about it.
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._failed_addr, link._retry_at = WIFI_ADDR, 160.0
        link._usb_wifi_state({"evt": "wifi", "link": 3,
                              "ip": "192.168.4.80"})
        assert bridge_sent(bridge) == [self.MOVE]

    def test_a_new_address_does_not_wait_for_the_failed_one(self, monkeypatch,
                                                            tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._failed_addr, link._retry_at = WIFI_ADDR, 160.0
        link._usb_wifi_state(self._info(wlink=3, ip="192.168.4.81"))
        assert bridge_sent(bridge) == [self.MOVE]
        assert link._pending == ("move", "tcp://192.168.4.81:8888")

    def test_a_move_in_flight_is_not_asked_twice(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state(self._info(wlink=3, ip="192.168.4.80"))
        link._usb_wifi_state({"evt": "wifi", "link": 3,
                              "ip": "192.168.4.80"})
        assert bridge_sent(bridge) == [self.MOVE]

    def test_with_no_bridge_nothing_is_sent(self, tmp_path):
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL,
                        usb_path=str(tmp_path / "ttyACM9"))
        link._usb_wifi_state(self._info(wlink=3, ip="192.168.4.80"))
        assert link._pending is None

    def test_a_stored_network_is_not_news(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state({"evt": "wifi", "saved": 1, "ssid": "Shop"})
        link._usb_wifi_state({"evt": "wifi", "saved": "x", "ssid": "Shop"})
        assert bridge.logger.messages == []

    def test_a_network_the_board_did_not_store_is_warned(self, monkeypatch,
                                                         tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        link._usb_wifi_state({"evt": "wifi", "saved": -1, "ssid": "Shop"})
        assert bridge.logger.messages == wifi_said(
            ("warning", "the BridgeBox did not store the WiFi network "
                        "({'evt': 'wifi', 'saved': -1, 'ssid': 'Shop'})"))

    def test_the_config_network_sent_comes_first(self, monkeypatch,
                                                 tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop",
                                           password="hunter22")
        link._usb_wifi_state(self._info(ssid=""))
        assert bridge_sent(bridge) == [{"cmd": "wifi", "ssid": "Shop",
                                        "pass": "hunter22", "key": WIFI_KEY}]
        assert link._said == "creds"

    def test_the_hotspot_after_the_config_network_means_it_could_not_join(
            self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop")
        link._creds_sent = True
        link._usb_wifi_state(self._info(portal=1))
        assert bridge.logger.messages == wifi_said(
            ("warning", "the BridgeBox could not join Shop. Check wifi_ssid "
                        "and wifi_password, then FIRMWARE_RESTART, or set it "
                        "up from its bb-bridge hotspot."))

    def test_joining_after_the_config_network_says_nothing(self, monkeypatch,
                                                           tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop")
        link._creds_sent = True
        link._usb_wifi_state(self._info(wlink=1))
        assert bridge.logger.messages == []


class TestWifiLinkSendCreds:
    CREDS = {"cmd": "wifi", "ssid": "Shop", "pass": "hunter22",
             "key": WIFI_KEY}
    SAID = ("info", "giving the BridgeBox the WiFi network Shop from the "
                    "config; it restarts to join it")

    def test_a_board_with_no_network_is_given_the_configs(self, monkeypatch,
                                                          tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop",
                                           password="hunter22")
        assert link._send_creds({"evt": "info", "ssid": "", "portal": 1})
        assert bridge_sent(bridge) == [self.CREDS]
        assert link._creds_sent is True
        assert bridge.logger.messages == wifi_said(self.SAID)

    def test_a_board_on_another_network_is_given_the_configs(self,
                                                             monkeypatch,
                                                             tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop",
                                           password="hunter22")
        assert link._send_creds({"evt": "info", "ssid": "Home", "portal": 0})
        assert bridge_sent(bridge) == [self.CREDS]

    def test_a_board_back_on_its_hotspot_is_given_it_again(self, monkeypatch,
                                                           tmp_path):
        # It holds this network but could not join it.
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop",
                                           password="hunter22")
        assert link._send_creds({"evt": "info", "ssid": "Shop", "portal": 1})
        assert bridge_sent(bridge) == [self.CREDS]

    def test_a_board_on_this_network_is_left_alone(self, monkeypatch,
                                                   tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop",
                                           password="hunter22")
        assert not link._send_creds({"evt": "info", "ssid": "Shop",
                                     "portal": 0})
        assert bridge_sent(bridge) == []
        assert link._creds_sent is False

    def test_no_network_in_the_config_sends_nothing(self, monkeypatch,
                                                    tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path)
        assert not link._send_creds({"evt": "info", "ssid": "", "portal": 1})
        assert bridge_sent(bridge) == []

    def test_it_is_sent_once_per_start(self, monkeypatch, tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop",
                                           password="hunter22")
        assert link._send_creds({"evt": "info", "ssid": "", "portal": 1})
        assert not link._send_creds({"evt": "info", "ssid": "Shop",
                                     "portal": 1})
        assert bridge_sent(bridge) == [self.CREDS]

    def test_with_no_bridge_nothing_is_sent(self):
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL, ssid="Shop")
        assert not link._send_creds({"evt": "info", "ssid": ""})
        assert link._creds_sent is False

    def test_an_open_network_is_sent_with_an_empty_password(self, monkeypatch,
                                                            tmp_path):
        link, bridge, _saved = wifi_bridge(monkeypatch, tmp_path, ssid="Shop")
        link._send_creds({"evt": "info", "ssid": ""})
        assert bridge_sent(bridge) == [{"cmd": "wifi", "ssid": "Shop",
                                        "pass": "", "key": WIFI_KEY}]


class TestWifiLinkKeyStored:
    def test_a_reply_with_nothing_in_flight_is_ignored(self, monkeypatch,
                                                       tmp_path):
        # A tcp_key -store write, or one a new link dropped.
        link, bridge, saved = wifi_bridge(monkeypatch, tmp_path)
        link._key_stored({"evt": "linkkey", "saved": 1})
        assert bridge.logger.messages == []
        assert bridge._serial is not None
        assert saved == []

    def test_with_no_bridge_it_is_ignored_and_cleared(self):
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        link._pending = ("move", WIFI_ADDR)
        link._key_stored({"evt": "linkkey", "saved": 1})
        assert (link._pending, link.addr) == (None, None)

    @pytest.mark.parametrize("saved", [-1, None])
    def test_a_key_the_board_did_not_store_is_warned(self, monkeypatch,
                                                     tmp_path, saved):
        link, bridge, saved_addrs = wifi_bridge(monkeypatch, tmp_path)
        link._pending = ("move", WIFI_ADDR)
        frame = {"evt": "linkkey", "saved": saved, "len": 32}
        link._key_stored(frame)
        assert bridge.logger.messages == wifi_said(
            ("warning", f"the BridgeBox did not store its link key "
                        f"({frame})"))
        assert (link._pending, link.addr) == (None, None)
        assert bridge._serial is not None
        assert saved_addrs == []

    def test_a_claim_says_the_board_is_this_printers(self, monkeypatch,
                                                     tmp_path):
        link, bridge, saved = wifi_bridge(monkeypatch, tmp_path, usb=None,
                                          addr=WIFI_ADDR)
        link._pending = ("claim", WIFI_ADDR)
        link._key_stored({"evt": "linkkey", "saved": 1, "len": 32})
        assert bridge.logger.messages == wifi_said(
            ("info", "the BridgeBox now holds this printer's link key, so "
                     "only this printer can connect to it"))
        assert bridge._serial is not None
        assert saved == []

    @pytest.mark.parametrize("stored", [1, 0])
    def test_a_move_saves_the_address_and_reopens(self, monkeypatch, tmp_path,
                                                  stored):
        # 0 is a key the board already held: the move goes ahead.
        link, bridge, saved = wifi_bridge(monkeypatch, tmp_path)
        old = bridge._serial
        link._failed_addr, link._retry_at = WIFI_ADDR, 160.0
        link._pending = ("move", WIFI_ADDR)
        link._key_stored({"evt": "linkkey", "saved": stored, "len": 32})
        assert link.addr == WIFI_ADDR
        assert (link._failed_addr, link._retry_at, link._pending) == (
            None, 0.0, None)
        assert bridge.logger.messages == wifi_said(
            ("debug", f"the BridgeBox joined WiFi at {WIFI_ADDR}; moving the "
                     f"link there"))
        assert bridge._serial is None
        assert old.closed is True
        assert saved == []                            # on the reactor
        bridge.reactor.run_callbacks()
        assert saved == [WIFI_ADDR]


class TestUsbPort:
    @staticmethod
    def _finder(monkeypatch: pytest.MonkeyPatch,
                found: Optional[str]) -> List[bool]:
        """Register a finder for auto:chain1."""
        calls: List[bool] = []

        def finder(probe: bool) -> Optional[str]:
            """:return Optional[str]: ``found``"""
            calls.append(probe)
            return found

        monkeypatch.setattr(bridge_mod, "_AUTO_FINDERS",
                            {"auto:chain1": finder})
        return calls

    def test_a_port_is_its_own_device(self, monkeypatch):
        calls = self._finder(monkeypatch, "/dev/ttyACM1")
        assert usb_port("/dev/serial/by-id/usb-x-if00") == (
            "/dev/serial/by-id/usb-x-if00")
        assert calls == []

    def test_the_reactor_never_looks(self, monkeypatch):
        # Tests run on the main thread, as Klipper's reactor does.
        calls = self._finder(monkeypatch, "/dev/ttyACM1")
        assert usb_port("auto:chain1") == "/dev/ttyACM1"
        assert calls == [False]

    def test_another_thread_looks(self, monkeypatch):
        calls = self._finder(monkeypatch, "/dev/ttyACM1")
        got: List[str] = []
        worker = threading.Thread(
            target=lambda: got.append(usb_port("auto:chain1")))
        worker.start()
        worker.join()
        assert (got, calls) == (["/dev/ttyACM1"], [True])

    def test_no_board_yet_raises(self, monkeypatch):
        self._finder(monkeypatch, None)
        with pytest.raises(OSError) as err:
            usb_port("auto:chain1")
        assert str(err.value) == (
            "no BridgeBox found on USB yet (serial_port: auto)")


class TestBridgeCandidates:
    def test_both_board_names_are_listed_sorted(self, monkeypatch):
        found = {bridge_mod.BRIDGE_USB_GLOBS[0]: ["/dev/serial/by-id/usb-E2"],
                 bridge_mod.BRIDGE_USB_GLOBS[1]: ["/dev/serial/by-id/usb-A1",
                                                  "/dev/serial/by-id/usb-Z9"]}
        monkeypatch.setattr(bridge_mod.glob, "glob", found.__getitem__)
        assert bridge_candidates() == ["/dev/serial/by-id/usb-A1",
                                       "/dev/serial/by-id/usb-E2",
                                       "/dev/serial/by-id/usb-Z9"]

    def test_none_plugged_in(self, monkeypatch):
        monkeypatch.setattr(bridge_mod.glob, "glob", lambda pattern: [])
        assert bridge_candidates() == []


#: A probe's ask, after the newline that ends any half line in the board.
ASK_INFO = b'\n{"cmd":"info"}\n'


class TestProbeBridge:
    INFO = {"evt": "info", "up": 5, "fw": "AFC-2.87", "proto": "bambubus-1",
            "ip": "192.168.4.55"}

    @staticmethod
    def _serial(monkeypatch: pytest.MonkeyPatch, port: Any = None,
                error: Optional[BaseException] = None) -> List[tuple]:
        """Answer serial.Serial with ``port``, or raise ``error``."""
        opened: List[tuple] = []

        def _open(*args: Any, **kwargs: Any) -> Any:
            """:return Any: ``port``"""
            opened.append((args, kwargs))
            if error is not None:
                raise error
            return port

        fake = types.ModuleType("serial")
        fake.Serial = _open                                # type: ignore
        monkeypatch.setitem(sys.modules, "serial", fake)
        return opened

    def test_a_bridge_answers_with_its_info(self, monkeypatch):
        # The frame comes in two reads, after a status line.
        line = (json.dumps(self.INFO) + "\n").encode()
        port = FakeSerial([b'{"evt":"status","units":0}\n' + line[:9],
                           line[9:]])
        # What queued before the ask is dropped before it is sent.
        dropped: List[int] = []
        port.reset_input_buffer = lambda: dropped.append(len(port.written))
        opened = self._serial(monkeypatch, port)
        assert probe_bridge("/dev/ttyACM3") == self.INFO
        assert opened == [(("/dev/ttyACM3", 115200),
                           {"timeout": 0.1, "write_timeout": 0.5})]
        assert (dropped, port.written) == ([0], [ASK_INFO])
        assert port.closed is True

    def test_an_ask_the_board_missed_is_sent_again(self, monkeypatch):
        late = (json.dumps(self.INFO) + "\n").encode()
        port = FakeSerial([b""] * bridge_mod.PROBE_ASK_EVERY + [late])
        self._serial(monkeypatch, port)
        assert probe_bridge("/dev/ttyACM3") == self.INFO
        assert port.written == [ASK_INFO] * 2

    @pytest.mark.parametrize("line", [
        b'{"evt":"info","proto":"other"}\n',
        b'{"evt":"status","proto":"bambubus-1"}\n',
        b"not json\n",
        b'{"evt":"info","proto":"bambubus-1"}',          # never finished
    ])
    def test_anything_else_is_not_a_bridge(self, monkeypatch, line):
        port = FakeSerial([line])
        self._serial(monkeypatch, port)
        assert probe_bridge("/dev/ttyACM3") is None
        assert port.closed is True

    def test_it_waits_only_its_reads(self, monkeypatch):
        late = (json.dumps(self.INFO) + "\n").encode()
        port = FakeSerial([b""] * bridge_mod.PROBE_READS + [late])
        self._serial(monkeypatch, port)
        assert probe_bridge("/dev/ttyACM3") is None
        assert port.lines == [late]
        assert port.written == [ASK_INFO] * 3

    def test_a_port_that_will_not_open_is_not_a_bridge(self, monkeypatch):
        self._serial(monkeypatch, error=OSError("busy"))
        assert probe_bridge("/dev/ttyACM3") is None

    def test_a_port_that_fails_is_not_a_bridge_and_is_closed(self,
                                                             monkeypatch):
        port = FakeSerial(fail_write=OSError("gone"))
        self._serial(monkeypatch, port)
        assert probe_bridge("/dev/ttyACM3") is None
        assert port.closed is True


class TestAskBridge:
    ASK = b'\n{"cmd":"ping"}\n'

    def test_the_first_wanted_line_is_the_answer(self, monkeypatch):
        port = FakeSerial([b'{"evt":"status"}\nnot json\n{"evt":"pong","n":1}\n'
                           b'{"evt":"pong","n":2}\n'])
        opened = TestProbeBridge._serial(monkeypatch, port)
        assert ask_bridge("/dev/ttyACM3", self.ASK,
                          lambda obj: obj.get("evt") == "pong") == {
                              "evt": "pong", "n": 1}
        assert opened == [(("/dev/ttyACM3", 115200),
                           {"timeout": 0.1, "write_timeout": 0.5})]
        assert port.written == [self.ASK]
        assert port.closed is True

    def test_no_wanted_line_is_none_after_its_reads(self, monkeypatch):
        port = FakeSerial([b'{"evt":"status"}\n'])
        TestProbeBridge._serial(monkeypatch, port)
        assert ask_bridge("/dev/ttyACM3", self.ASK,
                          lambda obj: obj.get("evt") == "pong") is None
        assert port.written == [self.ASK] * 3
        assert port.closed is True

    def test_a_port_that_will_not_open_is_none(self, monkeypatch):
        TestProbeBridge._serial(monkeypatch, error=OSError("busy"))
        assert ask_bridge("/dev/ttyACM3", self.ASK, lambda obj: True) is None


class TestStoreLinkKey:
    ASK = (b'\n{"cmd": "linkkey", "key": "' + WIFI_KEY.encode() + b'"}\n')

    @pytest.mark.parametrize("saved", [0, 1])
    def test_a_board_that_stored_the_key_is_true(self, monkeypatch, saved):
        # 0 is a key the board already held.
        reply = f'{{"evt":"linkkey","saved":{saved},"len":32}}\n'.encode()
        port = FakeSerial([b'{"evt":"status","units":0}\n' + reply])
        opened = TestProbeBridge._serial(monkeypatch, port)
        assert store_link_key("/dev/ttyACM3", WIFI_KEY) is True
        assert opened == [(("/dev/ttyACM3", 115200),
                           {"timeout": 0.1, "write_timeout": 0.5})]
        assert port.written == [self.ASK]
        assert port.closed is True

    def test_a_board_that_could_not_store_it_is_false(self, monkeypatch):
        port = FakeSerial([b'{"evt":"linkkey","saved":-1,"len":32}\n'])
        TestProbeBridge._serial(monkeypatch, port)
        assert store_link_key("/dev/ttyACM3", WIFI_KEY) is False

    def test_a_board_that_does_not_answer_is_false(self, monkeypatch):
        port = FakeSerial([b'{"evt":"error","msg":"linkkey: no network '
                           b'stored yet -- set one first"}\n'])
        TestProbeBridge._serial(monkeypatch, port)
        assert store_link_key("/dev/ttyACM3", WIFI_KEY) is False
        assert port.written == [self.ASK] * 3


class TestAttachWifi:
    def test_a_registered_link_is_handed_to_the_bridge(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        monkeypatch.setattr(bridge_mod, "_WIFI_LINKS",
                            {"/dev/ttyACM9": link})
        attach_wifi("/dev/ttyACM9", bridge)
        assert bridge.wifi is link

    def test_no_link_leaves_the_bridge_alone(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        monkeypatch.setattr(bridge_mod, "_WIFI_LINKS",
                            {"/dev/ttyACM9": WifiLink(WIFI_KEY, lambda a: None,
                                                      WIFI_LABEL)})
        attach_wifi("/dev/ttyACM8", bridge)
        attach_wifi(None, bridge)
        assert bridge.wifi is None
        assert bridge._serial_factory is FakeSerial


class TestBambuBridgeUseWifi:
    def test_ports_open_through_the_link(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        link = WifiLink(WIFI_KEY, lambda a: None, WIFI_LABEL)
        bridge.use_wifi(link)
        assert bridge.wifi is link
        assert bridge._serial_factory == link.open
        assert link._bridge is bridge
        assert link._usb_open is FakeSerial


class TestBambuBridgeNoteUnknownCommand:
    """A command the BridgeBox's firmware does not know."""

    def test_it_names_the_firmware_the_bridge_reported(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge._info = {"evt": "info", "fw": "AFC-2.90"}
        bridge._note_unknown_command()
        assert bridge._unknown_cmd_said is True
        assert bridge.logger.messages == [
            ("warning", "BridgeBox: the BridgeBox (firmware AFC-2.90) does not know a "
                        "command this AFC sent, as one on older firmware answers. Update it "
                        "with AFC_BAMBU_FLASH: see BRIDGE_FLASH_HOWTO.md.")]

    def test_before_the_bridge_said_its_firmware_it_names_none(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge._note_unknown_command()
        assert bridge.logger.messages == [("warning", UNKNOWN_COMMAND)]

    def test_a_repeat_stays_in_the_file(self, monkeypatch):
        bridge = make_bambu_bridge(monkeypatch)
        bridge._note_unknown_command()
        bridge._note_unknown_command()
        line = "BridgeBox: bridge error: unknown command"
        assert bridge.logger.messages == [("warning", UNKNOWN_COMMAND), ("debug", line)]
        assert bridge.logger.file_only == [line]


class TestBambuBridgeLed:
    def test_the_led_is_handed_each_info_frame(self, bambu_bridge):
        bambu_bridge.led = MagicMock()
        frame = {"evt": "info", "chip": "ESP32C3", "rgb": 1}
        bambu_bridge.handle_line(json.dumps(frame))
        bambu_bridge.led.on_info.assert_called_once_with(bambu_bridge, frame)
