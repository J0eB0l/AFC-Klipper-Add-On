"""Unit tests for extras/AFC_TN2R.py"""

from __future__ import annotations

import os
import re
from typing import Any, Dict, List
from unittest.mock import MagicMock

import pytest

from extras.AFC_TN2R import (
    ADC_MAX,
    PROTO,
    AFCTN2R,
    TN2RAdc,
    TN2RLed,
    TN2RLink,
    adc_index,
    load_config_prefix,
    port_serial,
)
from tests.conftest import MockConfig, MockGCodeCommand, MockLogger, MockPrinter
from tests.test_AFC_BoxTurtleUSB import FakeReactor, PtyBoard, wait_readable


# ── fakes ─────────────────────────────────────────────────────────────────────

class Pins:
    """Klipper's pin registry: chips by name."""

    def __init__(self) -> None:
        self.chips: Dict[str, Any] = {}

    def register_chip(self, name: str, chip: Any) -> None:
        self.chips[name] = chip


class TN2RPrinter(MockPrinter):
    """A printer whose reactor is the fake one and that can add objects."""

    def __init__(self) -> None:
        super().__init__()
        self._reactor = self.reactor = FakeReactor()
        self._objects["pins"] = Pins()
        self._afc.led_obj = {}
        self._afc.logger = MockLogger()

    def add_object(self, name: str, obj: Any) -> None:
        self._objects[name] = obj

    def config_error(self, msg: str) -> Exception:
        return ValueError(msg)


def make_board(values=None, name="AFC_TN2R TN2R", printer=None) -> AFCTN2R:
    printer = printer or TN2RPrinter()
    config = MockConfig(name=name, printer=printer, values=values or {})
    board = load_config_prefix(config)
    printer._objects[name] = board
    return board


class Recorder:
    """An [AFC_buffer]'s ADC callback."""

    def __init__(self) -> None:
        self.samples: List[Any] = []

    def __call__(self, samples) -> None:
        self.samples.append(samples)


@pytest.fixture
def linked():
    """A board object with its link on a pty, connected through the handshake."""
    master, slave = os.openpty()
    path = os.ttyname(slave)
    board = make_board({"serial_port": path, "led": "Ind", "led_count": 1})
    reactor = board.reactor
    fake = PtyBoard(master, reactor)
    fake.info = {"ok": True, "proto": PROTO, "fw": "0.1.0", "uid": "UID1", "reset": "power_on"}
    assert board.link.open(path)
    reactor.run_callbacks()
    assert board.link.connected
    yield board, fake, reactor
    board.link.close("test done", notify=False)
    for fd in (master, slave):
        try:
            os.close(fd)
        except OSError:
            pass


def push_line(board: AFCTN2R, fake: PtyBoard, reactor: FakeReactor, obj: Dict[str, Any]) -> None:
    """Writes one line from the board and lets the link read it."""
    fake.write(obj)
    wait_readable(board.link)
    reactor.step()


# ── helpers ───────────────────────────────────────────────────────────────────

class TestHelpers:
    def test_adc_index_by_board_name(self):
        assert adc_index("PSF") == 0
        assert adc_index("es1") == 1
        assert adc_index(" ES5 ") == 5

    def test_adc_index_by_chip_pin(self):
        assert adc_index("PA0") == 0
        assert adc_index("pa7") == 5

    def test_adc_index_not_an_input(self):
        assert adc_index("PA1") is None
        assert adc_index("RGB") is None

    def test_port_serial(self):
        assert port_serial("/dev/serial/by-id/usb-AFC_TN2R_240049000F57-if00") == "240049000F57"
        assert port_serial("/dev/serial/by-id/usb-AFC_BoxTurtle_X-if00") is None
        assert port_serial(None) is None


# ── setup ─────────────────────────────────────────────────────────────────────

class TestSetup:
    def test_registers_its_chip_under_its_name(self):
        board = make_board()
        assert board.printer.lookup_object("pins").chips["TN2R"] is board

    def test_defaults(self):
        board = make_board()
        assert board.serial_port == "auto"
        assert board.report_time == pytest.approx(0.05)
        assert board.led is None
        assert isinstance(board.link, TN2RLink)

    def test_led_stand_in_is_an_afc_led(self):
        board = make_board({"led": "Turtle_2_Buffer_Indicator", "led_color_order": "grbw"})
        led = board.printer.lookup_object("AFC_led Turtle_2_Buffer_Indicator")
        assert isinstance(led, TN2RLed)
        assert board.afc.led_obj["Turtle_2_Buffer_Indicator"] is led
        assert led.order == "GRBW"

    def test_bad_led_order(self):
        with pytest.raises(Exception, match="led_color_order"):
            make_board({"led": "X", "led_color_order": "RG"})

    def test_registers_commands(self):
        printer = TN2RPrinter()
        printer._gcode.register_mux_command = MagicMock()
        make_board(printer=printer)
        calls = printer._gcode.register_mux_command.call_args_list
        assert [(c.args[0], c.args[1], c.args[2]) for c in calls] == [
            ("AFC_TURTLENECK_STATUS", "NAME", "TN2R"), ("AFC_TURTLENECK_BOOTLOADER", "NAME", "TN2R")]

    def test_command_names_have_no_digits(self):
        """Klipper cuts a command name at its first digit (AFC_TN2R_X would parse as AFC_TN2)."""
        printer = TN2RPrinter()
        printer._gcode.register_mux_command = MagicMock()
        make_board(printer=printer)
        for call in printer._gcode.register_mux_command.call_args_list:
            assert re.fullmatch(r"[A-Z_]+", call.args[0])


# ── pins ──────────────────────────────────────────────────────────────────────

class TestPins:
    def test_adc_pin(self):
        board = make_board()
        adc = board.setup_pin("adc", {"pin": "PSF"})
        assert isinstance(adc, TN2RAdc)
        assert adc.index == 0
        assert board.pins == [adc]

    def test_not_an_adc_input(self):
        board = make_board()
        with pytest.raises(ValueError, match="only has ADC pins"):
            board.setup_pin("adc", {"pin": "RGB"})

    def test_not_an_adc_pin_type(self):
        board = make_board()
        with pytest.raises(ValueError, match="endstop"):
            board.setup_pin("endstop", {"pin": "PSF"})

    def test_klipper_callback_form(self):
        adc = TN2RAdc(make_board(), 0)
        cb = Recorder()
        adc.setup_adc_sample(0.1, 0.005, 5)
        adc.setup_adc_callback(0.1, cb)
        adc.push(5.0, 0.25)
        assert cb.samples == [[(5.0, 0.25)]]

    def test_kalico_callback_form(self):
        adc = TN2RAdc(make_board(), 0)
        cb = Recorder()
        adc.setup_adc_callback(cb)
        adc.push(5.0, 0.5)
        assert cb.samples == [[(5.0, 0.5)]]

    def test_no_callback_yet(self):
        TN2RAdc(make_board(), 0).push(1.0, 0.5)


# ── link ──────────────────────────────────────────────────────────────────────

class TestLink:
    def test_handshake_sets_stream_switches_and_led(self, linked):
        board, fake, reactor = linked
        fake.drain()
        cmds = [m["cmd"] for m in fake.received]
        assert cmds[0] == "info"
        stream = next(m for m in fake.received if m["cmd"] == "stream")
        assert stream["ms"] == 50
        sw = [m for m in fake.received if m["cmd"] == "sw_cfg"]
        assert {m.get("sw") for m in sw} == {"trailing", "advance", None}
        assert any(m.get("debounce_ms") == 3 for m in sw)
        led_cfg = next(m for m in fake.received if m["cmd"] == "led_cfg")
        assert led_cfg["count"] == 1 and led_cfg["order"] == "GRBW"
        assert any(level == "info" and "TN2R connected" in msg
                   for level, msg in board.logger.messages)

    def test_wrong_protocol_is_refused(self):
        master, slave = os.openpty()
        path = os.ttyname(slave)
        board = make_board({"serial_port": path})
        fake = PtyBoard(master, board.reactor)
        fake.info = {"ok": True, "proto": "boxturtle-1"}
        assert board.link.open(path)
        board.reactor.run_callbacks()
        assert not board.link.connected
        assert "not tn2r-1" in board.link.last_error
        os.close(master)
        os.close(slave)

    def test_refused_stream_closes(self):
        master, slave = os.openpty()
        path = os.ttyname(slave)
        board = make_board({"serial_port": path})
        fake = PtyBoard(master, board.reactor)
        fake.info = {"ok": True, "proto": PROTO}

        def handler(msg):
            if msg.get("cmd") == "info":
                return [dict(fake.info, id=msg["id"])]
            if msg.get("cmd") == "stream":
                return [{"id": msg["id"], "ok": False, "err": "bad ms"}]
            return [{"id": msg.get("id"), "ok": True}]
        fake.handler = handler
        assert board.link.open(path)
        board.reactor.run_callbacks()
        assert not board.link.connected
        assert board.link.last_error == "settings were refused"
        os.close(master)
        os.close(slave)

    def test_custom_rate(self):
        master, slave = os.openpty()
        path = os.ttyname(slave)
        board = make_board({"serial_port": path, "report_time": 0.1})
        fake = PtyBoard(master, board.reactor)
        fake.info = {"ok": True, "proto": PROTO}
        assert board.link.open(path)
        board.reactor.run_callbacks()
        fake.drain()
        assert next(m for m in fake.received if m["cmd"] == "stream")["ms"] == 100
        board.link.close("done", notify=False)
        os.close(master)
        os.close(slave)

    def test_readings_reach_the_pins(self, linked):
        board, fake, reactor = linked
        psf, es2 = board.setup_pin("adc", {"pin": "PSF"}), board.setup_pin("adc", {"pin": "ES2"})
        cb_psf, cb_es2 = Recorder(), Recorder()
        psf.setup_adc_callback(0.1, cb_psf)
        es2.setup_adc_callback(cb_es2)
        push_line(board, fake, reactor,
                  {"ev": "adc", "t": 100, "n": 8, "v": [4095, 0, 2048, 0, 0, 0], "sw": [1, 0]})
        assert cb_psf.samples[-1][0][1] == pytest.approx(1.0)
        assert cb_es2.samples[-1][0][1] == pytest.approx(2048 / ADC_MAX)
        assert board.switches == {"trailing": 1, "advance": 0}
        assert board.last_reading is not None

    def test_out_of_range_reading_is_clamped(self, linked):
        board, fake, reactor = linked
        psf = board.setup_pin("adc", {"pin": "PSF"})
        cb = Recorder()
        psf.setup_adc_callback(cb)
        push_line(board, fake, reactor, {"ev": "adc", "v": [5000]})
        assert cb.samples[-1][0][1] == 1.0

    def test_switch_event(self, linked):
        board, fake, reactor = linked
        push_line(board, fake, reactor, {"ev": "sw", "sw": "advance", "v": 1})
        assert board.switches["advance"] == 1
        push_line(board, fake, reactor, {"ev": "sw", "sw": "nope", "v": 1})
        assert "nope" not in board.switches

    def test_unplug_does_not_shut_down(self, linked):
        board, fake, reactor = linked
        psf = board.setup_pin("adc", {"pin": "PSF"})
        cb = Recorder()
        psf.setup_adc_callback(cb)
        push_line(board, fake, reactor, {"ev": "adc", "v": [1000]})
        board.link.close("port closed")
        assert not board.link.connected
        assert board.disconnects == 1
        # Looks for the board again at once, and the pin keeps its last reading.
        assert board.link.timer["when"] == reactor.NOW
        assert board.values[0] == pytest.approx(1000 / ADC_MAX)
        assert len(cb.samples) == 1
        assert any(level == "warning" and "TN2R disconnected" in msg
                   for level, msg in board.logger.messages)

    def test_status(self, linked):
        board, fake, reactor = linked
        push_line(board, fake, reactor, {"ev": "adc", "v": [0, 4095], "sw": [0, 1]})
        status = board.get_status()
        assert status["connected"] is True
        assert status["fw"] == "0.1.0"
        assert status["values"]["psf"] == 0.0
        assert status["values"]["es1"] == 1.0
        assert status["values"]["es5"] is None
        assert status["switches"] == {"trailing": 0, "advance": 1}

    def test_status_command(self, linked):
        board, fake, reactor = linked
        push_line(board, fake, reactor, {"ev": "adc", "v": [2048]})
        board.cmd_AFC_TURTLENECK_STATUS(MockGCodeCommand())
        level, msg = board.logger.messages[-1]
        assert level == "info"
        assert "TN2R: connected" in msg and "firmware 0.1.0" in msg and "PSF 0.500" in msg

    def test_bootloader_holds_the_port(self, linked):
        board, fake, reactor = linked
        board.cmd_AFC_TURTLENECK_BOOTLOADER(MockGCodeCommand({"HOLD": "60"}))
        fake.drain()
        assert fake.received[-1]["cmd"] == "bootloader"
        assert board.link.fd is None
        assert board.link.timer["when"] == pytest.approx(reactor.now + 60, abs=0.5)
        # Not counted as an unplug.
        assert board.disconnects == 0

    def test_bootloader_needs_the_board(self):
        board = make_board()
        board.cmd_AFC_TURTLENECK_BOOTLOADER(MockGCodeCommand())
        assert board.link.fd is None
        assert board.logger.messages[-1] == ("error", "TN2R: TN2R is not connected")


class TestPickPort:
    def test_skips_a_port_another_section_has(self):
        printer = TN2RPrinter()
        first = make_board(printer=printer)
        second = make_board(name="AFC_TN2R TN2R_2", printer=printer)
        a = "/dev/serial/by-id/usb-AFC_TN2R_A-if00"
        b = "/dev/serial/by-id/usb-AFC_TN2R_B-if00"
        first.link.fd = 5
        first.link.port = a
        assert second.pick_port([a, b]) == b
        first.link.fd = None

    def test_skips_a_board_another_section_names(self):
        printer = TN2RPrinter()
        make_board({"serial_uid": "A"}, printer=printer)
        second = make_board(name="AFC_TN2R TN2R_2", printer=printer)
        a = "/dev/serial/by-id/usb-AFC_TN2R_A-if00"
        b = "/dev/serial/by-id/usb-AFC_TN2R_B-if00"
        assert second.pick_port([a, b]) == b

    def test_none(self):
        assert make_board().pick_port([]) is None


# ── LED stand-in ──────────────────────────────────────────────────────────────

class TestLed:
    def test_sends_colors(self, linked):
        board, fake, reactor = linked
        board.led.led_change(1, "1,0,0,0")
        fake.drain()
        led = fake.received[-1]
        assert led["cmd"] == "led" and led["i"] == 1 and led["color"] == "FF000000"
        assert board.led.get_status()["color_data"] == [(1.0, 0.0, 0.0, 0.0)]

    def test_list_and_range_forms(self, linked):
        board, fake, reactor = linked
        board.led.led_change("1-1", [0, 1, 0])
        board.led.led_change([1], [0, 0, 1, 0])
        assert board.led.colors[1] == [0.0, 0.0, 1.0, 0.0]

    def test_index_past_the_header_is_ignored(self, linked):
        board, fake, reactor = linked
        board.led.led_change(2, "1,1,1,1")
        assert 2 not in board.led.colors

    def test_kept_while_unplugged_and_sent_on_reconnect(self, linked):
        board, fake, reactor = linked
        path = board.link.port
        board.link.close("port closed")
        board.led.led_change(1, "0,0,1,0")
        assert board.led.colors[1] == [0.0, 0.0, 1.0, 0.0]
        fake.received.clear()
        assert board.link.open(path)
        reactor.run_callbacks()
        fake.drain()
        cmds = [m["cmd"] for m in fake.received]
        assert "led_cfg" in cmds
        assert fake.received[-1]["color"] == "0000FF00"

    def test_off_and_on(self, linked):
        board, fake, reactor = linked
        board.led.led_change(1, "0,1,0,0")
        board.led.turn_off_leds()
        assert board.led.colors[1] == [0.0, 0.0, 0.0, 0.0]
        board.led.led_change(1, "1,0,0,0")
        assert board.led.colors[1] == [0.0, 0.0, 0.0, 0.0]
        board.led.turn_on_leds()
        assert board.led.colors[1] == [1.0, 0.0, 0.0, 0.0]
        fake.drain()
        assert fake.received[-1]["color"] == "FF000000"
