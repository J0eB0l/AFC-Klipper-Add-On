"""Unit tests for extras/AFC_TN2R.py"""

from __future__ import annotations

import os
import re
from typing import Any, Dict, List
from unittest.mock import MagicMock

import pytest

from extras.AFC_TN2R import AFCTN2R, load_config_prefix
import afc_lib.tn2r.board as board_mod
from afc_lib.tn2r.board import ADC_MAX, PROTO, TN2RAdc, TN2RLed, TN2RLink, adc_index, port_serial
from tests.conftest import MockConfig, MockGCodeCommand, MockLogger, MockPrinter
from tests.test_AFC_BoxTurtleUSB import FakeReactor, PtyBoard, wait_readable


# Fakes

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


def sent(fake: PtyBoard) -> List[Dict[str, Any]]:
    """What the link wrote to the board, without the request ids."""
    fake.drain()
    return [{k: v for k, v in m.items() if k != "id"} for m in fake.received]


def clear(fake: PtyBoard) -> None:
    """Forgets what the link wrote so far."""
    fake.drain()
    fake.received.clear()


# Port_serial

class TestPortSerial:
    def test_port_serial(self):
        assert port_serial("/dev/serial/by-id/usb-AFC_TN2R_240049000F57-if00") == "240049000F57"
        assert port_serial("/dev/serial/by-id/usb-AFC_BoxTurtle_X-if00") is None
        assert port_serial(None) is None

    def test_wrong_suffix(self):
        assert port_serial("/dev/serial/by-id/usb-AFC_TN2R_ABC-if01") is None

    def test_no_serial_between_prefix_and_suffix(self):
        assert port_serial("/dev/serial/by-id/usb-AFC_TN2R_-if00") is None


# Adc_index

class TestAdcIndex:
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


# TN2RLink

class TestTN2RLinkFindPort:
    A = "/dev/serial/by-id/usb-AFC_TN2R_A-if00"
    B = "/dev/serial/by-id/usb-AFC_TN2R_B-if00"

    def test_named_port_that_exists(self, tmp_path):
        path = tmp_path / "tty"
        path.write_text("")
        board = make_board({"serial_port": str(path)})
        assert board.link.find_port() == str(path)

    def test_named_port_missing(self, tmp_path):
        board = make_board({"serial_port": str(tmp_path / "tty")})
        assert board.link.find_port() is None

    def test_auto_takes_the_first_sorted_board(self, monkeypatch):
        board = make_board()
        globs = []
        monkeypatch.setattr(board_mod.glob, "glob",
                            lambda pattern: globs.append(pattern) or [self.B, self.A])
        assert board.link.find_port() == self.A
        assert globs == ["/dev/serial/by-id/usb-AFC_TN2R_*-if00"]

    def test_auto_with_serial_uid_keeps_only_that_board(self, monkeypatch):
        board = make_board({"serial_uid": "B"})
        monkeypatch.setattr(board_mod.glob, "glob", lambda pattern: [self.A, self.B])
        assert board.link.find_port() == self.B

    def test_auto_with_serial_uid_and_no_such_board(self, monkeypatch):
        board = make_board({"serial_uid": "Z9"})
        monkeypatch.setattr(board_mod.glob, "glob", lambda pattern: [self.A, self.B])
        assert board.link.find_port() is None


class TestTN2RLinkHandshake:
    def test_wrong_protocol_is_refused(self):
        master, slave = os.openpty()
        path = os.ttyname(slave)
        board = make_board({"serial_port": path})
        fake = PtyBoard(master, board.reactor)
        fake.info = {"ok": True, "proto": "boxturtle-1"}
        assert board.link.open(path)
        board.reactor.run_callbacks()
        assert not board.link.connected
        assert board.link.last_error == (
            f"TN2R: board at {path} speaks boxturtle-1, not tn2r-1; flash the matching firmware")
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

    def test_no_answer_to_info(self, linked):
        board, fake, reactor = linked
        port = board.link.port
        board.link.connected = False
        fake.info = {"ok": False, "err": "busy"}
        board.link._handshake(reactor.now)
        assert board.link.fd is None
        assert board.link.last_error == "no answer to info (busy)"
        assert board.logger.messages[1:] == [
            ("warning", f"TN2R: closed {port}: no answer to info (busy)")]

    def test_connects(self, linked):
        board, fake, reactor = linked
        board.link.connected = False
        board.link.last_error = "old"
        board.link.info = {}
        fake.info = {"ok": True, "proto": PROTO, "fw": "0.2.0", "uid": "UID2"}
        clear(fake)
        board.link._handshake(reactor.now)
        assert board.link.connected is True
        assert board.link.last_error == ""
        assert {k: v for k, v in board.link.info.items() if k != "id"} == fake.info
        assert [m["cmd"] for m in sent(fake)][:2] == ["info", "stream"]
        assert board.logger.messages[-1] == (
            "info", f"TN2R: TN2R connected on {board.link.port} (firmware 0.2.0, board UID2)")


# TN2RAdc

class TestTN2RAdcInit:
    def test_attributes(self):
        board = make_board()
        adc = TN2RAdc(board, 3)
        assert adc.board is board
        assert adc.index == 3
        assert adc.callback is None


class TestTN2RAdcSetupAdcSample:
    def test_ignored(self):
        adc = TN2RAdc(make_board(), 0)
        assert adc.setup_adc_sample(0.1, 0.005, 5, minval=0.0) is None
        assert adc.callback is None


class TestTN2RAdcSetupAdcCallback:
    def test_klipper_callback_form(self):
        adc = TN2RAdc(make_board(), 0)
        cb = Recorder()
        adc.setup_adc_sample(0.1, 0.005, 5)
        adc.setup_adc_callback(0.1, cb)
        assert adc.callback is cb
        adc.push(5.0, 0.25)
        assert cb.samples == [[(5.0, 0.25)]]

    def test_kalico_callback_form(self):
        adc = TN2RAdc(make_board(), 0)
        cb = Recorder()
        adc.setup_adc_callback(cb)
        assert adc.callback is cb
        adc.push(5.0, 0.5)
        assert cb.samples == [[(5.0, 0.5)]]


class TestTN2RAdcGetMcu:
    def test_primary_mcu(self):
        board = make_board()
        mcu = object()
        board.printer._objects["mcu"] = mcu
        assert TN2RAdc(board, 0).get_mcu() is mcu


class TestTN2RAdcPush:
    def test_no_callback_yet(self):
        adc = TN2RAdc(make_board(), 0)
        adc.push(1.0, 0.5)
        assert adc.callback is None

    def test_hands_the_reading_on(self):
        adc = TN2RAdc(make_board(), 0)
        cb = Recorder()
        adc.callback = cb
        adc.push(1.0, 0.5)
        adc.push(2.0, 0.75)
        assert cb.samples == [[(1.0, 0.5)], [(2.0, 0.75)]]


# TN2RLed

class TestTN2RLedInit:
    def test_attributes(self):
        board = make_board()
        led = TN2RLed(board, "Ind", 3, "RGB")
        assert led.board is board
        assert led.name == "Ind"
        assert led.count == 3
        assert led.order == "RGB"
        assert led.colors == {}
        assert led.last_led_color == {}
        assert led.keep_leds_off is False


class TestTN2RLedSend:
    def test_sends_when_connected(self, linked):
        board, fake, reactor = linked
        clear(fake)
        board.led._send(1, [0.0, 1.0, 0.0, 0.0])
        assert sent(fake) == [{"cmd": "led", "i": 1, "n": 1, "color": "00FF0000"}]

    def test_unreadable_color(self, linked):
        board, fake, reactor = linked
        clear(fake)
        board.led._send(1, ["x"])
        assert sent(fake) == []

    def test_not_connected(self, linked):
        board, fake, reactor = linked
        clear(fake)
        board.link.connected = False
        board.led._send(1, [0.0, 1.0, 0.0, 0.0])
        assert sent(fake) == []


class TestTN2RLedSetColorFn:
    def test_sets_and_keeps_the_color(self, linked):
        board, fake, reactor = linked
        clear(fake)
        board.led.set_color_fn(1, [1.0, 0.0, 0.0, 0.0])
        assert board.led.colors == {1: [1.0, 0.0, 0.0, 0.0]}
        assert board.led.last_led_color == {"1": [1.0, 0.0, 0.0, 0.0]}
        assert sent(fake) == [{"cmd": "led", "i": 1, "n": 1, "color": "FF000000"}]

    def test_without_update_last(self):
        led = make_board({"led": "Ind"}).led
        led.set_color_fn(1, [1.0, 0.0, 0.0, 0.0], update_last=False)
        assert led.colors == {1: [1.0, 0.0, 0.0, 0.0]}
        assert led.last_led_color == {}

    def test_kept_off(self):
        led = make_board({"led": "Ind"}).led
        led.keep_leds_off = True
        led.set_color_fn(1, [1.0, 0.0, 0.0, 0.0])
        assert led.colors == {}
        assert led.last_led_color == {"1": [1.0, 0.0, 0.0, 0.0]}

    def test_index_below_one(self):
        led = make_board({"led": "Ind"}).led
        led.set_color_fn(0, [1.0, 0.0, 0.0, 0.0])
        assert led.colors == {}
        assert led.last_led_color == {"0": [1.0, 0.0, 0.0, 0.0]}

    def test_index_past_the_header(self):
        led = make_board({"led": "Ind", "led_count": 2}).led
        led.set_color_fn(2, [1.0, 0.0, 0.0, 0.0])
        led.set_color_fn(3, [0.0, 1.0, 0.0, 0.0])
        assert led.colors == {2: [1.0, 0.0, 0.0, 0.0]}


class TestTN2RLedLedChange:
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
        assert board.led.colors[1] == [0.0, 1.0, 0.0, 0.0]
        board.led.led_change([1], [0, 0, 1, 0])
        assert board.led.colors[1] == [0.0, 0.0, 1.0, 0.0]

    def test_index_past_the_header_is_ignored(self, linked):
        board, fake, reactor = linked
        board.led.led_change(2, "1,1,1,1")
        assert 2 not in board.led.colors

    def test_range_string(self):
        led = make_board({"led": "Ind", "led_count": 3}).led
        led.led_change("2-3", "0.5,0,0")
        assert led.colors == {2: [0.5, 0.0, 0.0, 0.0], 3: [0.5, 0.0, 0.0, 0.0]}
        assert led.last_led_color == {"2": [0.5, 0.0, 0.0, 0.0], "3": [0.5, 0.0, 0.0, 0.0]}

    def test_single_index_string(self):
        led = make_board({"led": "Ind", "led_count": 3}).led
        led.led_change("2", "0,0,0,1")
        assert led.colors == {2: [0.0, 0.0, 0.0, 1.0]}

    def test_index_list(self):
        led = make_board({"led": "Ind", "led_count": 3}).led
        led.led_change(["1", 3], [1, 1, 1, 1])
        assert led.colors == {1: [1.0, 1.0, 1.0, 1.0], 3: [1.0, 1.0, 1.0, 1.0]}

    def test_without_update_last(self):
        led = make_board({"led": "Ind"}).led
        led.led_change(1, "1,0,0,0", update_last=False)
        assert led.colors == {1: [1.0, 0.0, 0.0, 0.0]}
        assert led.last_led_color == {}


class TestTN2RLedTurnOffLeds:
    def test_every_led_off_and_kept_off(self):
        led = make_board({"led": "Ind", "led_count": 2}).led
        led.led_change(1, "0,1,0,0")
        led.turn_off_leds()
        assert led.keep_leds_off is True
        assert led.colors == {1: [0.0, 0.0, 0.0, 0.0], 2: [0.0, 0.0, 0.0, 0.0]}
        assert led.last_led_color == {"1": [0.0, 1.0, 0.0, 0.0]}


class TestTN2RLedTurnOnLeds:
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

    def test_restores_every_kept_color(self):
        led = make_board({"led": "Ind", "led_count": 2}).led
        led.last_led_color = {"1": [1.0, 0.0, 0.0, 0.0], "2": [0.0, 0.0, 1.0, 0.0]}
        led.keep_leds_off = True
        led.turn_on_leds()
        assert led.keep_leds_off is False
        assert led.colors == {1: [1.0, 0.0, 0.0, 0.0], 2: [0.0, 0.0, 1.0, 0.0]}


class TestTN2RLedResend:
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

    def test_layout_then_colors_in_order(self, linked):
        board, fake, reactor = linked
        board.led.count = 3
        board.led.colors = {3: [0.0, 0.0, 1.0, 0.0], 1: [1.0, 0.0, 0.0, 0.0]}
        clear(fake)
        board.led.resend()
        assert sent(fake) == [
            {"cmd": "led_cfg", "count": 3, "order": "GRBW"},
            {"cmd": "led", "i": 1, "n": 1, "color": "FF000000"},
            {"cmd": "led", "i": 3, "n": 1, "color": "0000FF00"}]


class TestTN2RLedGetStatus:
    def test_one_tuple_per_led(self):
        led = make_board({"led": "Ind", "led_count": 2}).led
        led.colors[2] = [0.0, 0.5, 0.0, 0.0]
        assert led.get_status() == {"color_data": [(0.0, 0.0, 0.0, 0.0), (0.0, 0.5, 0.0, 0.0)]}


# AFCTN2R

class TestAFCTN2RInit:
    def test_registers_its_chip_under_its_name(self):
        board = make_board()
        assert board.printer.lookup_object("pins").chips["TN2R"] is board

    def test_defaults(self):
        board = make_board()
        assert board.name == "TN2R"
        assert board.serial_port == "auto"
        assert board.serial_uid is None
        assert board.report_time == pytest.approx(0.05)
        assert board.switch_invert == {"trailing": False, "advance": False}
        assert board.debounce_ms == 3
        assert board.pins == []
        assert board.values == [None] * 6
        assert board.switches == {}
        assert board.disconnects == 0
        assert board.led is None
        assert isinstance(board.link, TN2RLink)
        assert board.link.port_cfg == "auto"
        assert board.link.uid is None

    def test_options(self):
        board = make_board({"serial_port": "/dev/ttyX", "serial_uid": "U1", "report_time": 0.2,
                            "trailing_invert": True, "debounce_ms": 7})
        assert board.serial_port == "/dev/ttyX"
        assert board.serial_uid == "U1"
        assert board.report_time == pytest.approx(0.2)
        assert board.switch_invert == {"trailing": True, "advance": False}
        assert board.debounce_ms == 7
        assert board.link.port_cfg == "/dev/ttyX"
        assert board.link.uid == "U1"

    def test_led_stand_in_is_an_afc_led(self):
        board = make_board({"led": "Turtle_2_Buffer_Indicator", "led_color_order": "grbw"})
        led = board.printer.lookup_object("AFC_led Turtle_2_Buffer_Indicator")
        assert isinstance(led, TN2RLed)
        assert board.led is led
        assert board.afc.led_obj["Turtle_2_Buffer_Indicator"] is led
        assert led.order == "GRBW"
        assert led.count == 1

    def test_bad_led_order(self):
        with pytest.raises(Exception) as e:
            make_board({"led": "X", "led_color_order": "RG"})
        assert str(e.value) == "TN2R: led_color_order must be one of GRB, GRBW, RGB, RGBW"

    def test_registers_commands(self):
        printer = TN2RPrinter()
        printer._gcode.register_mux_command = MagicMock()
        make_board(printer=printer)
        calls = printer._gcode.register_mux_command.call_args_list
        assert [(c.args[0], c.args[1], c.args[2]) for c in calls] == [
            ("AFC_TURTLENECK_STATUS", "NAME", "TN2R"),
            ("AFC_TURTLENECK_BOOTLOADER", "NAME", "TN2R")]

    def test_command_names_have_no_digits(self):
        """Klipper cuts a command name at its first digit (AFC_TN2R_X would parse as AFC_TN2)."""
        printer = TN2RPrinter()
        printer._gcode.register_mux_command = MagicMock()
        make_board(printer=printer)
        for call in printer._gcode.register_mux_command.call_args_list:
            assert re.fullmatch(r"[A-Z_]+", call.args[0])


class TestAFCTN2RSetupPin:
    def test_adc_pin(self):
        board = make_board()
        adc = board.setup_pin("adc", {"pin": "PSF"})
        assert isinstance(adc, TN2RAdc)
        assert adc.index == 0
        assert adc.board is board
        assert board.pins == [adc]

    def test_not_an_adc_input(self):
        board = make_board()
        with pytest.raises(ValueError) as e:
            board.setup_pin("adc", {"pin": "RGB"})
        assert str(e.value) == ("TN2R only has ADC pins (PSF, ES1, ES2, ES3, ES4, ES5); "
                                "'RGB' as adc is not one")
        assert board.pins == []

    def test_not_an_adc_pin_type(self):
        board = make_board()
        with pytest.raises(ValueError) as e:
            board.setup_pin("endstop", {"pin": "PSF"})
        assert str(e.value) == ("TN2R only has ADC pins (PSF, ES1, ES2, ES3, ES4, ES5); "
                                "'PSF' as endstop is not one")
        assert board.pins == []


class TestAFCTN2RHandleReady:
    def test_starts_looking_for_the_board(self):
        board = make_board()
        assert board.link.timer["when"] == FakeReactor.NEVER
        board._handle_ready()
        assert board.link.timer["when"] == FakeReactor.NOW


class TestAFCTN2RHandleDisconnect:
    def test_closes_the_link_for_good(self, linked):
        board, fake, reactor = linked
        board._handle_disconnect()
        assert board.link.fd is None
        assert board.link.timer["when"] == FakeReactor.NEVER
        assert board.link.last_error == "klipper stopping"
        assert board.disconnects == 0
        assert len(board.logger.messages) == 1


class TestAFCTN2RPickPort:
    A = "/dev/serial/by-id/usb-AFC_TN2R_A-if00"
    B = "/dev/serial/by-id/usb-AFC_TN2R_B-if00"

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

    def test_its_own_open_port_is_not_busy(self):
        board = make_board()
        board.link.fd = 5
        board.link.port = self.A
        assert board.pick_port([self.A]) == self.A
        board.link.fd = None

    def test_open_without_a_port_is_not_busy(self):
        printer = TN2RPrinter()
        first = make_board(printer=printer)
        second = make_board(name="AFC_TN2R TN2R_2", printer=printer)
        first.link.fd = 5
        first.link.port = None
        assert second.pick_port([self.A]) == self.A
        first.link.fd = None

    def test_closed_link_port_is_not_busy(self):
        printer = TN2RPrinter()
        first = make_board(printer=printer)
        second = make_board(name="AFC_TN2R TN2R_2", printer=printer)
        first.link.port = self.A
        assert second.pick_port([self.A]) == self.A

    def test_skips_a_port_another_section_names(self):
        printer = TN2RPrinter()
        make_board({"serial_port": self.A}, printer=printer)
        second = make_board(name="AFC_TN2R TN2R_2", printer=printer)
        assert second.pick_port([self.A, self.B]) == self.B

    def test_own_serial_uid_takes_a_board_another_names(self):
        printer = TN2RPrinter()
        make_board({"serial_uid": "A"}, printer=printer)
        second = make_board({"serial_uid": "A"}, name="AFC_TN2R TN2R_2", printer=printer)
        assert second.pick_port([self.A, self.B]) == self.A

    def test_every_port_taken(self):
        printer = TN2RPrinter()
        make_board({"serial_port": self.A}, printer=printer)
        second = make_board(name="AFC_TN2R TN2R_2", printer=printer)
        assert second.pick_port([self.A]) is None


class TestAFCTN2RInBootloader:
    def test_a_board_that_is_away_is_not_said_to_wait_there(self, tmp_path):
        board = make_board({"serial_port": str(tmp_path / "tty")})
        assert board.in_bootloader() is False
        assert board.link._timer_cb(200.0) == 200.0 + TN2RLink.RETRY_TIME
        assert board.link.bootloader is False


class TestAFCTN2RHandleLinkUp:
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
        assert board.logger.messages == [
            ("info", f"TN2R: TN2R connected on {board.link.port} (firmware 0.1.0, board UID1)")]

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

    def test_sends_every_setting(self, linked):
        board, fake, reactor = linked
        board.switch_invert["advance"] = True
        board.debounce_ms = 9
        board.report_time = 0.0204
        clear(fake)
        assert board.handle_link_up({"fw": "0.3.0", "uid": "UID3"}) is True
        assert sent(fake) == [
            {"cmd": "stream", "ms": 20},
            {"cmd": "sw_cfg", "sw": "trailing", "invert": False},
            {"cmd": "sw_cfg", "sw": "advance", "invert": True},
            {"cmd": "sw_cfg", "debounce_ms": 9},
            {"cmd": "led_cfg", "count": 1, "order": "GRBW"}]
        assert board.logger.messages[1:] == [
            ("info", f"TN2R: TN2R connected on {board.link.port} (firmware 0.3.0, board UID3)")]

    def test_board_serial_from_its_port_name(self, linked):
        board, fake, reactor = linked
        board.link.port = "/dev/serial/by-id/usb-AFC_TN2R_SER9-if00"
        assert board.handle_link_up({"fw": "0.3.0", "uid": "UID3"}) is True
        assert board.logger.messages[1:] == [
            ("info", "TN2R: TN2R connected on /dev/serial/by-id/usb-AFC_TN2R_SER9-if00 "
                     "(firmware 0.3.0, board SER9)")]

    def test_without_led(self):
        master, slave = os.openpty()
        path = os.ttyname(slave)
        board = make_board({"serial_port": path})
        fake = PtyBoard(master, board.reactor)
        fake.info = {"ok": True, "proto": PROTO, "fw": "0.1.0", "uid": "UID1"}
        assert board.link.open(path)
        board.reactor.run_callbacks()
        assert board.link.connected
        assert [m["cmd"] for m in sent(fake)] == ["info", "stream", "sw_cfg", "sw_cfg", "sw_cfg"]
        board.link.close("done", notify=False)
        os.close(master)
        os.close(slave)

    def test_refused_stream(self, linked):
        board, fake, reactor = linked

        def handler(msg):
            return [{"id": msg["id"], "ok": False, "err": "bad ms"}]
        fake.handler = handler
        clear(fake)
        assert board.handle_link_up({"fw": "0.3.0"}) is False
        assert sent(fake) == [{"cmd": "stream", "ms": 50}]
        assert len(board.logger.messages) == 1


class TestAFCTN2RHandleLinkDown:
    def test_unplug_does_not_shut_down(self, linked):
        board, fake, reactor = linked
        psf = board.setup_pin("adc", {"pin": "PSF"})
        cb = Recorder()
        psf.setup_adc_callback(cb)
        push_line(board, fake, reactor, {"ev": "adc", "v": [1000]})
        port = board.link.port
        board.link.close("port closed")
        assert not board.link.connected
        assert board.disconnects == 1
        # Looks for the board again at once, and the pin keeps its last reading.
        assert board.link.timer["when"] == reactor.NOW
        assert board.values[0] == pytest.approx(1000 / ADC_MAX)
        assert len(cb.samples) == 1
        assert board.logger.messages == [
            ("info", f"TN2R: TN2R connected on {port} (firmware 0.1.0, board UID1)"),
            ("warning", f"TN2R: closed {port}: port closed"),
            ("warning", "TN2R: TN2R disconnected (port closed); its readings stop until "
                        "it is back")]

    def test_was_connected(self):
        board = make_board()
        board.handle_link_down("unplugged", True)
        assert board.disconnects == 1
        assert board.logger.messages == [
            ("warning", "TN2R: TN2R disconnected (unplugged); its readings stop until it is back")]

    def test_never_connected(self):
        board = make_board()
        board.handle_link_down("no answer", False)
        assert board.disconnects == 0
        assert board.logger.messages == []


class TestAFCTN2RHandleEvent:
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

    def test_negative_reading_is_clamped(self):
        board = make_board()
        board.handle_event({"ev": "adc", "v": [-10]}, 7.0)
        assert board.values[0] == 0.0

    def test_extra_readings_and_switches_are_dropped(self):
        board = make_board()
        board.handle_event({"ev": "adc", "v": [4095] * 7, "sw": [1, 1, 1]}, 7.0)
        assert board.values == [1.0] * 6
        assert board.switches == {"trailing": 1, "advance": 1}

    def test_no_readings_or_switches(self):
        board = make_board()
        psf = board.setup_pin("adc", {"pin": "PSF"})
        cb = Recorder()
        psf.setup_adc_callback(cb)
        board.handle_event({"ev": "adc"}, 7.0)
        assert board.values == [None] * 6
        assert board.switches == {}
        assert cb.samples == []

    def test_pin_without_a_reading_gets_nothing(self):
        board = make_board()
        psf, es5 = board.setup_pin("adc", {"pin": "PSF"}), board.setup_pin("adc", {"pin": "ES5"})
        cb_psf, cb_es5 = Recorder(), Recorder()
        psf.setup_adc_callback(cb_psf)
        es5.setup_adc_callback(cb_es5)
        board.handle_event({"ev": "adc", "v": [819]}, 7.0)
        assert cb_psf.samples == [[(7.0, pytest.approx(0.2))]]
        assert cb_es5.samples == []

    def test_switch_event_without_a_value(self):
        board = make_board()
        board.switches["trailing"] = 1
        board.handle_event({"ev": "sw", "sw": "trailing"}, 7.0)
        assert board.switches == {"trailing": 0}

    def test_other_events_are_ignored(self):
        board = make_board()
        board.handle_event({"ev": "log", "v": [4095], "sw": "trailing"}, 7.0)
        assert board.values == [None] * 6
        assert board.switches == {}


class TestAFCTN2RCmdAfcTurtleneckStatus:
    def test_status_command(self, linked):
        board, fake, reactor = linked
        push_line(board, fake, reactor, {"ev": "adc", "v": [2048]})
        board.cmd_AFC_TURTLENECK_STATUS(MockGCodeCommand())
        assert board.logger.messages[1:] == [
            ("info", f"TN2R: connected\n  port {board.link.port}, firmware 0.1.0\n  PSF 0.500\n"
                     f"  disconnects since start: 0")]

    def test_not_connected_with_its_last_error(self):
        board = make_board()
        board.link.last_error = "port closed"
        board.disconnects = 2
        board.values[1] = 0.25
        board.switches = {"advance": 1}
        board.cmd_AFC_TURTLENECK_STATUS(MockGCodeCommand())
        assert board.logger.messages == [
            ("info", "TN2R: not connected\n  port closed\n  ES1 0.250\n  trailing 0, advance 1\n"
                     "  disconnects since start: 2")]

    def test_not_connected_never_seen(self):
        board = make_board()
        board.cmd_AFC_TURTLENECK_STATUS(MockGCodeCommand())
        assert board.logger.messages == [
            ("info", "TN2R: not connected\n  disconnects since start: 0")]


class TestAFCTN2RCmdAfcTurtleneckBootloader:
    def test_bootloader_holds_the_port(self, linked):
        board, fake, reactor = linked
        board.cmd_AFC_TURTLENECK_BOOTLOADER(MockGCodeCommand({"HOLD": "60"}))
        fake.drain()
        assert fake.received[-1]["cmd"] == "bootloader"
        assert board.link.fd is None
        assert board.link.timer["when"] == pytest.approx(reactor.now + 60, abs=0.5)
        # Not counted as an unplug.
        assert board.disconnects == 0
        assert board.logger.messages[1:] == [
            ("info", "TN2R: TN2R is in its bootloader; flash it within 60 s")]

    def test_bootloader_needs_the_board(self):
        board = make_board()
        board.cmd_AFC_TURTLENECK_BOOTLOADER(MockGCodeCommand())
        assert board.link.fd is None
        assert board.logger.messages == [("error", "TN2R: TN2R is not connected")]

    def test_refused(self, linked):
        board, fake, reactor = linked

        def handler(msg):
            return [{"id": msg["id"], "ok": False, "err": "busy"}]
        fake.handler = handler
        board.cmd_AFC_TURTLENECK_BOOTLOADER(MockGCodeCommand())
        assert board.link.fd is not None
        assert board.link.connected is True
        assert board.logger.messages[1:] == [
            ("error", "TN2R: TN2R refused the bootloader request (busy)")]


class TestAFCTN2RGetStatus:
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

    def test_not_connected(self):
        board = make_board()
        board.link.info = {"fw": "0.1.0"}
        board.link.last_error = "port closed"
        board.disconnects = 3
        assert board.get_status() == {
            "connected": False,
            "port": None,
            "fw": None,
            "error": "port closed",
            "values": {"psf": None, "es1": None, "es2": None, "es3": None, "es4": None,
                       "es5": None},
            "switches": {},
            "disconnects": 3,
        }


class TestLoadConfigPrefix:
    def test_builds_the_board(self):
        printer = TN2RPrinter()
        config = MockConfig(name="AFC_TN2R TN2R_3", printer=printer, values={})
        board = load_config_prefix(config)
        assert isinstance(board, AFCTN2R)
        assert board.name == "TN2R_3"
        assert printer.lookup_object("pins").chips["TN2R_3"] is board
