# Armored Turtle Automated Filament Control
#
# TurtleNeck 2 buffer board (TN2R) on its own USB firmware (protocol tn2r-1).
#
# The TN2R reads its compensator (PSF) and up to five more compensators (ES1-ES5) on its ADC and
# streams the readings as JSON lines over USB, so it is not a Klipper MCU and unplugging it never
# shuts Klipper down. This section registers a pin chip under its own name with one virtual ADC
# pin per input, so an [AFC_buffer] reads it the same way it read the board as an MCU:
#
#   [AFC_TN2R TN2R]
#   serial_port: auto
#
#   [AFC_buffer Turtle_2]
#   type: FPS_PSF
#   adc_pin: TN2R:PSF
#
# Put the [AFC_TN2R] section above any section that uses its pins, since those look the chip up
# while the config loads.
#
# While the board is unplugged its readings stop (the buffer keeps the last one) and the link looks
# for it again; it comes back on its own when plugged in.
#
# `led` names an AFC_led stand-in for the board's RGB header, so `led_index: <name>:1` options
# keep working; the board gets the colors over USB.
#
# Copyright (C) 2024-2026 Armored Turtle
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import glob
import os
import traceback

from configparser import Error as error
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Union

if TYPE_CHECKING:
    from extras.AFC_utils import AFCGcmd

try: from extras.AFC_utils import ERROR_STR
except: raise error("Error when trying to import AFC_utils.ERROR_STR\n{trace}".format(trace=traceback.format_exc()))

try: from extras.AFC_BoxTurtleUSB import TurtleLink, led_hex
except: raise error(ERROR_STR.format(import_lib="AFC_BoxTurtleUSB", trace=traceback.format_exc()))

PROTO = "tn2r-1"
PORT_GLOB = "/dev/serial/by-id/usb-AFC_TN2R_*-if00"
PORT_PREFIX = "usb-AFC_TN2R_"
PORT_SUFFIX = "-if00"
# The board's inputs in the order of its readings, with the names a pin can be given by.
ADC_INPUTS = (("PSF", "PA0"), ("ES1", "PA3"), ("ES2", "PA4"), ("ES3", "PA5"), ("ES4", "PA6"),
              ("ES5", "PA7"))
SWITCHES = ("trailing", "advance")
ADC_MAX = 4095.0
LED_ORDERS = ("GRB", "GRBW", "RGB", "RGBW")
LED_MAX = 8


def port_serial(port: Optional[str]) -> Optional[str]:
    """
    :param port: A /dev/serial/by-id path
    :return str: The board's chip serial from its USB name, or None for any other path
    """
    name = os.path.basename(port or "")
    if not (name.startswith(PORT_PREFIX) and name.endswith(PORT_SUFFIX)):
        return None
    return name[len(PORT_PREFIX):-len(PORT_SUFFIX)] or None


def adc_index(pin: str) -> Optional[int]:
    """
    The reading index of an input, by its board name (PSF, ES1..ES5) or its chip pin (PA0,
    PA3..PA7).

    :param pin: Pin name as written after the chip name, any case
    :return int: Index into the board's readings, or None for a pin the board has no ADC on
    """
    pin = pin.strip().upper()
    for index, names in enumerate(ADC_INPUTS):
        if pin in names:
            return index
    return None


class TN2RLink(TurtleLink):
    """
    The board's USB link: TurtleLink's port handling, reconnect and pings, finding TN2R boards and
    checking their protocol.
    """

    def find_port(self) -> Optional[str]:
        """
        Finds the board's tty.

        :return str: The tty path, or None when the board is not plugged in
        """
        if self.port_cfg != "auto":
            return self.port_cfg if os.path.exists(self.port_cfg) else None
        ports = sorted(glob.glob(PORT_GLOB))
        if self.uid:
            ports = [p for p in ports if self.uid in p]
        return self.unit.pick_port(ports)

    def _handshake(self, eventtime: float) -> None:
        """
        Ends any half line in the board's buffer, asks for info and checks the protocol, then lets
        the board object push its settings.

        :param eventtime: Reactor time
        """
        self._write(b"\n")
        reply = self.request("info", timeout=2.0)
        if not reply.get("ok"):
            self.close(f"no answer to info ({reply.get('err')})")
            return
        if reply.get("proto") != PROTO:
            msg = (f"{self.unit.name}: board at {self.port} speaks "
                   f"{reply.get('proto')}, not {PROTO}; flash the matching firmware")
            self.close(msg)
            return
        self.info = reply
        self.connected = True
        self.last_error = ""
        if not self.unit.handle_link_up(reply):
            self.close("settings were refused")


class TN2RAdc:
    """
    One virtual ADC pin, shaped like Klipper's MCU_adc for an [AFC_buffer]: readings are pushed as
    they arrive, scaled 0..1.
    """

    def __init__(self, board: "AFCTN2R", index: int) -> None:
        """
        :param board: The board this pin reads
        :param index: Index of the input in the board's readings
        """
        self.board = board
        self.index = index
        self.callback: Optional[Callable] = None

    def setup_adc_sample(self, *args: Any, **kwargs: Any) -> None:
        """
        Sample timing is the board's own, so the consumer's is not used.

        :param args: Whatever the Klipper or Kalico caller passes
        :param kwargs: Likewise
        """
        return None

    def setup_adc_callback(self, report_time: Any, callback: Optional[Callable] = None) -> None:
        """
        Registers the consumer's callback.

        :param report_time: Klipper passes (report_time, callback); Kalico and older Klipper pass
                            only the callback, which then arrives here
        :param callback: The callback, in the two-argument form
        """
        self.callback = report_time if callback is None else callback

    def get_mcu(self) -> Any:
        """
        :return Any: The primary MCU, for code that asks which MCU a pin is on
        """
        return self.board.printer.lookup_object("mcu")

    def push(self, read_time: float, value: float) -> None:
        """
        Hands one reading to the consumer as a Klipper sample list.

        :param read_time: Reactor time of the reading
        :param value: The reading, 0..1
        """
        if self.callback is not None:
            self.callback([(read_time, value)])


class TN2RLed:
    """
    Stand-in for an [AFC_led] on the board's RGB header: AFC sets colors through the same calls
    and the board gets them over USB. The colors are kept and sent again on every reconnect.
    """

    def __init__(self, board: "AFCTN2R", name: str, count: int, order: str) -> None:
        """
        :param board: The board that drives the LEDs
        :param name: The AFC_led name that led_index options use
        :param count: LEDs on the header
        :param order: Color order the LEDs take
        """
        self.board = board
        self.name = name
        self.count = count
        self.order = order
        self.colors: Dict[int, List[float]] = {}
        self.last_led_color: Dict[str, List[float]] = {}
        self.keep_leds_off = False

    def _send(self, index: int, color: List[float]) -> None:
        """
        Sends one LED's color when the board is connected.

        :param index: 1-based LED index
        :param color: r, g, b, w as 0..1
        """
        hex_color = led_hex(color)
        if hex_color is None or not self.board.link.connected:
            return
        self.board.link.send("led", i=index, n=1, color=hex_color)

    def set_color_fn(self, index: int, color: List[float], update_last: bool = True) -> None:
        """
        Sets one LED, like AFC_led.set_color_fn.

        :param index: 1-based LED index
        :param color: r, g, b, w as 0..1
        :param update_last: True to keep it as the color to restore after TURN_ON_AFC_LED
        """
        if update_last:
            self.last_led_color[str(index)] = color
        if self.keep_leds_off:
            return
        if index < 1 or index > self.count:
            return
        self.colors[index] = color
        self._send(index, color)

    def led_change(self, index: Union[int, str, List[int]], status: Union[str, List[float]],
                   update_last: bool = True) -> None:
        """
        Sets the color of one or more LEDs, like AFC_led.led_change.

        :param index: LED index, "start-end" range string, or list of indexes
        :param status: Color as a "R,G,B[,W]" string or a list of floats
        :param update_last: When True, saves the color so it can be restored later
        """
        if isinstance(status, list):
            colors = [float(c) for c in status]
        else:
            colors = [float(c) for c in status.split(',')]
        colors += [0.0] * (4 - len(colors))
        if isinstance(index, str) and "-" in index:
            start, end = map(int, index.split("-"))
            indexes = list(range(start, end + 1))
        elif isinstance(index, list):
            indexes = [int(i) for i in index]
        else:
            indexes = [int(index)]
        for i in indexes:
            self.set_color_fn(i, colors, update_last)

    def turn_off_leds(self) -> None:
        """
        Turns every LED off and keeps it off until turn_on_leds.
        """
        for i in range(1, self.count + 1):
            self.set_color_fn(i, [0.0, 0.0, 0.0, 0.0], False)
        self.keep_leds_off = True

    def turn_on_leds(self) -> None:
        """
        Restores the colors set before turn_off_leds.
        """
        self.keep_leds_off = False
        for index, value in self.last_led_color.items():
            self.set_color_fn(int(index), value, False)

    def resend(self) -> None:
        """
        Sends the layout and every color again (the board starts dark after a reconnect).
        """
        self.board.link.send("led_cfg", count=self.count, order=self.order)
        for index, color in sorted(self.colors.items()):
            self._send(index, color)

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        :param eventtime: Reactor time (unused)
        :return dict: color_data as AFC_led reports it, one (r, g, b, w) per LED
        """
        data = [tuple(self.colors.get(i, [0.0, 0.0, 0.0, 0.0])) for i in range(1, self.count + 1)]
        return {"color_data": data}


class AFCTN2R:
    """
    A TN2R buffer board on USB: the link, the pin chip with its virtual ADC pins, the switches and
    the optional LED stand-in.
    """

    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.name = config.get_name().split()[-1]
        self.afc = self.printer.load_object(config, 'AFC')
        self.logger = self.afc.logger
        self.serial_port = config.get('serial_port', 'auto')
        self.serial_uid = config.get('serial_uid', None)
        # How often the board sends its readings, seconds.
        self.report_time = config.getfloat('report_time', 0.050, minval=0.010, maxval=1.0)
        self.switch_invert = {name: config.getboolean(f'{name}_invert', False)
                              for name in SWITCHES}
        self.debounce_ms = config.getint('debounce_ms', 3, minval=1, maxval=50)
        self.link = TN2RLink(self, self.serial_port, self.serial_uid)
        self.pins: List[TN2RAdc] = []
        self.values: List[Optional[float]] = [None] * len(ADC_INPUTS)
        self.switches: Dict[str, int] = {}
        self.last_reading: Optional[float] = None
        self.disconnects = 0

        led_name = config.get('led', None)
        self.led: Optional[TN2RLed] = None
        if led_name:
            order = config.get('led_color_order', 'GRBW').strip().upper()
            if order not in LED_ORDERS:
                orders = ", ".join(LED_ORDERS)
                error_string = f"{self.name}: led_color_order must be one of {orders}"
                raise config.error(error_string)
            count = config.getint('led_count', 1, minval=1, maxval=LED_MAX)
            self.led = TN2RLed(self, led_name, count, order)
            self.printer.add_object(f"AFC_led {led_name}", self.led)
            self.afc.led_obj[led_name] = self.led

        self.printer.lookup_object("pins").register_chip(self.name, self)
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("klippy:disconnect", self._handle_disconnect)
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_mux_command('AFC_TURTLENECK_STATUS', "NAME", self.name,
                                        self.cmd_AFC_TURTLENECK_STATUS,
                                        desc=self.cmd_AFC_TURTLENECK_STATUS_help)
        self.gcode.register_mux_command('AFC_TURTLENECK_BOOTLOADER', "NAME", self.name,
                                        self.cmd_AFC_TURTLENECK_BOOTLOADER,
                                        desc=self.cmd_AFC_TURTLENECK_BOOTLOADER_help)

    # ── pin chip ──────────────────────────────────────────────────────────────

    def setup_pin(self, pin_type: str, pin_params: Dict[str, Any]) -> TN2RAdc:
        """
        Hands out a virtual ADC pin.

        :param pin_type: Klipper pin type; only "adc" exists on this chip
        :param pin_params: Parsed pin parameters; "pin" is the input name
        :return TN2RAdc: The pin
        """
        pin = pin_params.get("pin", "")
        index = adc_index(pin)
        if pin_type != "adc" or index is None:
            names = ", ".join(names[0] for names in ADC_INPUTS)
            error_string = (f"{self.name} only has ADC pins ({names}); "
                            f"'{pin}' as {pin_type} is not one")
            raise self.printer.config_error(error_string)
        adc = TN2RAdc(self, index)
        self.pins.append(adc)
        return adc

    # ── link ──────────────────────────────────────────────────────────────────

    def _handle_ready(self) -> None:
        """
        Starts looking for the board once Klipper is ready.
        """
        self.link.start()

    def _handle_disconnect(self) -> None:
        """
        Closes the link when Klipper stops.
        """
        self.link.stop()

    def pick_port(self, ports: List[str]) -> Optional[str]:
        """
        Which plugged-in board this section opens on serial_port: auto: never one another TN2R
        section has open or names.

        :param ports: The boards' by-id paths, sorted
        :return str: The port to open, or None to wait
        """
        busy = set()
        claimed = set()
        for _, other in self.printer.lookup_objects('AFC_TN2R'):
            if other is self:
                continue
            if other.link.fd is not None and other.link.port:
                busy.add(os.path.realpath(other.link.port))
            elif other.link.port_cfg != "auto":
                busy.add(os.path.realpath(other.link.port_cfg))
            if other.serial_uid:
                claimed.add(other.serial_uid)
        for port in ports:
            if os.path.realpath(port) in busy:
                continue
            if not self.serial_uid and port_serial(port) in claimed:
                continue
            return port
        return None

    def handle_link_up(self, info: Dict[str, Any]) -> bool:
        """
        The board answered: sets its stream rate, switches and LEDs.

        :param info: The board's info reply
        :return bool: False when a setting was refused
        """
        ms = int(round(self.report_time * 1000))
        if not self.link.request("stream", ms=ms).get("ok"):
            return False
        for name in SWITCHES:
            self.link.send("sw_cfg", sw=name, invert=self.switch_invert[name])
        self.link.send("sw_cfg", debounce_ms=self.debounce_ms)
        if self.led is not None:
            self.led.resend()
        serial = port_serial(self.link.port)
        self.logger.info(f"{self.name}: TN2R connected on {self.link.port} "
                         f"(firmware {info.get('fw')}, board {serial or info.get('uid')})")
        return True

    def handle_link_down(self, reason: str, was_connected: bool) -> None:
        """
        The board went away. Its readings stop; nothing else depends on it being there.

        :param reason: Why the link closed
        :param was_connected: True when the board had been connected
        """
        if was_connected:
            self.disconnects += 1
            self.logger.warning(f"{self.name}: TN2R disconnected ({reason}); its readings stop "
                                f"until it is back")

    def handle_event(self, msg: Dict[str, Any], eventtime: float) -> None:
        """
        Called from the link's fd handler for every event from the board.

        :param msg: The event
        :param eventtime: Reactor time
        """
        ev = msg.get("ev")
        if ev == "adc":
            raw = msg.get("v") or []
            for index, value in enumerate(raw[:len(ADC_INPUTS)]):
                self.values[index] = max(0.0, min(1.0, float(value) / ADC_MAX))
            sw = msg.get("sw") or []
            for index, value in enumerate(sw[:len(SWITCHES)]):
                self.switches[SWITCHES[index]] = int(value)
            self.last_reading = eventtime
            for adc in self.pins:
                value = self.values[adc.index]
                if value is not None:
                    adc.push(eventtime, value)
        elif ev == "sw":
            name = msg.get("sw")
            if name in SWITCHES:
                self.switches[name] = int(msg.get("v", 0))

    # ── commands and status ───────────────────────────────────────────────────

    cmd_AFC_TURTLENECK_STATUS_help = "Shows a TN2R board's link, firmware and readings"
    def cmd_AFC_TURTLENECK_STATUS(self, gcmd: AFCGcmd) -> None:
        """
        Shows whether the TN2R board is connected, its firmware and its latest readings.

        Usage
        -----
        `AFC_TURTLENECK_STATUS NAME=<name>`

        Example
        -----
        ```
        AFC_TURTLENECK_STATUS NAME=TN2R
        ```
        """
        lines = [f"{self.name}: {'connected' if self.link.connected else 'not connected'}"]
        if self.link.connected:
            info = self.link.info
            lines.append(f"  port {self.link.port}, firmware {info.get('fw')}")
        elif self.link.last_error:
            lines.append(f"  {self.link.last_error}")
        readings = ", ".join(f"{names[0]} {value:.3f}"
                             for names, value in zip(ADC_INPUTS, self.values)
                             if value is not None)
        if readings:
            lines.append(f"  {readings}")
        if self.switches:
            lines.append("  " + ", ".join(f"{name} {self.switches.get(name, 0)}"
                                          for name in SWITCHES))
        lines.append(f"  disconnects since start: {self.disconnects}")
        self.logger.info("\n".join(lines))

    cmd_AFC_TURTLENECK_BOOTLOADER_help = "Restarts a TN2R board into its bootloader to flash it"
    def cmd_AFC_TURTLENECK_BOOTLOADER(self, gcmd: AFCGcmd) -> None:
        """
        Restarts the TN2R board into its Katapult bootloader and leaves the port alone for a while
        so Katapult's flashtool can write new firmware. The link looks for the board again after
        HOLD seconds (default 120).

        Usage
        -----
        `AFC_TURTLENECK_BOOTLOADER NAME=<name> [HOLD=<seconds>]`

        Example
        -----
        ```
        AFC_TURTLENECK_BOOTLOADER NAME=TN2R
        ```
        """
        hold = gcmd.get_float('HOLD', 120.0, minval=5.0, maxval=3600.0)
        if not self.link.connected:
            self.logger.error(f"{self.name}: TN2R is not connected")
            return
        reply = self.link.request("bootloader")
        if not reply.get("ok"):
            self.logger.error(f"{self.name}: TN2R refused the bootloader request "
                              f"({reply.get('err')})")
            return
        self.link.close("bootloader requested", notify=False)
        self.reactor.update_timer(self.link.timer, self.reactor.monotonic() + hold)
        self.logger.info(f"{self.name}: TN2R is in its bootloader; flash it within {hold:.0f} s")

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        :param eventtime: Reactor time (unused)
        :return dict: Link state, firmware and the latest readings
        """
        readings = {names[0].lower(): value for names, value in zip(ADC_INPUTS, self.values)}
        return {
            "connected": self.link.connected,
            "port": self.link.port,
            "fw": self.link.info.get("fw") if self.link.connected else None,
            "error": self.link.last_error,
            "values": readings,
            "switches": dict(self.switches),
            "disconnects": self.disconnects,
        }


def load_config_prefix(config):
    return AFCTN2R(config)
