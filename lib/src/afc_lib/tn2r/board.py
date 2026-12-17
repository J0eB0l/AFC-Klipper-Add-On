# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

"""
The TurtleNeck 2 (TN2R) board on its USB firmware: its link, ADC pins and RGB header.
"""

from __future__ import annotations

import glob
import os
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Union

from afc_lib.boxturtle_usb.link import TurtleLink
from afc_lib.boxturtle_usb.protocol import led_hex

if TYPE_CHECKING:
    from extras.AFC_TN2R import AFCTN2R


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
        if (hex_color is None
            or not self.board.link.connected):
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
        if (index < 1
            or index > self.count):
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
        if (isinstance(index, str)
            and "-" in index):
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
