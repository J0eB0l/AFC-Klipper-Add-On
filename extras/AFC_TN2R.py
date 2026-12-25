# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# TurtleNeck 2 buffer board (TN2R) on its own USB firmware (protocol tn2r-1).
#
# The TN2R reads its compensator (PSF) and up to five more compensators (ES1-ES5) on its ADC and
# streams the readings as JSON lines over USB, so it is not a Klipper MCU and unplugging it never
# shuts Klipper down. This section registers a pin chip under its own name with one virtual ADC
# pin per input, so an [AFC_buffer] of `type: FPS_PSF` reads it the same way it read the board as
# an MCU:
#
#   [AFC_TN2R TN2R]
#   serial_port: auto
#
#   [AFC_buffer Turtle_2]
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

import os
import traceback

from configparser import Error as error
from typing import TYPE_CHECKING, Any, Dict, List, Optional

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from afc_lib.utils import AFCGcmd

try: from afc_lib.utils import ERROR_STR
except:
    error_str = f"Error when trying to import afc_lib.utils.ERROR_STR\n{traceback.format_exc()}"
    raise error(error_str)

try:
    from afc_lib.tn2r.board import (
        ADC_INPUTS, SWITCHES, ADC_MAX, LED_ORDERS, LED_MAX, port_serial, adc_index, TN2RLink,
        TN2RAdc, TN2RLed)
except:
    error_str = ERROR_STR.format(import_lib="afc_lib.tn2r", trace=traceback.format_exc())
    raise error(error_str)


class AFCTN2R:
    """
    A TN2R buffer board on USB: the link, the pin chip with its virtual ADC pins, the switches and
    the optional LED stand-in.
    """

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Reads the board's options and sets up its link, pins and LED stand-in.

        :param config: This board's config section
        """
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

    # Pin chip

    def setup_pin(self, pin_type: str, pin_params: Dict[str, Any]) -> TN2RAdc:
        """
        Hands out a virtual ADC pin.

        :param pin_type: Klipper pin type; only "adc" exists on this chip
        :param pin_params: Parsed pin parameters; "pin" is the input name
        :return TN2RAdc: The pin
        """
        pin = pin_params.get("pin", "")
        index = adc_index(pin)
        if (pin_type != "adc"
            or index is None):
            names = ", ".join(names[0] for names in ADC_INPUTS)
            error_string = (f"{self.name} only has ADC pins ({names}); "
                            f"'{pin}' as {pin_type} is not one")
            raise self.printer.config_error(error_string)
        adc = TN2RAdc(self, index)
        self.pins.append(adc)
        return adc

    # Link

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
            if (other.link.fd is not None
                and other.link.port):
                busy.add(os.path.realpath(other.link.port))
            elif other.link.port_cfg != "auto":
                busy.add(os.path.realpath(other.link.port_cfg))
            if other.serial_uid:
                claimed.add(other.serial_uid)
        for port in ports:
            if os.path.realpath(port) in busy:
                continue
            if (not self.serial_uid
                and port_serial(port) in claimed):
                continue
            return port
        return None

    def in_bootloader(self) -> bool:
        """
        Whether the board waits in its bootloader. A TN2R that does is not looked for.

        :return bool: Always False
        """
        return False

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
            for adc in self.pins:
                value = self.values[adc.index]
                if value is not None:
                    adc.push(eventtime, value)
        elif ev == "sw":
            name = msg.get("sw")
            if name in SWITCHES:
                self.switches[name] = int(msg.get("v", 0))

    # Commands and status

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


def load_config_prefix(config: ConfigWrapper) -> AFCTN2R:
    """
    Builds the TN2R board from its config section.

    :param config: The [AFC_TN2R] config section
    :return AFCTN2R: The board
    """
    return AFCTN2R(config)
