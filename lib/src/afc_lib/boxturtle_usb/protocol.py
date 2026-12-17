# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

"""
The BoxTurtle USB firmware's line protocol, ports, firmware files and LED specs.
"""

from __future__ import annotations

import hashlib
import json
import os
import struct
from typing import Any, Dict, List, Optional, Union

PROTO = "boxturtle-1"
PORT_GLOB = "/dev/serial/by-id/usb-AFC_BoxTurtle_*-if00"
PORT_PREFIX = "usb-AFC_BoxTurtle_"
PORT_SUFFIX = "-if00"
# The AFC-Lite's LED headers, RGB1 to RGB4, and the color orders the board drives.
LED_HEADERS = 4
LED_ORDERS = ("GRB", "GRBW", "RGB", "RGBW")
NUM_LANES = 4
# Longest line the board reads, newline included.
LINE_MAX = 255
# Room for any request id when sizing a line before it gets its id.
ID_ROOM = 9999999
# Firmware fault codes that need AFC to act.
ASSIST_FAULTS = ("clog", "not_feeding")
# Driver faults that stop the lane; tmc_open (a motor unplugged) only stops what was running.
TMC_FAULTS = ("tmc_uart", "tmc_ot", "tmc_short", "tmc_reset", "tmc_uv",
              "tmc_unknown", "tmc_open")
# What fw_home reports when the hub keeps reading filament after the lane let go of it.
HUB_STUCK = ("the filament left the lane but the hub still reads filament: "
             "hub stuck or broken piece in hub")
# Firmware updates: Katapult's flashtool writes an image over the board's USB bootloader. An image
# comes with a manifest (<image>.json) naming its version and the protocol it speaks.
FW_FORMAT = "BTFW1"
FW_DEFAULT = "boxturtle/boxturtle.bin"  # in the config folder, where the update page puts it
FLASH_TOOLS = ("~/katapult/scripts/flashtool.py", "~/CanBoot/scripts/flashtool.py")
KATAPULT_GLOB = "/dev/serial/by-id/usb-katapult_*_{serial}-if00"
# Apps start above the 128 KiB bootloader: the reset vector's top half.
FW_APP_REGIONS = (0x0802, 0x0803)


def encode_line(msg: Dict[str, Any]) -> bytes:
    """
    Encodes one request as a JSON line the firmware's parser reads.

    :param msg: Flat dict of str, int, float or bool values
    :return bytes: The line, ending in a newline
    """
    parts = []
    for key, value in msg.items():
        if isinstance(value, bool):
            text = "true" if value else "false"
        elif isinstance(value, int):
            text = str(value)
        elif isinstance(value, float):
            text = f"{value:.3f}"
        else:
            text = json.dumps(str(value))
        parts.append(f'"{key}":{text}')
    return ("{" + ",".join(parts) + "}\n").encode()


def split_fields(cmd: str, fields: Dict[str, Any], keep: tuple = ()) -> list:
    """
    Splits one request's fields over as many lines as it takes to keep each under LINE_MAX.

    :param cmd: Firmware command
    :param fields: Fields to send
    :param keep: Field names every line needs (such as lane)
    :return list: One dict of fields per line
    """
    base = {k: fields[k] for k in keep if k in fields}
    parts = []
    part = dict(base)
    for key, value in fields.items():
        if key in base:
            continue
        trial = dict(part, **{key: value})
        if (len(encode_line({"id": ID_ROOM, "cmd": cmd, **trial})) > LINE_MAX
                and len(part) > len(base)):
            parts.append(part)
            trial = dict(base, **{key: value})
        part = trial
    parts.append(part)
    return parts


def parse_turtle_led(spec: str, counts: Dict[int, int]) -> list:
    """
    Reads a lane's turtle_led: one or more RGB<header>:<first>[-<last>] ranges, comma separated,
    with LEDs counted from 1 on each header.

    :param spec: The option value
    :param counts: LEDs on each header, by header number
    :return list: (header, first, last) for each range
    :raises ValueError: When a range is malformed or past its header's LEDs
    """
    ranges = []
    for part in (p.strip() for p in spec.split(",")):
        head, sep, span = part.upper().partition(":")
        first, _, last = span.partition("-")
        try:
            header = int(head[3:]) if head.startswith("RGB") else 0
            first_led = int(first)
            last_led = int(last) if last else first_led
        except ValueError:
            header = 0
        if (not sep
            or header not in counts
            or not 1 <= first_led <= last_led):
            error_string = (f"turtle_led {part} is not "
                            f"RGB<1-{LED_HEADERS}>:<first>[-<last>]")
            raise ValueError(error_string)
        if last_led > counts[header]:
            error_string = (f"turtle_led {part} is past the {counts[header]} LEDs "
                            f"of rgb{header}_chain_count")
            raise ValueError(error_string)
        ranges.append((header, first_led, last_led))
    return ranges


def port_serial(port: Optional[str]) -> Optional[str]:
    """
    :param port: A /dev/serial/by-id path
    :return str: The board's chip serial from its USB name, or None for any other path
    """
    name = os.path.basename(port or "")
    if not (name.startswith(PORT_PREFIX) and name.endswith(PORT_SUFFIX)):
        return None
    return name[len(PORT_PREFIX):-len(PORT_SUFFIX)] or None


def find_flash_tool() -> Optional[str]:
    """
    :return str: Katapult's flashtool.py, or None when it is not installed
    """
    for path in FLASH_TOOLS:
        full = os.path.expanduser(path)
        if os.path.isfile(full):
            return full
    return None


def read_firmware(path: str) -> tuple:
    """
    Reads a firmware image and its manifest and checks they belong together, speak this AFC's
    protocol and start above the bootloader.

    :param path: The image; its manifest is path + ".json"
    :return tuple: (image bytes, version)
    :raises ValueError: Why the image can't be flashed (OSError when a file can't be read)
    """
    with open(path, "rb") as f:
        image = f.read()
    with open(path + ".json") as f:
        manifest = json.load(f)
    if (not isinstance(manifest, dict)
        or manifest.get("format") != FW_FORMAT):
        error_string = f"{os.path.basename(path)}.json is not a BoxTurtle firmware manifest"
        raise ValueError(error_string)
    if manifest.get("proto") != PROTO:
        error_string = (f"the firmware speaks {manifest.get('proto')} and this AFC speaks "
                        f"{PROTO}; update AFC first")
        raise ValueError(error_string)
    if (manifest.get("len") != len(image)
            or manifest.get("sha256") != hashlib.sha256(image).hexdigest()):
        error_string = f"{os.path.basename(path)} does not match its manifest"
        raise ValueError(error_string)
    if (len(image) < 8
        or struct.unpack_from("<I", image, 4)[0] >> 16 not in FW_APP_REGIONS):
        error_string = f"{os.path.basename(path)} does not start above the bootloader"
        raise ValueError(error_string)
    version = manifest.get("version")
    if (not isinstance(version, str)
        or not version):
        error_string = f"{os.path.basename(path)}.json names no version"
        raise ValueError(error_string)
    return image, version


def board_file(var_file: str) -> str:
    """
    :param var_file: AFC's VarFile setting
    :return str: Where each hot swap slot's board is saved, next to AFC's other saved state
    """
    return os.path.expanduser(f"{var_file}.turtle")


def led_hex(color: Union[str, List[float]]) -> Optional[str]:
    """
    Turns an AFC LED color ("r,g,b,w" string or list, 0..1 each) into the firmware's RRGGBBWW hex.

    :param color: AFC color string or list of floats
    :return str: Hex color, or None if the color can't be read
    """
    try:
        if isinstance(color, str):
            values = [float(v) for v in color.split(",")]
        else:
            values = [float(v) for v in color]
    except (TypeError, ValueError):
        return None
    values = (values + [0.0, 0.0, 0.0, 0.0])[:4]
    return "".join(f"{max(0, min(255, int(round(v * 255)))):02X}" for v in values)
