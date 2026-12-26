# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The host side of the BridgeBox link: the newline-JSON protocol to the bridge
# board over USB or TCP (WiFi), its ports, the link key, and the shared bridge
# registry the Bambu units and the BridgeBox chain use.

from __future__ import annotations
import glob
import hashlib
import hmac
import json
import logging
import logging.handlers
import os
import queue
import re
import traceback
import socket
import threading
import chelper

import time
from collections import deque
from typing import Any, Callable, Deque, Dict, List, Optional, Set, Tuple

WRITE_PACE_DEPTH = 8
WRITE_PACE_S = 0.02

CONNECT_GRACE_S = 2.0

SILENCE_LOG_S = 2.5

#: How long after one of its reports the bridge still counts as heard, in seconds. It sends one
#: every 0.1s while a unit moves, and at least one a second.
HEARD_GAP_S = 0.7


def _queued_cmd_name(data: bytes) -> str:
    """
    The `cmd` of a queued write, for a log line.

    :param data: the queued line
    :return str: the command name
    """
    return str(json.loads(data)["cmd"])


def parse_bridge_line(line: str) -> Optional[dict]:
    """
    Parse one line from the bridge as a JSON object.

    :param line: the raw line
    :return Optional[dict]: the object, or None for a blank line, bad JSON or a non-object
    """
    line = line.strip()
    if not line:
        return None
    try:
        obj = json.loads(line)
    except (ValueError, TypeError):
        return None
    return obj if isinstance(obj, dict) else None


def routine_info(logger: Any, message: str) -> None:
    """
    Log a routine message: to the console when debug printing is on, to the log only otherwise.

    :param logger: the AFC logger
    :param message: the text
    """
    if logger.print_debug_console:
        logger.info(message)
    else:
        logger.debug(message)


class FaultGuard:
    """
    Runs the parts of a timer or an event handler, where a fault would stop Klipper, so that the
    fault of one is logged and the others still run.
    """

    name: str
    logger: Any
    #: Part -> the last fault logged for it.
    _faults: Dict[str, str]

    def _guarded(self, what: str, step: Callable[..., Any], *args: Any) -> Any:
        """
        Run a step whose fault must not stop the ones after it, and log the fault.

        :param what: the step, for the log
        :param step: what to call
        :param args: its arguments
        :return Any: what it returned, None after a fault
        """
        try:
            return step(*args)
        except Exception as e:
            self._log_fault(what, e)
            return None

    def _log_fault(self, what: str, error: Exception) -> None:
        """
        Log a fault with its traceback, once while it stays the same.

        :param what: the step it happened in
        :param error: the exception being handled
        """
        msg = f"{self.name}: {what} failed ({type(error).__name__}: {error})"
        if self._faults.get(what) == msg:
            return
        self._faults[what] = msg
        self.logger.warning(msg)
        self.logger.debug(msg, traceback=traceback.format_exc())


#: A number as an AMS prints it.
_NUM = r"[0-9]+\.?[0-9]*"

_BLDC_I_RE = re.compile(rf"bldc_i:({_NUM})A")

_CHMB_AD_RE = re.compile(rf"\[AMS_CHMB\].*?\bad:(\d+)(?:\s*,\s*({_NUM}))?")

_CHMB_STATE_RE = re.compile(
    r"\[AMS_CHMB\]s:(\d+)(?:,\d+)?\s*[|,]\s*"
    r"rf:(\d+)(?:,\d+)?\s*[|,]\s*"
    r"(?:cd:\d+\s*[|,]\s*)?"
    rf"vt:({_NUM})(?:\s*,\s*\d+)?"
    r"(?:.*?\bhts?:(\d+)\s*,)?")
_MOTION_FINISH_RE = re.compile(r"\b(?:(?:feed|pull|preload)\s+finish|pull\s+suc+ess"
                               r"|feed\s+to\s+(?:normal|dw\s+ok))\b", re.IGNORECASE)

_STATE_SWITCH_DONE_RE = re.compile(r"state_switch\s+finish\s*,\s*\w+\s*,\s*err_code:0x00\b",
                                   re.IGNORECASE)

TRAY_NONE = 255

#: How many narration lines are kept for a later report.
NARRATION_KEPT = 24

_TRAY_NOW_RE = re.compile(r"tray_now:(\d+)")

_BUFF_POS_RE = re.compile(r"buff_pos:(-?[0-9]+\.[0-9]+)")

_BUFF_REFILL_RE = re.compile(rf"BUFF,\s*pos:(-?{_NUM})\s*->\s*(-?{_NUM})"
                             r"(?:[^\n]*?det:(\d+)\s*mm)?", re.IGNORECASE)

_CLEAN_FINISH_RE = re.compile(r"\b(?:feed|pull|preload)\s+finish\s*(?:,|$)", re.IGNORECASE)

FINISH_ARRIVAL_TOLERANCE_MM = 100.0

_ODOM_RESET_RE = re.compile(r"odom\s+reset\s+tray\s*\d+", re.IGNORECASE)
_ERR_CODE_RE = re.compile(r"err_code:\s*(0x[0-9A-Fa-f]+|\d+)\s*->\s*(0x[0-9A-Fa-f]+|\d+)")

_ODOM_NO_TRAY_RE = re.compile(r"odom\s+tray_id\s+error\s*255", re.IGNORECASE)


_LEN_DET_M_RE = re.compile(r"len_det:([0-9]+\.[0-9]+)\s*m\b")

_ASSIST_DONE_RE = re.compile(r"assist finish\s*-?\d*")

_TUBE_LEN_MM_RE = re.compile(r"tube_len:(\d+)\s*mm")
_TUBE_LEN_M_RE = re.compile(r"tube_len:([0-9]+\.[0-9]+)\s*m\b")
_DW_LEN_M_RE = re.compile(r"dw_len:([0-9]+\.[0-9]+)\s*m\b")


_DRY_REFUSED_RE = re.compile(r"\[AMS_CHMB\]\s*err,\s*([^\[\r\n]{1,60})")


_CAP_MEASURE_RE = re.compile(
    r"odom\s+"
    r"(?:load\s+from\s+flash\s+(\d+)\s*,\s*"
    rf"|C:({_NUM})\s*,\s*)?"
    rf"R:({_NUM})\s*,\s*"
    r"P:(\d+)\s*%?",
    re.IGNORECASE)

_CAP_MEASURE_ALT_RE = re.compile(
    r"odom\s+r(\d+)\s*,\s*"
    rf"dt{_NUM}\s*,\s*"
    rf"R({_NUM})\s*,\s*"
    r"(\d+)\s*%",
    re.IGNORECASE)

_CAP_SAVE_RE = re.compile(rf"odom\s+save\s+tray:(\d+)\s*,\s*R:({_NUM})", re.IGNORECASE)

#: What a unit says at the end of a scan: an AMS 1 only once it has measured, an AMS 2 and an AMS
#: HT always.
_SCAN_END_RE = re.compile(
    r"odom\s+calib\s+succ?ess|\bcali\s+end\b|Calibration\s+rst:(\d+)", re.IGNORECASE)

_DRY_CFG_RE = re.compile(r"\[AMS_CHMB\]\s*rotate:(\d+),\s*(\d+),\s*pw_lim:(\d+),"
                         r"\s*cool_down:\d+,\s*(\d+),\s*dur:(\d+),\s*tmpr:(\d+)")

_STEP_SEP = r"STEP\d*\s*[,:]\s*"


def _STEP(tail: str) -> "re.Pattern[str]":
    """
    Compile a pattern for an AMS `STEP` narration line.

    :param tail: the pattern for the text after the step label
    :return re.Pattern[str]: the case-insensitive pattern
    """
    return re.compile(r"\[AMS_[A-Z_]+\]\s*" + _STEP_SEP + tail, re.IGNORECASE)


_AMS_HUMAN = (
    (re.compile(r"\[AMS_CHMB\]\s*err,\s*ams-ht shell open", re.IGNORECASE),
     lambda m: ("AMS HT lid is open -- drying continues, but the chamber "
                "cannot hold temperature until the shell is closed.")),
    (_DRY_REFUSED_RE,
     lambda m: (f"AMS refused the drying command: {m.group(1).strip()}. "
                f"An AMS will not dry with filament out in the hub -- reel "
                f"the lane back to its bay first (LANE_UNLOAD).")),
    (re.compile(r"\[AMS_CHMB\]ignore[^,]*,\s*ams_state:(\d+)"),
     lambda m: (f"AMS refused the drying command -- it was busy "
                f"(state {m.group(1)}). Wait for it to settle and try again.")),
    (re.compile(r"\[AMS_CHMB\]set state CTC_STATE_SELF_CHECK.*?ref:(\d+)"),
     lambda m: f"AMS drying: self-check started, target {m.group(1)}C",
     True),
    (re.compile(r"\[AMS_CHMB\]set state CTC_STATE_HEATING"),
     lambda m: "AMS drying: self-check passed, now heating",
     True),
    (re.compile(r"\[AMS_CHMB\]set state CTC_STATE_OFF"),
     lambda m: "AMS drying: heater off",
     True),
    (re.compile(r"\[AMS_SWITCH\]new tube_len:(\d+) mm.*?err:(-?\d+) mm"),
     lambda m: (f"AMS measured the PTFE path at {m.group(1)}mm "
                f"(+/-{m.group(2)}mm)"),
     True),
    (_STEP("card auth success"),
     lambda m: "AMS: tag authenticated",
     True),
    (_STEP("auth card successful"),
     lambda m: "AMS: tag authenticated",
     True),
    (_STEP("first detected"),
     lambda m: "AMS: spool detected",
     True),
    (_STEP(r"select card fail, err (\d+)"),
     lambda m: f"AMS could not read the spool tag (err {m.group(1)})",
     True),
    (_STEP(r"odom calib succ?ess(?:\s+exit\s+(\d+))?"),
     lambda m: "AMS finished measuring the spool",
     True),
    (re.compile(r"\[RF\]\s*tray(\d+): info write to flash"),
     lambda m: (f"AMS: tag for bay {int(m.group(1)) + 1} cached in the unit's "
                f"flash (a later read returns it even after a swap)"),
     True),
    (re.compile(r"preload\s+finish", re.IGNORECASE),
     lambda m: "AMS staged the spool at its feeder",
     True),
    (re.compile(rf"odom\s+C:{_NUM}\s*,\s*R:({_NUM})\s*,\s*P:(\d+)%"),
     lambda m: (f"AMS measured the spool: about {m.group(2)}% left "
                f"(spool radius {float(m.group(1)) * 1000:.0f} mm)"),
     True),
    (re.compile(r"odom\s+load\s+from\s+flash\s*(\d+)\s*,\s*"
                rf"R:{_NUM}\s*,\s*P:(\d+)"),
     lambda m: (f"AMS: bay {int(m.group(1)) + 1} remembers about "
                f"{m.group(2)}% left from its last measurement"),
     True),
    (re.compile(r"odom\s+save\s+tray:(\d+)"),
     lambda m: f"AMS stored a new measurement for bay {int(m.group(1)) + 1}",
     True),
    (re.compile(r"feed\s+finish\s+-?\d+\s*,\s*stall\s*,\s*"
                rf"len_det:({_NUM})\s*m\s*,\s*tube_len:({_NUM})\s*m"),
     lambda m: (f"AMS: the filament STALLED after {float(m.group(1)):.2f} m "
                f"of a {float(m.group(2)):.2f} m path -- check for a jam "
                f"between the bay and the toolhead")),
    (re.compile(r"err_code:0x00\s*->\s*0x16\b"), None),
    (re.compile(r"err_code:0x16\s*->\s*0x0+\b"), None),
    (re.compile(r"err_code:0x00\s*->\s*0x17\b"), None),
    (re.compile(r"err_code:0x17\s*->\s*0x0+\b"), None),
    (re.compile(r"err_code:0x00\s*->\s*0x80\b"), None),
    (re.compile(r"err_code:0x80\s*->\s*0x0+\b"), None),
    (re.compile(r"err_code:0x00\s*->\s*0x([0-9A-Fa-f]+)"),
     lambda m: f"AMS raised error 0x{m.group(1).upper()}",
     "routine"),
    (re.compile(r"err_code:0x[0-9A-Fa-f]+\s*->\s*0x0+\b"),
     lambda m: "AMS cleared its error",
     "routine"),
    (re.compile(r"tray\s+(\d+)\s+out\s*,\s*clear\s+magic_num"),
     lambda m: f"AMS: bay {int(m.group(1)) + 1} is now empty",
     True),
    (re.compile(r"ams\s+pmsm\s+cali\s+finish", re.IGNORECASE),
     lambda m: "AMS finished its power-up self-check",
     True),
    (re.compile(r"pmsm\s+self\s+check\s+good", re.IGNORECASE),
     lambda m: "AMS motor self-check passed",
     True),
    (_STEP("second detected"),
     lambda m: "AMS: spool turned a full revolution (measuring)",
     True),
    (_STEP(r"odom calib\s*,\s*tray (\d+)"),
     lambda m: f"AMS started measuring bay {int(m.group(1)) + 1}",
     True),
    (_STEP(r"cali end"),
     lambda m: "AMS finished its measuring cycle",
     True),
    (_STEP(r"Calibration rst:(\d+)"),
     lambda m: f"AMS finished measuring (result {m.group(1)})",
     True),
    (_STEP(r"auth fail:-?(\d+)"),
     lambda m: ("AMS could not authenticate the tag -- third-party spool, "
                "or the tag is unreadable"),
     True),
    (re.compile(r"\[RF\]\s*tray(\d+): info same as last read"),
     lambda m: (f"AMS: bay {int(m.group(1)) + 1} holds the same spool as "
                f"before"),
     True),
    (_STEP(r"odom invalid tray (\d+)"),
     lambda m: (f"AMS: bay {int(m.group(1)) + 1} has no stored measurement "
                f"yet"),
     True),
    (_STEP(r"odom load tray (\d+) info invailed"),
     lambda m: f"AMS: bay {int(m.group(1)) + 1} has no stored measurement yet",
     True),
    (_STEP(r"odom tray_id error (\d+)"),
     lambda m: ("AMS: asked to move with NO TRAY SELECTED -- the unit "
                "rejected the command"),
     True),
    (re.compile(r"\[AMS_LED\]\s*TIMEOUT error (\d+)"),
     lambda m: "AMS: TIMEOUT -- the unit gave up on the move"),
    (re.compile(r"\bfeed tray:(\d+)\s*,"),
     lambda m: f"AMS: feeding from bay {int(m.group(1)) + 1}",
     True),
    (re.compile(rf"assist finish stall!\s*pos:(-?{_NUM})->(-?{_NUM})"),
     lambda m: (f"AMS stopped its assist (buffer {m.group(1)} -> "
                f"{m.group(2)})"),
     True),
    (re.compile(rf"feed to dw ok\s*,\s*len_det:({_NUM})\s*m"),
     lambda m: f"AMS: filament reached the hub after {float(m.group(1)):.2f} m",
     True),
    (re.compile(rf"feed finish\s*,\s*buff_pos:{_NUM}\s*,\s*bldc_i:{_NUM}A"
                rf"\s*,\s*t:({_NUM})s"),
     lambda m: f"AMS finished feeding ({float(m.group(1)):.1f} s)",
     True),
    (re.compile(r"new tube_len:(\d+)\s*mm"),
     lambda m: f"AMS learned the bay-to-hub path length: {m.group(1)} mm",
     True),
    (re.compile(r"preload start", re.IGNORECASE),
     lambda m: "AMS is staging the spool at its feeder",
     True),
    (re.compile(r"\[AMS_ADA\]\s*init", re.IGNORECASE),
     lambda m: "AMS powered up (any follower state it held is gone)",
     True),
)

_RFID_FOREIGN_TAG_RE = re.compile(
    r"auth fail\s*:?\s*-?\d+",
    re.IGNORECASE)

_AMS_GAVE_UP_RE = re.compile(r"state_switch\s+finish\s*,\s*fail\b", re.IGNORECASE)

_AMS_NO_TRAY_RE = _STEP(r"odom tray_id error (\d+)")

_AMS_TRAY_SW_RE = re.compile(
    r"\[AMS_TRAY\]\s*tray\[(\d+)\]\s*sw_sta\s*update\s*,\s*(\d+)\s*->\s*(\d+)")

_DBG_AMSTIME_RE = re.compile(r"\[DBG\]\s*ams time\b[^\[]*")

_FW_DIAG_RE = re.compile(r"^\s*\[(?:HT-MEAS|BB-GATE|CAP)\]")

#: What a unit says when a move of its went wrong.
_FAULT_SIGNS = ("stall", "finish -1", "timeout error", "state:6", "en:0,mode:7")

_ACK_ROUTINE = frozenset(("assist", "select", "stop"))

# Scan and measure commands: what we send and every answer is written to AFC.log in full.
_SCAN_CMDS = frozenset(("capscan", "cali", "scan", "reid"))

#: Answers that only say that the bridge took a command.
_ECHOES = frozenset(("armms", "bind", "ht0fhold", "htuid", "prime", "rcspan", "rehome", "relink",
                     "serial"))

_UNSET = object()

try:                                        # pragma: no cover
    from serial import SerialTimeoutException as _SerialTimeout
except Exception:                           # pragma: no cover
    class _SerialTimeout(Exception):
        pass


def split_tcp_key(raw: Optional[str]) -> Tuple[Optional[str], bool]:
    """
    Split a `tcp_key` option into the key and its `-store` flag.

    :param raw: the option's text
    :return Tuple[Optional[str], bool]: the key or None, and True when it ended with `-store`
    """
    if not raw:
        return None, False
    parts = raw.split()
    store = (bool(parts)
             and parts[-1] == "-store")
    if store:
        parts = parts[:-1]
    return (" ".join(parts) or None), store


class LinkKeyError(OSError):
    pass


class TcpPort:
    DEFAULT_PORT = 8888

    @staticmethod
    def parse(spec: str) -> Tuple[str, int]:
        """
        Split a bridge address into host and port. A scheme, a trailing slash and a bracketed IPv6
        host are accepted.

        :param spec: the address, such as `tcp://host:port`
        :return Tuple[str, int]: the host and the port, `DEFAULT_PORT` when none is given
        """
        raw = str(spec or "").strip()
        if "://" in raw:
            raw = raw.split("://", 1)[1]
        raw = raw.rstrip("/")
        if raw.startswith("["):
            host, _, tail = raw[1:].partition("]")
            port = tail.lstrip(":")
        elif raw.count(":") > 1:
            host, port = raw, ""
        else:
            host, _, port = raw.partition(":")
        host = host.strip()
        if not host:
            error_str = f"no host in bridge address {spec!r}"
            raise ValueError(error_str)
        try:
            return host, int(port) if port else TcpPort.DEFAULT_PORT
        except ValueError:
            error_str = f"bad port in bridge address {spec!r}"
            raise ValueError(error_str)

    def __init__(self, host: str, port: int, timeout: float = 0.1, write_timeout: float = 0.5,
                 connect_timeout: float = 3.0, key: Optional[str] = None) -> None:
        """
        Connect to a BridgeBox over TCP with keepalive on, and answer its link key challenge.

        :param host: the board's host
        :param port: the board's TCP port
        :param timeout: seconds a read waits
        :param write_timeout: seconds a write may take at most
        :param connect_timeout: seconds to connect and authenticate
        :param key: the link key, or None when none is configured
        """
        self._sock = socket.create_connection((host, int(port)), timeout=connect_timeout)
        self._timeout = float(timeout)
        self._pushback = b""
        self._sock.settimeout(timeout)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        for opt, value in ((socket.TCP_NODELAY, 1), (socket.TCP_KEEPIDLE, 20),
                           (socket.TCP_KEEPINTVL, 5), (socket.TCP_KEEPCNT, 3)):
            self._sock.setsockopt(socket.IPPROTO_TCP, opt, value)
        self._write_timeout = float(write_timeout)
        self.name = f"tcp://{host}:{int(port)}"
        self.challenged = False
        self._authenticate(key, connect_timeout)

    def _authenticate(self, key: Optional[str], timeout: float) -> None:
        """
        Answer the bridge's link key challenge, when it sends one. A first line that is not a
        challenge is kept for the reader. Raises `LinkKeyError` when a key is wanted and none is
        set, or when the bridge rejects it.

        :param key: the link key, or None
        :param timeout: seconds to wait, at least 2
        """
        deadline = time.monotonic() + max(float(timeout), 2.0)
        buf = b""
        self._sock.settimeout(0.2)
        try:
            while (time.monotonic() < deadline
                   and b"\n" not in buf):
                try:
                    chunk = self._sock.recv(256)
                except (socket.timeout, TimeoutError):
                    if not key:
                        return
                    continue
                if not chunk:
                    error_str = f"{self.name}: closed during authentication"
                    raise OSError(error_str)
                buf += chunk
            if b"\n" not in buf:
                return
            line = buf.split(b"\n", 1)[0].decode("utf-8", "replace")
            if ('"auth"' not in line
                or '"nonce"' not in line):
                self._pushback = buf
                return
            if not key:
                error_str = (f"{self.name}: the BridgeBox asked for a link key and none is "
                             f"configured -- set tcp_key to match the board")
                raise LinkKeyError(error_str)
            self.challenged = True
            nonce = bytes.fromhex(json.loads(line)["nonce"])
            mac = hmac.new(key.encode(), nonce, hashlib.sha512).digest()[:32]
            self._sock.sendall(f'{{"cmd":"auth","mac":"{mac.hex()}"}}\n'.encode())
            reply = buf.split(b"\n", 1)[1]
            while (time.monotonic() < deadline
                   and b"\n" not in reply):
                try:
                    chunk = self._sock.recv(256)
                except (socket.timeout, TimeoutError):
                    continue
                if not chunk:
                    error_str = f"{self.name}: closed during authentication"
                    raise OSError(error_str)
                reply += chunk
            rl = reply.split(b"\n", 1)[0].decode("utf-8", "replace")
            if '"ok":1' not in rl.replace(" ", ""):
                error_str = f"{self.name}: the BridgeBox rejected the link key"
                raise LinkKeyError(error_str)
        finally:
            self._sock.settimeout(self._timeout)

    def read(self, size: int = 1) -> bytes:
        """
        Read from the socket the way a serial port reads: nothing on a timeout.

        :param size: bytes to read at most
        :return bytes: the data, empty when nothing arrived in time
        """
        if self._pushback:
            data, self._pushback = self._pushback[:size], self._pushback[size:]
            return data
        try:
            data = self._sock.recv(size)
        except (socket.timeout, TimeoutError, BlockingIOError):
            return b""
        if not data:
            error_str = f"{self.name}: the BridgeBox closed the connection"
            raise OSError(error_str)
        return data

    def write(self, data: bytes) -> int:
        """
        Send all of the data, the way a serial port writes, within the write timeout.

        :param data: the bytes
        :return int: the number of bytes sent
        """
        view = memoryview(data)
        deadline = time.monotonic() + self._write_timeout
        while view:
            if time.monotonic() >= deadline:
                error_str = f"{self.name}: Write timeout"
                raise _SerialTimeout(error_str)
            try:
                sent = self._sock.send(view)
            except (socket.timeout, TimeoutError, BlockingIOError):
                continue
            if not sent:
                error_str = f"{self.name}: the BridgeBox closed the connection"
                raise OSError(error_str)
            view = view[sent:]
        return len(data)

    def close(self) -> None:
        """
        Close the socket.
        """
        self._sock.close()


BB_RAW_WRITE_TIMEOUT = 5.0


_BRIDGES: Dict[str, "BambuBridge"] = {}

_WIFI_LINKS: Dict[str, "WifiLink"] = {}

_WIFI_LINK_UP = 3

_BOARD_LEDS: Dict[str, "BoardLed"] = {}

_AUTO_FINDERS: Dict[str, Callable[[bool], Optional[str]]] = {}

BRIDGE_USB_GLOBS = (
    "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_*-if00",
    "/dev/serial/by-id/usb-Raspberry_Pi_Pico_*-if00",
)

PROBE_READS = 15

PROBE_ASK_EVERY = 5


def usb_port(spec: str) -> str:
    """
    Resolve a serial port spec, running its auto-finder when it has one. Raises `OSError` when an
    auto port finds no BridgeBox yet.

    :param spec: the configured port, or the key of an auto-finder
    :return str: the port's path
    """
    finder = _AUTO_FINDERS.get(spec)
    if finder is None:
        return spec
    path = finder(threading.current_thread() is not threading.main_thread())
    if path is None:
        error_str = "no BridgeBox found on USB yet (serial_port: auto)"
        raise OSError(error_str)
    return path


def bridge_candidates() -> List[str]:
    """
    The USB ports that may hold a BridgeBox, by their by-id names.

    :return List[str]: the matching paths, sorted
    """
    return sorted(p for pattern in BRIDGE_USB_GLOBS
                  for p in glob.glob(pattern))


def ask_bridge(path: str, ask: bytes, wanted: Callable[[dict], bool]) -> Optional[dict]:
    """
    Open a USB port, send it a line and read its answer.

    :param path: the port
    :param ask: the line, sent again while no answer comes
    :param wanted: whether a line the port sent is the answer
    :return Optional[dict]: the answer, or None
    """
    try:
        import serial
        with serial.Serial(path, 115200, timeout=0.1, write_timeout=0.5) as port:
            port.reset_input_buffer()
            buf = b""
            for i in range(PROBE_READS):
                if i % PROBE_ASK_EVERY == 0:
                    port.write(ask)
                *lines, buf = (buf + port.read(4096)).split(b"\n")
                for raw in lines:
                    obj = parse_bridge_line(raw.decode("utf-8", "replace"))
                    if (obj is not None
                        and wanted(obj)):
                        return obj
    except Exception:
        # Another program has it, or it is no serial port.
        return None
    return None


def probe_bridge(path: str) -> Optional[dict]:
    """
    Ask a USB port whether a BridgeBox is on it.

    :param path: the port
    :return Optional[dict]: the board's `info` answer, or None when no BridgeBox answered
    """
    return ask_bridge(path, b'\n{"cmd":"info"}\n',
                      lambda obj: (obj.get("evt") == "info"
                                   and obj.get("proto") == "bambubus-1"))


def store_link_key(path: str, key: str) -> bool:
    """
    Give the BridgeBox on a USB port a link key. It checks its next WiFi connection against it.

    :param path: the board's port
    :param key: the link key
    :return bool: whether the board stored it
    """
    ask = ("\n" + json.dumps({"cmd": "linkkey", "key": key}) + "\n").encode()
    reply = ask_bridge(path, ask, lambda obj: obj.get("evt") == "linkkey")
    return (reply is not None
            and reply.get("saved") in (0, 1))


class WifiLink:
    RETRY_S = 60.0

    def __init__(self, key: str, save: Callable[[str], None], label: str,
                 usb_path: Optional[str] = None, addr: Optional[str] = None,
                 ssid: Optional[str] = None, password: str = "",
                 give_key: Optional[Callable[[str, str], bool]] = None) -> None:
        """
        A chain's link to a BridgeBox that Klipper keys itself.

        :param key: the link key
        :param save: saves the address the board reported
        :param label: the chain's name, for messages
        :param usb_path: the board's USB port, or None for a chain on a tcp:// port
        :param addr: the board's `tcp://host:port`, when known
        :param ssid: a network to give the board over USB
        :param password: that network's password
        :param give_key: gives the board at a host a link key over USB, for a chain on a tcp://
                         port; returns whether the board stored it
        """
        self.key = key
        self._give_key = give_key
        self._key_given = False
        self._save = save
        self.label = label
        self.usb_path = usb_path
        self.addr = addr
        self.ssid = ssid
        self._password = password
        self._creds_sent = False
        self.on_wifi = False
        self._bridge: Optional["BambuBridge"] = None
        self._usb_open: Optional[Callable[[], Any]] = None
        self._failed_addr: Optional[str] = None
        self._retry_at = 0.0
        self._pending: Optional[Tuple[str, str]] = None
        self._said: Optional[str] = None

    def attach(self, bridge: "BambuBridge", usb_open: Callable[[], Any]) -> None:
        """
        Tie the link to its bridge.

        :param bridge: the bridge the link serves
        :param usb_open: opens the board's USB port
        """
        self._bridge = bridge
        self._usb_open = usb_open

    def forget(self, key: str) -> None:
        """
        Start over with a new link key. A board with a USB port also loses its learned address.

        :param key: the new link key
        """
        self.key = key
        if self.usb_path:
            self.addr = None
        self._failed_addr = None
        self._retry_at = 0.0
        self._pending = None
        self._said = None
        self._creds_sent = False
        self._key_given = False

    def _say(self, state: str, message: str, warning: bool = False, console: bool = True,
             routine: bool = False) -> None:
        """
        Log a link message once per state, so a repeat of the same state stays quiet.

        :param state: the state the message is for
        :param message: the text
        :param warning: log it as a warning
        :param console: False logs it to the debug log only
        :param routine: log it as a routine message
        """
        if (state == self._said
            or self._bridge is None):
            return
        self._said = state
        if not console:
            self._bridge.logger.debug(f"{self.label}: {message}")
            return
        if routine:
            routine_info(self._bridge.logger, f"{self.label}: {message}")
            return
        logger = self._bridge.logger
        (logger.warning if warning else logger.info)(f"{self.label}: {message}")

    def open(self) -> Any:
        """
        Open the bridge's port: TCP when the address is known and either USB is not plugged in or
        the retry wait has passed, USB otherwise.

        :return Any: the open port
        """
        usb_in = (bool(self.usb_path)
                  and os.path.exists(self.usb_path))
        if (self.addr
            and (not usb_in
                 or time.monotonic() >= self._retry_at)):
            host, port = TcpPort.parse(self.addr)
            try:
                link = TcpPort(host, port, timeout=0.1, write_timeout=0.5, key=self.key)
            except Exception as e:
                self._tcp_failed(e, usb_in)
                if not usb_in:
                    raise
            else:
                self.on_wifi = True
                self._failed_addr = None
                self._key_given = False
                self._say("wifi", f"BridgeBox connected over WiFi at {self.addr}", routine=True)
                return link
        elif (not self.addr
              and not usb_in
              and self.usb_path not in _AUTO_FINDERS):
            self._say("no-addr", "connection: wifi needs the BridgeBox on "
                      "this printer's USB once, to learn its WiFi address", warning=True)
        self.on_wifi = False
        return self._usb_open()

    def _tcp_failed(self, error: Exception, usb_in: bool) -> None:
        """
        Note a failed TCP connection, wait `RETRY_S` before trying again, and say why it failed.

        :param error: the connection error
        :param usb_in: whether the board's USB port is present
        """
        self._failed_addr = self.addr
        self._retry_at = time.monotonic() + self.RETRY_S
        if (isinstance(error, LinkKeyError)
            and usb_in):
            if not self._key_given:
                # The board's next info frame moves the link back, with this printer's key.
                self._key_given = True
                self._failed_addr = None
            self._say("key", f"the BridgeBox at {self.addr} holds another "
                      f"printer's link key; staying on USB, which "
                      f"gives it this printer's key", warning=True)
        elif isinstance(error, LinkKeyError):
            self._key_refused()
        elif (self._bridge is not None
              and self._bridge.restarting()):
            self._say("restart", f"no answer at {self.addr} yet ({error}), the BridgeBox is "
                      f"still starting", console=False)
        elif usb_in:
            self._say("usb", f"can't reach the BridgeBox on WiFi at "
                      f"{self.addr} ({error}); staying on USB", warning=True)
        else:
            self._say("down", f"can't reach the BridgeBox at {self.addr} "
                      f"({error}). If it is new, finish its WiFi "
                      f"setup from its bb-bridge hotspot; Klipper keeps trying.", warning=True)

    def _key_refused(self) -> None:
        """
        The board refused this printer's link key and its cable is not in. A chain on a tcp://
        port never opens USB for its link, so its board is given the key over USB here when it is
        on this printer's USB, once until a connection succeeds. Ports are opened off the main
        thread only.
        """
        if (self.usb_path is None
            and self._give_key is not None):
            if threading.current_thread() is threading.main_thread():
                return
            if (not self._key_given
                and self._give_key(TcpPort.parse(str(self.addr))[0], self.key)):
                self._key_given = True
                self._say("rekeyed", f"the BridgeBox at {self.addr} held another printer's "
                          f"link key. It is on this printer's USB, so it now has this "
                          f"printer's key.")
                return
        self._say("key", f"the BridgeBox at {self.addr} holds another "
                  f"printer's link key. Plug it into this "
                  f"printer's USB to give it this printer's key, "
                  f"or run AFC_BRIDGEBOX_RESET_WIFI on the printer "
                  f"that set it up.", warning=True)

    def on_connect(self, port: Any) -> None:
        """
        On a new WiFi connection the board did not challenge, give it this printer's link key.

        :param port: the port just opened
        """
        self._pending = None
        if (self.on_wifi
            and self._bridge is not None
            and not port.challenged):
            self._pending = ("claim", str(self.addr))
            self._bridge.send({"cmd": "linkkey", "key": self.key})

    def on_frame(self, obj: dict) -> None:
        """
        Handle a link frame from the bridge.

        :param obj: the `info`, `wifi` or `linkkey` frame
        """
        if obj.get("evt") == "linkkey":
            self._key_stored(obj)
        elif obj.get("cleared") == 1:
            self._cleared(obj)
        elif (not self.on_wifi
              and self.usb_path):
            self._usb_wifi_state(obj)

    def _cleared(self, obj: dict) -> None:
        """
        Handle the board clearing its WiFi and key from its BOOT button: forget the address and say
        what to do next.

        :param obj: the frame reporting the clear
        """
        if (obj.get("by") != "button"
            or self._bridge is None
            or self._said == "cleared"):
            return
        usb_in = (bool(self.usb_path)
                  and os.path.exists(self.usb_path))
        addr = self.addr
        self.forget(self.key)
        if usb_in:
            if addr:
                self._bridge.reactor.register_async_callback(lambda et: self._save(""))
            self._say("cleared", "the BridgeBox's BOOT button cleared its "
                      "WiFi and key; the link is on USB until its WiFi is set up again")
        else:
            self.addr = addr
            self._say("cleared", "the BridgeBox's BOOT button cleared its "
                      "WiFi and key. Set it up again from its "
                      "bb-bridge hotspot; Klipper keeps trying to reach it.", warning=True)
        if self.on_wifi:
            self._bridge._drop_port()

    def _usb_wifi_state(self, obj: dict) -> None:
        """
        Follow the board's WiFi state while the link is on USB: send it the configured network, say
        what setup it needs, and move the link to WiFi once the board has an address.

        :param obj: the `info` or `wifi` frame
        """
        is_info = obj.get("evt") == "info"
        if (is_info
            and obj.get("link") != "wifi"):
            self._say("no-radio", "this BridgeBox's firmware has no WiFi, so "
                      "it stays on USB", warning=True)
            return
        if (not is_info
            and "saved" in obj):
            saved = obj.get("saved")
            if (isinstance(saved, int)
                and saved < 0):
                self._say("creds-failed", f"the BridgeBox did not store the "
                          f"WiFi network ({obj})", warning=True)
            return
        if (is_info
            and self._send_creds(obj)):
            return
        up = obj.get("wlink") if is_info else obj.get("link")
        ip = str(obj.get("ip") or "0.0.0.0")
        if (up != _WIFI_LINK_UP
            or ip == "0.0.0.0"
            or obj.get("portal")):
            if (self._creds_sent
                and obj.get("portal")):
                self._say("join-failed", f"the BridgeBox could not join "
                          f"{self.ssid}. Check wifi_ssid and wifi_password, then "
                          f"FIRMWARE_RESTART, or set it up "
                          f"from its bb-bridge hotspot.", warning=True)
            elif (obj.get("portal")
                  or (is_info
                      and not obj.get("ssid"))):
                self._say("setup", "the BridgeBox isn't on your WiFi yet. "
                          "Join its bb-bridge hotspot from a phone "
                          "and choose your network; it moves to "
                          "WiFi by itself and stays on USB until then.")
            return
        addr = f"tcp://{ip}:{TcpPort.DEFAULT_PORT}"
        if (is_info
            and addr == self._failed_addr
            and time.monotonic() < self._retry_at):
            return
        if (self._pending == ("move", addr)
            or self._bridge is None):
            return
        self._pending = ("move", addr)
        self._bridge.send({"cmd": "linkkey", "key": self.key})

    def _send_creds(self, obj: dict) -> bool:
        """
        Give the board the configured WiFi network once, unless it is already on it.

        :param obj: the board's `info` frame
        :return bool: True when the network was sent
        """
        if (not self.ssid
            or self._creds_sent
            or self._bridge is None):
            return False
        if (obj.get("ssid") == self.ssid
            and not obj.get("portal")):
            return False
        self._creds_sent = True
        self._bridge.send({"cmd": "wifi", "ssid": self.ssid, "pass": self._password,
                           "key": self.key})
        self._say("creds", f"giving the BridgeBox the WiFi network "
                  f"{self.ssid} from the config; it restarts to join it")
        return True

    def _key_stored(self, obj: dict) -> None:
        """
        Act on the board's answer to a link key: report the claim, or save the new address and move
        the link to WiFi.

        :param obj: the `linkkey` frame
        """
        pending, self._pending = self._pending, None
        if (pending is None
            or self._bridge is None):
            return
        kind, addr = pending
        if obj.get("saved") not in (0, 1):
            self._say("key-failed", f"the BridgeBox did not store its link "
                      f"key ({obj})", warning=True)
            return
        if kind == "claim":
            self._say("claimed", "the BridgeBox now holds this printer's link "
                      "key, so only this printer can connect to it")
            return
        self.addr = addr
        self._failed_addr = None
        self._retry_at = 0.0
        self._bridge.reactor.register_async_callback(lambda et, a=addr: self._save(a))
        self._say("moving", f"the BridgeBox joined WiFi at {addr}; moving the link there",
                  console=False)
        self._bridge._drop_port()


def attach_wifi(serial_port: Optional[str], bridge: "BambuBridge") -> None:
    """
    Move a bridge onto the WiFi link configured for its port, when there is one.

    :param serial_port: the bridge's configured port
    :param bridge: the bridge
    """
    link = _WIFI_LINKS.get(str(serial_port))
    if link is not None:
        bridge.use_wifi(link)


class BoardLed:
    def __init__(self, ready: str, loaded: str, name: str) -> None:
        """
        The colors of a BridgeBox's status LED, sent to the board each time it introduces itself. It
        takes part in TURN_OFF_AFC_LED and TURN_ON_AFC_LED like an AFC_led.

        :param ready: the color with units on the bus and none loaded: RRGGBB, rainbow, or empty for
        the board's own
        :param loaded: the color with a lane loaded to the toolhead, likewise
        :param name: the chain, for messages
        """
        self.ready = ready
        self.loaded = loaded
        self.name = name
        self.lit = True
        self._bridge: Optional["BambuBridge"] = None
        self._said = False

    def on_info(self, bridge: "BambuBridge", info: Dict[str, Any]) -> None:
        """
        A board introduced itself: send it the colors when its LED has any to set.

        :param bridge: the link it is on
        :param info: its `info` frame
        """
        if not info.get("rgb"):
            self._bridge = None
            if ((self.ready
                 or self.loaded)
                and not self._said):
                self._said = True
                bridge.logger.info(f"{self.name}: led_bridge_ready and led_bridge_tool_loaded "
                                   f"are not used: this BridgeBox's LED has no colors to set, "
                                   f"or its firmware is too old to")
            return
        self._bridge = bridge
        self._send()

    def _send(self) -> None:
        """
        Send the colors, or black for both while the AFC LEDs are off.
        """
        if self._bridge is None:
            return
        cmd = {"cmd": "led"}
        for state, color in (("ready", self.ready), ("loaded", self.loaded)):
            if not self.lit:
                color = "000000"
            if color:
                cmd[state] = color
        self._bridge.send(cmd)

    def turn_off_leds(self) -> None:
        """
        Turn the LED off while the BridgeBox works normally. Its fault and setup colors still show.
        """
        self.lit = False
        self._send()

    def turn_on_leds(self) -> None:
        """
        Give the LED its colors back.
        """
        self.lit = True
        self._send()


def attach_led(serial_port: Optional[str], bridge: "BambuBridge") -> None:
    """
    Give a bridge the LED colors set for its port, when there are any.

    :param serial_port: the bridge's configured port
    :param bridge: the bridge
    """
    bridge.led = _BOARD_LEDS.get(str(serial_port))


class BambuBridge:
    RECONNECT_SAY_S = 10.0

    STALE_ERROR_S = 1.0

    def __init__(self, serial_factory: Callable[[], Any], reactor: Any, logger: Any) -> None:
        """
        The host side of one bridge board's link.

        :param serial_factory: opens the bridge's port
        :param reactor: the Klipper reactor
        :param logger: the AFC logger
        """
        self._serial_factory = serial_factory
        self.reactor = reactor
        self.logger = logger
        self.store_key: Optional[str] = None
        self.wifi: Optional[WifiLink] = None
        self.led: Optional[BoardLed] = None
        self.name = "bridge"
        self._unit_names: Dict[int, str] = {}
        self._listeners: List[Callable[[dict], None]] = []
        self._diag_prev: Optional[Tuple[str, int, int]] = None
        self._bus_said: Optional[str] = None
        self._serial: Optional[Any] = None
        self._thread: Optional[threading.Thread] = None
        self._run = False
        # Why the port last did not open, and how long the reader waits before it tries again.
        self._open_error = ""
        self._backoff = 0.5
        self._latest: Optional[dict] = None
        # When that came in, and how long the bridge had been heard by then.
        self._latest_t: float = 0.0
        self._heard_s: float = 0.0
        self._lock = threading.Lock()
        self._last_dbg: Optional[str] = None
        self._last_human: Optional[str] = None
        self._last_chmb_t: float = 0.0
        self._last_human_t: float = 0.0
        self._chmb_by_unit: Dict[int, dict] = {}
        self._dry_err_u: Dict[int, str] = {}
        self._dry_cfg_u: Dict[int, Dict[str, int]] = {}
        # When the chain's last scan was first seen running, and when it was over.
        self._scan_seen: Tuple[Optional[float], Optional[float]] = (None, None)
        # When the bridge last said that its measuring window is open.
        self._window_t: Optional[float] = None
        self._scan_end_by_addr: Dict[int, Dict[str, Any]] = {}
        # New spools the bridge did not scan since the last status frame.
        self._insert_skips: List[Tuple[Any, Any]] = []
        self._cap_measure: Dict[int, Dict[str, Any]] = {}
        self._nar_lg: Optional[Any] = None
        self._tube_by_addr: Dict[int, float] = {}
        self._tube_by_unit: Dict[int, float] = {}
        self._dw_by_unit: Dict[int, float] = {}
        self._dw_n_by_unit: Dict[int, int] = {}
        self._dw_addr_by_unit: Dict[int, int] = {}
        self._active_unit: Optional[int] = None
        self._last_dbg_n: int = 0
        self._last_dbg_t: float = 0.0
        self._gave_up_by_addr: Dict[int, float] = {}
        self._no_tray_by_addr: Dict[int, float] = {}
        self._tray_sw: Dict[Tuple[int, int, int], Tuple[int, float]] = {}
        self._write_drop_t: Optional[float] = None
        self._write_timeouts: int = 0
        self._gap_timeouts_seen: int = 0
        self._down_t: Optional[float] = time.monotonic()
        self._down_epoch: int = 0
        self._last_frame_t: Optional[float] = None
        self._connected_t: Optional[float] = None
        self._grace_this_conn: bool = False
        self._spoke_since_connect: bool = True
        self._silence_logged_t: Optional[float] = None
        self._drop_logged_epoch: int = -1
        self._rfid_foreign_by_addr: Dict[int, float] = {}
        self._finish_seq: int = 0
        self._switch_seq: int = 0
        # Each unit's last line, with None for the lines not tied to a unit.
        self._finish_by_unit: Dict[Optional[int], Tuple[int, bool, str]] = {}
        self._switch_by_unit: Dict[Optional[int], Tuple[int, str]] = {}
        self._assist_seq: int = 0
        self._assist_by_unit: Dict[Optional[int], int] = {}
        self._fault_seq: int = 0
        self._fault_seq_by_unit: Dict[int, int] = {}
        self._fault_text_by_unit: Dict[int, str] = {}
        self._fault_seq_unattr: int = 0
        self._fault_text_unattr: str = ""
        self._tray_now_by_unit: Dict[int, int] = {}
        self._tray_release_seq_by_unit: Dict[int, int] = {}
        self._tray_release_from_by_unit: Dict[int, int] = {}
        self._err_code_by_unit: Dict[int, Tuple[int, float]] = {}
        self._bldc_i: float = 0.0
        # What the chain's last report said.
        self._chain_uids: List[str] = []
        self._chain_htmask: int = 0
        self._chain_capmask: Optional[int] = None
        self._chain_fw: str = ""
        self._chain_a2mask: int = 0
        self._chain_a2asks: List[int] = []
        self._chain_tags: str = ""
        self._chain_capn: int = 0
        self._chain_capdiag: int = 0
        self._chain_capwhy: Optional[int] = None
        self._chain_capwhy_unit: Optional[int] = None
        self._chain_capwhy_slot: Optional[int] = None
        self._chain_sel: Tuple[int, int, int] = (-1, 0, 0)
        self._last_raw_reply: str = ""
        self._last_idsave: Optional[tuple] = None
        self._last_fw: Optional[tuple] = None
        self._fw_raw: bool = False
        # The link stays let go until then, for the AMS updater.
        self._held_until: float = 0.0
        self._hold_lock = threading.Lock()
        self._wq: "queue.Queue" = queue.Queue(maxsize=512)
        self._wthread: Optional[threading.Thread] = None
        self._info: Optional[dict] = None
        self._unknown_cmd_said: bool = False
        self._expect_reset: bool = False
        self._restart_t: Optional[float] = None
        self._bus_owner: Optional[str] = None
        self._bus_claim_t: float = 0.0
        self._mcaddr_ack: Dict[int, int] = {}
        self._fstate_last: Any = _UNSET
        self._tray_gone: Set[Optional[int]] = set()
        self._said: Deque[List[Any]] = deque(maxlen=NARRATION_KEPT)
        self._buff_pos: Optional[float] = None
        self._buff_refill: Optional[Tuple[float, float, Optional[float]]] = None
        self._buff_refill_seq: int = 0
        self._fswitch_seq: int = 0
        self._mot_unit: Optional[int] = None
        self._reconnect_cbs: List[Callable[[], None]] = []
        self._fw_up_ms: Optional[int] = None
        self._fw_rebooted = False
        self._looked_for_reboot = True
        self._info_asked = False
        self._info_due: Optional[float] = None
        self._line_errors: Set[str] = set()
        # What to do with each event of the bridge.
        self._events: Dict[str, Callable[[dict], None]] = {
            "status": self._on_status, "mot": self._merge_motion,
            "insskip": self._on_insert_skip, "reply": self._on_reply,
            "raw": self._on_raw_reply, "error": self._on_error,
            "uartdiag": self._note_uartdiag, "fw": self._on_transfer,
            "idsave": self._on_idsave, "ack": self._on_ack, "amsdbg": self._on_narration,
            "linkkey": self._on_linkkey, "mcaddr": self._on_mcaddr, "slow": self._on_slow,
            "sniff": self._on_sniff, "sniff_mode": self._on_sniff_mode, "info": self._on_info,
            "wifi": self._on_wifi, "chain": self._on_chain, "scan": self._on_scan_answer,
            "capscan": self._on_scan_answer, "cali": self._on_scan_answer,
            "reid": self._on_scan_answer, "fswitch": self._on_fswitch}

    def add_listener(self, cb: Callable[[dict], None]) -> None:
        """
        Add a callback for every status frame, once.

        :param cb: takes the status frame
        """
        if cb not in self._listeners:
            self._listeners.append(cb)

    def remove_listener(self, cb: Callable[[dict], None]) -> None:
        """
        Remove a status frame callback, if it was added.

        :param cb: the callback
        """
        if cb in self._listeners:
            self._listeners.remove(cb)

    def consume_reboot(self) -> bool:
        """
        Take the flag that the bridge restarted without being asked to, clearing it.

        :return bool: True when it restarted since the last call
        """
        self._looked_for_reboot = True
        if not self._fw_rebooted:
            return False
        self._fw_rebooted = False
        return True

    def replay_reconnect_listeners(self) -> None:
        """
        Run every reconnect callback on the reactor.
        """
        for cb in list(self._reconnect_cbs):
            self.reactor.register_async_callback(lambda et, c=cb: c())

    def add_reconnect_listener(self, cb: Callable[[], None]) -> None:
        """
        Add a callback for each time the link reconnects, once.

        :param cb: the callback
        """
        if cb not in self._reconnect_cbs:
            self._reconnect_cbs.append(cb)

    def remove_reconnect_listener(self, cb: Callable[[], None]) -> None:
        """
        Remove a reconnect callback, if it was added.

        :param cb: the callback
        """
        if cb in self._reconnect_cbs:
            self._reconnect_cbs.remove(cb)

    def request_info(self) -> None:
        """
        Ask the bridge for its `info` frame.
        """
        self.send({"cmd": "info"})
        self.logger.debug("BridgeBox: request_info -> sent {\"cmd\":\"info\"}")

    def use_wifi(self, link: WifiLink) -> None:
        """
        Open the bridge's port through a WiFi link, which falls back to USB.

        :param link: the chain's WiFi link
        """
        link.attach(self, self._serial_factory)
        self.wifi = link
        self._serial_factory = link.open

    def start(self, may_be_late: bool = False) -> None:
        """
        Open the port and start the reader and writer threads. The reader keeps trying a port that
        does not open.

        :param may_be_late: whether the port often comes up after Klipper, so one that does not
        open yet is only a routine message
        """
        try:
            self._serial = self._serial_factory()
            self._down_t = None
            self._mark_connected()
        except Exception as e:
            self._serial = None
            message = (f"BridgeBox: the BridgeBox is not there yet ({e}). It connects by itself "
                       f"once it is plugged in and has power.")
            if (may_be_late
                or self.wifi is not None):
                routine_info(self.logger, message)
            else:
                self.logger.warning(message)
        self._run = True
        self._thread = threading.Thread(target=self._reader, name="afc_bambu_read", daemon=True)
        self._thread.start()
        self._wthread = threading.Thread(target=self._writer, name="afc_bambu_write", daemon=True)
        self._wthread.start()

    def _writer(self) -> None:
        """
        Writer thread: send queued lines to the port, pacing them while the queue is deep. A timed
        out write is logged and dropped; any other failure drops the port.
        """
        try:
            thread_name = threading.current_thread().name
            chelper.get_ffi()[1].set_thread_name(thread_name.encode("utf-8"))
        except Exception:
            pass
        while self._run:
            try:
                data = self._wq.get(timeout=0.25)
            except queue.Empty:
                continue
            port = self._serial
            if port is None:
                continue
            try:
                port.write(data)
            except _SerialTimeout:
                self._write_drop_t = self.reactor.monotonic()
                self._write_timeouts += 1
                self.logger.debug(f"BridgeBox: bridge busy, write of "
                                  f"'{_queued_cmd_name(data)}' timed out after "
                                  f"{port._write_timeout:g} s (may still be delivered)",
                                  only_debug=True)
            except Exception as e:
                self._port_failed(port, "write", e)
            if (not self._fw_raw
                and self._wq.qsize() > WRITE_PACE_DEPTH):
                time.sleep(WRITE_PACE_S)

    def _drain_writes(self, timeout: float = 2.0) -> bool:
        """
        Wait for the writer thread to send everything queued, pausing the reactor between checks.

        :param timeout: seconds to wait at most
        :return bool: True when the queue is empty
        """
        end = self.reactor.monotonic() + timeout
        while self.reactor.monotonic() < end:
            if self._wq.empty():
                return True
            self.reactor.pause(self.reactor.monotonic() + 0.005)
        return self._wq.empty()

    def stop(self) -> None:
        """
        Stop the threads and close the port.
        """
        self._run = False
        if self._serial is not None:
            self._close(self._serial)

    def _close(self, port: Any) -> None:
        """
        Close a port. One whose board is gone may refuse to, which changes nothing.

        :param port: the port
        """
        try:
            port.close()
        except Exception as e:
            self.logger.debug(f"BridgeBox: could not close its port: {e}",
                              traceback=traceback.format_exc())

    def hold(self, seconds: float) -> None:
        """
        Let go of the link so the AMS updater can use the bridge, or take it back.

        :param seconds: how long to stay off the link at most; 0 takes it back now
        """
        if seconds <= 0:
            self._held_until = 0.0
            return
        with self._hold_lock:
            self._held_until = time.monotonic() + seconds
            self._drop_port()

    def held(self) -> bool:
        """
        Whether the link is let go for the AMS updater.

        :return bool: True while held
        """
        return time.monotonic() < self._held_until

    def last_err_code(self, unit: int) -> Tuple[Optional[int], float]:
        """
        The last error code a unit changed to, and when.

        :param unit: the unit's chain index
        :return Tuple[Optional[int], float]: the code, None when none was heard, and its time
        """
        with self._lock:
            return self._err_code_by_unit.get(unit, (None, 0.0))

    #: A unit's state byte from the start of a tag scan until the spool is parked again.
    UNIT_SCANS = 3

    #: How long after the last sign of a scan the bridge takes the next one. It drops one while its
    #: measuring window is open, which it says about once a second.
    SCAN_SETTLE_S = 4.0

    #: A unit that reads as scanning for longer than this is stuck.
    SCAN_MAX_S = 180.0

    def _note_scan_state(self, obj: dict) -> None:
        """
        Keep when the units of the chain start and stop scanning. The bridge runs one scan at a
        time for all of them.

        :param obj: a status frame
        """
        scanning = any((u.get("online")
                        and u.get("ustate") == self.UNIT_SCANS)
                       for u in obj.get("units") or [])
        began, over = self._scan_seen
        running = (began is not None
                   and over is None)
        if scanning == running:
            return
        now = self.reactor.monotonic()
        self._scan_seen = (now, None) if scanning else (began, now)

    def scan_running(self, now: float) -> bool:
        """
        Whether a unit is scanning, or was so short a time ago that the bridge drops a new scan.

        :param now: the current time
        :return bool: True while the next scan has to wait
        """
        began, over = self._scan_seen
        if (began is not None
            and over is None
            and now - began < self.SCAN_MAX_S):
            return True
        return any((sign is not None
                    and now - sign < self.SCAN_SETTLE_S)
                   for sign in (over, self._window_t))

    def scan_seen_since(self, since: float) -> bool:
        """
        Whether there was a sign of a scan at or after a time.

        :param since: the time
        :return bool: True when there was one
        """
        began, over = self._scan_seen
        return ((began is not None
                 and over is None)
                or any((sign is not None
                        and sign >= since) for sign in (over, self._window_t)))

    BUS_CLAIM_MAX_S = 120.0

    def bus_taken(self, owner: str, now: float) -> bool:
        """
        Whether an owner's scan has to wait for another one on the chain. Another owner's claim
        holds for `BUS_CLAIM_MAX_S` at the most.

        :param owner: who wants to scan
        :param now: the current time
        :return bool: True while it has to wait
        """
        return (self.scan_running(now)
                or (self._bus_owner not in (None, owner)
                    and now - self._bus_claim_t < self.BUS_CLAIM_MAX_S))

    def try_claim_bus(self, owner: str, now: float) -> bool:
        """
        Claim the AMS bus for a scan.

        :param owner: who claims it
        :param now: the current time
        :return bool: True when the claim was taken
        """
        if self.bus_taken(owner, now):
            return False
        self._bus_owner = owner
        self._bus_claim_t = now
        return True

    def release_bus(self, owner: str) -> None:
        """
        Release the AMS bus, if this owner holds it.

        :param owner: who claimed it
        """
        if self._bus_owner == owner:
            self._bus_owner = None

    def bus_owner(self) -> Optional[str]:
        """
        Who holds the AMS bus.

        :return Optional[str]: the owner, or None when it is free
        """
        return self._bus_owner

    def last_fault(self, unit: int) -> Tuple[int, str, float]:
        """
        The last motion fault heard, such as a stall or timeout, with the motor current.

        :param unit: the unit's chain index. A newer fault not tied to a unit counts too.
        :return Tuple[int, str, float]: the fault's sequence number, its text and the `bldc_i`
                                        current in A
        """
        with self._lock:
            seq = self._fault_seq_by_unit.get(unit, 0)
            if seq >= self._fault_seq_unattr:
                return (seq, self._fault_text_by_unit.get(unit, ""), self._bldc_i)
            return (self._fault_seq_unattr, self._fault_text_unattr, self._bldc_i)

    def set_narration_log(self, log_dir: str, tag: str = "",
                          max_bytes: int = 10 * 1024 * 1024) -> bool:
        """
        Open the rotating `AFC_BambuAMS` log that AMS narration is written to, once.

        :param log_dir: directory for the file
        :param tag: suffix for the file and logger names
        :param max_bytes: size at which the file rotates
        :return bool: True when the log is open
        """
        if self._nar_lg is not None:
            return True
        suffix = ("_" + tag) if tag else ""
        lg = logging.getLogger("AFC_BambuAMS_file" + suffix)
        if not any(isinstance(h, logging.handlers.RotatingFileHandler)
                   for h in lg.handlers):
            try:
                fh = logging.handlers.RotatingFileHandler(
                    os.path.join(log_dir, f"AFC_BambuAMS{suffix}.log"), maxBytes=max_bytes,
                    backupCount=1)
                fh.setFormatter(logging.Formatter("%(asctime)s %(message)s", datefmt="%H:%M:%S"))
                lg.addHandler(fh)
            except OSError as e:
                self.logger.warning(f"BridgeBox: could not open AFC_BambuAMS{suffix}.log: {e}")
                return False
        lg.setLevel(logging.DEBUG)
        lg.propagate = False
        self._nar_lg = lg
        return True

    def _narrate_to_file(self, text: str, addr: Optional[int], unit: Optional[int] = None,
                         always: bool = False) -> None:
        """
        Write a narration line to the AMS log, tagged with its address and unit, when verbose.

        :param text: the line
        :param addr: the AMS bus address, or None
        :param unit: the unit's chain index, or None
        :param always: write it even when not verbose
        """
        if (self._nar_lg is not None
            and (always
                 or self._verbose())):
            self._nar_lg.debug(f"0x{'----' if addr is None else f'{addr:04X}'} "
                               f"u{'?' if unit is None else unit} {text}")

    def _verbose(self) -> bool:
        """
        Whether debug output goes to the console.

        :return bool: True when the logger's `print_debug_console` is on
        """
        return self.logger.print_debug_console

    def last_buff_pos(self) -> Optional[float]:
        """
        The last buffer position the AMS reported.

        :return Optional[float]: the position, or None until one is heard
        """
        with self._lock:
            return self._buff_pos

    def last_buff_refill(self) -> Optional[Tuple[float, float, Optional[float]]]:
        """
        The last buffer refill the AMS reported.

        :return Optional[Tuple[float, float, Optional[float]]]: the start and end positions and the
                                                                 detected length in mm, or None
        """
        with self._lock:
            return self._buff_refill

    def buff_refill_seq(self) -> int:
        """
        How many buffer refills have been heard, to tell a new one apart.

        :return int: the count
        """
        with self._lock:
            return self._buff_refill_seq

    def fswitch_seq(self) -> int:
        """
        How many answers about the filament switch have come in, to tell a new one apart.

        :return int: the count
        """
        with self._lock:
            return self._fswitch_seq

    def motion_unit(self) -> Optional[int]:
        """
        The unit the last motion report was for, whose readings are newer than the status frame's.

        :return Optional[int]: its chain index, or None once a status frame has followed the report
        """
        with self._lock:
            return self._mot_unit

    def _note_dry(self, text: str, unit: int) -> None:
        """
        Keep why a unit refused to dry, until its self-check or heating starts, and the drying
        settings it took.

        :param text: the AMS line
        :param unit: the unit's chain index
        """
        refused = _DRY_REFUSED_RE.search(text)
        took = _DRY_CFG_RE.search(text)
        with self._lock:
            if refused:
                self._dry_err_u[unit] = refused.group(1).strip()
            elif any(sign in text for sign in ("CTC_STATE_HEATING", "CTC_STATE_SELF_CHECK",
                                               "check ok!", "shell ok!")):
                self._dry_err_u.pop(unit, None)
            if took:
                forward, back, _power, _cool, minutes, temp = map(int, took.groups())
                self._dry_cfg_u[unit] = {"rotate": 1 if (forward
                                                         or back) else 0,
                                         "dur": minutes, "tmpr": temp}

    def last_dry_cfg(self, unit: int) -> Optional[Dict[str, int]]:
        """
        The drying settings a unit last reported taking.

        :param unit: the unit's chain index
        :return Optional[Dict[str, int]]: a copy with `rotate`, `dur` and `tmpr`, or None
        """
        with self._lock:
            cfg = self._dry_cfg_u.get(unit)
            return dict(cfg) if cfg else None

    def _attach_save_tray(self, text: str, addr: int) -> None:
        """
        Add the saved tray to an address's last spool measurement when the saved radius matches it.

        :param text: the AMS line
        :param addr: the AMS bus address
        """
        saved = _CAP_SAVE_RE.search(text)
        if saved is None:
            return
        tray, radius = int(saved.group(1)), float(saved.group(2))
        with self._lock:
            rec = self._cap_measure.get(addr)
            if (rec is not None
                and abs(round(radius, 3) - rec["radius_m"]) < 0.0005):
                rec["save_tray"] = tray
                rec["save_radius_m"] = radius

    def _note_cap_measure(self, text: str, addr: int, now: float) -> None:
        """
        Keep the spool measurement an AMS line reports.

        :param text: the AMS line
        :param addr: the AMS bus address
        :param now: the time the line arrived
        """
        m = _CAP_MEASURE_RE.search(text)
        if m:
            tray, circ, radius, pct = m.groups()
        else:
            m = _CAP_MEASURE_ALT_RE.search(text)
            tray, radius, pct = m.groups() if m else (None, None, None)
            circ = None
        if pct is not None:
            with self._lock:
                self._cap_measure[addr] = {
                    "pct": min(100, int(pct)),
                    "pct_raw": int(pct),
                    "radius_m": float(radius),
                    "circumference_m": float(circ) if circ else None,
                    "tray": int(tray) if tray is not None else None,
                    "restored": tray is not None,
                    "save_tray": None,
                    "save_radius_m": None,
                    "t": now,
                }
        self._attach_save_tray(text, addr)

    def last_scan_end(self, addr: int) -> Optional[Dict[str, Any]]:
        """
        The last line in which a unit at an address said that its scan is over.

        :param addr: the AMS bus address
        :return Optional[Dict[str, Any]]: its time `t` and the calibration result `rst`, 0 when the
        line had none, or None
        """
        return self._scan_end_by_addr.get(addr)

    def last_cap_measure(self, addr: int) -> Optional[Dict[str, Any]]:
        """
        The last spool measurement at an address.

        :param addr: the AMS bus address
        :return Optional[Dict[str, Any]]: a copy of it, or None
        """
        with self._lock:
            m = self._cap_measure.get(addr)
            return dict(m) if m else None

    def clear_dry_error(self, unit: int) -> None:
        """
        Forget the reason a unit refused to dry.

        :param unit: the unit's chain index
        """
        with self._lock:
            self._dry_err_u.pop(unit, None)

    def last_dry_error(self, unit: int) -> Optional[str]:
        """
        The reason a unit last refused to dry.

        :param unit: the unit's chain index
        :return Optional[str]: the AMS's reason, or None
        """
        with self._lock:
            return self._dry_err_u.get(unit)

    def _finish_succeeded(self, text: str, addr: int) -> bool:
        """
        Whether a finish line means the filament arrived. A stall still counts when the length
        traveled reached the path length, within `FINISH_ARRIVAL_TOLERANCE_MM`. An AMS that has
        not learned its path yet reports a length of 0.

        :param text: the AMS line
        :param addr: the AMS bus address, for its learned path length
        :return bool: True when the move succeeded
        """
        low = text.lower()
        if (("finish -1" not in low
             and "stall" not in low)
            or _CLEAN_FINISH_RE.search(text)):
            return True
        det = _LEN_DET_M_RE.search(text)
        tube = _TUBE_LEN_M_RE.search(text)
        target = float(tube.group(1)) * 1000.0 if tube else self._tube_by_addr.get(addr, 0.0)
        return (det is not None
                and target > 0
                and float(det.group(1)) * 1000.0 >= target - FINISH_ARRIVAL_TOLERANCE_MM)

    def _note_finish(self, unit: Optional[int], ok: bool, text: str) -> None:
        """
        Record the end of a feed or pull for the unit that reported it.

        :param unit: the unit's chain index, or None when the line is not tied to one
        :param ok: whether the move succeeded
        :param text: the AMS line
        """
        with self._lock:
            self._finish_seq += 1
            self._finish_by_unit[unit] = (self._finish_seq, ok, text)

    def _note_tray_engaged(self, unit: Optional[int]) -> None:
        """
        Let the next no-tray line of a unit end a pull again.

        :param unit: the unit's chain index, or None when the line is not tied to one
        """
        if unit is None:
            self._tray_gone.clear()
        else:
            self._tray_gone -= {unit, None}

    def _note_tray_gone(self, unit: Optional[int]) -> bool:
        """
        Remember that a unit has no tray selected. It repeats the line about twice a second and only
        the first one ends a pull. A line not tied to a unit is a repeat while any unit has none.

        :param unit: the unit's chain index, or None when the line is not tied to one
        :return bool: True for the first line, False for a repeat
        """
        if (unit in self._tray_gone
            or (unit is None
                and self._tray_gone)):
            return False
        self._tray_gone.add(unit)
        return True

    def _trace_fstate(self, obj: dict) -> None:
        """
        Write a change of the status frame's `fstate` to the AMS log, when verbose.

        :param obj: the status frame
        """
        now = obj.get("fstate")
        if (self._nar_lg is None
            or now == self._fstate_last
            or not self._verbose()):
            return
        before = "-" if self._fstate_last is _UNSET else self._fstate_last
        self._fstate_last = now
        self._nar_lg.debug(f"HOST-- fstate {before} -> {now} (buff={obj.get('buff')})")

    def name_unit(self, unit: int, name: str) -> None:
        """
        Set the name narration uses for a unit.

        :param unit: the unit's chain index
        :param name: its name
        """
        self._unit_names[unit] = name

    def _speaker(self, unit: Optional[int]) -> str:
        """
        The name to narrate a line under.

        :param unit: the unit's chain index, or None for the active unit
        :return str: the unit's name, or the bridge's when unknown
        """
        return self._unit_names.get(self._active_unit if unit is None else unit, self.name)

    def set_active_unit(self, unit: int) -> None:
        """
        Set the unit that lines without their own unit are attributed to.

        :param unit: the unit's chain index
        """
        with self._lock:
            self._active_unit = unit

    def dw_len(self, unit: int) -> Tuple[Optional[float], int, int]:
        """
        The `dw_len` path length a unit last reported, with how often it reported one.

        :param unit: the unit's chain index
        :return Tuple[Optional[float], int, int]: the length in mm or None, the report count and the
                                                 AMS bus address
        """
        with self._lock:
            return (self._dw_by_unit.get(unit), self._dw_n_by_unit.get(unit, 0),
                    self._dw_addr_by_unit.get(unit, 0))

    def tube_len(self, addr: int, unit: int) -> Optional[float]:
        """
        The bay-to-hub path length an AMS reported. The address alone only tells while no line was
        tied to a unit.

        :param addr: the AMS bus address
        :param unit: the unit's chain index
        :return Optional[float]: the length in mm, or None when not known
        """
        with self._lock:
            if self._tube_by_unit:
                return self._tube_by_unit.get(unit)
            return self._tube_by_addr.get(addr)

    @staticmethod
    def _newest(lines: Dict[Optional[int], Tuple], unit: int) -> Optional[Tuple]:
        """
        The newest of the lines kept per unit that counts for one unit.

        :param lines: each unit's last line, as a tuple that starts with its sequence number
        :param unit: the unit's chain index. A line not tied to a unit counts for every unit.
        :return Optional[Tuple]: that line, or None when none was heard
        """
        return max((lines[u] for u in (unit, None) if u in lines), default=None)

    def last_finish(self, unit: int) -> Tuple[int, bool, str]:
        """
        The last feed or pull finish heard.

        :param unit: the unit's chain index. A newer finish not tied to a unit counts too.
        :return Tuple[int, bool, str]: its sequence number, whether it succeeded and its text
        """
        with self._lock:
            return self._newest(self._finish_by_unit, unit) or (0, False, "")

    def chip(self) -> Optional[str]:
        """
        The bridge board's chip, from its `info` frame.

        :return Optional[str]: the chip name, or None until known
        """
        with self._lock:
            return (self._info or {}).get("chip")

    def last_switch_finish(self, unit: int) -> Tuple[int, str]:
        """
        The last successful `state_switch finish` heard.

        :param unit: the unit's chain index. A newer one not tied to a unit counts too.
        :return Tuple[int, str]: its sequence number and text
        """
        with self._lock:
            return self._newest(self._switch_by_unit, unit) or (0, "")

    def last_tray_release(self, unit: int) -> Tuple[int, Optional[int]]:
        """
        The last time a unit's selected tray went to none.

        :param unit: the unit's chain index
        :return Tuple[int, Optional[int]]: the release's sequence number and the tray it left; 0
                                           and None when none was heard
        """
        with self._lock:
            return (self._tray_release_seq_by_unit.get(unit, 0),
                    self._tray_release_from_by_unit.get(unit))

    def narrates_tray(self, unit: int) -> bool:
        """
        Whether a unit reports its selected tray in its own narration.

        :param unit: the unit's chain index
        :return bool: True once a `tray_now` report was heard from that unit
        """
        with self._lock:
            return unit in self._tray_now_by_unit

    def _keep_said(self, text: str, unit: Optional[int], now: float) -> None:
        """
        Keep a narration line for a later report, folding a repeat into its entry.

        :param text: the unit's line
        :param unit: the chain index the line was attributed to, when known
        :param now: the reactor time it arrived
        """
        with self._lock:
            last = self._said[-1] if self._said else None
            if (last is not None
                and last[1] == unit
                and last[2] == text):
                last[0] = now
                last[3] += 1
                return
            self._said.append([now, unit, text, 1])

    def said_since(self, since: float, unit: int) -> List[Tuple[str, int]]:
        """
        The narration lines last heard at or after a time, oldest first.

        :param since: the reactor time to report from
        :param unit: the unit's chain index. Lines not tied to a unit are reported too.
        :return List[Tuple[str, int]]: the line and how often it was heard in a row, per entry
        """
        with self._lock:
            return [(text, count) for when, who, text, count in self._said
                    if (when >= since
                        and who in (unit, None))]

    def last_assist_done(self, unit: int) -> int:
        """
        A unit's last `assist finish` line. One that is not tied to a unit counts for every unit.

        :param unit: the unit's chain index
        :return int: its number among all those lines, 0 before the first
        """
        with self._lock:
            return max(self._assist_by_unit.get(unit, 0), self._assist_by_unit.get(None, 0))

    def latest_status(self) -> Optional[dict]:
        """
        The latest status frame, with motion reports folded in.

        :return Optional[dict]: a copy, or None before the first
        """
        with self._lock:
            return dict(self._latest) if self._latest is not None else None

    def heard_s(self) -> float:
        """
        How long the bridge has been heard so far. That stands still while a WiFi link holds its
        reports up, so a wheel that turns meanwhile does not seem to have stopped.

        :return float: seconds
        """
        with self._lock:
            return self._heard_until(time.monotonic())

    def _heard_until(self, now: float) -> float:
        """
        How long the bridge has been heard. The caller holds the lock.

        :param now: the time to count to
        :return float: seconds
        """
        return self._heard_s + min(now - self._latest_t, HEARD_GAP_S)

    def _keep_latest(self, status: Dict[str, Any]) -> None:
        """
        Keep the latest status and the time it came in. The caller holds the lock.

        :param status: a status frame, or the last one with a motion report folded in
        """
        now = time.monotonic()
        self._heard_s = self._heard_until(now)
        self._latest_t = now
        self._latest = status

    def write_raw(self, data: bytes) -> bool:
        """
        Write a piece of a firmware image straight to the port once queued writes drain. It may
        take up to `BB_RAW_WRITE_TIMEOUT`.

        :param data: the bytes
        :return bool: True when all of it was written
        """
        port = self._serial
        if port is None:
            return False
        if not self._drain_writes():
            self.logger.warning("BridgeBox: queued writes did not drain; not starting the image")
            return False
        timeout, port._write_timeout = port._write_timeout, BB_RAW_WRITE_TIMEOUT
        try:
            port.write(data)
            return True
        except _SerialTimeout as e:
            self.logger.warning(f"BridgeBox: busy mid-transfer: {e}")
            return False
        except Exception as e:
            self._port_failed(port, "firmware write", e)
            return False
        finally:
            port._write_timeout = timeout

    def send(self, obj: dict) -> None:
        """
        Queue a command for the writer thread. It is dropped while the link is down or held, and
        during a firmware transfer unless it is a firmware command.

        :param obj: the command
        """
        cmd = obj["cmd"]
        if self._serial is None:
            if (not self.held()
                and not self.restarting()
                and self._drop_logged_epoch != self._down_epoch):
                self._drop_logged_epoch = self._down_epoch
                log = self.logger.info if self._down_epoch == 0 else self.logger.warning
                log(f"BridgeBox: the link is down -- dropped {cmd}, and anything else sent until "
                    f"it is back")
            return
        if (self._fw_raw
            and not cmd.startswith("fw")):
            self.logger.debug(f"BridgeBox: dropped {cmd} during a firmware transfer")
            return
        if cmd == "reset":
            self._expect_reset = True
        try:
            self._wq.put_nowait((json.dumps(obj) + "\n").encode())
        except queue.Full:
            self.logger.warning(f"BridgeBox: write queue full, dropped {cmd}")
            return
        if cmd in _SCAN_CMDS:
            self.logger.debug(f"BridgeBox: sent {json.dumps(obj, sort_keys=True)}",
                              only_debug=True)
        elif cmd == "raw":
            # The bridge's echo never sees a raw frame, so the capture gets it here.
            self._narrate_to_file(f'{{"evt":"tx","dir":"raw","hex":"{obj["hex"]}"}}', None,
                                  always=True)

    def rfid_foreign_tag_since(self, since: Optional[float], addr: int) -> bool:
        """
        Whether a tag failed authentication, as a third-party tag does, at or after a time.

        :param since: the time, or None
        :param addr: the AMS bus address
        :return bool: True when one did
        """
        return self._heard_since(self._rfid_foreign_by_addr.get(addr), since)

    @staticmethod
    def _heard_since(heard: Optional[float], since: Optional[float]) -> bool:
        """
        Whether something was last heard at or after a time.

        :param heard: when it was last heard, or None for never
        :param since: the time, or None
        :return bool: True when it was
        """
        return (heard is not None
                and since is not None
                and heard >= since)

    def gave_up_since(self, since: Optional[float], addr: int) -> bool:
        """
        Whether an AMS gave up on a state switch at or after a time.

        :param since: the time, or None
        :param addr: the AMS bus address
        :return bool: True when it did
        """
        return self._heard_since(self._gave_up_by_addr.get(addr), since)

    def no_tray_since(self, since: Optional[float], addr: int) -> bool:
        """
        Whether an AMS rejected a move for having no tray selected at or after a time.

        :param since: the time, or None
        :param addr: the AMS bus address
        :return bool: True when it did
        """
        return self._heard_since(self._no_tray_by_addr.get(addr), since)

    def tray_switches(self, addr: int, unit: int, slot: int) -> Optional[Tuple[int, float]]:
        """
        The last change of a slot's tray switch state.

        :param addr: the AMS bus address
        :param unit: the unit's chain index
        :param slot: the slot index
        :return Optional[Tuple[int, float]]: the new state and its time, or None
        """
        return self._tray_sw.get((addr, unit, slot))

    def writes_dropped_since(self, since: Optional[float]) -> bool:
        """
        Whether a write timed out at or after a time.

        :param since: the time, or None
        :return bool: True when one did
        """
        return self._heard_since(self._write_drop_t, since)

    @staticmethod
    def _motion_entry(unit: dict, obj: dict) -> dict:
        """
        A status frame's unit entry with a motion report folded in.

        :param unit: the entry as the status frame listed it
        :param obj: the motion report
        :return dict: the entry, updated when the report is for that unit
        """
        if unit["n"] != obj["u"]:
            return unit
        entry = dict(unit)
        if "odom" in obj:
            entry["odom"] = obj["odom"]
        # The report carries the unit's own reading once it has one, which is when its entry does.
        if ("buff" in obj
            and "buff" in unit):
            entry["buff"] = obj["buff"]
        return entry

    def _merge_motion(self, obj: dict) -> None:
        """
        Fold a motion report into the latest status frame.

        :param obj: the motion report
        """
        with self._lock:
            if self._latest is None:
                return
            merged = dict(self._latest)
            for key in ("buff", "buffn"):
                if key in obj:
                    merged[key] = obj[key]
            merged["units"] = [self._motion_entry(u, obj) for u in merged["units"]]
            self._keep_latest(merged)
            self._mot_unit = obj["u"]

    def handle_line(self, line: str) -> None:
        """
        Act on one line from the bridge.

        :param line: the line, without its newline
        """
        obj = parse_bridge_line(line)
        if obj is None:
            return
        event = obj.get("evt")
        if (self.wifi is not None
            and event in ("info", "wifi", "linkkey")):
            self.wifi.on_frame(obj)
        act = self._events.get(event)
        if act is not None:
            act(obj)
        elif event not in _ECHOES:
            self.logger.debug(f"BridgeBox: unhandled bridge event {obj}", only_debug=True)

    def _on_status(self, obj: dict) -> None:
        """
        Keep a status frame and hand it to the listeners.

        :param obj: the `status` frame
        """
        if self._insert_skips:
            # In the frame, so that a unit hears of them with the spool itself.
            obj["insskip"], self._insert_skips = self._insert_skips, []
        with self._lock:
            self._keep_latest(obj)
            self._mot_unit = None
        self._note_scan_state(obj)
        if (not self._info_asked
            or (self._info_due is not None
                and time.monotonic() >= self._info_due)):
            self._info_asked = True
            self._info_due = None
            self.request_info()
        self._trace_fstate(obj)
        for cb in list(self._listeners):
            self.reactor.register_async_callback(lambda et, c=cb: c(obj))

    def _on_insert_skip(self, obj: dict) -> None:
        """
        Remember a new spool that the bridge did not scan until the next status frame.

        :param obj: the `insskip` frame
        """
        self.logger.debug(f"BridgeBox: a new spool was not scanned: {obj}", only_debug=True)
        self._insert_skips.append((obj["unit"], obj["slot"]))

    def _on_reply(self, obj: dict) -> None:
        """
        Keep the last motion reply of an AMS.

        :param obj: the `reply` frame
        """
        with self._lock:
            self._last_raw_reply = obj["hex"]

    def _on_raw_reply(self, obj: dict) -> None:
        """
        Keep what the bus carried in the window of a raw frame: its own echo, then any answer.

        :param obj: the `raw` frame
        """
        with self._lock:
            self._last_raw_reply = obj["rx"]
        self._narrate_to_file(f'{{"evt":"tx","dir":"rawrx","hex":"{obj["rx"]}"}}', None,
                              always=True)

    def _on_error(self, obj: dict) -> None:
        """
        Say that the bridge refused a command.

        :param obj: the `error` frame
        """
        msg = obj.get("msg")
        if msg != "unknown command":
            self.logger.warning(f"BridgeBox: error: {msg}")
            return
        since = (time.monotonic() - self._connected_t if self._connected_t is not None
                 else None)
        if (since is not None
            and since < self.STALE_ERROR_S):
            self.logger.debug(f"BridgeBox: bridge error {since:.2f}s after connect, "
                              f"from a line sent before it (ignored): {msg}", only_debug=True)
            return
        self._note_unknown_command()

    def _on_transfer(self, obj: dict) -> None:
        """
        Keep and log the state of a firmware transfer to the bridge.

        :param obj: the `fw` frame
        """
        state = obj["state"]
        detail = obj.get("detail", "")
        if "got" in obj:
            detail = f"{obj['got']}/{obj['len']} bytes"
        if "want" in obj:
            detail += (f", computed 0x{obj['crc']:08X}, expected 0x{obj['want']:08X}, "
                       f"head {obj['head']}, tail {obj['tail']}")
        with self._lock:
            self._last_fw = (state, detail)
        if state in ("crc_bad", "stalled", "refused", "busy"):
            self.logger.warning(f"BridgeBox: firmware transfer {state}: {detail}")
        elif state == "applying":
            self._expect_reset = True
            # An S3 on USB restarts without its port closing, so no reconnect asks.
            self._info_due = time.monotonic() + self.INFO_AFTER_APPLY_S
            self.logger.info("BridgeBox: it writes its new firmware now and restarts; the link "
                             "drops for a few seconds")
        else:
            self.logger.debug(f"BridgeBox: firmware transfer {state}"
                              f"{f': {detail}' if detail else ''}")

    def _on_idsave(self, obj: dict) -> None:
        """
        Keep and log what became of the unit identities the bridge stores.

        :param obj: the `idsave` frame
        """
        state, n = obj["state"], obj["n"]
        with self._lock:
            self._last_idsave = (state, n)
        if state == "wiped":
            self.logger.info("BridgeBox: its stored unit identities are erased; its next "
                             "power-up takes the units in the order they answer, until PREP "
                             "stores them again")
        elif state == "written":
            routine_info(self.logger, f"BridgeBox: it stored {n} unit identities for its next "
                                      f"restart")
        elif state == "failed":
            self.logger.warning("BridgeBox: it could NOT store the unit identities; the units "
                                "keep their order of answering at a restart")
        else:
            self.logger.debug(f"BridgeBox: bridge identities already stored ({n} units)")

    def _on_ack(self, obj: dict) -> None:
        """
        Log that the bridge took a command, the routine ones only when verbose.

        :param obj: the `ack` frame
        """
        routine = obj["cmd"] in _ACK_ROUTINE
        if (not routine
            or self._verbose()):
            self.logger.debug(f"BridgeBox: bridge ack {obj['cmd']} (slot {obj['slot']})",
                              only_debug=routine)

    def _on_narration(self, obj: dict) -> None:
        """
        Read a line an AMS narrated: keep what it says about a move, a scan, a dry or a fault, put
        it into words and log it.

        :param obj: the `amsdbg` frame
        """
        text, addr = obj["text"], obj["addr"]
        unit = obj["unit"] if obj["unit"] >= 0 else None
        now = self.reactor.monotonic()
        self._narrate_to_file(text, addr, unit)
        if _FW_DIAG_RE.match(text):
            if "[HT-MEAS]" in text:
                self._window_t = now
            if self._verbose():
                self.logger.debug(f"BridgeBox: bridge diag {text}", only_debug=True)
            return
        if unit is not None:
            self._note_dry(text, unit)
            for m in _AMS_TRAY_SW_RE.finditer(text):
                self._tray_sw[(addr, unit, int(m.group(1)))] = (int(m.group(3)), now)
        self._note_cap_measure(text, addr, now)
        self._note_scan_end(text, addr, now)
        self._note_refused_move(text, addr, now)
        if _RFID_FOREIGN_TAG_RE.search(text):
            self._rfid_foreign_by_addr[addr] = now
        if "[DBG] ams time" in text:
            text = _DBG_AMSTIME_RE.sub("", text).strip()
            if "[" not in text:
                return
        self._keep_said(text.strip(), unit, now)
        self._note_buffer(text)
        self._note_moves(text, addr, unit)
        self._note_fault(text, unit)
        self._note_err_code(text, unit, now)
        self._say_in_words(text, unit, now)
        self._note_path_len(text, addr, unit)
        self._note_chamber(text, unit, now)
        self._log_narration(text, now)

    def _note_scan_end(self, text: str, addr: int, now: float) -> None:
        """
        Keep when a unit said that its scan is over.

        :param text: the AMS line
        :param addr: the AMS bus address
        :param now: the time the line arrived
        """
        m = _SCAN_END_RE.search(text)
        if m:
            self._scan_end_by_addr[addr] = {"t": now, "rst": int(m.group(1) or 0)}

    def _note_refused_move(self, text: str, addr: int, now: float) -> None:
        """
        Keep when a unit gave up on a state switch, or refused a move for having no tray selected.

        :param text: the AMS line
        :param addr: the AMS bus address
        :param now: the time the line arrived
        """
        if _AMS_GAVE_UP_RE.search(text):
            self._gave_up_by_addr[addr] = now
            routine_info(self.logger, f"BridgeBox: the AMS reported it has STOPPED "
                                      f"retrying ({text.strip()[:90]})")
        if _AMS_NO_TRAY_RE.search(text):
            self._no_tray_by_addr[addr] = now

    def _note_buffer(self, text: str) -> None:
        """
        Keep the buffer position and the last buffer refill an AMS reported.

        :param text: the AMS line
        """
        pos = _BUFF_POS_RE.search(text)
        refill = _BUFF_REFILL_RE.search(text)
        with self._lock:
            if pos:
                self._buff_pos = float(pos.group(1))
            if refill:
                start, end, detected = refill.groups()
                self._buff_pos = float(end)
                self._buff_refill = (float(start), float(end),
                                     float(detected) if detected else None)
                self._buff_refill_seq += 1

    def _note_path_len(self, text: str, addr: int, unit: Optional[int]) -> None:
        """
        Keep the path lengths an AMS reported: the whole path's and the one to its hub.

        :param text: the AMS line
        :param addr: the AMS bus address
        :param unit: the unit's chain index, or None for the active unit
        """
        if unit is None:
            unit = self._active_unit
        tube_mm, tube_m = _TUBE_LEN_MM_RE.search(text), _TUBE_LEN_M_RE.search(text)
        tube = (float(tube_mm.group(1)) if tube_mm
                else float(tube_m.group(1)) * 1000.0 if tube_m
                else 0.0)
        dw_m = _DW_LEN_M_RE.search(text)
        dw = float(dw_m.group(1)) * 1000.0 if dw_m else 0.0
        with self._lock:
            known = addr in self._tube_by_addr
            if tube:
                self._tube_by_addr[addr] = tube
            if unit is not None:
                if tube:
                    self._tube_by_unit[unit] = tube
                if dw:
                    self._dw_by_unit[unit] = dw
                    self._dw_n_by_unit[unit] = self._dw_n_by_unit.get(unit, 0) + 1
                    self._dw_addr_by_unit[unit] = addr
        if (tube
            and not known):
            self.logger.debug(f"{self.name}: AMS 0x{addr:04X} reports its measured filament path "
                              f"as {tube:.0f}mm -- using it to size move timeouts instead of the "
                              f"configured estimate")

    def _note_moves(self, text: str, addr: int, unit: Optional[int]) -> None:
        """
        Keep the tray an AMS has selected and the ends of its feeds, pulls, assists and state
        switches.

        :param text: the AMS line
        :param addr: the AMS bus address
        :param unit: the unit's chain index, or None when the line is not tied to one
        """
        with self._lock:
            if _ASSIST_DONE_RE.search(text):
                self._assist_seq += 1
                self._assist_by_unit[unit] = self._assist_seq
            if _STATE_SWITCH_DONE_RE.search(text):
                self._switch_seq += 1
                self._switch_by_unit[unit] = (self._switch_seq, text)
            if unit is not None:
                self._note_tray_now(text, unit)
        if _MOTION_FINISH_RE.search(text):
            self._note_finish(unit, self._finish_succeeded(text, addr), text)
            self._note_tray_engaged(unit)
        elif _ODOM_RESET_RE.search(text):
            self._note_finish(unit, True, text)
            self._note_tray_engaged(unit)
        elif (_ODOM_NO_TRAY_RE.search(text)
              and self._note_tray_gone(unit)):
            self._note_finish(unit, True, text)

    def _note_tray_now(self, text: str, unit: int) -> None:
        """
        Follow the tray a unit has selected, and count each time it lets one go. The caller holds
        the lock.

        :param text: the AMS line
        :param unit: the unit's chain index
        """
        for tray in map(int, _TRAY_NOW_RE.findall(text)):
            before = self._tray_now_by_unit.get(unit, TRAY_NONE)
            if (before != TRAY_NONE
                and tray == TRAY_NONE):
                self._tray_release_seq_by_unit[unit] = (
                    self._tray_release_seq_by_unit.get(unit, 0) + 1)
                self._tray_release_from_by_unit[unit] = before
            self._tray_now_by_unit[unit] = tray

    def _note_fault(self, text: str, unit: Optional[int]) -> None:
        """
        Keep the motor current an AMS reported, and a line that says a move of its went wrong.

        :param text: the AMS line
        :param unit: the unit's chain index, or None when the line is not tied to one
        """
        current = _BLDC_I_RE.search(text)
        low = text.lower()
        # A slipping rocker says "stall" too, and is no fault.
        fault = (any(sign in low for sign in _FAULT_SIGNS)
                 and not ("rocker stall" in low
                          and "tray_cnt" in low))
        with self._lock:
            if current:
                self._bldc_i = float(current.group(1))
            if not fault:
                return
            self._fault_seq += 1
            if unit is not None:
                self._fault_seq_by_unit[unit] = self._fault_seq
                self._fault_text_by_unit[unit] = text.strip()
            else:
                self._fault_seq_unattr = self._fault_seq
                self._fault_text_unattr = text.strip()

    def _note_err_code(self, text: str, unit: Optional[int], now: float) -> None:
        """
        Keep the error code a unit changed to.

        :param text: the AMS line
        :param unit: the unit's chain index, or None when the line is not tied to one
        :param now: the time the line arrived
        """
        m = _ERR_CODE_RE.search(text)
        if (m is None
            or unit is None):
            return
        code = m.group(2)
        with self._lock:
            self._err_code_by_unit[unit] = (int(code, 16 if code.startswith("0x") else 10), now)

    def _note_chamber(self, text: str, unit: Optional[int], now: float) -> None:
        """
        Keep what an AMS said about its chamber while it dries, and log it once a minute.

        :param text: the AMS line
        :param unit: the unit's chain index, or None when the line is not tied to one
        :param now: the time the line arrived
        """
        if ("[AMS_CHMB]" in text
            and ("res:" in text
                 or "i_avr:" in text
                 or " i:" in text)):
            self.logger.debug(f"{self.name}: selfcheck | "
                              + text.split("[AMS_CHMB]", 1)[-1].strip()[:150])
        m = _CHMB_STATE_RE.search(text)
        if m is None:
            return
        state, target, temp, humidity = m.groups()
        heater = _CHMB_AD_RE.search(text)
        ad_n, ad_v = heater.groups() if heater else (None, None)
        if unit is not None:
            rec = {"temp": float(temp), "seen": now, "state": int(state),
                   "target": float(target)}
            if humidity:
                rec["humidity"] = int(humidity)
            if ad_n:
                rec["ad_n"] = int(ad_n)
            if ad_v:
                rec["ad_v"] = float(ad_v)
            self._chmb_by_unit[unit] = rec
        if now - self._last_chmb_t < 60.0:
            return
        self._last_chmb_t = now
        self.logger.debug(f"{self.name}: drying -- chamber {temp}C"
                          f"{f', ad {ad_n}' if ad_n else ''}{f'/{ad_v}' if ad_v else ''}"
                          f"{f', humidity {int(humidity)}%' if humidity else ''}, "
                          f"target {target}C")

    def _say_in_words(self, text: str, unit: Optional[int], now: float) -> None:
        """
        Put an AMS line into words. What needs the user goes to the console; the steps of a load
        or a scan are logged when verbose.

        :param text: the AMS line
        :param unit: the unit's chain index, or None for the active unit
        :param now: the time the line arrived
        """
        for pattern, render, *kind in _AMS_HUMAN:
            m = pattern.search(text)
            if not m:
                continue
            if render is None:
                return
            if (kind
                and not self._verbose()):
                continue
            msg = f"{self._speaker(unit)}: {render(m)}"
            if kind == [True]:
                self.logger.debug(msg, only_debug=True)
            elif (msg != self._last_human
                  and now - self._last_human_t >= 1.0):
                self._last_human = msg
                self._last_human_t = now
                self.logger.info(msg)

    def _log_narration(self, text: str, now: float) -> None:
        """
        Write an AMS line to AFC.log when verbose. One that repeats is written once a minute, with
        how often it was heard.

        :param text: the AMS line
        :param now: the time the line arrived
        """
        if text == self._last_dbg:
            self._last_dbg_n += 1
            if now - self._last_dbg_t < 60.0:
                return
            text = f"(x{self._last_dbg_n} repeated) {text}"
        else:
            self._last_dbg = text
            self._last_dbg_n = 1
        self._last_dbg_t = now
        if self._verbose():
            self.logger.debug(f"AMS: {text}", only_debug=True)

    def _on_linkkey(self, obj: dict) -> None:
        """
        Log whether the bridge stored the link key it was given.

        :param obj: the `linkkey` frame
        """
        saved = obj["saved"]
        if saved == 1:
            self.logger.debug("BridgeBox: link key stored on the bridge; it is asked "
                              "for from the next connection")
        elif saved == 0:
            self.logger.debug("BridgeBox: link key already stored on the bridge",
                              only_debug=True)
        else:
            self.logger.warning(f"BridgeBox: it did not store the link key {obj}")

    def _on_mcaddr(self, obj: dict) -> None:
        """
        Keep the address the bridge confirmed for a unit.

        :param obj: the `mcaddr` frame
        """
        with self._lock:
            self._mcaddr_ack[obj["unit"]] = obj["addr"]

    def _on_slow(self, obj: dict) -> None:
        """
        Log, when verbose, that the bridge was held up for longer than usual.

        :param obj: the `slow` frame
        """
        if self._verbose():
            self.logger.debug(f"BridgeBox: bridge loop held {obj['ms']} ms (bus reads "
                              f"{obj['rr_ms']} ms over {obj['rr_n']}, longest "
                              f"{obj['rr_max_us']} us, capped {obj['capped']}, capscans "
                              f"{obj['capscan']})", only_debug=True)

    def _on_sniff(self, obj: dict) -> None:
        """
        Write a frame the bridge heard while it listens to AFC.log.

        :param obj: the `sniff` frame
        """
        counters = "".join(f" {key}={obj[key]}" for key in ("sq", "ov", "rf", "us")
                           if key in obj)
        self.logger.debug(f"SNIFF {obj['hex']}{counters}", only_debug=True)

    def _on_sniff_mode(self, obj: dict) -> None:
        """
        Say that the bridge started or stopped listening only. It answers status requests either
        way, so nothing else tells a listening bridge from units that went quiet.

        :param obj: the `sniff_mode` frame
        """
        mode = ("ON -- it only listens and is NOT driving the bus" if obj["on"]
                else "OFF -- it drives the bus again")
        self.logger.info(f"{self.name}: BridgeBox sniff mode {mode}")

    def _on_info(self, obj: dict) -> None:
        """
        Keep what the board is. An uptime that went back means that it restarted.

        :param obj: the `info` frame
        """
        with self._lock:
            self._info = obj
        self.logger.debug(f"BridgeBox: info REPLY chip={obj.get('chip')} "
                          f"fw={obj.get('fw')} up={obj.get('up')}")
        if self.led is not None:
            self.led.on_info(self, obj)
        up, before = obj.get("up", 0), self._fw_up_ms
        self._fw_up_ms = up
        if (before is None
            or up >= before):
            return
        self._fw_rebooted = True
        if self._expect_reset:
            self._expect_reset = False
            self.logger.info(f"BridgeBox: the BridgeBox restarted on {obj.get('fw')}")
        else:
            self.logger.debug(f"BridgeBox: bridge REBOOTED (uptime {before} -> {up} "
                              f"ms); units on the wire lost their master")
            self.logger.info("BridgeBox: the BridgeBox restarted; reconnecting its AMS units")
        # The units look for a restart once after each reconnect. They already did when this answer
        # is late, or when an S3 or C3 on USB restarted, whose port stays open.
        if self._looked_for_reboot:
            self.replay_reconnect_listeners()

    def _on_wifi(self, obj: dict) -> None:
        """
        Log the state of the board's WiFi.

        :param obj: the `wifi` frame
        """
        # A board says its WiFi state when it starts, so its uptime is read again.
        self._info_asked = False
        if "cleared" in obj:
            said = f"wiped, cleared={obj['cleared']} by={obj.get('by', 'command')}"
        else:
            said = (f"link={obj.get('link')} ip={obj.get('ip')} assoc={obj.get('assoc')} "
                    f"tries={obj.get('tries')}")
        self.logger.debug(f"{self.name}: bridge WiFi {said}")

    def _on_scan_answer(self, obj: dict) -> None:
        """
        Write the bridge's answer to a scan, a measurement or a filament switch move to AFC.log.

        :param obj: the `scan`, `capscan`, `cali`, `reid` or `fswitch` frame
        """
        self.logger.debug(f"BridgeBox: bridge answered {json.dumps(obj, sort_keys=True)}",
                          only_debug=True)

    def _on_fswitch(self, obj: dict) -> None:
        """
        Fold the bridge's answer about the filament switch into the latest status frame.

        :param obj: the `fswitch` frame
        """
        with self._lock:
            self._fswitch_seq += 1
            # Like the status frame, which leaves out a switch that never answered.
            if (self._latest is not None
                and obj["seen"]):
                self._latest = dict(self._latest, fs=obj)
        self._on_scan_answer(obj)

    def _on_chain(self, obj: dict) -> None:
        """
        Keep the chain's report: the UID, class and tag byte of each unit, and the state of the
        capacity window and of an AMS HT's select.

        :param obj: the `chain` frame
        """
        uids = obj["uids"].strip().upper()
        with self._lock:
            self._chain_uids = [u.strip() for u in uids.split(",")] if uids else []
            self._chain_htmask = obj.get("htmask", 0)
            self._chain_capmask = obj.get("capmask")
            self._chain_fw = obj.get("fw", "")
            self._chain_a2mask = obj.get("a2mask", 0)
            self._chain_a2asks = [int(x) for x in obj.get("a2asks", "").split(",") if x]
            self._chain_tags = obj.get("tags", "")
            self._chain_capn = obj.get("capn", 0)
            self._chain_capdiag = obj.get("capdiag", 0)
            self._chain_capwhy = obj.get("capwhy")
            self._chain_capwhy_unit = obj.get("capwhyu")
            self._chain_capwhy_slot = obj.get("capwhys")
            self._chain_sel = (obj.get("selid", -1), obj.get("selsent", 0), obj.get("selack", 0))

    def chain_uids(self) -> List[str]:
        """
        The unit UIDs on the chain, from the last `chain` frame.

        :return List[str]: a copy, in chain order
        """
        with self._lock:
            return list(self._chain_uids)

    def chain_snapshot(self) -> Dict[str, Any]:
        """
        The chain's last report.

        :return Dict[str, Any]: its `uids`, `htmask`, `a2mask` and `a2asks`
        """
        with self._lock:
            return {"uids": list(self._chain_uids), "htmask": self._chain_htmask,
                    "a2mask": self._chain_a2mask, "a2asks": list(self._chain_a2asks)}

    def mcaddr_ack(self, unit: int) -> Optional[int]:
        """
        The address the bridge confirmed for a unit in its last `mcaddr` frame.

        :param unit: the unit's chain index
        :return Optional[int]: the address, or None when none was confirmed
        """
        with self._lock:
            return self._mcaddr_ack.get(unit)

    def chain_diag(self) -> Tuple[int, str, Tuple[int, int, int]]:
        """
        Chain details for a diagnostic report.

        :return Tuple[int, str, Tuple[int, int, int]]: the HT unit bits, the firmware version,
                                                       and the last selection's id, sent and acked
                                                       counts
        """
        with self._lock:
            fw = str((self._info or {}).get("fw") or "")
            return self._chain_htmask, fw or self._chain_fw, self._chain_sel

    QUIET_WARN_S = 45.0
    QUIET_REPEAT_S = 300.0
    QUIET_DROP_S = 30.0
    INFO_AFTER_APPLY_S = 5.0
    RESET_QUIET_S = 2.0
    RESTART_S = 30.0

    def _check_quiet(self) -> None:
        """
        Warn when the bridge has been unreachable or silent for `QUIET_WARN_S`, repeating every
        `QUIET_REPEAT_S`.
        """
        now = time.monotonic()
        down = self._serial is None
        since = self._down_t if down else self._last_frame_t
        if since is None:
            return
        quiet_for = now - since
        if (quiet_for < self.QUIET_WARN_S
            or not self._silence_due(now)):
            return
        if down:
            self.logger.warning(f"BridgeBox: unreachable for {quiet_for:.0f}s "
                                f"({self._open_error}); commands are being dropped")
        else:
            self.logger.warning(f"BridgeBox: silent for {quiet_for:.0f}s")

    def _silence_due(self, now: float) -> bool:
        """
        Whether to warn of a silence now: once every `QUIET_REPEAT_S` until the bridge speaks.

        :param now: the current time
        :return bool: True when a warning is due, which then counts as given
        """
        last = self._silence_logged_t
        if (last is not None
            and (now - last) < self.QUIET_REPEAT_S):
            return False
        self._silence_logged_t = now
        return True

    def _note_unknown_command(self) -> None:
        """
        Say that the BridgeBox did not know a command, and how to update it. Said once; a repeat
        goes to the log only.
        """
        if self._unknown_cmd_said:
            self.logger.debug("BridgeBox: bridge error: unknown command", only_debug=True)
            return
        self._unknown_cmd_said = True
        fw = str((self._info or {}).get("fw") or "")
        runs = f" (firmware {fw})" if fw else ""
        self.logger.warning(f"BridgeBox: the BridgeBox{runs} does not know a command this AFC "
                            f"sent, as one on older firmware answers. Update it with "
                            f"AFC_BAMBU_FLASH: see BRIDGE_FLASH_HOWTO.md.")

    def _note_uartdiag(self, obj: dict) -> None:
        """
        Say when the AMS bus goes quiet and how, from the bridge's `uartdiag` frames: no signal, or
        signal with no messages. Say so again when messages flow.

        :param obj: the `uartdiag` frame
        """
        self.logger.debug(f"BridgeBox: bridge uartdiag {obj}", only_debug=True)
        why = obj["why"]
        now = (why, obj["edges"], obj["frames"])
        prev, self._diag_prev = self._diag_prev, now
        label = self.wifi.label if self.wifi is not None else "BridgeBox"
        if why == "frames":
            if self._bus_said is not None:
                self._bus_said = None
                self.logger.info(f"{label}: the AMS bus is talking again")
            return
        if (why != "still"
            or prev is None
            or prev[0] not in ("silent", "still")
            or now[1] < 0
            or now[2] != prev[2]):
            return
        state = "no_signal" if now[1] == prev[1] else "deaf"
        if state == self._bus_said:
            return
        self._bus_said = state
        if state == "no_signal":
            self.logger.warning(f"{label}: no signal on the AMS bus. Check the bus cable to "
                                f"the BridgeBox and that the AMS has power.")
        else:
            self.logger.warning(f"{label}: the BridgeBox hears the AMS bus but no message "
                                f"gets through. Press RST on the BridgeBox; it reconnects by "
                                f"itself.")

    def _mark_connected(self) -> None:
        """
        Start a new connection: reset its grace and info state, and give an unchallenged board the
        link key to store.
        """
        self._connected_t = time.monotonic()
        self._grace_this_conn = self._spoke_since_connect
        self._spoke_since_connect = False
        self._info_asked = False
        if (self.store_key
            and not (isinstance(self._serial, TcpPort)
                     and self._serial.challenged)):
            self.send({"cmd": "linkkey", "key": self.store_key})
        if self.wifi is not None:
            self.wifi.on_connect(self._serial)

    def _drop_if_silent(self) -> bool:
        """
        Drop an open link that has been silent for `QUIET_DROP_S`, or for `RESET_QUIET_S` after an
        asked-for reset over TCP, to force a reconnect.

        :return bool: True when the link was dropped
        """
        if (self._serial is None
            or self._fw_raw):
            return False
        since = self._last_frame_t
        if self._connected_t is not None:
            since = self._connected_t if since is None else max(since, self._connected_t)
        if since is None:
            return False
        now = time.monotonic()
        quiet_for = now - since
        if (self._expect_reset
            and isinstance(self._serial, TcpPort)
            and quiet_for >= self.RESET_QUIET_S):
            self._restart_began()
            self._drop_port()
            return True
        if quiet_for < self.QUIET_DROP_S:
            return False
        say = self.logger.warning if self._silence_due(now) else self.logger.debug
        say(f"BridgeBox: silent for {self.QUIET_DROP_S:.0f}s on an open link -- dropping it to "
            f"force a reconnect")
        self._drop_port()
        return True

    def _restart_began(self) -> None:
        """
        Note that the board began the restart it was asked for, and say so.
        """
        self._expect_reset = False
        self._restart_t = time.monotonic()
        self.logger.info("BridgeBox: it restarts as asked; reconnecting")

    def restarting(self) -> bool:
        """
        Whether the board began a restart it was asked for less than `RESTART_S` ago.

        :return bool: True while it can still be starting
        """
        return (self._restart_t is not None
                and time.monotonic() - self._restart_t < self.RESTART_S)

    def is_connected(self) -> bool:
        """
        Whether a port is open.

        :return bool: True while the link is up
        """
        return self._serial is not None

    def link(self) -> Optional[str]:
        """
        How the host reaches the bridge now, for a panel to show.

        :return Optional[str]: "wifi" over its TCP link, "usb" over its serial port, None while
        no port is open
        """
        port = self._serial
        if port is None:
            return None
        return "wifi" if isinstance(port, TcpPort) else "usb"

    def silent_for(self) -> Optional[float]:
        """
        How long since the bridge last sent anything. Within `CONNECT_GRACE_S` of a reconnect, it
        counts from the reconnect when the bridge spoke on the connection before.

        :return Optional[float]: seconds, or None before the first frame
        """
        if self._last_frame_t is None:
            return None
        now = time.monotonic()
        quiet = now - self._last_frame_t
        if (self._grace_this_conn
            and self._connected_t is not None
            and (now - self._connected_t) < CONNECT_GRACE_S):
            return min(quiet, now - self._connected_t)
        return quiet

    def _note_frame_gap(self, now: float) -> None:
        """
        Log a gap longer than `SILENCE_LOG_S` since the last frame on this connection, with how many
        writes timed out during it.

        :param now: the time the new data arrived
        """
        total = self._write_timeouts
        n = total - self._gap_timeouts_seen
        self._gap_timeouts_seen = total
        prev = self._last_frame_t
        if (prev is None
            or (self._connected_t is not None
                and prev < self._connected_t)):
            return
        gap = now - prev
        if gap <= SILENCE_LOG_S:
            return
        self.logger.debug(f"BridgeBox: bridge was silent {gap:.1f} s; {n} write(s) timed "
                          f"out meanwhile", only_debug=True)

    def down_since(self) -> Optional[float]:
        """
        When the link went down.

        :return Optional[float]: the time, or None while connected
        """
        return None if self._serial is not None else self._down_t

    def _drop_port(self) -> None:
        """
        Close the port and drop queued writes, so the reader reconnects.
        """
        port = self._serial
        self._serial = None
        self._connected_t = None
        if (port is not None
            or self._down_t is None):
            self._down_t = time.monotonic()
            self._down_epoch += 1
        while True:
            try:
                self._wq.get_nowait()
            except queue.Empty:
                break
        if port is not None:
            self._close(port)

    def _port_failed(self, port: Any, doing: str, error: Exception) -> None:
        """
        Drop a port that could not be read or written, so the reader reconnects. Nothing is said
        about one that was let go on purpose.

        :param port: the port
        :param doing: what failed, such as `read`
        :param error: why it failed
        """
        if self._serial is not port:
            return
        if (self._run
            and not self.held()):
            if self._expect_reset:
                self._restart_began()
            else:
                self.logger.warning(f"BridgeBox: {doing} failed: {error}; reconnecting")
                self.logger.debug(f"BridgeBox: {doing}", traceback=traceback.format_exc())
        self._drop_port()

    def _reader(self) -> None:
        """
        Reader thread: open the port when there is none, then read lines and handle each one. A
        read failure or a long silence drops the port.
        """
        try:
            thread_name = threading.current_thread().name
            chelper.get_ffi()[1].set_thread_name(thread_name.encode("utf-8"))
        except Exception:
            pass
        buf = b""
        while self._run:
            port = self._serial
            if port is None:
                buf = b""
                self._reopen()
                continue
            try:
                chunk = port.read(64)
            except Exception as e:
                self._port_failed(port, "read", e)
                continue
            if not chunk:
                self._check_quiet()
                self._drop_if_silent()
                continue
            now = time.monotonic()
            self._note_frame_gap(now)
            self._last_frame_t = now
            self._silence_logged_t = None
            self._spoke_since_connect = True
            *lines, buf = (buf + chunk).split(b"\n")
            for raw in lines:
                self._take_line(raw.decode(errors="replace"))

    def _reopen(self) -> None:
        """
        Try once to open the port again, and wait longer after each time it does not open.
        """
        if self.held():
            time.sleep(0.25)
            return
        try:
            port = self._serial_factory()
            # The hold lock keeps a hold from landing between the check and the reconnect being
            # announced for a port it closed.
            with self._hold_lock:
                self._serial = port
                # A stop or a hold that came while the port was opening.
                if (not self._run
                    or self.held()):
                    self._drop_port()
                    return
                self._announce_link()
            self._backoff = 0.5
        except Exception as e:
            self._open_error = str(e)
            self._check_quiet()
            time.sleep(self._backoff)
            self._backoff = min(self._backoff * 2, 5.0)

    def _announce_link(self) -> None:
        """
        Start a connection that was lost anew: say so and run the reconnect callbacks.
        """
        down_for = time.monotonic() - self._down_t if self._down_t is not None else 0.0
        self._down_t = None
        self._mark_connected()
        if down_for >= self.RECONNECT_SAY_S:
            self.logger.info(f"BridgeBox: the BridgeBox link is back after {down_for:.0f}s")
        else:
            self.logger.debug(f"BridgeBox: bridge reconnected"
                              f"{f' after {down_for:.0f}s down' if down_for >= 1 else ''}")
        self._looked_for_reboot = False
        # The answer says whether the board restarted.
        self.send({"cmd": "info"})
        self.replay_reconnect_listeners()

    def _take_line(self, line: str) -> None:
        """
        Handle a line for the reader thread, which has to outlive a line it cannot handle. Each
        kind of failure is said once.

        :param line: the line, without its newline
        """
        try:
            self.handle_line(line)
        except Exception as e:
            if repr(e) in self._line_errors:
                return
            self._line_errors.add(repr(e))
            self.logger.debug(f"BridgeBox: could not handle a line from the bridge: {line[:200]}",
                              traceback=traceback.format_exc())
