# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# This file includes an implementation of ACE2 commands adapted from the multiACE project. https://github.com/decay71/multiace
# Originally authored by decay71 and licensed under the GNU General Public License v3.0.
# Full license text available at: https://www.gnu.org/licenses/gpl-3.0.html
#
# AFC unit driver for the Anycubic ACE PRO 2 filament changer.
#
# The Pro 2 speaks a completely different wire protocol from the original ACE
# Pro: a binary, sequence-numbered, Protocol-Buffers-style framing (not the V1
# JSON protocol). That wire protocol, the framing, Kermit-style CRC16, the
# command opcodes, the per-command protobuf field layouts, and the response
# decoders, is adapted from the multiACE project:
#
#     multiACE, https://github.com/decay71/multiace (GPL-3.0)
#
# Everything else (lane load/unload, feed assist, RFID->Spoolman, dryer, the
# diagnostics) is inherited unchanged from the V1 AFC_ACE unit: this class just
# swaps the serial transport. multiACE's protocol maps the same V1 method names
# and returns V1-shaped result dicts, so the V1 unit code runs as-is.

from __future__ import annotations

import contextlib
import glob
import logging
import os
import struct
import time

from typing import Any, Callable, Dict, List, Optional, Tuple, Union, TYPE_CHECKING

from extras.AFC_ACE import (
    afcACE, ACEConnection, ACESerialError, ACETimeoutError, REQUEST_TIMEOUT,
    FEED_SPEED_CEILING, HUB_SWITCH_STEP, HUB_SWITCH_TRIES, _ACE_CLAIMED_PORTS,
)

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from extras.AFC_lane import AFCLane
    from extras.AFC_utils import AFCGcmd
    from gcode import GCodeCommand
    from reactor import SelectReactor as Reactor

_logger = logging.getLogger("AFC_ACE2")


# V2 wire protocol (adapted from multiACE, decay71/multiace, GPL-3.0)
# Frame: PREAMBLE(2) | flags(1) | seq(2 LE) | cmd(1) | payLen(1) | payload |
#        CRC16(2 LE) | END_MARKER(1)
PREAMBLE = b'\xFF\xAA'
END_MARKER = 0xFE
FLAG_REQUEST = 0x00
FLAG_RESPONSE = 0x80
# ACE2 firmware encoder-per-mm scale: the feed-check expects
# encoder_reading = commanded_mm * 1.2342. Used to validate SET_FEED_CHECK
# params and report slip.
ACE2_ENCODER_SCALE = 1.2342
# The unit answers a feed or an unwind as the move starts. A long move waits
# this long for that answer before asking the slot whether it is moving.
MOVE_ACK_TIMEOUT = 3.0
# Wait for that status reply; a move must outlast both waits to be checked.
MOVE_ACK_MARGIN = 2.0
# An unload takes up about this much before its long unwind (rollback assist
# and the buffer's collapse), so the unwind that puts the tip back where a
# load starts is this much shorter than the feed a calibration measures.
CALIBRATE_UNLOAD_TAKEUP = 40.0
# A load's feed runs this far past where a calibration saw the filament touch
# the extruder gears, so it ends pressed into them.
CALIBRATE_PRESS = 35.0
# A hub calibration backs off the hub's switch at this speed (mm/s), so the
# unwind stops close to where the switch clears.
HUB_SWITCH_SPEED = 25.0
# A move run until a check says so reads that check this often (s).
RUN_UNTIL_POLL = 0.1
# A feed that looks for a lane's filament at a sensor runs this far (mm) past
# the lane's own way to its toolhead before it is given up.
FEED_TO_PAST = 500.0
HEADER_LEN = 7
TRAILER_LEN = 3
MIN_FRAME_LEN = HEADER_LEN + TRAILER_LEN
MAX_PAYLOAD_LEN = 100


class Cmd:
    """ACE2 serial-protocol command opcodes.

    Each attribute is the integer command byte sent to (or received from) the
    ACE2 controller in a protocol frame. Grouped roughly by function: device
    discovery/identity, status/info queries, feed/rollback motion, drying, RFID,
    and miscellaneous hardware controls (valve, fan, temperature).
    """
    DISCOVER_DEVICE = 0
    ASSIGN_DEVICE_ID = 1
    IAP_VERSION = 5
    GET_STATUS = 6
    GET_INFO = 7
    FEED_OR_ROLLBACK = 8
    STOP_FEED_OR_ROLLBACK = 9
    UPDATE_SPEED = 10
    DRYING = 11
    SET_DRY_TEMP = 12
    GET_FILAMENT_INFO = 13
    SET_RFID_ENABLE = 14
    GET_MATERIAL_INFO = 16
    SET_MATERIAL_NAME = 18
    SET_FEED_CHECK = 19
    GET_TEMP = 64
    SET_DRY_POWER = 65
    SET_VALVE = 66
    FILAMENT_IDENTIFY = 68
    RFID_TEST = 69
    FLASH_LED = 70
    SET_FAN = 71
    # Opcode 73 (GET_SENSOR_STATE) returns the 17-channel filament-sensor
    # bitmask; kept under both names for clarity.
    GET_KEY_STATE = 73
    GET_SENSOR_STATE = 73
    GET_FEED_INFO = 76
    # Custom firmware patch (ace2_rfid): expose the MFRC522 registers so the host
    # runs the full OpenRFID stack (Bambu MIFARE, Anycubic NTAG, raw UID). Both
    # take a single packed-u32 field 1; reg-read replies field 1 = value.
    #   reg-read  arg = (slot<<16) | reg              -> {1: value}
    #   reg-write arg = (slot<<16) | (reg<<8) | value -> {} (ack)
    MFRC522_REG_READ = 0x50
    MFRC522_REG_WRITE = 0x51
    # ace2_rfid v2: host-owned reader power so encrypted (Bambu MIFARE) reads
    # aren't interrupted by the firmware's own identify power-gating.
    #   reader-power arg = (reader_index<<16) | on   (on=1 power, 0 off) -> {} ack
    # reader_index is the physical slot >> 1 (2 readers cover 4 slots).
    MFRC522_READER_POWER = 0x52

SLOT_STATES = {0: 'ready', 1: 'feeding', 2: 'rollback', 3: 'assisting', 4: 'rollback_assisting',
               5: 'preloading', 6: 'upgrading', 129: 'feed_error', 130: 'rollback_error',
               131: 'assist_error', 132: 'preload_error', 133: 'stuck_error', 134: 'tangled_error',
               135: 'motor_error'}
FILAMENT_STATES = {0: 'empty', 1: 'unknown', 2: 'identified', 3: 'identifying'}

# GET_SENSOR_STATE (opcode 73) 17-channel bitmask layout: each of the 4 slots
# has 4 optical sensors, then a single shared buffer-feed sensor at bit 16.
# INSERT (4*slot+0) toggles on spool insert. BUF_RST (4*slot+2) is on at rest and
# BUF_BACK (4*slot+3) at the back limit (the slot's buffer-position switches).
# The shared BUF_FEED (bit 16) pulses while the buffer moves between the two.
SENSORS_PER_SLOT = 4
SENSOR_INSERT, SENSOR_EMPTY, SENSOR_BUF_RST, SENSOR_BUF_BACK = 0, 1, 2, 3
SENSOR_BUF_FEED_BIT = 16     # shared buffer-feed sensor (not per-slot)
SENSOR_BITMASK_WIDTH = 17
DRY_STATES = {0: 'stop', 1: 'starting', 2: 'keeping', 3: 'stopping', 4: 'ptc_error', 5: 'ntc_error'}

FEED_MODE_FEED = 0
FEED_MODE_ROLLBACK = 1
FEED_MODE_ASSIST = 2
FEED_MODE_ROLLBACK_ASSIST = 3

# FLASH_LED (opcode 70) payload that blinks the four lane LEDs: two rounds of
# five slow flashes, about 6 s.
# Field 1 is a component mask; 0x0F is the four lane LEDs, and its other bits
# drive other parts of the unit, so only these values are ever sent.
# Fields 2-6 are the blink pattern.
FLASH_LED_LANES = ((1, 0x0F), (2, 2), (3, 0), (4, 4), (5, 0), (6, 0))

# Opcodes whose response reports a status/error in protobuf field 1 (0 = ok).
# For every other opcode field 1 is data; the feed/rollback family's error_2
# refusal is relied on by _start_feed_assist and the load sequence.
_ERROR_CODE_OPCODES = frozenset({Cmd.FEED_OR_ROLLBACK, Cmd.STOP_FEED_OR_ROLLBACK, Cmd.UPDATE_SPEED})

def crc16_kermit(data: Union[bytes, bytearray]) -> int:
    """
    Compute the Kermit-style CRC16 used by the ACE 2 Pro framing.

    :param data: Bytes-like sequence to checksum.
    :return int: 16-bit CRC value as an integer.
    """
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc & 0xFFFF

# protobuf encode helpers
def pb_varint(value: int) -> bytes:
    """
    Encode an unsigned integer as a protobuf base-128 varint.

    :param value: Non-negative integer to encode.
    :return bytes: Bytes containing the varint encoding.
    """
    r = bytearray()
    value = int(value)
    if value < 0:
        # A negative slot/length/speed would silently truncate to a bogus small
        # positive (7-bit mask), sending the unit a wrong motion parameter with
        # no diagnostic. Reject it instead.
        error_str = f"pb_varint cannot encode negative value {value}"
        raise ValueError(error_str)
    while value > 0x7F:
        r.append((value & 0x7F) | 0x80)
        value >>= 7
    r.append(value & 0x7F)
    return bytes(r)

def pb_uint32(field: int, value: int) -> bytes:
    """
    Encode a protobuf varint field (wire type 0) with a uint32 value.

    :param field: Protobuf field number.
    :param value: Integer value to encode.
    :return bytes: Bytes containing the tag and varint-encoded value.
    """
    return pb_varint((field << 3) | 0) + pb_varint(int(value))

def pb_bool(field: int, value: Any) -> bytes:
    """
    Encode a protobuf varint field (wire type 0) with a boolean value.

    :param field: Protobuf field number.
    :param value: Truthy value encoded as 1, falsy as 0.
    :return bytes: Bytes containing the tag and varint-encoded boolean.
    """
    return pb_varint((field << 3) | 0) + pb_varint(1 if value else 0)

def pb_string(field: int, text: Union[str, bytes]) -> bytes:
    """
    Encode a protobuf length-delimited field (wire type 2) with a UTF-8 string.

    :param field: Protobuf field number.
    :param text: str (UTF-8 encoded) or bytes-like value.
    :return bytes: Bytes containing the tag, length varint, and the raw bytes.
    """
    data = text.encode('utf-8') if isinstance(text, str) else bytes(text)
    return pb_varint((field << 3) | 2) + pb_varint(len(data)) + data

# protobuf decode helpers
def pb_decode_varint(data: Union[bytes, bytearray], pos: int) -> Tuple[int, int]:
    """
    Decode a single base-128 varint from a buffer at a given offset.

    :param data: Bytes-like buffer to read from.
    :param pos: Index at which to start decoding.
    :return Tuple[int, int]: Tuple of (decoded integer, index past the varint).
    """
    result, shift = 0, 0
    while pos < len(data):
        b = data[pos]
        pos += 1
        result |= (b & 0x7F) << shift
        if not (b & 0x80):
            return result, pos
        shift += 7
    return result, pos

def pb_decode(data: Union[bytes, bytearray]) -> Dict[int, List[Tuple[int, Any]]]:
    """
    Decode a protobuf message into a mapping of field number to entries.

    Supports varint (0), 64-bit (1), length-delimited (2) and 32-bit (5) wire
    types; decoding stops on an unsupported wire type or truncated data.

    :param data: Raw protobuf-encoded bytes.
    :return dict: Dict mapping each field number to a list of
                  `(wire_type, value)` tuples in the order they appeared.
    """
    fields: Dict[int, Any] = {}
    pos = 0
    val: Any
    while pos < len(data):
        tag, pos = pb_decode_varint(data, pos)
        fnum, wtype = tag >> 3, tag & 7
        if wtype == 0:
            val, pos = pb_decode_varint(data, pos)
        elif wtype == 1:
            if pos + 8 > len(data):
                break
            val = struct.unpack_from('<d', data, pos)[0]
            pos += 8
        elif wtype == 2:
            ln, pos = pb_decode_varint(data, pos)
            val = bytes(data[pos:pos + ln])
            pos += ln
        elif wtype == 5:
            if pos + 4 > len(data):
                break
            val = struct.unpack_from('<f', data, pos)[0]
            pos += 4
        else:
            break
        fields.setdefault(fnum, []).append((wtype, val))
    return fields

def _fval(fields: Dict[int, List[Tuple[int, Any]]], num: int, default: Any = 0) -> Any:
    """
    Return the value of the first entry for a protobuf field.

    :param fields: Decoded fields mapping from :func:`pb_decode`.
    :param num: Field number to look up.
    :param default: Value returned when the field is absent.
    :return Any: The field's first value, or `default` if not present.
    """
    return fields.get(num, [(0, default)])[0][1]

def _fstr(fields: Dict[int, List[Tuple[int, Any]]], num: int, default: str = '') -> str:
    """
    Return a decoded string for the first entry of a length-delimited field.

    :param fields: Decoded fields mapping from :func:`pb_decode`.
    :param num: Field number to look up.
    :param default: Value returned when the field is not bytes.
    :return str: UTF-8 decoded string, a hex string if decoding fails, or
             `default` when the field value is not bytes.
    """
    val = fields.get(num, [(2, b'')])[0][1]
    if isinstance(val, bytes):
        try:
            return val.decode('utf-8')
        except UnicodeDecodeError:
            return val.hex()
    return default

def dump_fields(fields: Dict[int, List[Tuple[int, Any]]]) -> Dict[int, Any]:
    """
    Render a pb_decode field map into a readable diagnostic mapping, for
    raw-dump commands. field number -> decoded entry (int, float, printable
    'string', or 'hex:..' for binary / nested data).

    :param fields: Decoded fields mapping from :func:`pb_decode`.
    :return Dict[int, Any]: Dict of field number -> value (or list when a field repeats).
    """
    out = {}
    for fnum in sorted(fields):
        entries = []
        for wtype, val in fields[fnum]:
            if wtype == 0:
                entries.append(val)
            elif wtype in (1, 5):
                entries.append(round(float(val), 4))
            elif isinstance(val, (bytes, bytearray)):
                try:
                    s = val.decode('utf-8')
                    entries.append(repr(s) if s.isprintable() else 'hex:' + val.hex())
                except Exception:
                    entries.append('hex:' + val.hex())
            else:
                entries.append(val)
        out[fnum] = entries if len(entries) > 1 else entries[0]
    return out

def method_to_v2(method: str, params: Optional[Dict[str, Any]]) -> Tuple[int, bytes]:
    """
    Map a V1 method name + params to a (cmd_opcode, protobuf_payload) tuple.

    Unknown methods fall back to a harmless `GET_STATUS` query.

    :param method: V1 method name (e.g. `feed_filament`, `get_status`).
    :param params: Optional dict of method parameters; treated as empty if None.
    :return Tuple[int, bytes]: Tuple of (V2 command opcode, protobuf-encoded payload bytes).
    """
    params = params or {}
    if method == 'get_info':
        return Cmd.GET_INFO, b''
    if method == 'get_status':
        return Cmd.GET_STATUS, b''
    if method == 'discover_device':
        return Cmd.DISCOVER_DEVICE, b''
    if method == 'start_feed_assist':
        slot = int(params.get('index', 0))
        speed = int(params.get('speed', 10))
        return Cmd.FEED_OR_ROLLBACK, (pb_uint32(1, slot) + pb_uint32(2, speed) + pb_uint32(3, 0)
                                      + pb_uint32(4, FEED_MODE_ASSIST))
    if method == 'start_rollback_assist':
        # Assist in reverse: the ACE reels in what the extruder pushes back into
        # its buffer. STOP_FEED_OR_ROLLBACK (stop_feed_assist) ends it.
        slot = int(params.get('index', 0))
        speed = int(params.get('speed', 10))
        return Cmd.FEED_OR_ROLLBACK, (pb_uint32(1, slot) + pb_uint32(2, speed) + pb_uint32(3, 0)
                                      + pb_uint32(4, FEED_MODE_ROLLBACK_ASSIST))
    if method == 'stop_feed_assist':
        return Cmd.STOP_FEED_OR_ROLLBACK, pb_uint32(1, int(params.get('index', 0)))
    if method == 'feed_filament':
        slot = int(params.get('index', 0))
        length = int(params.get('length', 0))
        speed = int(params.get('speed', 50))
        return Cmd.FEED_OR_ROLLBACK, (pb_uint32(1, slot) + pb_uint32(2, speed)
                                      + pb_uint32(3, length) + pb_uint32(4, FEED_MODE_FEED))
    if method == 'unwind_filament':
        slot = int(params.get('index', 0))
        length = int(params.get('length', 0))
        speed = int(params.get('speed', 50))
        return Cmd.FEED_OR_ROLLBACK, (pb_uint32(1, slot) + pb_uint32(2, speed)
                                      + pb_uint32(3, length) + pb_uint32(4, FEED_MODE_ROLLBACK))
    if method in ('stop_feed_filament', 'stop_unwind_filament'):
        return Cmd.STOP_FEED_OR_ROLLBACK, pb_uint32(1, int(params.get('index', 0)))
    if method == 'update_feeding_speed':
        slot = int(params.get('index', 0))
        speed = int(params.get('speed', 50))
        return Cmd.UPDATE_SPEED, pb_uint32(1, slot) + pb_uint32(2, speed)
    if method == 'get_filament_info':
        return Cmd.GET_FILAMENT_INFO, pb_uint32(1, int(params.get('index', 0)))
    if method == 'drying':
        temp = int(params.get('temp', 50))
        duration = int(params.get('duration', 0))
        # The DRYING fan field is on/off, not a speed: map any positive fan_speed
        # to 1 (unlike SET_FAN's 0-100% scale).
        fan_on = 1 if int(params.get('fan_speed', 1)) > 0 else 0
        return Cmd.DRYING, (pb_uint32(1, temp) + pb_uint32(2, duration) + pb_uint32(3, fan_on))
    if method == 'drying_stop':
        return Cmd.DRYING, pb_uint32(1, 0) + pb_uint32(2, 0)
    if method == 'flash_led':
        return Cmd.FLASH_LED, b''.join(pb_uint32(n, v) for n, v in FLASH_LED_LANES)
    if method == 'set_fan_speed':
        speed = int(params.get('speed', 0))
        return Cmd.SET_FAN, (pb_uint32(1, speed) + pb_bool(2, speed > 0) + pb_bool(3, speed > 0))
    if method == 'set_rfid_enable':
        slot = int(params.get('index', 0))
        enable = bool(params.get('enable', True))
        return Cmd.SET_RFID_ENABLE, pb_uint32(1, slot) + pb_bool(2, enable)
    if method == 'set_feed_check':
        # V2 SET_FEED_CHECK: field 1 = check_length (minimum encoder reading to
        # pass), field 2 = error_length (checkpoint distance). Both 3..254.
        check_len = int(params.get('check_length', 254))
        error_len = int(params.get('error_length', 254))
        return Cmd.SET_FEED_CHECK, (pb_uint32(1, check_len) + pb_uint32(2, error_len))
    if method == 'mfrc522_reg_read':
        # arg = (slot<<16) | reg  (see Cmd.MFRC522_REG_READ)
        return Cmd.MFRC522_REG_READ, pb_uint32(1, int(params.get('arg', 0)) & 0xFFFFFFFF)
    if method == 'mfrc522_reg_write':
        # arg = (slot<<16) | (reg<<8) | value
        return Cmd.MFRC522_REG_WRITE, pb_uint32(1, int(params.get('arg', 0)) & 0xFFFFFFFF)
    if method == 'mfrc522_reader_power':
        # arg = (reader_index<<16) | on  (see Cmd.MFRC522_READER_POWER)
        return Cmd.MFRC522_READER_POWER, pb_uint32(1, int(params.get('arg', 0)) & 0xFFFFFFFF)
    if method == 'filament_identify':
        return Cmd.FILAMENT_IDENTIFY, pb_uint32(1, int(params.get('index', 0)))
    if method == 'set_dry_temp':
        return Cmd.SET_DRY_TEMP, pb_uint32(1, int(params.get('temp', 50)))
    if method == 'get_temp':
        return Cmd.GET_TEMP, b''
    if method == 'get_feed_info':
        return Cmd.GET_FEED_INFO, b''
    if method == 'get_material_info':
        return Cmd.GET_MATERIAL_INFO, pb_uint32(1, int(params.get('index', 0)))
    if method == 'set_material_name':
        # field 1 = slot index, field 2 = the material-name string. Variable
        # length, persists to NVM, and clears the slot status byte.
        slot = int(params.get('index', 0))
        name = str(params.get('name', ''))
        return Cmd.SET_MATERIAL_NAME, pb_uint32(1, slot) + pb_string(2, name)
    if method in ('get_sensor_state', 'get_key_state'):
        return Cmd.GET_SENSOR_STATE, b''
    if method == 'raw':
        cmd_id = int(params.get('cmd', 0))
        hex_payload = params.get('hex', '') or ''
        try:
            payload = bytes.fromhex(hex_payload) if hex_payload else b''
        except ValueError:
            payload = b''
        return cmd_id, payload
    # Unknown method (e.g. V1-only enable_rfid/disable_rfid/drying_stop variants):
    # fall back to a harmless status query rather than sending garbage.
    _logger.debug(f"ACE2: unknown method {method!r} -> GET_STATUS")
    return Cmd.GET_STATUS, b''

def encode_frame(request_id: int, cmd: int, payload: bytes = b'') -> bytes:
    """
    Build a complete V2 request frame from an explicit opcode and payload.

    Lower-level than :func:`encode_request`: takes the command byte directly
    instead of mapping a method name.

    :param request_id: Sequence number for the request (truncated to 16 bits).
    :param cmd: Command opcode byte to send.
    :param payload: Raw protobuf payload bytes (default empty).
    :return bytes: Complete framed request as bytes (preamble, header, payload, CRC,
             end marker).
    :raises ValueError: When the payload exceeds `MAX_PAYLOAD_LEN`.
    """
    seq = int(request_id) & 0xFFFF
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD_LEN:
        error_str = f"V2 payload exceeds {MAX_PAYLOAD_LEN} bytes for opcode {cmd}"
        raise ValueError(error_str)
    inner = bytearray([FLAG_REQUEST, seq & 0xFF, (seq >> 8) & 0xFF, cmd & 0xFF,
                       len(payload) & 0xFF])
    inner.extend(payload)
    crc = crc16_kermit(bytes(inner))
    return (bytes(PREAMBLE) + bytes(inner) + bytes([crc & 0xFF, (crc >> 8) & 0xFF, END_MARKER]))

def encode_request(request_id: int, method: str, params: Optional[Dict[str, Any]]) -> bytes:
    """
    Build a complete V2 request frame for a method/params.

    :param request_id: Sequence number for the request (truncated to 16 bits).
    :param method: V1 method name to encode.
    :param params: Optional dict of method parameters.
    :return bytes: Complete framed request as bytes (preamble, header, payload, CRC,
             end marker).
    :raises ValueError: When the encoded payload exceeds `MAX_PAYLOAD_LEN`.
    """
    cmd, payload = method_to_v2(method, params)
    return encode_frame(request_id, cmd, payload)

def _decode_status(fields: Dict[int, List[Tuple[int, Any]]]) -> Dict[str, Any]:
    """
    Convert a decoded GET_STATUS message into a V1-shaped status dict.

    Builds a list of four slot entries (padding missing slots as empty), decodes
    the dryer sub-message, and derives an overall busy/ready status.

    :param fields: Decoded protobuf fields from :func:`pb_decode`.
    :return Dict[str, Any]: V1-shaped status dict with `slots`, `dryer_status`, `temp`,
             `humidity` and related keys.
    """
    slots: List[Dict[str, Any]] = []
    for wtype, slot_payload in fields.get(9, []):
        if wtype != 2:
            continue
        sub = pb_decode(slot_payload)
        slot_state = SLOT_STATES.get(_fval(sub, 1, 0), 'unknown')
        filament_state = FILAMENT_STATES.get(_fval(sub, 2, 0), 'empty')
        slots.append({
            # Slot index (0-based, by position), matches the V1 status shape so
            # consumers (e.g. _derive_action's slot tag) can name the slot.
            'index': len(slots),
            # Any non-empty filament state means present ('identified' needs an
            # RFID read); RFID identification is carried separately in 'rfid'.
            'status': 'empty' if filament_state == 'empty' else 'ready',
            'slot_status': slot_state,
            'sku': '', 'type': '',
            'rfid': 2 if filament_state == 'identified' else 0,
            'brand': '',
            'color': [0, 0, 0],
        })
    while len(slots) < 4:
        slots.append({
            'index': len(slots),
            'status': 'empty', 'slot_status': 'unknown',
            'sku': '', 'type': '', 'rfid': 0, 'brand': '',
            'color': [0, 0, 0],
        })
    dry_status = {'status': 'stop', 'target_temp': 0, 'duration': 0, 'remain_time': 0}
    for wtype, dry_payload in fields.get(2, []):
        if wtype != 2:
            continue
        dsub = pb_decode(dry_payload)
        dry_status = {
            'status': DRY_STATES.get(_fval(dsub, 1, 0), 'stop'),
            'target_temp': _fval(dsub, 2, 0),
            'duration': _fval(dsub, 3, 0),
            'remain_time': _fval(dsub, 4, 0),
        }
        break
    any_busy = any(s.get('slot_status') in ('feeding', 'rollback', 'preloading') for s in slots)
    return {
        'status': 'busy' if any_busy else 'ready',
        'dryer_status': dry_status,
        'temp': _fval(fields, 3, 0),
        'humidity': _fval(fields, 4, 0),
        'enable_rfid': 1 if _fval(fields, 5, 0) else 0,
        'fan_speed': 0,
        'feed_assist_count': _fval(fields, 7, 0),
        'cont_assist_time': float(_fval(fields, 8, 0)),
        'slots': slots,
    }

def v2_response_to_v1(cmd: int, seq: int, payload: bytes,
                      logger: Optional[logging.Logger] = None) -> Dict[str, Any]:
    """
    Decode a V2 response payload into a V1-shaped {id, code, msg, result}.

    :param cmd: V2 command opcode the response corresponds to.
    :param seq: Sequence number echoed from the request.
    :param payload: Raw protobuf payload bytes from the response frame.
    :param logger: Optional logger for decode failures; module logger if None.
    :return Dict[str, Any]: V1-shaped dict with `id`, `code`, `msg` and `result` keys.
    """
    # '_cmd' lets the transport verify a reply's opcode matches the pending
    # request (id-reuse guard in ACE2Connection._response_matches_pending). It's
    # a top-level key, so send_command's result.get('result') never exposes it.
    ret = {'id': seq, '_cmd': cmd, 'code': 0, 'msg': 'success', 'result': {}}
    if not payload:
        return ret
    try:
        fields = pb_decode(payload)
    except Exception as e:
        # f-string, not printf args: AFC's logger.debug takes
        # (message, only_debug, traceback).
        (logger or _logger).debug(f"ACE2 protobuf decode failure cmd={cmd}: {e}")
        return ret
    if cmd == Cmd.DISCOVER_DEVICE:
        ret['result'] = {'uid1': _fval(fields, 1), 'uid2': _fval(fields, 2),
                         'uid3': _fval(fields, 3)}
    elif cmd == Cmd.GET_INFO:
        res = {'model': 'ACE 2 Pro',
               'firmware': _fstr(fields, 1, ''),
               'boot_version': _fstr(fields, 2, '')}
        # Surface any additional get_info protobuf fields the firmware sends
        # (e.g. a per-unit / chain id), so daisy-chain support can key off them
        # instead of silently dropping them. Numeric value if scalar.
        for k in sorted(fields):
            if k not in (1, 2):
                res[f'field{k}'] = _fval(fields, k)
        ret['result'] = res
    elif cmd == Cmd.GET_STATUS:
        ret['result'] = _decode_status(fields)
    elif cmd == Cmd.GET_TEMP:
        ret['result'] = {
            'box1_temp': _fval(fields, 1, 0.0), 'box2_temp': _fval(fields, 2, 0.0),
            'ptc1_temp': _fval(fields, 3, 0.0), 'ptc2_temp': _fval(fields, 4, 0.0),
            'env_temp': _fval(fields, 5, 0.0), 'env_humidity': _fval(fields, 6, 0.0),
        }
    elif cmd == Cmd.GET_MATERIAL_INFO:
        # Stored per-slot material name (+ status byte). The name lives in a
        # nested message at field 2 -> field 1 (request field 1 = slot index;
        # response field 2 = {1: name}). Written by SET_MATERIAL_NAME (cmd 18).
        material_name = ''
        for wtype, sub_payload in fields.get(2, []):
            if wtype != 2:
                continue
            material_name = _fstr(pb_decode(sub_payload), 1, '')
            break
        ret['result'] = {
            'index': _fval(fields, 1, 0),
            'material_name': material_name,
            'status': _fval(fields, 3, 0),
            'raw': dump_fields(fields),
        }
    elif cmd == Cmd.GET_SENSOR_STATE:
        # 17-channel filament-sensor bitmask in field 1 (not an error code).
        # Decode it into the raw mask plus a per-channel boolean list.
        mask = _fval(fields, 1, 0)
        mask = int(mask) if isinstance(mask, int) else 0
        sensors = [bool(mask & (1 << i)) for i in range(SENSOR_BITMASK_WIDTH)]
        # Decode into per-slot named signals so callers get each lane's buffer
        # state (buf_rst / buf_back) without re-deriving bit offsets.
        slot_sensors = []
        for slot in range(4):
            base = slot * SENSORS_PER_SLOT
            slot_sensors.append({
                'insert': sensors[base + SENSOR_INSERT],
                'empty': sensors[base + SENSOR_EMPTY],
                'buf_rst': sensors[base + SENSOR_BUF_RST],
                'buf_back': sensors[base + SENSOR_BUF_BACK],
            })
        ret['result'] = {
            'sensor_bitmask': mask,
            'sensors': sensors,
            'slot_sensors': slot_sensors,
            'buf_feed': sensors[SENSOR_BUF_FEED_BIT],
        }
    elif cmd == Cmd.GET_FEED_INFO:
        # Per-slot feed diagnostics: repeated FeedInfo { steps, length, decoder }.
        # Field numbers follow the declaration order; best-effort decode for
        # tuning/diagnostics only.
        feeds = []
        for wtype, sub_payload in fields.get(1, []):
            if wtype != 2:
                continue
            sub = pb_decode(sub_payload)
            feeds.append({
                'steps': _fval(sub, 1, 0),
                'length': _fval(sub, 2, 0),
                'decoder': _fval(sub, 3, 0),
            })
        ret['result'] = {'feed_info': feeds, 'raw_fields': sorted(fields.keys())}
    elif cmd in (Cmd.GET_FILAMENT_INFO, Cmd.FILAMENT_IDENTIFY):
        ftype = _fstr(fields, 4, '')
        # Field 5 is repeated (up to 10), one per colour of the spool.
        colors_rgba = []
        for wtype, color_payload in fields.get(5, []):
            if wtype == 2:
                colors_rgba.append(_fval(pb_decode(color_payload), 1, 0))
        color = [0, 0, 0]
        if colors_rgba:
            rgba = colors_rgba[0]
            color = [(rgba >> 24) & 0xFF, (rgba >> 16) & 0xFF, (rgba >> 8) & 0xFF]
        # Temperature ranges live in nested {1: min, 2: max} tag fields: field 6
        # = nozzle, field 7 = bed, as the {min,max} dicts _apply_slot_info reads.
        def _temp_range(fnum: int) -> Dict[str, Any]:
            """
            Pull a min/max temperature pair out of a nested protobuf field.

            :param fnum: field number holding the range message
            :return dict: {'min', 'max'}, empty when unset
            """
            for _w, _payload in fields.get(fnum, []):
                if _w != 2:
                    continue
                _sub = pb_decode(_payload)
                _lo, _hi = _fval(_sub, 1, 0), _fval(_sub, 2, 0)
                return {'min': _lo, 'max': _hi} if (_lo or _hi) else {}
            return {}
        extruder_temp = _temp_range(6)
        bed_temp = _temp_range(7)
        ret['result'] = {
            'index': _fval(fields, 1, 0),
            # Tag format version; stock Anycubic tags carry 101.
            'version': _fval(fields, 2, 0),
            'sku': _fstr(fields, 3, ''),
            'type': ftype, 'brand': '', 'color': color,
            'colors_rgba': colors_rgba,
            'rfid': 2 if ftype else 0,
            # diameter is uint32 in 0.01mm units. Field 11 is a static tag value
            # surfaced as total_length (mm), not a live remaining.
            'diameter': _fval(fields, 8, 0) / 100.0,
            'total_length': _fval(fields, 11, 0),
            # Fields 9 (length) and 10 (icon_type): AFC's firmware formats
            # (version 0x03xx) carry the tag's UID in them; see fw_info_to_tag.
            'length': _fval(fields, 9, 0),
            'icon_type': _fval(fields, 10, 0),
            'extruder_temp': extruder_temp,
            'hotbed_temp': bed_temp,
            # Full raw field map for diagnostics (see AFC_ACE_RFID_DUMP).
            'raw': dump_fields(fields),
        }
    elif cmd == Cmd.MFRC522_REG_READ:
        # Custom passthrough reply: field 1 = the MFRC522 register byte.
        ret['result'] = {'val': _fval(fields, 1, 0) & 0xFF}
    else:
        # Only opcodes in _ERROR_CODE_OPCODES treat field 1 as an error code.
        if cmd in _ERROR_CODE_OPCODES:
            code = _fval(fields, 1, 0)
            if (isinstance(code, int)
                and code != 0):
                ret['code'] = code
                ret['msg'] = f"error_{code}"
        # No dedicated decoder for this opcode. Surface the decoded protobuf
        # field map under raw_fields. Action commands (feed/drying/valve/…)
        # land here; their callers ignore the result, so this key is harmless.
        ret['result'] = {'raw_fields': dump_fields(fields)}
    return ret

def decode_frames(buffer: bytearray,
                  logger: Optional[logging.Logger] = None) -> List[Dict[str, Any]]:
    """
    Consume complete V2 frames from a bytearray, returning V1-shaped
    response dicts (request frames are skipped). Mutates buffer in place.

    Resyncs on the preamble, validates payload length, end marker and CRC,
    dropping malformed or partial frames as needed.

    :param buffer: Mutable `bytearray` of received bytes; consumed in place.
    :param logger: Optional logger for diagnostics; module logger if None.
    :return List[Dict[str, Any]]: List of V1-shaped response dicts decoded from complete frames.
    """
    log = logger or _logger
    results = []
    while len(buffer) >= MIN_FRAME_LEN:
        start = buffer.find(PREAMBLE)
        if start < 0:
            if buffer.endswith(b'\xFF'):
                del buffer[:-1]
            else:
                del buffer[:]
            break
        if start > 0:
            del buffer[:start]
        if len(buffer) < HEADER_LEN:
            break
        payload_len = buffer[6]
        if payload_len > MAX_PAYLOAD_LEN:
            del buffer[:2]
            continue
        total_len = HEADER_LEN + payload_len + TRAILER_LEN
        if len(buffer) < total_len:
            break
        if buffer[total_len - 1] != END_MARKER:
            del buffer[:2]
            continue
        inner = bytes(buffer[2:HEADER_LEN + payload_len])
        crc_in_frame = (buffer[HEADER_LEN + payload_len]
                        | (buffer[HEADER_LEN + payload_len + 1] << 8))
        if crc_in_frame != crc16_kermit(inner):
            log.debug("ACE2 CRC mismatch, dropping frame")
            del buffer[:total_len]
            continue
        flags = buffer[2]
        seq = buffer[3] | (buffer[4] << 8)
        cmd = buffer[5]
        payload = bytes(buffer[HEADER_LEN:HEADER_LEN + payload_len])
        del buffer[:total_len]
        if not (flags & FLAG_RESPONSE):
            continue
        results.append(v2_response_to_v1(cmd, seq, payload, log))
    return results

# ACE2 auto-discovery: serial_port: auto + ace_index (V2 probe)
# Like V1's autodetect with a V2 probe. ace_index orders units by USB topology
# (cable order); the STM32 UID confirms an ACE 2 and allows pinning via ace_uid.
# Only unclaimed ports are probed.
ACE2_BYID_GLOB = "/dev/serial/by-id/*1a86_USB_Single_Serial*-if00"
def _ace2_scan_candidates() -> List[str]:
    """
    CH34x serial devices currently present, as real tty paths.

    :return List[str]: resolved tty paths, sorted by their by-id link
    """
    out: List[str] = []
    for p in sorted(glob.glob(ACE2_BYID_GLOB)):
        try:
            out.append(os.path.realpath(p))
        except Exception:
            out.append(p)
    return out

def _ace2_topology_key(real_tty: str) -> str:
    """
    Stable USB-topology sort key so 'cable order' is consistent across
    reboots: the /dev/serial/by-path link for this tty, with digit runs
    zero-padded so 2.10 sorts after 2.2 rather than lexically before it.

    :param real_tty: resolved tty path of the device
    :return str: the sort key
    """
    import re
    bypath = ""
    try:
        for p in glob.glob("/dev/serial/by-path/*"):
            with contextlib.suppress(Exception):
                if os.path.realpath(p) == real_tty:
                    bypath = os.path.basename(p)
                    break
    except Exception:
        pass
    return re.sub(r"\d+", lambda m: m.group().zfill(6), bypath or real_tty)

def _ace2_extract_uid(buf: bytearray) -> Optional[Tuple[int, int, int]]:
    """
    Pull (uid1,uid2,uid3) from the first complete discover response in buf.

    :param buf: bytes read from the port so far
    :return Optional[Tuple[int, int, int]]: the UID, or None if not found yet
    """
    i = buf.find(PREAMBLE)
    if (i < 0
        or len(buf) < i + HEADER_LEN):
        return None
    flags = buf[i + 2]
    cmd = buf[i + 5]
    payload_len = buf[i + 6]
    end = i + HEADER_LEN + payload_len + TRAILER_LEN
    if len(buf) < end:
        return None
    if (not (flags & FLAG_RESPONSE)
        or cmd != Cmd.DISCOVER_DEVICE):
        return None
    payload = bytes(buf[i + HEADER_LEN:i + HEADER_LEN + payload_len])
    try:
        fields = pb_decode(payload)
        u1 = _fval(fields, 1)
        if u1 is None:
            return None
        return (int(u1), int(_fval(fields, 2) or 0), int(_fval(fields, 3) or 0))
    except Exception:
        return None

def probe_ace2_uid(port: str, baud: int, timeout: float = 1.5) -> Optional[Tuple[int, int, int]]:
    """
    Open `port`, send one V2 discover_device, and return the ACE 2's 96-bit
    STM32 UID. Standalone (no reactor); never raises.

    :param port: serial device path to probe
    :param baud: baud rate to open it at
    :param timeout: seconds to wait for the discover reply
    :return Optional[Tuple[int, int, int]]: (uid1, uid2, uid3), or None if it is
                                            not a live ACE 2
    """
    try:
        import serial as pyserial
    except ImportError:
        return None
    ser = None
    try:
        ser = pyserial.Serial(port=port, baudrate=baud, timeout=0.2, write_timeout=0.5)
        with contextlib.suppress(Exception):
            ser.reset_input_buffer()
        ser.write(encode_frame(0, Cmd.DISCOVER_DEVICE))
        buf = bytearray()
        deadline = time.time() + timeout
        while time.time() < deadline:
            chunk = ser.read(256)
            if chunk:
                buf += chunk
                uid = _ace2_extract_uid(buf)
                if uid is not None:
                    return uid
            else:
                time.sleep(0.02)
        return None
    except Exception:
        return None
    finally:
        with contextlib.suppress(Exception):
            if ser is not None:
                ser.close()

def resolve_ace2_port(ace_index: int, baud: int, ace_uid: Optional[Tuple[int, int, int]] = None,
                      settle: float = 6.0, logger: Optional[Any] = None) -> Optional[str]:
    """
    The tty for the ACE 2 this section wants. Probes CH34x devices over a
    settle window (rides the watchdog re-enumeration). With ace_uid, binds to
    the box reporting that UID; otherwise binds ace_index (1-based) by
    USB-topology (cable) order.

    A claimed port is never re-probed (another unit's connection already has it open),
    but still occupies its topology position so other units' indices don't shift;
    resolving to a claimed port itself returns None rather than handing out a port in use.

    :param ace_index: 1-based unit index in cable order
    :param baud: baud rate for the probe
    :param ace_uid: optional UID to bind to instead of ace_index
    :param settle: seconds to keep rescanning for devices
    :param logger: optional logger for each discovered unit
    :return Optional[str]: the port, or None if no matching unit was found
    """
    deadline = time.time() + max(settle, 0.5)
    found: Dict[str, Tuple[int, int, int]] = {}
    while True:
        for port in _ace2_scan_candidates():
            if (port in _ACE_CLAIMED_PORTS
                or port in found):
                continue
            uid = probe_ace2_uid(port, baud)
            if uid is not None:
                found[port] = uid
                if logger is not None:
                    # f-string: this can be AFC's logger, whose info() takes
                    # (message, console_only).
                    logger.info(f"ACE2 autodetect: {port} -> uid {uid}")
                if (ace_uid is not None
                    and uid == tuple(ace_uid)):
                    return port
        if time.time() >= deadline:
            break
        time.sleep(0.5)
    if ace_uid is not None:
        return next((p for p, u in found.items() if u == tuple(ace_uid)), None)
    # A currently-claimed candidate is a known-real ACE2 (claiming only ever
    # follows a successful connect), so it counts toward topology position
    # even though this pass couldn't re-probe it.
    claimed_candidates = {p for p in _ace2_scan_candidates() if p in _ACE_CLAIMED_PORTS}
    known = set(found) | claimed_candidates
    if known:
        ordered = sorted(known, key=_ace2_topology_key)
        if 1 <= ace_index <= len(ordered):
            candidate = ordered[ace_index - 1]
            if candidate not in _ACE_CLAIMED_PORTS:
                return candidate
    return None

# Transport: V2 framing over the inherited connection machinery
class ACE2Connection(ACEConnection):
    """ACE 2 Pro transport. Reuses the V1 connection's reactor I/O, request
    completion, heartbeat and reconnect machinery, but encodes/decodes the V2
    binary protocol. The high-level command wrappers (feed_filament, get_status,
    get_filament_info, …) are inherited verbatim, they just call send_command,
    which here speaks V2 and returns the same V1-shaped result dicts."""

    # UID bound on the first successful resolve, so a later reconnect can
    # still validate the cached port even when no ace_uid is configured.
    _bound_uid: Optional[Tuple[int, int, int]] = None

    def _resolve_connect_port(self, logger: Optional[Any] = None) -> str:
        """
        ACE2 override: resolve serial_port: auto with the V2 discover probe
        (V1's uses a JSON get_info). Cache-first on reconnect: re-check the
        last port before the full settle-window scan, while that port is still
        an ACE 2 by id (a gone unit's ttyACM number goes to the next USB serial
        device, which must not be opened and sent V2 frames on every retry).
        Runs on a worker thread, so it logs to `logger`.

        :param logger: logger to use from the worker thread
        :return str: the serial port to open
        """
        if not self._auto:
            return self._serial_port
        if (self._resolved_port
            and self._resolved_port in _ace2_scan_candidates()):
            with contextlib.suppress(Exception):
                uid = probe_ace2_uid(self._resolved_port, self._baud_rate)
                want = self._ace_uid or self._bound_uid
                if (uid is not None
                    and want is not None
                    and uid == tuple(want)):
                    self._bound_uid = uid
                    return self._resolved_port
        port = resolve_ace2_port(self._ace_index, self._baud_rate, ace_uid=self._ace_uid,
                                 logger=logger or self._logger)
        if port is None:
            error_str = (f"ACE2 autodetect: no unit found for ace_index " f"{self._ace_index}"
                         + (f" / ace_uid {self._ace_uid}" if self._ace_uid else "")
                         + " (serial_port: auto). Is it plugged in / powered?")
            raise ACESerialError(error_str)
        # _bound_uid gets (re)set from this port's own discover_device reply
        # in _pre_info_handshake once connected, not probed again here, so
        # resolving doesn't open a second throwaway serial connection.
        return port

    def _pre_info_handshake(self) -> None:
        """
        ACE 2 Pro must be discovered before it answers other commands. The V2
        initial handshake sends discover_device first (then get_info); without it
        the unit ignores get_status/get_info and never replies.

        Also binds this connection's uid from the discover reply, so a later
        reconnect with no ace_uid configured can still trust the cached-port
        fast path in _resolve_connect_port.
        """
        try:
            result = self.send_command("discover_device", timeout=3.0)
        except Exception as e:
            self._logger.debug(f"ACE2 discover_device failed (non-fatal): {e}")
            return
        if isinstance(result, dict):
            uid = (result.get("uid1"), result.get("uid2"), result.get("uid3"))
            if all(v is not None for v in uid):
                self._bound_uid = uid

    def _poll_extras(self) -> None:
        """
        Poll GET_TEMP and GET_SENSOR_STATE each heartbeat so the unit caches
        the box/PTC/env thermal channels (for temperature_ace sensors) and the
        per-lane buffer/filament sensor state (for get_status). Fire-and-forget:
        the replies are routed to the unit's caches by _on_hw_status_callback.
        ACE2 only (the V1 firmware has neither command).
        """
        self.send_command_async("get_temp", quiet=True)
        self.send_command_async("get_sensor_state", quiet=True)

    def send_command(self, method: str, params: Optional[Dict[str, Any]] = None,
                     timeout: float = REQUEST_TIMEOUT) -> Any:
        """
        Encode and send a V2 request, then block for its matching response.

        :param method: V1 method name to send.
        :param params: Optional dict of method parameters.
        :param timeout: Maximum time in seconds to wait for the response.
        :return Any: The `result` portion of the decoded response.
        :raises ACESerialError: When not connected, encoding/writing fails, or
                                the device reports a non-zero error code.
        :raises ACETimeoutError: When no response arrives before the deadline.
        """
        if (not self._connected
            or self._serial is None):
            error_str = "ACE2 not connected"
            raise ACESerialError(error_str)
        # The V2 wire id is 16 bits, so key the pending completion by the masked
        # value or requests past id 65535 would never match their reply.
        request_id = self._next_request_id & 0xFFFF
        self._next_request_id += 1
        try:
            cmd, payload = method_to_v2(method, params or {})
            frame = encode_frame(request_id, cmd, payload)
        except Exception as e:
            error_str = f"ACE2 encode failed for '{method}': {e}"
            raise ACESerialError(error_str)

        completion = self._reactor.completion()
        self._pending[request_id] = completion
        # Remember the opcode so a stale reply landing on a reused 16-bit id
        # (which recycle every 65536 requests) can't complete this request with
        # another command's data, see _response_matches_pending.
        self._pending_cmd[request_id] = cmd
        try:
            self._serial.write(frame)
            self._serial.flush()
        except Exception as e:
            self._pending.pop(request_id, None)
            self._pending_cmd.pop(request_id, None)
            self._track_timeout()
            # Write failure is a strong disconnect signal, reconnect now rather
            # than limp until the heartbeat-silence check.
            self.reconnect()
            error_str = f"ACE2 write failed: {e}"
            raise ACESerialError(error_str)

        self._logger.debug(f"ACE2 TX: id={request_id} {method} {params or {}}")
        deadline = self._reactor.monotonic() + timeout
        # try/finally so both pending maps are always cleared, even if wait() is
        # interrupted.
        try:
            result = completion.wait(deadline)
        finally:
            self._pending.pop(request_id, None)
            self._pending_cmd.pop(request_id, None)

        if result is None:
            self._track_timeout()
            error_str = (f"ACE2 command '{method}' (id={request_id}) timed out "
                         f"after {timeout}s")
            raise ACETimeoutError(error_str)
        if isinstance(result, dict):
            code = result.get("code", 0)
            if code != 0:
                error_str = (f"ACE2 command '{method}' failed: code={code}, "
                             f"msg={result.get('msg') or 'error'}")
                raise ACESerialError(error_str)
            return result.get("result", result)
        return result

    def send_command_async(self, method: str, params: Optional[Dict[str, Any]] = None,
                           quiet: bool = False) -> None:
        """
        Send a V2 request without waiting for a response (fire-and-forget).

        Encode/write failures are logged and swallowed so the caller never
        blocks; the request id is tracked so its reply can be discarded.

        :param method: V1 method name to send.
        :param params: Optional dict of method parameters.
        :param quiet: True for a routine heartbeat poll, see `_maybe_log_rx`.
        """
        if (not self._connected
            or self._serial is None):
            return
        # 16-bit wire id (see send_command): track the masked value so the
        # unit's echoed id matches and its reply is recognised, not logged as
        # an "unknown request".
        request_id = self._next_request_id & 0xFFFF
        self._next_request_id += 1
        if len(self._async_ids) == self._async_ids.maxlen:
            evicted_id = self._async_ids[0]
            self._quiet_async_ids.discard(evicted_id)
            self._quiet_request_methods.pop(evicted_id, None)
        self._async_ids.append(request_id)
        if quiet:
            self._quiet_async_ids.add(request_id)
            self._quiet_request_methods[request_id] = method
        try:
            frame = encode_request(request_id, method, params or {})
        except Exception as e:
            self._logger.debug(f"ACE2 async encode failed: {e}")
            return
        try:
            self._serial.write(frame)
            self._serial.flush()
        except Exception as e:
            self._logger.debug(f"ACE2 async write failed: {e}")
            self.reconnect()      # disconnect signal, reconnect immediately
            return
        if (not quiet
            or self._debug):
            self._logger.debug(f"ACE2 TX (async): id={request_id} {method}")

    def _response_matches_pending(self, response_id: int, response: Any) -> bool:
        """
        Reject a reply whose opcode doesn't match the pending request's. The
        16-bit wire id recycles every 65536 requests, so a very late reply for a
        timed-out id could otherwise complete a different later request that
        reused the id. The decoded response carries its opcode in '_cmd'. If we
        have no recorded opcode for the id (async, or already cleared), don't block.

        :param response_id: the id echoed by the unit
        :param response: the decoded response
        :return bool: True if the response may complete the pending request
        """
        expected = self._pending_cmd.get(response_id)
        if expected is None:
            return True
        got = response.get('_cmd') if isinstance(response, dict) else None
        return got is None or got == expected

    def _parse_frames(self) -> None:
        """
        Decode V2 frames from the read buffer and dispatch to _handle_response
        (inherited), which routes by response id to the pending completion.
        """
        buf = bytearray(self._read_buffer)
        responses = decode_frames(buf, self._logger)
        self._read_buffer = bytes(buf)
        for response in responses:
            self._maybe_log_rx(response, "ACE2")
            self._handle_response(response)

    def start_rollback_assist(self, slot_index: int, timeout: float = 2.0) -> Any:
        """
        Enable rollback assist for a slot and wait for ACK.

        :param slot_index: 0-based slot index.
        :param timeout: Seconds to wait for the ACK.
        :return Any: The response result payload.
        """
        return self.send_command("start_rollback_assist", params={"index": slot_index},
                                 timeout=timeout)

    def feed_filament(self, slot_index: int, length_mm: float, speed_mm_s: float) -> Any:
        """
        Feed filament forward from a slot, sending the command once more when
        the unit never started it (see _send_move).

        :param slot_index: Slot index (0-based)
        :param length_mm: Distance to feed in mm
        :param speed_mm_s: Feed speed in mm/s
        :return Any: The response result payload.
        """
        return self._send_move("feed_filament", "feeding",
                               {"index": slot_index, "length": length_mm, "speed": speed_mm_s})

    def unwind_filament(self, slot_index: int, length_mm: float, speed_mm_s: float,
                        mode: str = "normal") -> Any:
        """
        Unwind filament back into a slot, sending the command once more when
        the unit never started it (see _send_move).

        :param slot_index: Slot index (0-based)
        :param length_mm: Distance to unwind in mm
        :param speed_mm_s: Unwind speed in mm/s
        :param mode: Unwind mode ("normal" or another the firmware supports)
        :return Any: The response result payload.
        """
        return self._send_move("unwind_filament", "rollback",
                               {"index": slot_index, "length": length_mm, "speed": speed_mm_s,
                                "mode": mode})

    def _send_move(self, method: str, moving_state: str, params: Dict[str, Any]) -> Any:
        """
        Send a feed or an unwind. The unit answers a move as it starts, so a
        long move waits only MOVE_ACK_TIMEOUT for the answer. When none comes
        the slot's state tells the two cases apart: it is moving, so only the
        answer was lost, or it is not, so the command was, and the command is
        sent once more. A move short enough to end before that check keeps the
        full wait, as a finished move reads the same as one that never started.

        :param method: "feed_filament" or "unwind_filament"
        :param moving_state: the slot state the unit reports while the move runs
        :param params: the command's params (index, length, speed)
        :return Any: The response result payload, {} for a running move whose
                     answer was lost.
        :raises ACETimeoutError: When the command sent again got no answer
                                 either and the slot is still not moving.
        """
        duration = params["length"] / max(params["speed"], 1)
        if duration < MOVE_ACK_TIMEOUT + MOVE_ACK_MARGIN:
            return self.send_command(method, params=params, timeout=duration + 10)
        slot = params["index"]
        for attempt in range(2):
            try:
                return self.send_command(method, params=params, timeout=MOVE_ACK_TIMEOUT)
            except ACETimeoutError as e:
                lost = e
            status = self.get_status(timeout=MOVE_ACK_MARGIN)
            if status["slots"][slot].get("slot_status") == moving_state:
                self._logger.debug(f"ACE2 {method} on slot {slot} got no answer, "
                                   "but the slot is moving")
                return {}
            if attempt == 0:
                self._logger.info(f"ACE2 {method} on slot {slot} got no answer and the "
                                  "slot is not moving, sending it again")
        raise lost

    def enable_rfid(self) -> None:
        """
        Nothing to turn on: the ACE 2 has no firmware tag reader (AFC_ACE2_rfid
        reads tags host-side). Its per-slot "RFID enable" is the factory
        identify, see set_identify.
        """

    def set_identify(self, enable: bool) -> None:
        """
        Turn the factory identify on or off on every slot, fire-and-forget.
        On, an insert runs the unit's own slow identify cycle, which feeds and
        stages the filament; off, AFC stages it.

        :param enable: True for on.
        """
        for slot in range(self.slot_count):
            self.send_command_async("set_rfid_enable", {"index": slot, "enable": enable})

class afcACE2(afcACE):
    """Anycubic ACE 2 Pro AFC unit. Reuses all of afcACE's AFC integration
    (load/unload, feed assist, RFID->Spoolman, dryer, diagnostics) and only
    swaps the serial transport to the V2 protocol."""

    _LOGO_TITLE = "ACE 2 PRO"
    # Unlike V1, the ACE 2's insert preload only grips the filament at the slot;
    # it does not advance it to the hub. Defer to prep_post_load's dist_hub feed
    # so the lane actually stages to the hub after a fresh insert settles.
    _preloads_to_hub_on_insert = False
    # The ACE 2 reads tags host-side over the MFRC522 passthrough
    # (AFC_ACE2_rfid), not through the firmware's get_filament_info, so it must
    # not do the V1 firmware inventory sweep at startup prep.
    _uses_firmware_rfid = False

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Initialize the ACE 2 Pro unit on top of the V1 ACE unit.

        :param config: ConfigWrapper for this unit; `type` defaults to `ACE2`
                       and the dryer set-point ceiling defaults to 70C.
        """
        super().__init__(config)
        self.type = config.get('type', 'ACE2')
        # Optional per-box pin for serial_port: auto: the STM32 UID from
        # discover_device as "uid1,uid2,uid3" (as in AFC_ACE_serial.log).
        # When omitted, ace_index picks by USB-topology (cable) order.
        self.ace_uid: Optional[Tuple[int, int, int]] = None
        _uid = config.get("ace_uid", None)
        if _uid:
            parts = tuple(p for p in _uid.replace(",", " ").split() if p)
            try:
                nums = tuple(int(p) for p in parts)
            except ValueError:
                nums = ()
            if len(nums) != 3:
                error_str = (f"[{config.get_name()}] ace_uid must be three integers "
                             f"'uid1,uid2,uid3' (copy them from the discover line in "
                             f"AFC_ACE_serial.log); got '{_uid}'")
                raise config.error(error_str)
            uid1, uid2, uid3 = nums
            self.ace_uid = (uid1, uid2, uid3)
        # ACE 2 Pro V2 serial runs at 230400 baud (the V1 ACE default is 115200)
        self.baud_rate = config.getint("baud_rate", 230400)
        self.max_dryer_temperature = config.getfloat("max_dryer_temperature", 70.0, minval=0.0)
        # Encoder feed-check (V2 SET_FEED_CHECK): at feed_error_length mm the
        # encoder must read at least feed_check_length, giving a slip tolerance of
        # ~feed_error_length - feed_check_length / 1.2342 (~23mm at 200/185).
        # Lower feed_check_length to widen it; 3 effectively disables the check.
        self.feed_check_length = config.getint("feed_check_length", 200, minval=3, maxval=254)
        self.feed_error_length = config.getint("feed_error_length", 185, minval=3, maxval=254)
        # The encoder can only reach feed_error_length * 1.2342, so a
        # feed_check_length at or above that would fail every feed.
        _expected = self.feed_error_length * ACE2_ENCODER_SCALE
        if self.feed_check_length >= _expected:
            error_str = (
                f"[{config.get_name()}] feed_check_length ({self.feed_check_length}) must be < "
                f"feed_error_length * {ACE2_ENCODER_SCALE:.4f} = {_expected:.0f}, otherwise "
                f"the encoder can never reach it and every feed raises FEED_ERROR. Lower "
                f"feed_check_length to widen tolerance (tolerance_mm ~= feed_error_length - "
                f"feed_check_length / {ACE2_ENCODER_SCALE:.4f}).")
            raise config.error(error_str)
        self._stuck_detection = config.getboolean("stuck_spool_detection", True)
        # A filament tip thicker than the filament (a formed or blobbed tip) can
        # catch the entry of the buffer plunger's tube and drag the plunger to
        # its end, which stops the filament and trips the slip check. Before a
        # load feed is resent after a feed error, back the lane off this far so
        # the plunger can spring back to rest. 0 turns it off. The idea and its
        # values come from tobecwb's ace2k firmware (github.com/tobecwb/ace2k).
        self.snag_backoff_length = config.getfloat("snag_backoff_length", 5.0,
                                                   minval=0.0, maxval=20.0)
        # Staging: skip_factory_autostage turns the factory identify off on
        # every slot.  AFC then stages an insert itself, stage_initial_dist mm into the unit
        # plus dist_hub.
        legacy = config.getsection("AFC_ACE2_rfid") if config.has_section("AFC_ACE2_rfid") else None
        skip_factory_stage = True
        legacy_stage_dist = 330.0
        if legacy:
            skip_factory_stage = legacy.getboolean("skip_factory_autostage", True)
            legacy_stage_dist = legacy.getfloat("stage_initial_dist", 330.0, minval=0.0)

        self.skip_factory_autostage = config.getboolean("skip_factory_autostage",
                                                        skip_factory_stage)
        stage_dist = config.getfloat("stage_initial_dist", legacy_stage_dist, minval=0.0)
        self.stage_initial_dist = stage_dist if self.skip_factory_autostage else 0.0
        # Force eject buffer to same as stage_initial_dist - 25, but still allow for users to
        # override.
        if self.stage_initial_dist > 0.0:
            default_eject_buffer = max(25, self.stage_initial_dist - 25)
            self.eject_buffer = config.getfloat("eject_buffer", default_eject_buffer, minval=0.0)
        # The unit turns the identify back on across a reset, so set it on every
        # connect and reconnect.
        self.printer.register_event_handler("afc_ace:connected", self._handle_ace_connected)
        self.gcode.register_mux_command('AFC_ACE_IDENTIFY', "UNIT", self.name,
                                        self.cmd_AFC_ACE_IDENTIFY,
                                        desc=self.cmd_AFC_ACE_IDENTIFY_help)
        # The lanes parked at a filament switch, each with the mm of its unload's unwind that
        # did not run; the lane whose unload may park now, with the check that ends its unwind
        # until that has run; and the mm the lane that loads now is nearer its toolhead for it.
        self._parked_ahead: Dict[str, float] = {}
        self._parking: Optional[Tuple[AFCLane, Optional[Callable[[], bool]]]] = None
        self._load_ahead = 0.0

    def _apply_feed_check(self) -> None:
        """
        Push the encoder feed-check window to the ACE (V2 only). The unit
        forgets it across a reset, so this is sent on connect and reconnect.
        """
        if self._ace is None:
            return
        try:
            self._ace.send_command_async("set_feed_check", {
                "check_length": self.feed_check_length,
                "error_length": self.feed_error_length,
            })
            self.logger.info(
                f"ACE2 {self.name}: feed check set check_length={self.feed_check_length} "
                f"error_length={self.feed_error_length}")
        except Exception as e:
            self.logger.warning(f"ACE2 {self.name}: set_feed_check failed (non-fatal): {e}")

    def _handle_ace_connected(self, unit: Any, reconnected: bool) -> None:
        """
        `afc_ace:connected` handler: set this unit's factory identify, off for
        skip_factory_autostage, else on.

        :param unit: the ACE unit that connected.
        :param reconnected: True after a reset (unused).
        """
        if unit is not self or self._ace is None:
            return
        state = "off" if self.skip_factory_autostage else "on"
        try:
            self._ace.set_identify(not self.skip_factory_autostage)
            self.logger.info(f"ACE2 {self.name}: factory identify {state} for every slot")
        except Exception as e:
            self.logger.warning(
                f"ACE2 {self.name}: factory identify {state} failed (non-fatal): {e}")

    # How long the buffer plunger gets to settle after a back-off.
    _SNAG_SETTLE_TIME = 0.5

    def _buffer_reading(self, slot: int) -> str:
        """
        One slot's buffer switch bits as the unit reports them, for the tip
        snag log lines. Their polarity is not settled yet (a loaded lane at
        idle reads buf_rst=0 buf_back=0 bit16=1), so they are logged raw.

        :param slot: 0-based ACE slot index.
        :return str: e.g. "buf_rst=0 buf_back=0 bit16=1", or "unread" when the
            read fails.
        """
        try:
            state = self._ace.get_sensor_state()
            s = state['slot_sensors'][slot]
            return (f"buf_rst={int(s['buf_rst'])} buf_back={int(s['buf_back'])} "
                    f"bit16={int(state['buf_feed'])}")
        except Exception:
            return "unread"

    def _ram_buffer(self, cur_lane: AFCLane) -> Any:
        """
        The unit's buffer (an [AFC_buffer] with type: ace) when it is this
        lane's toolhead sensor (pin_tool_start: buffer).

        :param cur_lane: Lane being loaded.
        :return: the buffer, or None to load to the toolhead sensor as usual
        """
        buffer_obj = getattr(cur_lane, "buffer_obj", None)
        if (getattr(cur_lane.extruder_obj, "tool_start", None) == "buffer"
            and getattr(buffer_obj, "type", None) == "ace"):
            return buffer_obj
        return None

    def _advance_tool_stn(self, cur_lane: AFCLane, cur_extruder: Any, slot: int,
                          tool_stn: float) -> None:
        """
        Move the extruder tool_stn mm. A lane brought to the extruder on the unit's
        buffer is already against the gears with feed assist holding the buffer full,
        and a feed would end that assist, so the unit feeds nothing alongside.

        :param cur_lane: Lane being loaded.
        :param cur_extruder: Extruder the lane loads into.
        :param slot: 0-based ACE slot index of the lane.
        :param tool_stn: Distance in mm from the toolhead sensor to the nozzle.
        """
        if self._ram_buffer(cur_lane) is None:
            super()._advance_tool_stn(cur_lane, cur_extruder, slot, tool_stn)
            return
        cur_lane.activate_toolhead_extruder()
        self.afc.move_e_pos(tool_stn, cur_extruder.tool_load_speed, "tool stn")

    def _wait_for_feed_complete(self, slot_index: int, length_mm: float, speed_mm_s: float,
                                lane: Optional[AFCLane] = None, poll_interval: float = 0.5) -> bool:
        """
        Wait for a feed or unwind to finish. A load feed for a lane whose
        toolhead sensor is the unit's buffer is watched meanwhile
        (`_watch_feed`) and stopped once the filament stalls against the
        buffer. Near the end of the feed that is the extruder, any earlier it
        is a feed error.

        :param slot_index: 0-based ACE slot index being moved.
        :param length_mm: Move length in mm.
        :param speed_mm_s: Move speed in mm/s.
        :param lane: Lane a load feed is for, else None.
        :param poll_interval: Status poll interval in seconds.
        :return bool: True once the move ended or was stopped; False on
            no-start or timeout.
        """
        if (lane is None
            and self._parking is not None
            and slot_index == self._get_slot(self._parking[0].name)
            and length_mm > self._parking[0].short_move_dis):
            return self._wait_park(slot_index, length_mm, speed_mm_s)
        buf = self._ram_buffer(lane) if lane is not None else None
        if (lane is None
            or buf is None):
            return super()._wait_for_feed_complete(slot_index, length_mm, speed_mm_s, lane,
                                                   poll_interval)
        done, stall = self._watch_feed(slot_index, length_mm, speed_mm_s, buf, poll_interval)
        if stall is None:
            return done
        left = length_mm - stall["length"]
        if left <= buf.max_extra_length:
            self.logger.info(f"ACE {self.name}: {lane.name} stopped by the extruder "
                             f"{left:.0f}mm before the end of its feed")
            return True
        self._last_move_error = "feed_error"
        self.logger.warning(f"ACE {self.name}: {lane.name} stalled against its buffer "
                            f"{stall['length']:.0f}mm into a {length_mm:.0f}mm feed")
        return True

    def _watch_feed(self, slot: int, length_mm: float, speed_mm_s: float, buf: Any,
                    poll_interval: float = 0.5) -> Tuple[bool, Optional[Dict[str, Any]]]:
        """
        Wait for a feed to finish as `_wait_for_feed_complete` does, and stop
        it as soon as the slot's buffer is pressed forward and the drive turns
        without moving the filament. Left to run its length, the feed grinds
        the filament at the drive.

        :param slot: 0-based ACE slot index being fed.
        :param length_mm: Feed length in mm, used to bound the wait.
        :param speed_mm_s: Feed speed in mm/s, used to bound the wait.
        :param buf: The lane's ACE buffer, for its poll interval.
        :param poll_interval: Status poll interval in seconds.
        :return tuple: (True once the feed ended or was stopped, False on
            no-start or timeout; the buffer read it was stopped on, None when
            it was not stopped)
        """
        from extras.AFC_ACE2_buffer import SlipWatch, read_slot
        reactor = self.afc.reactor
        self._last_move_error = None
        start = reactor.monotonic()
        if (self._ace is None
            or not self._ace.connected):
            return False, None
        expected = length_mm / min(max(speed_mm_s, 1.0), FEED_SPEED_CEILING)
        max_wait = expected * 1.5 + 15.0
        watch = SlipWatch()
        hw_status: Optional[Dict[str, Any]] = None
        started = False
        idle_reads = 0
        status_due = start
        while True:
            now = reactor.monotonic()
            if now - start > max_wait:
                self.logger.debug(f"ACE wait: timeout waiting for slot {slot} movement "
                                  f"({max_wait:.1f}s)")
                return False, None
            sample = read_slot(self, slot)
            if (sample is not None
                and watch.update(sample["length"], float(sample["decoder"]))
                and not sample["rest"]
                and not sample["back"]):
                self._stop_feed_at_sensor(slot)
                return True, sample
            if now >= status_due:
                try:
                    hw_status = self._ace.get_status(timeout=0.5)
                except Exception:
                    hw_status = None
                if hw_status is not None:
                    # The error can sit on a single frame; the heartbeat's copy
                    # covers one this poll missed, once it is newer than the move.
                    seen_frames = [hw_status]
                    if (self._hw_status_time or 0) > start:
                        seen_frames.append(self._cached_hw_status)
                    for seen in seen_frames:
                        if self._slot_in_error(seen, slot):
                            self._note_move_error(seen, slot)
                    if self._slot_is_moving(hw_status, slot):
                        started = True
                        idle_reads = 0
                    elif started:
                        idle_reads += 1
                        if idle_reads >= 2:
                            return True, None
                status_due = now + (poll_interval if started else 0.2)
            if (not started
                and now - start >= self.feed_departure_timeout):
                # A short feed can start and finish between polls.
                if (expected <= 2.0
                    and hw_status is not None
                    and not self._slot_in_error(hw_status, slot)):
                    self.logger.debug(f"ACE wait: slot {slot} short feed ({length_mm:.0f}mm) "
                                      f"completed before motion was observed, treating as done")
                    return True, None
                self.logger.debug(f"ACE wait: slot {slot} never reported motion after its "
                                  f"feed command")
                return False, None
            reactor.pause(now + buf.poll_interval)

    def _ram_to_buffer(self, slot: int, cur_lane: AFCLane, approach: float) -> str:
        """
        Bring the filament the last stretch to the extruder in feed assist.
        Feed assist stops by itself once the unit's buffer is full, so the
        filament has arrived when the full switch is on and the encoder has
        stopped. Not full and not moving is a jam.

        :param slot: 0-based ACE slot index being loaded.
        :param cur_lane: Lane being loaded.
        :param approach: How far short of the extruder the feed stopped, in mm.
        :return str: '' once it arrived, else why it did not
        """
        from extras.AFC_ACE2_buffer import decoder_step, read_slot
        buf = cur_lane.buffer_obj
        reactor = self.afc.reactor
        self._start_feed_assist(slot)
        if slot not in self._feed_assist_active:
            return f"feed assist would not start on slot {slot}"
        max_push = approach + buf.max_extra_length
        pushed = 0.0
        last_dec = None
        still_since = None
        start = reactor.monotonic()
        deadline = start + buf.arrival_timeout
        reason = ""
        while True:
            now = reactor.monotonic()
            if now > deadline:
                reason = (f"the buffer did not fill within {buf.arrival_timeout:.0f}s "
                          f"({pushed:.0f}mm pushed)")
                break
            sample = read_slot(self, slot)
            if sample is not None:
                step = decoder_step(last_dec, sample["decoder"])
                pushed += step
                if last_dec is not None:
                    if step <= buf.still_eps_mm:
                        still_since = still_since if still_since is not None else now
                    else:
                        still_since = None
                last_dec = sample["decoder"]
                still_for = (now - still_since) if still_since is not None else 0.0
                if (sample["full"]
                    and still_for >= buf.still_seconds):
                    self.logger.info(f"ACE {self.name}: {cur_lane.name} reached the extruder, "
                                     f"buffer full after {pushed:.0f}mm of feed assist")
                    buf.mark_arrival(cur_lane, self, slot, pushed)
                    break
                if (not sample["full"]
                    and still_for >= buf.stall_seconds):
                    reason = (f"the filament stopped after {pushed:.0f}mm of feed assist "
                              f"without filling the buffer, check for a jam")
                    break
                if pushed > max_push:
                    reason = (f"feed assist pushed {pushed:.0f}mm without filling the "
                              f"buffer, check the bowden length")
                    break
            reactor.pause(reactor.monotonic() + buf.poll_interval)
        if reason:
            self._stop_feed_assist(slot)
        # On arrival assist keeps running: _confirm_engaged needs it to hold
        # the buffer full until the extruder takes the filament.
        return reason

    def _confirm_engaged(self, slot: int, cur_lane: AFCLane, distance: float,
                         speed: float) -> str:
        """
        Confirm the extruder took the filament. Feed assist holds the buffer
        full against whatever stopped the filament, so it only drains when
        the extruder pulls filament out of it. Still full once the tool_stn
        move is done means the extruder never gripped it: then push again,
        a short feed (the motor's full force, which feed assist does not
        use, stopped once it stalls) while the extruder turns another
        tool_stn, and watch a further tool_stn pull, up to engage_retries
        times.

        :param slot: 0-based ACE slot index being loaded.
        :param cur_lane: Lane being loaded.
        :param distance: How far the extruder pulls (tool_stn), in mm.
        :param speed: Its speed, in mm/s.
        :return str: '' once the buffer drained, else why not
        """
        buf = cur_lane.buffer_obj
        if distance <= 0:
            self.logger.warning(f"ACE {self.name}: {cur_lane.name} has no tool_stn move, so "
                                f"there is nothing to confirm the extruder took it")
            if not self._use_feed_assist(cur_lane):
                self._stop_feed_assist(slot)
            return ""
        reason = self._wait_for_drain(slot, buf, distance, speed)
        tries = 0
        while (reason == "full"
               and tries < buf.engage_retries):
            tries += 1
            self.logger.info(f"ACE {self.name}: {cur_lane.name} not taken by the extruder yet, "
                             f"pushing {buf.engage_push_length:.0f}mm again "
                             f"(try {tries}/{buf.engage_retries})")
            try:
                self._stop_feed_assist(slot)
                self.afc.move_e_pos(distance, speed, "engage retry")
                self._wait_for_ace_ready()
                self._ace.feed_filament(slot, buf.engage_push_length, self.load_approach_speed)
                self._watch_feed(slot, buf.engage_push_length, self.load_approach_speed, buf)
                # Then watch for the drain on a fresh pull, assist holding the buffer full.
                self._start_feed_assist(slot)
                self.afc.move_e_pos(distance, speed, "engage check")
            except Exception as e:
                self.logger.warning(f"ACE {self.name}: {cur_lane.name} push retry failed: {e}")
            reason = self._wait_for_drain(slot, buf, distance, speed)
        if reason == "full":
            reason = (f"the buffer stayed full while the extruder pulled {distance:.0f}mm"
                      + (f" and after {tries} more push{'es' if tries > 1 else ''}"
                         if tries else "")
                      + ", so the filament is stopped short of the gears "
                        "(check for a catch or snag)")
        elif not reason:
            self.logger.info(f"ACE {self.name}: {cur_lane.name} taken by the extruder, "
                             f"the buffer drained")
        if (reason
            or not self._use_feed_assist(cur_lane)):
            self._stop_feed_assist(slot)
        return reason

    def _wait_for_drain(self, slot: int, buf: Any, distance: float, speed: float) -> str:
        """
        Watch the buffer while the extruder pulls distance mm.

        :param slot: 0-based ACE slot index.
        :param buf: the lane's ACE buffer
        :param distance: the extruder move, in mm
        :param speed: its speed, in mm/s
        :return str: '' when it drained, 'full' when it stayed full, else why
            it could not be read
        """
        from extras.AFC_ACE2_buffer import read_slot
        reactor = self.afc.reactor
        deadline = reactor.monotonic() + distance / max(speed, 1.0) + buf.engage_extra_seconds
        read_any = False
        while reactor.monotonic() < deadline:
            reactor.pause(reactor.monotonic() + buf.poll_interval)
            sample = read_slot(self, slot)
            if sample is None:
                continue
            read_any = True
            if not sample["full"]:
                return ""
        return "full" if read_any else "the unit's buffer could not be read"

    def _clear_tip_snag(self, slot: int, cur_lane: AFCLane) -> None:
        """
        Back the lane off snag_backoff_length mm before a load feed is resent
        after a feed error, so a tip caught at the buffer tube's entry lets go
        and the plunger springs back. The buffer switches are logged before
        and after.

        :param slot: 0-based ACE slot index.
        :param cur_lane: Lane being loaded.
        """
        dist = self.snag_backoff_length
        if (dist <= 0
            or self._ace is None
            or not self._ace.connected):
            return
        before = self._buffer_reading(slot)
        self.logger.info(f"ACE load: {cur_lane.name} backing off {dist:.0f}mm to free a "
                         f"caught tip (buffer {before})")
        try:
            self._wait_for_ace_ready()
            self._ace.unwind_filament(slot, dist, self.retract_speed)
            self._wait_for_feed_complete(slot, dist, self.retract_speed)
        except Exception as e:
            self.logger.warning(f"ACE load: {cur_lane.name} back-off failed: {e}")
            return
        reactor = self.afc.reactor
        reactor.pause(reactor.monotonic() + self._SNAG_SETTLE_TIME)
        after = self._buffer_reading(slot)
        self.logger.info(f"ACE load: {cur_lane.name} after back-off, buffer {after}")

    def _calibrate_bowden_inner(self, cur_lane: AFCLane, cur_hub: Any,
                                slot: int) -> Tuple[bool, str, float]:
        """
        A lane whose toolhead sensor is the unit's buffer has no sensor to
        feed up to, so its bowden is measured on the unit's encoder: feed
        until the extruder gears stop the filament (_feed_to_gears), unwind
        what was fed, and save both lengths. afc_bowden_length is set so a
        load's feed ends with the filament pressed against the gears, and
        afc_unload_bowden_length so an unload leaves the tip where a load
        starts. Any other lane calibrates to its toolhead sensor as usual.

        :param cur_lane: Lane to calibrate.
        :param cur_hub: Hub object the measured lengths are saved to.
        :param slot: 0-based ACE slot index for the lane.
        :return tuple: (success, message, afc_bowden_length).
        """
        buf = self._ram_buffer(cur_lane)
        if buf is None:
            return super()._calibrate_bowden_inner(cur_lane, cur_hub, slot)
        if cur_lane.get_toolhead_pre_sensor_state():
            return False, "Filament is already at the extruder, unload first", 0
        # The unit drives one slot at a time: a feed is not answered while
        # another slot runs feed assist.
        for other_slot in list(self._feed_assist_active):
            if other_slot != slot:
                self._stop_feed_assist(other_slot)
        max_distance = 6000
        self.logger.raw(f"Calibrating afc_bowden_length for {cur_lane.name} on its buffer "
                        f"and encoder (max {max_distance}mm)")
        contact, fed, reason = self._feed_to_gears(slot, buf, max_distance)
        ratio = self._unwind_measured(slot, fed)
        # The unit unwinds a little less than it is told: cover what that
        # left, so the tip is back where the feed started.
        self._unwind_measured(slot, fed * (ratio - 1.0))
        if reason:
            return False, f"{cur_lane.name} did not reach the extruder: {reason}", contact

        # A lane not staged at its hub is loaded with dist_hub added to both.
        offset = 0.0 if cur_lane.loaded_to_hub else cur_lane.dist_hub
        bowden = round(contact + CALIBRATE_PRESS + buf.approach_length - offset, 2)
        unload = round((fed - CALIBRATE_UNLOAD_TAKEUP) * ratio - offset, 2)
        old_bowden = getattr(cur_hub, "afc_bowden_length", 0)
        old_unload = getattr(cur_hub, "afc_unload_bowden_length", 0)
        cur_hub.afc_bowden_length = bowden
        cur_hub.afc_unload_bowden_length = unload
        self.afc.function.ConfigRewrite(cur_hub.fullname, "afc_bowden_length", bowden,
                                        f"\n afc_bowden_length: New: {bowden} Old: {old_bowden}")
        self.afc.function.ConfigRewrite(
            cur_hub.fullname, "afc_unload_bowden_length", unload,
            f"\n afc_unload_bowden_length: New: {unload} Old: {old_unload}")
        return (True, f"afc_bowden_length calibration: {bowden}mm (was {old_bowden}mm), "
                      f"afc_unload_bowden_length: {unload}mm (was {old_unload}mm)", bowden)

    def _feed_to_gears(self, slot: int, buf: Any, max_distance: float,
                       seen: Optional[Callable[[], bool]] = None) -> Tuple[float, float, str]:
        """
        Feed until the extruder gears stop the filament, then stop the feed.
        The filament has arrived when the slot's buffer is pressed forward
        and, for the buffer's still_seconds, the encoder counts less than
        half of what the motor feeds. An encoder that stops with the motor,
        or without the buffer pressed, is a feed the unit ended or a jam.

        :param slot: 0-based ACE slot index.
        :param buf: the lane's ACE buffer, for its poll and stillness settings
        :param max_distance: the longest feed to try, in mm
        :param seen: a check that also ends the feed once it is True, None
            to feed up to the gears
        :return tuple: (mm the unit had fed, by its own count, when the
            filament last moved freely, mm the encoder counted in all, '' or
            why the filament did not arrive)
        """
        from extras.AFC_ACE2_buffer import read_slot
        reactor = self.afc.reactor
        sample = read_slot(self, slot)
        if (sample is None
            or not sample["rest"]):
            return 0.0, 0.0, "its buffer is not at rest, unload the lane first"
        try:
            self._wait_for_ace_ready()
            self._ace.feed_filament(slot, max_distance, self.feed_speed)
        except Exception as e:
            return 0.0, 0.0, f"the feed did not start: {e}"
        length = 0.0
        contact = 0.0
        last_dec: Optional[float] = None
        still_since: Optional[float] = None
        slipped = False
        reason = ""
        deadline = reactor.monotonic() + 2.0 * max_distance / max(self.feed_speed, 1.0) + 15.0
        while True:
            now = reactor.monotonic()
            if now > deadline:
                reason = f"no arrival after {length:.0f}mm, the unit's buffer could not be read"
                break
            if (seen is not None
                and seen()):
                break
            sample = read_slot(self, slot)
            if sample is not None:
                dec = float(sample["decoder"])
                moved = sample["length"] - length
                length = sample["length"]
                if (last_dec is not None
                    and dec - last_dec <= max(buf.still_eps_mm, moved / 2.0)):
                    still_since = still_since if still_since is not None else now
                    slipped = slipped or moved / 2.0 > buf.still_eps_mm
                else:
                    still_since = None
                    slipped = False
                    contact = length
                last_dec = dec
                still_for = (now - still_since) if still_since is not None else 0.0
                if (slipped
                    and not sample["rest"]
                    and not sample["back"]
                    and still_for >= buf.still_seconds):
                    break
                if still_for >= buf.stall_seconds:
                    reason = f"the feed stopped after {length:.0f}mm"
                    break
            reactor.pause(reactor.monotonic() + buf.poll_interval)
        self._stop_feed_at_sensor(slot)
        sample = read_slot(self, slot)
        fed = float(sample["decoder"]) if sample is not None else (last_dec or 0.0)
        return contact, fed, reason

    def _unwind_measured(self, slot: int, distance: float) -> float:
        """
        Unwind what a calibration feed pushed out, and compare the command
        with what the encoder counted: the unit covers a little less than an
        unwind tells it to.

        :param slot: 0-based ACE slot index.
        :param distance: mm to unwind
        :return float: commanded mm per mm the encoder counted, 1.0 when that
            could not be measured
        """
        from extras.AFC_ACE2_buffer import read_slot
        if distance < 1.0:
            return 1.0
        self.logger.info(f"ACE calibrate: unwinding {distance:.0f}mm")
        try:
            self._wait_for_ace_ready()
            self._ace.unwind_filament(slot, distance, self.retract_speed)
            self._wait_for_feed_complete(slot, distance, self.retract_speed)
            self._wait_for_ace_ready(timeout=15.0)
        except Exception as e:
            self.logger.error(f"ACE calibrate: unwind failed: {e}")
            return 1.0
        sample = read_slot(self, slot)
        unwound = -float(sample["decoder"]) if sample is not None else 0.0
        ratio = distance / unwound if unwound > 0 else 1.0
        if (ratio < 0.9
            or ratio > 1.1):
            return 1.0
        return ratio

    def _calibrate_hub_inner(self, cur_lane: AFCLane) -> Tuple[bool, str, float]:
        """
        Measure `dist_hub` on the unit's own feed count instead of in steps:
        one feed stopped when the hub's switch trips, a slow unwind stopped
        when it clears, then `hub_clear_move_dis` more. The base method
        answers what cannot be calibrated.

        :param cur_lane: Lane to calibrate.
        :return tuple: (success, message, measured_distance).
        """
        hub = self._hub_switch(cur_lane)
        if (hub is None
            or hub.state
            or not self._ace
            or not self._ace.connected):
            return super()._calibrate_hub_inner(cur_lane)
        slot = self._get_slot(cur_lane.name)
        # The unit drives one slot at a time: a feed is not answered while
        # another slot runs feed assist.
        for other_slot in list(self._feed_assist_active):
            if other_slot != slot:
                self._stop_feed_assist(other_slot)
        max_distance = 4000
        self.logger.raw(f"Calibrating dist_hub for {cur_lane.name} on the unit's feed count "
                        f"(max {max_distance}mm)")
        fed = self._run_to_hub_switch(slot, hub, max_distance, self.feed_speed, True)
        if not hub.state:
            if fed:
                self.lane_move(cur_lane, -fed, None)
            return False, (f"Hub sensor did not trigger after {fed or 0.0:.0f}mm. "
                           "Check filament path and hub sensor wiring."), fed or 0.0
        backed = self._run_to_hub_switch(slot, hub, -HUB_SWITCH_STEP * HUB_SWITCH_TRIES,
                                         HUB_SWITCH_SPEED, False)
        if hub.state:
            return False, ("Hub sensor did not clear while backing off it. "
                           "Check the hub for stuck filament."), fed or 0.0
        cleared: Optional[float] = 0.0
        if hub.hub_clear_move_dis > 0:
            cleared = self._run_to_hub_switch(slot, hub, -hub.hub_clear_move_dis,
                                              self.retract_speed, None)
        if (fed is None
            or backed is None
            or cleared is None):
            return False, ("The unit did not report how far it moved the lane, dist_hub is "
                           "unchanged."), 0.0
        self.logger.info(f"ACE hub calibrate: switch tripped {fed:.1f}mm out, cleared "
                         f"{backed:.1f}mm back")

        # A staged lane started dist_hub out; any other started at the slot,
        # ahead of the unit's own staging distance.
        start = cur_lane.dist_hub if cur_lane.loaded_to_hub else -self.stage_initial_dist
        old_dist = cur_lane.dist_hub
        new_dist = round(max(start + fed - backed - cleared, 0.0), 2)
        cal_msg = f"\n dist_hub: New: {new_dist} Old: {old_dist}"
        cur_lane.dist_hub = new_dist
        cur_lane.loaded_to_hub = True
        self.afc.save_vars()
        self.afc.function.ConfigRewrite(cur_lane.fullname, "dist_hub", new_dist, cal_msg)
        return True, f"dist_hub calibration: {new_dist}mm (was {old_dist}mm)", new_dist

    def _run_to_hub_switch(self, slot: int, hub: Any, distance: float, speed: float,
                           until: Optional[bool]) -> Optional[float]:
        """
        Run one feed or unwind and stop it once the hub's switch reads `until`.
        The unit's own count of the move is how far the lane went.

        :param slot: 0-based ACE slot index.
        :param hub: The lane's hub, which has a real switch.
        :param distance: Signed distance in mm; positive feeds, negative unwinds.
        :param speed: Speed of the move in mm/s.
        :param until: Switch state that stops the move, None to let it run out.
        :return Optional[float]: mm the unit counted for the move, or None when
            the move was refused or the unit could not say.
        """
        return self._run_until(slot, distance, speed, lambda: bool(hub.state) is until)

    def _run_until(self, slot: int, distance: float, speed: float,
                   stop: Callable[[], bool]) -> Optional[float]:
        """
        Run one feed or unwind and stop it once a check says so. The unit's
        own count of the move is how far the lane went.

        :param slot: 0-based ACE slot index.
        :param distance: Signed distance in mm; positive feeds, negative unwinds.
        :param speed: Speed of the move in mm/s.
        :param stop: Called while the move runs, True to stop it.
        :return Optional[float]: mm the unit counted for the move, or None when
            the move was refused or the unit could not say.
        """
        length = abs(distance)
        try:
            self._wait_for_ace_ready()
            if distance > 0:
                self._ace.feed_filament(slot, length, speed)
            else:
                self._ace.unwind_filament(slot, length, speed)
        except Exception as e:
            self.logger.error(f"ACE {self.name}: move on slot {slot} failed: {e}")
            return None
        return self._until(slot, length, speed, stop)

    def _until(self, slot: int, length: float, speed: float,
               stop: Callable[[], bool]) -> Optional[float]:
        """
        Wait for the move that runs on a slot and stop it once a check says so.
        The unit's own count of the move is how far the lane went.

        :param slot: 0-based ACE slot index.
        :param length: Length of the move in mm.
        :param speed: Speed of the move in mm/s.
        :param stop: Called while the move runs, True to stop it.
        :return Optional[float]: mm the unit counted for the move, or None when
            the unit could not say.
        """
        reactor = self.afc.reactor
        last_moving = reactor.monotonic()
        deadline = last_moving + 1.5 * length / min(max(speed, 1.0), FEED_SPEED_CEILING) + 15.0
        # A move that ran out, or never started, shows no motion for the
        # unit's departure timeout.
        while not stop():
            now = reactor.monotonic()
            try:
                moving = self._slot_is_moving(self._ace.get_status(timeout=2.0), slot)
            except Exception:
                moving = True
            if moving:
                last_moving = now
            if (now > deadline
                or now - last_moving >= self.feed_departure_timeout):
                break
            reactor.pause(now + RUN_UNTIL_POLL)
        self._stop_feed_at_sensor(slot)
        return self._last_feed_length(slot)

    def feed_to(self, lane: AFCLane, seen: Callable[[], bool], gcmd: AFCGcmd) -> bool:
        """
        Feed a lane in one move until a check sees its filament, stop it
        there, and unwind what the encoder counted, so the tip is back where
        it started. The feed also ends where a load's would: at the lane's
        toolhead sensor, or at the extruder gears for a lane whose toolhead
        sensor is the unit's buffer.

        :param lane: a lane with filament in its slot that is not loaded
        :param seen: called while the lane feeds, True once its filament was seen
        :param gcmd: command context, unused here but accepted for interface parity
        :return bool: True when the check saw the filament
        """
        if (not self._ace
            or not self._ace.connected):
            self.logger.warning(f"ACE {self.name}: not connected, {lane.name} is not fed")
            return False
        slot = self._get_slot(lane.name)
        distance = lane.dist_hub + FEED_TO_PAST
        if lane.hub_obj is not None:
            distance += lane.hub_obj.afc_bowden_length
        buf = self._ram_buffer(lane)
        with self._operation():
            # The unit drives one slot at a time: a feed is not answered while
            # another slot runs feed assist.
            for other_slot in list(self._feed_assist_active):
                if other_slot != slot:
                    self._stop_feed_assist(other_slot)
            if buf is not None:
                _contact, fed, reason = self._feed_to_gears(slot, buf, distance, seen)
            else:
                fed, reason = self._feed_to_sensor(slot, lane, distance, seen)
            found = bool(seen())
            if reason:
                self.logger.warning(f"ACE {self.name}: feed of {lane.name} to a sensor: {reason}")
            ratio = self._unwind_measured(slot, fed)
            # The unit unwinds a little less than it is told: cover what that
            # left, so the tip is back where the feed started.
            self._unwind_measured(slot, fed * (ratio - 1.0))
        return found

    def _feed_to_sensor(self, slot: int, lane: AFCLane, max_distance: float,
                        seen: Callable[[], bool]) -> Tuple[float, str]:
        """
        Feed until a check sees the filament or the lane's toolhead sensor
        reads it, then stop the feed.

        :param slot: 0-based ACE slot index.
        :param lane: the lane that is fed, which has a toolhead sensor
        :param max_distance: the longest feed to try, in mm
        :param seen: called while the lane feeds, True once its filament was seen
        :return tuple: (mm the encoder counted, '' or why nothing is unwound)
        """
        from extras.AFC_ACE2_buffer import read_slot
        moved = self._run_until(slot, max_distance, self.feed_speed,
                                lambda: self._fed_far_enough(lane, seen))
        if moved is None:
            return 0.0, "the unit did not report its feed, so nothing is unwound"
        sample = read_slot(self, slot)
        return (float(sample["decoder"]) if sample is not None else moved), ""

    @staticmethod
    def _fed_far_enough(lane: AFCLane, seen: Callable[[], bool]) -> bool:
        """
        Whether a feed that looks for a lane's filament can stop: a check saw
        it, or the lane's toolhead sensor reads it, where a load stops too.

        :param lane: the lane that is fed
        :param seen: the check, True once the lane's filament was seen
        :return bool: True to stop the feed
        """
        return (bool(seen())
                or bool(lane.get_toolhead_pre_sensor_state()))

    def unit_unload_lane(self, cur_lane: AFCLane, cur_extruder: Any, gcmd: AFCGcmd) -> bool:
        """
        Unload a lane as the V1 unit does, and park it when a filament switch
        asks for that: its unwind then ends once the lane is clear of the
        switch (see `_wait_park`).

        :param cur_lane: Lane to unload.
        :param cur_extruder: Extruder the lane is synced to on entry.
        :param gcmd: command context the unload runs through, if any
        :return bool: True on success, False on failure.
        """
        self._parked_ahead.pop(cur_lane.name, None)
        check = next((answer for answer in self.printer.send_event("afc:unload_park", cur_lane)
                      if callable(answer)), None)
        self._parking = (cur_lane, check) if check is not None else None
        unloaded = False
        try:
            unloaded = super().unit_unload_lane(cur_lane, cur_extruder, gcmd)
        finally:
            self._parking = None
            if not unloaded:
                self._parked_ahead.pop(cur_lane.name, None)
        return unloaded

    def _wait_park(self, slot: int, length_mm: float, speed_mm_s: float) -> bool:
        """
        Wait for the long unwind of an unload that may park at a filament
        switch, and stop it the hub's clear move past where the switch's check
        says the lane left the switch. The lane is then parked, nearer its
        toolhead by what was not unwound. A later long unwind of the same
        unload, for a lane its toolhead sensor still reads, takes it home after
        all.

        :param slot: 0-based ACE slot index being unwound.
        :param length_mm: Unwind length in mm.
        :param speed_mm_s: Unwind speed in mm/s.
        :return bool: True once the unwind ended or was stopped; False on
            no-start or timeout of an unwind that does not park.
        """
        lane, clear = self._parking
        if clear is None:
            self._parked_ahead.pop(lane.name, None)
            return super()._wait_for_feed_complete(slot, length_mm, speed_mm_s)
        self._parking = (lane, None)
        margin = lane.hub_obj.hub_clear_move_dis if lane.hub_obj is not None else 0.0
        # The unit's count of the unwind at each look from the one the check said so on.
        reads: List[float] = []

        def past() -> bool:
            """
            :return bool: True once the lane is the margin past where it left the switch
            """
            if (not reads
                and not clear()):
                return False
            reads.append(self._last_feed_length(slot) or 0.0)
            return reads[-1] - reads[0] >= margin

        unwound = self._until(slot, length_mm, speed_mm_s, past)
        if not reads:
            return True
        ahead = length_mm - (reads[-1] if unwound is None else unwound)
        if ahead >= 1.0:
            self._parked_ahead[lane.name] = ahead
            self.logger.info(f"ACE {self.name}: {lane.name} is parked clear of the filament "
                             f"switch, {ahead:.0f}mm short of a whole unload, until it loads "
                             "again or another lane of its inlet needs the way")
        return True

    def unit_load_lane(self, cur_lane: AFCLane, cur_extruder: Any, load_to_gears: bool = False,
                       *, gcmd: AFCGcmd) -> bool:
        """
        Load a lane as the V1 unit does. A lane parked at a filament switch is
        nearer its toolhead by what its unload did not unwind, so the load's
        fast feeds are that much shorter (see `_ace_feed_attempt`).

        :param cur_lane: Lane to load.
        :param cur_extruder: Extruder the lane loads into.
        :param load_to_gears: Stop after loading filament to the extruder gears or sensor.
        :param gcmd: command context this load is running under, if any.
        :return bool: True on a verified load, False on failure.
        """
        self._load_ahead = self._parked_ahead.pop(cur_lane.name, 0.0)
        try:
            return super().unit_load_lane(cur_lane, cur_extruder, load_to_gears, gcmd=gcmd)
        finally:
            self._load_ahead = 0.0

    def _ace_feed_attempt(self, slot: int, dist: float, speed: float,
                          cur_lane: AFCLane) -> Tuple[bool, bool]:
        """
        One feed of a load, as the V1 unit runs it. Each feed of the fast
        stretch of a lane that loads from where it parked at a filament switch
        is shorter by how much nearer its toolhead the lane is.

        :param slot: 0-based ACE slot index.
        :param dist: Feed distance in mm for this attempt.
        :param speed: Feed speed in mm/s for this attempt.
        :param cur_lane: Lane being loaded.
        :return tuple: (errored, success), as the V1 unit's
        """
        if (self._load_ahead
            and speed == self.feed_speed):
            dist -= self._load_ahead
            if dist < 0.5:
                return False, True
        return super()._ace_feed_attempt(slot, dist, speed, cur_lane)

    def parked(self, lane: AFCLane) -> bool:
        """
        Whether a lane is parked at a filament switch. One whose slot was
        emptied since is not, once AFC is up.

        :param lane: a lane of this unit
        :return bool: True while it is parked
        """
        if (lane.name in self._parked_ahead
            and self.afc.prep_done
            and not lane.loaded_to_hub):
            del self._parked_ahead[lane.name]
        return lane.name in self._parked_ahead

    def parked_ahead(self, lane: AFCLane) -> Optional[float]:
        """
        What a lane parked at a filament switch is kept with, to keep it over a
        restart.

        :param lane: a lane of this unit
        :return Optional[float]: the mm of its unload's unwind that did not run,
            None when it is not parked
        """
        return self._parked_ahead.get(lane.name)

    def keep_parked(self, lane: AFCLane, ahead: float) -> None:
        """
        Take a lane that was parked at a filament switch before a restart as
        parked still.

        :param lane: a lane of this unit
        :param ahead: the mm of its unload's unwind that did not run
        """
        self._parked_ahead[lane.name] = ahead

    def unpark(self, lane: AFCLane, gcmd: AFCGcmd) -> bool:
        """
        Reel a lane that is parked at a filament switch back to where a whole
        unload leaves it: unwind what its unload did not.

        :param lane: a lane of this unit
        :param gcmd: command context, unused here but accepted for interface parity
        :return bool: True once it is back, or was not parked
        """
        ahead = self._parked_ahead.get(lane.name)
        if ahead is None:
            return True
        if (not self._ace
            or not self._ace.connected):
            return False
        slot = self._get_slot(lane.name)
        with self._operation():
            try:
                self._stop_feed_assist(slot)
                self._wait_for_ace_ready()
                self._ace.unwind_filament(slot, ahead, self.retract_speed)
                if not self._wait_for_feed_complete(slot, ahead, self.retract_speed):
                    return False
            except Exception as e:
                self.logger.error(f"ACE {self.name}: reeling {lane.name} back failed: {e}")
                return False
        del self._parked_ahead[lane.name]
        return True

    def eject_lane(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """
        Eject a lane as the V1 unit does, one parked at a filament switch once
        it is back where a whole unload leaves it.

        :param lane: Lane to eject/retract back into the unit.
        :param gcmd: command context, unused here but accepted for interface parity
        """
        if self.unpark(lane, gcmd):
            super().eject_lane(lane, gcmd)

    cmd_AFC_ACE_IDENTIFY_help = "Blink an ACE 2's lane LEDs to show which unit it is"
    def cmd_AFC_ACE_IDENTIFY(self, gcmd: GCodeCommand) -> None:
        """
        Blink the four lane LEDs of this ACE 2 for about 6 seconds, to tell
        which physical unit a config name belongs to. Only the LEDs change;
        no motor, dryer or slot setting is touched.

        Usage
        -------
        `AFC_ACE_IDENTIFY UNIT=<unit>`

        Example
        -------
        ```
        AFC_ACE_IDENTIFY UNIT=Ace2_1
        ```
        """
        if (not self._ace
            or not self._ace.connected):
            gcmd.respond_info("ACE not connected")
            return
        try:
            self._ace.send_command("flash_led")
            gcmd.respond_info(f"{self.name}: blinking its lane LEDs")
        except Exception as e:
            gcmd.respond_info(f"Error blinking {self.name}: {e}")

    # ACE2 slot states that mean the encoder/odometer disagrees with the
    # commanded motor move, a real upstream jam, tangle, slip, or motor fault.
    # The unit's OdometerTimer task derives these, so they are hardware-accurate.
    _ENCODER_JAM_STATES = ('stuck_error', 'tangled_error', 'assist_error', 'motor_error')

    def _check_stuck(self, result: Dict[str, Any]) -> None:
        """
        ACE2 stuck/tangle detection from the firmware odometer verdict.

        The ACE2 carries a filament encoder; its OdometerTimer task compares the
        commanded motor steps against the measured encoder movement and reports a
        per-slot error state (stuck/tangled/assist/motor error) when they
        diverge. That is a true mechanical-jam signal, so we react to it directly
        instead of inferring a jam from how long feed-assist has run (the V1
        `_check_stuck` heuristic, which this overrides). Gated to the active
        assist lane's slot, the one being driven during a print, so an idle
        slot's stale error can never pause a healthy print. The caller skips this
        during load/unload (`_operation_active`), where feed/rollback errors
        are part of normal operation.

        :param result: Decoded GET_STATUS dict with a per-slot `slots` list.
        """
        if not self._stuck_detection:
            return
        if (not self.afc.function.in_print()
            or self.afc.function.is_paused()):
            self._stuck_tripped = False
            return
        name = self._active_assist_lane()
        if name is None:
            self._stuck_tripped = False
            return
        slot = self._slot_map.get(name)
        slots = result.get("slots")
        if (slot is None
            or not isinstance(slots, list)
            or slot >= len(slots)
            or not isinstance(slots[slot], dict)):
            return
        state = slots[slot].get("slot_status")
        if state not in self._ENCODER_JAM_STATES:
            self._stuck_tripped = False
            return
        if self._stuck_tripped:
            return
        self._stuck_tripped = True
        self.afc.reactor.register_callback(
            lambda et, n=name, s=slot, st=state: self._handle_encoder_jam(n, s, st))

    def _handle_encoder_jam(self, name: str, slot: int, state: str) -> None:
        """
        Stop assist on the jammed slot and pause the print (deferred from
        `_check_stuck`) for an ACE2 firmware-reported encoder jam.

        :param name: Lane name whose slot reported the jam.
        :param slot: ACE2 slot index for that lane.
        :param state: The firmware slot_status that tripped (e.g. `stuck_error`).
        """
        try:
            self._stop_feed_assist(slot)
        except Exception:
            pass
        pretty = {'stuck_error': 'stuck spool (encoder saw no movement while feeding)',
                  'tangled_error': 'tangled spool',
                  'assist_error': 'feed-assist slip (encoder fell behind the motor)',
                  'motor_error': 'motor error'}.get(state, state)
        msg = (f"ACE2 {self.name} lane {name}: {pretty}. The unit's filament encoder reports "
               "the spool is not moving with the motor, likely a jam or tangle at "
               "the unit. Clear the snag, then resume. Run AFC_ACE_STUCK_SPOOL_DETECTION "
               "ENABLE=0 to disable this check.")
        try:
            self.afc.error.AFC_error(msg, pause=True, gcmd="callback")
        except Exception:
            self.logger.error(msg)
            self.afc.run_script("PAUSE", gcmd="callback")

    def _make_connection(self, reactor: Reactor, serial_port: str, logger: logging.Logger,
                         baud_rate: int) -> ACE2Connection:
        """
        Create the V2 transport used in place of the V1 ACE connection.

        :param reactor: Klipper reactor for scheduling I/O.
        :param serial_port: Serial device path for the ACE 2 Pro.
        :param logger: Logger passed to the connection.
        :param baud_rate: Serial baud rate.
        :return ACE2Connection: A configured :class:`ACE2Connection` instance.
        """
        return ACE2Connection(reactor=reactor, serial_port=serial_port, logger=logger,
                              baud_rate=baud_rate, ace_index=self.ace_index, ace_uid=self.ace_uid,
                              debug=self.debug)

    def _reader_sibling_slot(self, slot: int) -> Optional[int]:
        """
        ACE 2 Pro has 2 MFRC522 readers, each covering a slot pair (0/1 -> r0,
        2/3 -> r1). The paired slot shares the reader, so a static read of one can
        return the other's tag, used to skip ambiguous startup RFID reads.

        :param slot: 0-based slot index
        :return Optional[int]: the slot sharing this slot's reader, or None
        """
        sib = int(slot) ^ 1
        return sib if 0 <= sib < self.SLOTS_PER_UNIT else None

def load_config_prefix(config: ConfigWrapper) -> afcACE2:
    """
    Klipper entry point that instantiates the ACE 2 Pro unit.

    :param config: ConfigWrapper for the unit section.
    :return afcACE2: A new :class:`afcACE2` instance.
    """
    return afcACE2(config)
