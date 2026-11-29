"""Unit tests for extras/AFC_ACE2.py."""

from __future__ import annotations

import configparser
import struct
import sys
import types
from typing import Any, Dict, Iterator, List, Optional, Tuple, Union

import pytest

from extras.AFC_ACE import ACESerialError, ACETimeoutError, afcACE
from extras.AFC_ACE2 import (
    _ace2_extract_uid,
    _ace2_scan_candidates,
    _ace2_topology_key,
    _decode_status,
    _fstr,
    _fval,
    ACE2Connection,
    afcACE2,
    decode_frames,
    dump_fields,
    encode_frame,
    encode_request,
    load_config_prefix,
    method_to_v2,
    pb_bool,
    pb_decode,
    pb_decode_varint,
    pb_string,
    pb_varint,
    probe_ace2_uid,
    resolve_ace2_port,
    v2_response_to_v1,
)
import extras.AFC_ACE2 as afc_ace2_module
from tests.ace_helpers import (
    AceConfig,
    AceLogger,
    AcePrinter,
    capture_log,
    FakeAce2Connection,
    FakeSerial,
    LaneSpec,
    make_ace2_unit,
    make_ace_connection,
    make_ace_printer,
    make_fake_ace_connection,
    make_gcmd,
    reset_ace_globals,
)


Ace2Field = Tuple[int, Union[int, str, bytes]]


class Ace2Wire:
    """
    The ACE 2 Pro wire protocol written out from its description rather than
    read from extras.AFC_ACE2: frame flags, opcodes, a base-128 varint,
    protobuf fields, and whole frames with their CRC-16 (reflected 0x8408,
    init 0xFFFF), computed byte-wise instead of the module's bit loop.
    """
    REQUEST = 0x00
    RESPONSE = 0x80
    DISCOVER_DEVICE = 0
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
    FILAMENT_IDENTIFY = 68
    FLASH_LED = 70
    SET_FAN = 71
    GET_SENSOR_STATE = 73
    GET_FEED_INFO = 76
    MFRC522_REG_READ = 0x50
    MFRC522_REG_WRITE = 0x51
    MFRC522_READER_POWER = 0x52

    @staticmethod
    def varint(value: int) -> bytes:
        """
        :param value: non-negative integer
        :return bytes: its base-128 varint, low group first
        """
        out = bytearray()
        while value >= 0x80:
            out.append(0x80 | (value & 0x7F))
            value >>= 7
        out.append(value)
        return bytes(out)

    @classmethod
    def message(cls, *fields: Ace2Field) -> bytes:
        """
        Encode protobuf fields in order: an int as a varint (wire type 0), a
        str (UTF-8) or bytes value length-delimited (wire type 2).

        :param fields: (field number, value) pairs
        :return bytes: the message
        """
        out = b""
        for num, value in fields:
            if isinstance(value, int):
                out += cls.varint(num << 3) + cls.varint(value)
            else:
                data = value.encode("utf-8") if isinstance(value, str) else value
                out += cls.varint((num << 3) | 2) + cls.varint(len(data)) + data
        return out

    @staticmethod
    def fixed32(num: int, value: float) -> bytes:
        """
        :param num: field number
        :param value: the float
        :return bytes: a 32-bit float field (wire type 5)
        """
        return bytes([(num << 3) | 5]) + struct.pack("<f", value)

    @staticmethod
    def fixed64(num: int, value: float) -> bytes:
        """
        :param num: field number
        :param value: the double
        :return bytes: a 64-bit double field (wire type 1)
        """
        return bytes([(num << 3) | 1]) + struct.pack("<d", value)

    @staticmethod
    def crc(data: bytes) -> int:
        """
        :param data: flags through payload of a frame
        :return int: the frame CRC (0x6F91 for b"123456789")
        """
        crc = 0xFFFF
        for byte in data:
            x = (byte ^ crc) & 0xFF
            x = (x ^ (x << 4)) & 0xFF
            crc = (((x << 8) | (crc >> 8)) ^ (x >> 4) ^ (x << 3)) & 0xFFFF
        return crc

    @classmethod
    def frame(cls, seq: int, cmd: int, payload: bytes = b"", flags: int = REQUEST) -> bytes:
        """
        :param seq: 16-bit sequence id
        :param cmd: opcode
        :param payload: protobuf payload
        :param flags: REQUEST or RESPONSE
        :return bytes: FF AA, flags, seq LE, cmd, length, payload, CRC LE, FE
        """
        inner = bytes([flags, seq & 0xFF, seq >> 8, cmd, len(payload)]) + payload
        crc = cls.crc(inner)
        return b"\xff\xaa" + inner + bytes([crc & 0xFF, crc >> 8, 0xFE])

    @classmethod
    def reply(cls, seq: int, cmd: int, payload: bytes = b"") -> bytes:
        """
        :param seq: 16-bit sequence id the unit echoes
        :param cmd: opcode
        :param payload: protobuf payload
        :return bytes: a response frame
        """
        return cls.frame(seq, cmd, payload, flags=cls.RESPONSE)


def ace2_status_slot(index: int, status: str = "empty", slot_status: str = "unknown",
                     rfid: int = 0) -> Dict[str, Any]:
    """
    One slot of a V1-shaped ACE 2 status, written out for expected values.

    :param index: 0-based slot
    :param status: "ready" (filament present) or "empty"
    :param slot_status: the slot's motor state name
    :param rfid: 2 when the filament was identified, else 0
    :return dict: the slot entry
    """
    return {"index": index, "status": status, "slot_status": slot_status, "sku": "",
            "type": "", "rfid": rfid, "brand": "", "color": [0, 0, 0]}


def ace2_link(next_id: int = 0, **kwargs: Any) -> Tuple[AcePrinter, ACE2Connection]:
    """
    A real ACE2Connection on a new printer: connected on a FakeSerial (no
    heartbeat), logging to printer.logger, its clock at 100s.

    :param next_id: next request id
    :param kwargs: other make_ace_connection keywords (serial, reconnect_enabled)
    :return tuple: (the printer, the connection)
    """
    printer = AcePrinter()
    return printer, make_ace_connection(ace2=True, printer=printer, next_id=next_id, **kwargs)


def ace2_link_answers(conn: ACE2Connection, **response: Any) -> None:
    """
    Answer each frame the connection writes as the unit would: the response,
    carrying the request's wire id, goes through the real _handle_response.

    :param conn: the connection
    :param response: the response's fields other than its id
    """
    def answer(frame: bytes) -> None:
        """
        :param frame: the request frame just written
        """
        conn._handle_response({"id": frame[3] | (frame[4] << 8), **response})

    conn._serial.on_write = answer


def ace2_link_script(conn: ACE2Connection,
                     script: Dict[int, List[Optional[Dict[str, Any]]]]) -> None:
    """
    Answer each frame the connection writes from its opcode's list, taken in
    order with the last entry repeating: a dict is the response's fields other
    than its id and opcode, None leaves the frame unanswered (it times out).

    :param conn: the connection
    :param script: opcode -> responses
    """
    def answer(frame: bytes) -> None:
        """
        :param frame: the request frame just written
        """
        queue = script[frame[5]]
        fields = queue.pop(0) if len(queue) > 1 else queue[0]
        if fields is not None:
            conn._handle_response({"id": frame[3] | (frame[4] << 8), "_cmd": frame[5], **fields})

    conn._serial.on_write = answer


def ace2_slot_states(*states: str) -> Dict[str, Any]:
    """
    :param states: each slot's motor state, slot 0 first
    :return dict: the fields of a get_status response reporting them
    """
    slots = [ace2_status_slot(index, "ready", state) for index, state in enumerate(states)]
    return {"code": 0, "msg": "success", "result": {"status": "ready", "slots": slots}}


def ace2_move_frame(seq: int, slot: int, length: int, speed: int, mode: int = 0) -> bytes:
    """
    :param seq: request id
    :param slot: 0-based slot
    :param length: mm
    :param speed: mm/s
    :param mode: 0 for a feed, 1 for an unwind
    :return bytes: the FEED_OR_ROLLBACK request frame
    """
    return Ace2Wire.frame(seq, Ace2Wire.FEED_OR_ROLLBACK,
                          Ace2Wire.message((1, slot), (2, speed), (3, length), (4, mode)))


#: The fields of the response a unit gives a move it started.
ACE2_MOVE_STARTED: Dict[str, Any] = {"code": 0, "msg": "success", "result": {"ack": 1}}


def ace2_jam_message(lane: str, what: str) -> str:
    """
    :param lane: the jammed lane
    :param what: the jam described in words
    :return str: the pause message for a jam on unit Ace2_1
    """
    return (f"ACE2 Ace2_1 lane {lane}: {what}. The unit's filament encoder reports the "
            "spool is not moving with the motor, likely a jam or tangle at the unit. "
            "Clear the snag, then resume. Run AFC_ACE_STUCK_SPOOL_DETECTION ENABLE=0 to "
            "disable this check.")


class TestPbVarint:
    def test_single_byte(self):
        assert pb_varint(0x7F) == b"\x7f"

    def test_multi_byte(self):
        # 300 = 0b10_0101100: low seven bits with the continuation bit, then 2.
        assert pb_varint(300) == bytes([0xAC, 0x02])
        # 0x80 is the first value that needs a second byte.
        assert pb_varint(0x80) == bytes([0x80, 0x01])

    def test_zero(self):
        assert pb_varint(0) == b"\x00"

    def test_negative_rejected(self):
        with pytest.raises(ValueError) as excinfo:
            pb_varint(-1)

        assert str(excinfo.value) == "pb_varint cannot encode negative value -1"


class TestPbBool:
    def test_truthy_encodes_one(self):
        # Field 2, wire type 0: tag 0x10.
        assert pb_bool(2, True) == bytes([0x10, 0x01])
        assert pb_bool(2, "yes") == bytes([0x10, 0x01])

    def test_falsy_encodes_zero(self):
        assert pb_bool(2, 0) == bytes([0x10, 0x00])
        assert pb_bool(2, None) == bytes([0x10, 0x00])


class TestPbString:
    def test_pb_string_encodes_tag_len_and_bytes(self):
        # Field 2, wire type 2: tag 0x12; length 2; then the text.
        assert pb_string(2, "AB") == bytes([0x12, 0x02]) + b"AB"
        # The length counts UTF-8 bytes, not characters.
        assert pb_string(2, "hé") == bytes([0x12, 0x03, 0x68, 0xC3, 0xA9])
        # A length past 127 takes a two-byte varint.
        assert pb_string(1, "x" * 130) == bytes([0x0A, 0x82, 0x01]) + b"x" * 130

    def test_pb_string_accepts_bytes(self):
        assert pb_string(1, b"\x01\x02") == bytes([0x0A, 0x02, 0x01, 0x02])
        assert pb_string(1, bytearray(b"\x03")) == bytes([0x0A, 0x01, 0x03])

    def test_pb_string_roundtrips_through_pb_decode(self):
        assert pb_decode(pb_string(2, "hello")) == {2: [(2, b"hello")]}


class TestPbDecodeVarint:
    def test_multi_byte(self):
        assert pb_decode_varint(bytes([0xAC, 0x02]), 0) == (300, 2)
        # Decoding starts at pos and stops after the varint's last byte.
        assert pb_decode_varint(bytes([0x00, 0xAC, 0x02, 0x05]), 1) == (300, 3)

    def test_truncated_continuation_returns_partial(self):
        # The last byte still has its continuation bit: the loop runs out of
        # data and returns what it has, with pos at the end.
        assert pb_decode_varint(bytes([0x85]), 0) == (5, 1)
        assert pb_decode_varint(b"", 0) == (0, 0)


class TestPbDecode:
    def test_varint_field(self):
        assert pb_decode(bytes([0x08, 0x05])) == {1: [(0, 5)]}

    def test_double_field(self):
        assert pb_decode(Ace2Wire.fixed64(1, 2.5)) == {1: [(1, 2.5)]}

    def test_double_truncated_breaks(self):
        # Field 2 decodes; the double after it has two of its eight bytes, so
        # decoding stops and drops it.
        assert pb_decode(bytes([0x10, 0x07, 0x09, 0x00, 0x00])) == {2: [(0, 7)]}

    def test_length_delimited_field(self):
        assert pb_decode(bytes([0x12, 0x02]) + b"AB") == {2: [(2, b"AB")]}

    def test_float_field(self):
        assert pb_decode(Ace2Wire.fixed32(3, 1.5)) == {3: [(5, 1.5)]}

    def test_float_truncated_breaks(self):
        assert pb_decode(bytes([0x10, 0x07, 0x1D, 0x00])) == {2: [(0, 7)]}

    def test_unsupported_wire_type_breaks(self):
        # Wire type 3 (start group) is not supported: decoding stops there and
        # a later valid field is not reached.
        assert pb_decode(bytes([0x0B, 0x00, 0x10, 0x07])) == {}

    def test_repeated_field_kept_in_order(self):
        assert pb_decode(bytes([0x08, 0x07, 0x08, 0x08])) == {1: [(0, 7), (0, 8)]}


class TestFval:
    def test_present(self):
        assert _fval({1: [(0, 42)]}, 1) == 42
        # A repeated field reads its first value.
        assert _fval({1: [(0, 42), (0, 43)]}, 1) == 42

    def test_absent_returns_default(self):
        assert _fval({}, 1, default=99) == 99
        assert _fval({2: [(0, 5)]}, 1) == 0


class TestFstr:
    def test_utf8_decode(self):
        assert _fstr({1: [(2, b"hi")]}, 1) == "hi"

    def test_invalid_utf8_falls_back_to_hex(self):
        assert _fstr({1: [(2, b"\xff\xfe")]}, 1) == "fffe"

    def test_non_bytes_returns_default(self):
        # A varint value under the field number is not bytes: the default.
        assert _fstr({1: [(0, 5)]}, 1, default="d") == "d"
        assert _fstr({1: [(0, 5)]}, 1) == ""

    def test_absent_field_reads_empty_not_default(self):
        # An absent field reads as empty bytes, which decode to "", so the
        # default only stands in for a non-bytes value.
        assert _fstr({}, 1, default="d") == ""


class TestDumpFields:
    def test_varint_scalar(self):
        assert dump_fields({1: [(0, 5)]}) == {1: 5}
        # Fields come out in field-number order.
        assert list(dump_fields({3: [(0, 1)], 1: [(0, 2)]})) == [1, 3]

    def test_float_is_rounded(self):
        assert dump_fields({1: [(5, 1.234567)], 2: [(1, 2.718281)]}) == {1: 1.2346, 2: 2.7183}

    def test_printable_bytes_repr(self):
        assert dump_fields({1: [(2, b"AB")]}) == {1: "'AB'"}

    def test_nonprintable_bytes_hex(self):
        # Valid UTF-8 that is not printable is shown as hex.
        assert dump_fields({1: [(2, b"\x01\x02")]}) == {1: "hex:0102"}

    def test_invalid_utf8_bytes_hex(self):
        assert dump_fields({1: [(2, b"\xff\xfe")]}) == {1: "hex:fffe"}

    def test_non_bytes_wire2_falls_through_to_else(self):
        assert dump_fields({1: [(2, 123)]}) == {1: 123}

    def test_repeated_field_becomes_list(self):
        assert dump_fields({1: [(0, 1), (0, 2)]}) == {1: [1, 2]}


class TestMethodToV2:
    @staticmethod
    def _map(method: str, params: Optional[Dict[str, Any]]
             ) -> Tuple[Tuple[int, bytes], List[Tuple[str, str]]]:
        """
        :param method: V1 method name
        :param params: its params
        :return tuple: (method_to_v2's result, the "AFC_ACE2" log lines it wrote)
        """
        with capture_log("AFC_ACE2") as log:
            result = method_to_v2(method, params)
        return result, log.messages

    def test_get_info(self):
        assert self._map("get_info", None) == ((7, b""), [])

    def test_get_status(self):
        assert self._map("get_status", {}) == ((6, b""), [])

    def test_discover_device(self):
        assert self._map("discover_device", {}) == ((0, b""), [])

    def test_start_feed_assist(self):
        # slot 2, speed 15, length 0, mode 2 (assist).
        assert self._map("start_feed_assist", {"index": 2, "speed": 15}) == (
            (8, bytes([0x08, 0x02, 0x10, 0x0F, 0x18, 0x00, 0x20, 0x02])), [])

    def test_start_feed_assist_defaults(self):
        # slot 0 and speed 10 when not given.
        assert self._map("start_feed_assist", {}) == (
            (8, bytes([0x08, 0x00, 0x10, 0x0A, 0x18, 0x00, 0x20, 0x02])), [])

    def test_stop_feed_assist(self):
        assert self._map("stop_feed_assist", {"index": 3}) == ((9, bytes([0x08, 0x03])), [])

    def test_start_rollback_assist(self):
        # slot 1, speed 10, length 0, mode 3 (rollback assist).
        assert self._map("start_rollback_assist", {"index": 1}) == (
            (8, bytes([0x08, 0x01, 0x10, 0x0A, 0x18, 0x00, 0x20, 0x03])), [])

    def test_feed_filament(self):
        # slot 1, speed 60, length 40, mode 0 (feed).
        assert self._map("feed_filament", {"index": 1, "length": 40, "speed": 60}) == (
            (8, bytes([0x08, 0x01, 0x10, 0x3C, 0x18, 0x28, 0x20, 0x00])), [])

    def test_unwind_filament(self):
        # Same layout as a feed, mode 1 (rollback).
        assert self._map("unwind_filament", {"index": 1, "length": 40, "speed": 60}) == (
            (8, bytes([0x08, 0x01, 0x10, 0x3C, 0x18, 0x28, 0x20, 0x01])), [])

    def test_stop_feed_filament(self):
        assert self._map("stop_feed_filament", {"index": 2}) == ((9, bytes([0x08, 0x02])), [])

    def test_stop_unwind_filament(self):
        """Must map to STOP_FEED_OR_ROLLBACK like the other stop methods, not
        fall through to the unknown-method GET_STATUS fallback -- that would
        silently turn ACEConnection.stop_unwind_filament into a no-op query
        and never actually stop the rollback."""
        assert self._map("stop_unwind_filament", {"index": 2}) == ((9, bytes([0x08, 0x02])), [])

    def test_update_feeding_speed(self):
        assert self._map("update_feeding_speed", {"index": 1, "speed": 70}) == (
            (10, bytes([0x08, 0x01, 0x10, 0x46])), [])

    def test_get_filament_info(self):
        assert self._map("get_filament_info", {"index": 3}) == ((13, bytes([0x08, 0x03])), [])

    def test_drying_fan_on(self):
        # temp 55, duration 120, and any positive fan_speed sends fan on (1).
        assert self._map("drying", {"temp": 55, "duration": 120, "fan_speed": 40}) == (
            (11, bytes([0x08, 0x37, 0x10, 0x78, 0x18, 0x01])), [])

    def test_drying_fan_off(self):
        assert self._map("drying", {"temp": 55, "duration": 120, "fan_speed": 0}) == (
            (11, bytes([0x08, 0x37, 0x10, 0x78, 0x18, 0x00])), [])

    def test_drying_stop(self):
        assert self._map("drying_stop", {}) == ((11, bytes([0x08, 0x00, 0x10, 0x00])), [])

    def test_set_fan_speed_on(self):
        # speed 80, then both on/off flags set.
        assert self._map("set_fan_speed", {"speed": 80}) == (
            (71, bytes([0x08, 0x50, 0x10, 0x01, 0x18, 0x01])), [])

    def test_set_fan_speed_off(self):
        assert self._map("set_fan_speed", {"speed": 0}) == (
            (71, bytes([0x08, 0x00, 0x10, 0x00, 0x18, 0x00])), [])

    def test_flash_led_lanes_only(self):
        # mask 0x0F (the four lane LEDs), then the blink pattern 2, 0, 4, 0, 0.
        assert self._map("flash_led", None) == (
            (70, bytes([0x08, 0x0F, 0x10, 0x02, 0x18, 0x00,
                        0x20, 0x04, 0x28, 0x00, 0x30, 0x00])), [])

    def test_set_rfid_enable_true(self):
        assert self._map("set_rfid_enable", {"index": 1, "enable": True}) == (
            (14, bytes([0x08, 0x01, 0x10, 0x01])), [])

    def test_set_rfid_enable_false(self):
        assert self._map("set_rfid_enable", {"index": 1, "enable": False}) == (
            (14, bytes([0x08, 0x01, 0x10, 0x00])), [])

    def test_set_feed_check(self):
        assert self._map("set_feed_check", {"check_length": 100, "error_length": 90}) == (
            (19, bytes([0x08, 0x64, 0x10, 0x5A])), [])

    def test_mfrc522_reg_read(self):
        # arg 0x010203 = 66051 as a varint: 0x83 0x84 0x04.
        assert self._map("mfrc522_reg_read", {"arg": 0x010203}) == (
            (0x50, bytes([0x08, 0x83, 0x84, 0x04])), [])

    def test_mfrc522_reg_read_masks_arg_to_32_bits(self):
        # -1 masks to 0xFFFFFFFF, which encodes, where -1 itself would not.
        assert self._map("mfrc522_reg_read", {"arg": -1}) == (
            (0x50, bytes([0x08, 0xFF, 0xFF, 0xFF, 0xFF, 0x0F])), [])
        assert self._map("mfrc522_reg_read", {"arg": (1 << 32) | 5}) == (
            (0x50, bytes([0x08, 0x05])), [])

    def test_mfrc522_reg_write(self):
        # arg 0x0405 = 1029 as a varint: 0x85 0x08.
        assert self._map("mfrc522_reg_write", {"arg": 0x0405}) == (
            (0x51, bytes([0x08, 0x85, 0x08])), [])

    def test_mfrc522_reader_power(self):
        # arg 0x10001 = 65537 as a varint: 0x81 0x80 0x04.
        assert self._map("mfrc522_reader_power", {"arg": 0x10001}) == (
            (0x52, bytes([0x08, 0x81, 0x80, 0x04])), [])

    def test_filament_identify(self):
        assert self._map("filament_identify", {"index": 2}) == ((68, bytes([0x08, 0x02])), [])

    def test_set_dry_temp(self):
        assert self._map("set_dry_temp", {"temp": 65}) == ((12, bytes([0x08, 0x41])), [])

    def test_get_temp(self):
        assert self._map("get_temp", {}) == ((64, b""), [])

    def test_get_feed_info(self):
        assert self._map("get_feed_info", {}) == ((76, b""), [])

    def test_raw_valid_hex(self):
        assert self._map("raw", {"cmd": 20, "hex": "0102"}) == ((20, b"\x01\x02"), [])

    def test_raw_invalid_hex_falls_back_to_empty(self):
        assert self._map("raw", {"cmd": 20, "hex": "zz"}) == ((20, b""), [])

    def test_raw_empty_hex(self):
        assert self._map("raw", {"cmd": 7}) == ((7, b""), [])
        assert self._map("raw", {"cmd": 7, "hex": None}) == ((7, b""), [])

    def test_unknown_method_falls_back_to_get_status(self):
        assert self._map("no_such_method", {}) == (
            (6, b""), [("debug", "ACE2: unknown method 'no_such_method' -> GET_STATUS")])

    def test_method_get_material_info(self):
        assert self._map("get_material_info", {"index": 3}) == ((16, bytes([0x08, 0x03])), [])

    def test_method_get_material_info_defaults_slot_zero(self):
        assert self._map("get_material_info", {}) == ((16, bytes([0x08, 0x00])), [])

    def test_method_set_material_name(self):
        # Field 1 the slot, field 2 the name string.
        assert self._map("set_material_name", {"index": 2, "name": "PLA"}) == (
            (18, bytes([0x08, 0x02, 0x12, 0x03]) + b"PLA"), [])

    def test_method_set_material_name_defaults(self):
        assert self._map("set_material_name", {}) == (
            (18, bytes([0x08, 0x00, 0x12, 0x00])), [])

    def test_method_get_sensor_state_aliases(self):
        assert self._map("get_sensor_state", {}) == ((73, b""), [])
        assert self._map("get_key_state", {}) == ((73, b""), [])

    @pytest.mark.parametrize("method,expected", [
        ("stop_feed_assist", (9, bytes([0x08, 0x00]))),
        ("feed_filament", (8, bytes([0x08, 0x00, 0x10, 0x32, 0x18, 0x00, 0x20, 0x00]))),
        ("unwind_filament", (8, bytes([0x08, 0x00, 0x10, 0x32, 0x18, 0x00, 0x20, 0x01]))),
        ("update_feeding_speed", (10, bytes([0x08, 0x00, 0x10, 0x32]))),
        ("drying", (11, bytes([0x08, 0x32, 0x10, 0x00, 0x18, 0x01]))),
        ("set_fan_speed", (71, bytes([0x08, 0x00, 0x10, 0x00, 0x18, 0x00]))),
        ("set_rfid_enable", (14, bytes([0x08, 0x00, 0x10, 0x01]))),
        ("set_feed_check", (19, bytes([0x08, 0xFE, 0x01, 0x10, 0xFE, 0x01]))),
        ("mfrc522_reg_write", (0x51, bytes([0x08, 0x00]))),
        ("set_dry_temp", (12, bytes([0x08, 0x32]))),
        ("raw", (0, b"")),
    ])
    def test_defaults_when_params_omitted(self, method, expected):
        # None params read as empty: slot 0, speed 50, drying at 50C with
        # the fan on, feed check 254/254 and RFID enabled.
        assert self._map(method, None) == (expected, [])


class TestEncodeFrame:
    def test_encode_frame_structure(self):
        # FF AA, request flag 00, seq 7 (LE), opcode 0x40, length 0, CRC (LE), FE.
        expected = bytes.fromhex("ff aa 00 07 00 40 00 cf 21 fe")

        assert encode_frame(7, 0x40, b"") == expected
        assert encode_frame(7, 0x40) == expected

    def test_encode_frame_embeds_payload(self):
        assert encode_frame(9, 20, b"\x01\x02\x03") == bytes.fromhex(
            "ff aa 00 09 00 14 03 01 02 03 df da fe")
        assert encode_frame(9, 20, b"\x01\x02\x03") == Ace2Wire.frame(9, 20, b"\x01\x02\x03")

    def test_encode_frame_masks_seq_to_16_bits(self):
        # 86480 wraps to 20944 = 0x51D0, sent low byte first.
        assert encode_frame(86480, 6, b"") == bytes.fromhex("ff aa 00 d0 51 06 00 1f 45 fe")

    def test_encode_frame_rejects_oversized_payload(self):
        with pytest.raises(ValueError) as excinfo:
            encode_frame(1, 20, b"\x00" * 101)

        assert str(excinfo.value) == "V2 payload exceeds 100 bytes for opcode 20"
        # 100 bytes is the largest payload a frame carries.
        assert encode_frame(1, 20, b"\x00" * 100) == Ace2Wire.frame(1, 20, b"\x00" * 100)


class TestEncodeRequest:
    def test_encode_request_delegates_to_encode_frame(self):
        assert encode_request(42, "get_temp", {}) == Ace2Wire.frame(42, Ace2Wire.GET_TEMP)
        assert encode_request(42, "get_info", None) == Ace2Wire.frame(42, Ace2Wire.GET_INFO)
        assert encode_request(42, "feed_filament", {"index": 1, "length": 40, "speed": 60}) == (
            Ace2Wire.frame(42, Ace2Wire.FEED_OR_ROLLBACK,
                           bytes([0x08, 0x01, 0x10, 0x3C, 0x18, 0x28, 0x20, 0x00])))

    def test_encode_request_rejects_oversized_payload(self):
        # A 200-character material name makes a 205-byte payload.
        with pytest.raises(ValueError) as excinfo:
            encode_request(1, "set_material_name", {"index": 0, "name": "x" * 200})

        assert str(excinfo.value) == "V2 payload exceeds 100 bytes for opcode 18"

    def test_encode_masks_id_to_16_bits(self):
        assert encode_request(86480, "get_status", {}) == Ace2Wire.frame(20944,
                                                                         Ace2Wire.GET_STATUS)


class TestDecodeStatus:
    IDLE_DRYER = {"status": "stop", "target_temp": 0, "duration": 0, "remain_time": 0}

    @classmethod
    def _status(cls, status: str, slots: List[Dict[str, Any]],
                **fields: Any) -> Dict[str, Any]:
        """
        :param status: overall "busy" or "ready"
        :param slots: the four slot entries
        :param fields: top-level values other than the zero defaults
        :return dict: the whole expected status
        """
        expected: Dict[str, Any] = {
            "status": status, "dryer_status": cls.IDLE_DRYER, "temp": 0, "humidity": 0,
            "enable_rfid": 0, "fan_speed": 0, "feed_assist_count": 0,
            "cont_assist_time": 0.0, "slots": slots}
        expected.update(fields)
        return expected

    def test_ace2_decode_status_indexes_and_tags_busy_slot(self):
        # One slot sent: motor state 1 (feeding), filament state 1 (unknown,
        # which still counts as present); the other three are padded.
        status = _decode_status({9: [(2, bytes([0x08, 0x01, 0x10, 0x01]))]})

        assert status == self._status("busy", [
            ace2_status_slot(0, "ready", "feeding"), ace2_status_slot(1),
            ace2_status_slot(2), ace2_status_slot(3)])
        # The slot index lets the unit tag its current action with the slot.
        assert afcACE._derive_action(status) == "feeding(slot 0)"

    def test_ace2_decode_status_pads_slots_with_index(self):
        assert _decode_status({}) == self._status("ready", [
            ace2_status_slot(0), ace2_status_slot(1), ace2_status_slot(2),
            ace2_status_slot(3)])

    @pytest.mark.parametrize("code,name,overall", [
        (0, "ready", "ready"), (1, "feeding", "busy"), (2, "rollback", "busy"),
        (3, "assisting", "ready"), (4, "rollback_assisting", "ready"),
        (5, "preloading", "busy"), (6, "upgrading", "ready"), (129, "feed_error", "ready"),
        (133, "stuck_error", "ready"), (99, "unknown", "ready"),
    ])
    def test_only_feeding_rollback_and_preloading_are_busy(self, code, name, overall):
        status = _decode_status({9: [(2, Ace2Wire.message((1, code), (2, 2)))]})

        assert status["status"] == overall
        # Filament state 2 (identified) is present and RFID-read.
        assert status["slots"][0] == ace2_status_slot(0, "ready", name, rfid=2)

    def test_unknown_filament_state_reads_empty(self):
        status = _decode_status({9: [(2, bytes([0x08, 0x00, 0x10, 0x09]))]})

        assert status["slots"][0] == ace2_status_slot(0, "empty", "ready")

    def test_first_dryer_entry_wins(self):
        first = bytes([0x08, 0x01, 0x10, 0x32, 0x18, 0x3C, 0x20, 0x1E])
        second = bytes([0x08, 0x02, 0x10, 0x46, 0x18, 0x0A, 0x20, 0x05])

        status = _decode_status({2: [(2, first), (2, second)]})

        assert status["dryer_status"] == {"status": "starting", "target_temp": 50,
                                          "duration": 60, "remain_time": 30}


class TestV2ResponseToV1:
    @staticmethod
    def _convert(cmd: int, seq: int, payload: Any) -> Tuple[Dict[str, Any],
                                                            List[Tuple[str, str]]]:
        """
        :param cmd: response opcode
        :param seq: echoed sequence id
        :param payload: response payload
        :return tuple: (the V1-shaped response, the "AFC_ACE2" log lines written)
        """
        with capture_log("AFC_ACE2") as log:
            ret = v2_response_to_v1(cmd, seq, payload)
        return ret, log.messages

    @staticmethod
    def _ok(cmd: int, seq: int, result: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param cmd: response opcode
        :param seq: echoed sequence id
        :param result: the decoded result
        :return dict: a successful V1-shaped response
        """
        return {"id": seq, "_cmd": cmd, "code": 0, "msg": "success", "result": result}

    @staticmethod
    def _bits(*on: int) -> List[bool]:
        """
        :param on: channels that are set
        :return list: the 17 sensor channels
        """
        return [channel in on for channel in range(17)]

    @staticmethod
    def _slot_sensors(insert: bool = False, empty: bool = False, buf_rst: bool = False,
                      buf_back: bool = False) -> Dict[str, bool]:
        """
        :return dict: one slot's named sensor signals
        """
        return {"insert": insert, "empty": empty, "buf_rst": buf_rst, "buf_back": buf_back}

    @staticmethod
    def _filament(**fields: Any) -> Dict[str, Any]:
        """
        :param fields: values other than the empty-tag defaults
        :return dict: a whole filament-info result
        """
        expected: Dict[str, Any] = {
            "index": 0, "version": 0, "sku": "", "type": "", "brand": "",
            "color": [0, 0, 0], "colors_rgba": [], "rfid": 0, "diameter": 0.0,
            "total_length": 0, "length": 0, "icon_type": 0,
            "extruder_temp": {}, "hotbed_temp": {}, "raw": {}}
        expected.update(fields)
        return expected

    # GET_SENSOR_STATE: four sensors per slot (insert, empty, buf_rst,
    # buf_back), then the shared buffer-feed sensor at channel 16.

    def test_decode_slot_bit_offsets(self):
        mask = (1 << 3) | (1 << 5) | (1 << 8) | (1 << 14) | (1 << 16)

        ret, logs = self._convert(73, 1, Ace2Wire.message((1, mask)))

        assert ret == self._ok(73, 1, {
            "sensor_bitmask": 82216, "sensors": self._bits(3, 5, 8, 14, 16),
            "slot_sensors": [self._slot_sensors(buf_back=True), self._slot_sensors(empty=True),
                             self._slot_sensors(insert=True), self._slot_sensors(buf_rst=True)],
            "buf_feed": True})
        assert logs == []

    def test_decode_all_clear(self):
        ret, logs = self._convert(73, 1, bytes([0x08, 0x00]))

        assert ret == self._ok(73, 1, {
            "sensor_bitmask": 0, "sensors": [False] * 17,
            "slot_sensors": [self._slot_sensors()] * 4, "buf_feed": False})
        assert logs == []

    def test_decode_keeps_raw_sensor_list(self):
        ret, logs = self._convert(73, 1, Ace2Wire.message((1, 1 << 16)))

        assert ret == self._ok(73, 1, {
            "sensor_bitmask": 65536, "sensors": self._bits(16),
            "slot_sensors": [self._slot_sensors()] * 4, "buf_feed": True})
        assert logs == []

    def test_get_sensor_state_decodes_bitmask_not_error(self):
        # 70928, a mask read from a live unit: channels 4, 8, 10, 12 and 16.
        ret, logs = self._convert(73, 9, Ace2Wire.message((1, 70928)))

        assert ret == self._ok(73, 9, {
            "sensor_bitmask": 70928, "sensors": self._bits(4, 8, 10, 12, 16),
            "slot_sensors": [self._slot_sensors(), self._slot_sensors(insert=True),
                             self._slot_sensors(insert=True, buf_rst=True),
                             self._slot_sensors(insert=True)],
            "buf_feed": True})
        assert logs == []

    def test_get_sensor_state_zero_mask_all_false(self):
        ret, logs = self._convert(73, 9, bytes([0x08, 0x00]))

        assert ret == self._ok(73, 9, {
            "sensor_bitmask": 0, "sensors": [False] * 17,
            "slot_sensors": [self._slot_sensors()] * 4, "buf_feed": False})
        assert logs == []

    def test_get_sensor_state_individual_bits(self):
        ret, logs = self._convert(73, 9, bytes([0x08, 0x11]))

        assert ret == self._ok(73, 9, {
            "sensor_bitmask": 17, "sensors": self._bits(0, 4),
            "slot_sensors": [self._slot_sensors(insert=True), self._slot_sensors(insert=True),
                             self._slot_sensors(), self._slot_sensors()],
            "buf_feed": False})
        assert logs == []

    def test_get_sensor_state_non_int_mask_reads_as_zero(self):
        # Field 1 arriving length-delimited is no bitmask: every channel off.
        ret, logs = self._convert(73, 9, bytes([0x0A, 0x01, 0xFF]))

        assert ret == self._ok(73, 9, {
            "sensor_bitmask": 0, "sensors": [False] * 17,
            "slot_sensors": [self._slot_sensors()] * 4, "buf_feed": False})
        assert logs == []

    # GET_STATUS, decoded by _decode_status.

    def test_busy_slot_identified_and_dryer(self):
        payload = (Ace2Wire.message((9, bytes([0x08, 0x01, 0x10, 0x02])),
                                    (9, bytes([0x08, 0x00, 0x10, 0x00])))
                   + Ace2Wire.message((2, Ace2Wire.message((1, 2), (2, 60), (3, 3600),
                                                           (4, 1800)))))
        payload += Ace2Wire.message((3, 25), (4, 40), (5, 3), (7, 9), (8, 12))

        ret, logs = self._convert(6, 4, payload)

        assert ret == self._ok(6, 4, {
            "status": "busy",
            "dryer_status": {"status": "keeping", "target_temp": 60, "duration": 3600,
                             "remain_time": 1800},
            "temp": 25, "humidity": 40, "enable_rfid": 1, "fan_speed": 0,
            "feed_assist_count": 9, "cont_assist_time": 12.0,
            "slots": [ace2_status_slot(0, "ready", "feeding", rfid=2),
                      ace2_status_slot(1, "empty", "ready"), ace2_status_slot(2),
                      ace2_status_slot(3)]})
        assert isinstance(ret["result"]["cont_assist_time"], float)
        assert logs == []

    def test_ready_when_no_busy_slot_and_rfid_disabled(self):
        # A ready slot holding filament of unknown type; no RFID field.
        ret, logs = self._convert(6, 4, Ace2Wire.message((9, bytes([0x08, 0x00, 0x10, 0x01]))))

        assert ret == self._ok(6, 4, {
            "status": "ready",
            "dryer_status": {"status": "stop", "target_temp": 0, "duration": 0,
                             "remain_time": 0},
            "temp": 0, "humidity": 0, "enable_rfid": 0, "fan_speed": 0,
            "feed_assist_count": 0, "cont_assist_time": 0.0,
            "slots": [ace2_status_slot(0, "ready", "ready"), ace2_status_slot(1),
                      ace2_status_slot(2), ace2_status_slot(3)]})
        assert logs == []

    def test_non_message_slot_and_dryer_entries_skipped(self):
        # Fields 9 and 2 arriving as varints are not slot or dryer messages.
        ret, logs = self._convert(6, 4, Ace2Wire.message((9, 5), (2, 5)))

        assert ret == self._ok(6, 4, {
            "status": "ready",
            "dryer_status": {"status": "stop", "target_temp": 0, "duration": 0,
                             "remain_time": 0},
            "temp": 0, "humidity": 0, "enable_rfid": 0, "fan_speed": 0,
            "feed_assist_count": 0, "cont_assist_time": 0.0,
            "slots": [ace2_status_slot(0), ace2_status_slot(1), ace2_status_slot(2),
                      ace2_status_slot(3)]})
        assert logs == []

    def test_empty_payload_short_circuits(self):
        ret, logs = self._convert(7, 3, b"")

        assert ret == {"id": 3, "_cmd": 7, "code": 0, "msg": "success", "result": {}}
        assert logs == []

    def test_decode_failure_is_logged_and_returns_default(self):
        logger = AceLogger()

        with capture_log("AFC_ACE2") as module_log:
            # Text instead of bytes: indexing yields str, which the varint
            # decoder cannot mask.
            ret = v2_response_to_v1(7, 5, "\x08\x05", logger)

        assert ret == {"id": 5, "_cmd": 7, "code": 0, "msg": "success", "result": {}}
        assert logger.messages == [
            ("debug", "ACE2 protobuf decode failure cmd=7: unsupported operand type(s) "
                      "for &: 'str' and 'int'")]
        assert module_log.messages == []

    def test_decode_failure_without_logger_uses_module_logger(self):
        ret, logs = self._convert(13, 5, "\x08")

        assert ret == {"id": 5, "_cmd": 13, "code": 0, "msg": "success", "result": {}}
        assert logs == [("debug", "ACE2 protobuf decode failure cmd=13: unsupported "
                                  "operand type(s) for &: 'str' and 'int'")]

    def test_discover_device(self):
        ret, logs = self._convert(0, 1, Ace2Wire.message((1, 11), (2, 22), (3, 33)))

        assert ret == self._ok(0, 1, {"uid1": 11, "uid2": 22, "uid3": 33})
        assert logs == []

    def test_get_info(self):
        ret, logs = self._convert(7, 1, Ace2Wire.message((1, "v1.1.31"), (2, "boot9")))

        assert ret == self._ok(7, 1, {"model": "ACE 2 Pro", "firmware": "v1.1.31",
                                      "boot_version": "boot9"})
        assert logs == []

    def test_get_info_surfaces_extra_fields(self):
        ret, logs = self._convert(7, 1, Ace2Wire.message((1, "v1"), (5, b"AB"), (3, 42)))

        assert ret == self._ok(7, 1, {"model": "ACE 2 Pro", "firmware": "v1",
                                      "boot_version": "", "field3": 42, "field5": b"AB"})
        assert list(ret["result"]) == ["model", "firmware", "boot_version", "field3", "field5"]
        assert logs == []

    def test_get_feed_info(self):
        # A varint field 1 is not a FeedInfo message and is skipped.
        payload = Ace2Wire.message((1, Ace2Wire.message((1, 100), (2, 200), (3, 300))),
                                   (1, 5), (4, 0))

        ret, logs = self._convert(76, 1, payload)

        assert ret == self._ok(76, 1, {
            "feed_info": [{"steps": 100, "length": 200, "decoder": 300}],
            "raw_fields": [1, 4]})
        assert logs == []

    def test_mfrc522_reg_read_masks_low_byte(self):
        ret, logs = self._convert(0x50, 1, Ace2Wire.message((1, 0x1FF)))

        assert ret == self._ok(0x50, 1, {"val": 0xFF})
        assert logs == []

    def test_filament_info_full(self):
        payload = Ace2Wire.message(
            (1, 2), (3, "SKU9"), (4, "PLA"), (5, Ace2Wire.message((1, 0x11223344))),
            (8, 175), (11, 330000), (6, Ace2Wire.message((1, 190), (2, 230))),
            (7, Ace2Wire.message((1, 55), (2, 65))))

        ret, logs = self._convert(13, 1, payload)

        assert ret == self._ok(13, 1, self._filament(
            index=2, sku="SKU9", type="PLA", color=[0x11, 0x22, 0x33],
            colors_rgba=[0x11223344], rfid=2,
            diameter=1.75, total_length=330000, extruder_temp={"min": 190, "max": 230},
            hotbed_temp={"min": 55, "max": 65},
            raw={1: 2, 3: "'SKU9'", 4: "'PLA'", 5: "hex:08c4e6888901", 6: "hex:08be0110e601",
                 7: "hex:08371041", 8: 175, 11: 330000}))
        assert logs == []

    def test_filament_info_every_colour_and_fields_9_and_10(self):
        # Field 5 repeats once per colour of a multi-colour spool.
        payload = Ace2Wire.message(
            (2, 0x0303), (3, "B:eSUN"), (4, "PLA Plus"),
            (5, Ace2Wire.message((1, 0xB87333FF))), (5, Ace2Wire.message((1, 0x50C878FF))),
            (9, 0x047B1F31), (10, (7 << 24) | 0xC92A81))

        result = self._convert(13, 1, payload)[0]["result"]

        assert result["colors_rgba"] == [0xB87333FF, 0x50C878FF]
        assert result["color"] == [0xB8, 0x73, 0x33]
        assert (result["length"], result["icon_type"]) == (0x047B1F31, 0x07C92A81)

    def test_filament_identify_no_type_no_color(self):
        # No type: not identified. A varint colour is skipped and an all-zero
        # temperature range reads as unset.
        payload = Ace2Wire.message((1, 0), (5, 9), (6, Ace2Wire.message((1, 0))))

        ret, logs = self._convert(68, 1, payload)

        assert ret == self._ok(68, 1, self._filament(raw={1: 0, 5: 9, 6: "hex:0800"}))
        assert logs == []

    def test_filament_info_temp_range_non_message_skipped(self):
        ret, logs = self._convert(13, 1, Ace2Wire.message((4, "PETG"), (6, 5)))

        assert ret == self._ok(13, 1, self._filament(type="PETG", rfid=2,
                                                     raw={4: "'PETG'", 6: 5}))
        assert logs == []

    def test_filament_info_temp_range_half_set_is_kept(self):
        # Only a nozzle minimum, only a bed maximum: either one keeps the range.
        payload = Ace2Wire.message((6, Ace2Wire.message((1, 190))),
                                   (7, Ace2Wire.message((2, 65))))

        ret, logs = self._convert(13, 1, payload)

        assert ret == self._ok(13, 1, self._filament(
            extruder_temp={"min": 190, "max": 0}, hotbed_temp={"min": 0, "max": 65},
            raw={6: "hex:08be01", 7: "hex:1041"}))
        assert logs == []

    def test_identify_reply_surfaces_tag_version(self):
        payload = Ace2Wire.message((1, 1), (2, 0x0102), (3, "SM0123ABCD"), (4, "PLA Basic"))

        ret, logs = self._convert(68, 5, payload)

        assert ret == self._ok(68, 5, self._filament(
            index=1, version=258, sku="SM0123ABCD", type="PLA Basic", rfid=2,
            raw={1: 1, 2: 258, 3: "'SM0123ABCD'", 4: "'PLA Basic'"}))
        assert logs == []

    def test_material_info_non_message_name_entry_skipped(self):
        ret, logs = self._convert(16, 1, Ace2Wire.message((1, 1), (2, 7)))

        assert ret == self._ok(16, 1, {"index": 1, "material_name": "", "status": 0,
                                       "raw": {1: 1, 2: 7}})
        assert logs == []

    def test_get_material_info_decode_extracts_name(self):
        # The name sits in a nested message: field 2 -> field 1.
        name = "S0395MB251230046650C3"

        ret, logs = self._convert(16, 5, Ace2Wire.message((1, 0),
                                                          (2, Ace2Wire.message((1, name)))))

        assert ret == self._ok(16, 5, {
            "index": 0, "material_name": name, "status": 0,
            "raw": {1: 0, 2: "hex:0a15" + name.encode("ascii").hex()}})
        assert logs == []

    def test_get_material_info_decode_with_status_and_slot(self):
        payload = Ace2Wire.message((1, 3), (2, Ace2Wire.message((1, "PETG"))), (3, 1))

        ret, logs = self._convert(16, 5, payload)

        assert ret == self._ok(16, 5, {"index": 3, "material_name": "PETG", "status": 1,
                                       "raw": {1: 3, 2: "hex:0a0450455447", 3: 1}})
        assert logs == []

    def test_get_material_info_first_name_entry_wins(self):
        payload = Ace2Wire.message((2, Ace2Wire.message((1, "AB"))),
                                   (2, Ace2Wire.message((1, "CD"))))

        ret, logs = self._convert(16, 5, payload)

        assert ret["result"]["material_name"] == "AB"
        assert ret["result"]["raw"] == {2: ["hex:0a024142", "hex:0a024344"]}
        assert logs == []

    def test_get_material_info_empty_name(self):
        ret, logs = self._convert(16, 5, bytes([0x08, 0x01]))

        assert ret == self._ok(16, 5, {"index": 1, "material_name": "", "status": 0,
                                       "raw": {1: 1}})
        assert logs == []

    def test_get_temp_decode_maps_all_channels_varint(self):
        payload = Ace2Wire.message((1, 21), (2, 22), (3, 23), (4, 24), (5, 25), (6, 40))

        ret, logs = self._convert(64, 3, payload)

        assert ret == self._ok(64, 3, {"box1_temp": 21, "box2_temp": 22, "ptc1_temp": 23,
                                       "ptc2_temp": 24, "env_temp": 25, "env_humidity": 40})
        assert logs == []

    def test_get_temp_decode_float_channels(self):
        payload = b"".join(Ace2Wire.fixed32(num, value) for num, value in (
            (1, 30.5), (2, 31.5), (3, 55.0), (4, 60.0), (5, 24.25), (6, 41.5)))

        ret, logs = self._convert(64, 1, payload)

        assert ret == self._ok(64, 1, {"box1_temp": 30.5, "box2_temp": 31.5, "ptc1_temp": 55.0,
                                       "ptc2_temp": 60.0, "env_temp": 24.25,
                                       "env_humidity": 41.5})
        assert logs == []

    def test_get_temp_missing_channels_default_zero(self):
        ret, logs = self._convert(64, 1, Ace2Wire.message((1, 27)))

        assert ret == self._ok(64, 1, {"box1_temp": 27, "box2_temp": 0.0, "ptc1_temp": 0.0,
                                       "ptc2_temp": 0.0, "env_temp": 0.0,
                                       "env_humidity": 0.0})
        assert logs == []

    def test_unmapped_opcode_surfaces_raw_fields(self):
        ret, logs = self._convert(20, 11, Ace2Wire.message((1, 0), (5, 99)))

        assert ret == self._ok(20, 11, {"raw_fields": {1: 0, 5: 99}})
        assert logs == []

    def test_non_error_opcode_does_not_extract_field1_as_error(self):
        # Outside the feed family field 1 is data, not a status code.
        ret, logs = self._convert(20, 11, Ace2Wire.message((1, 400)))

        assert ret == self._ok(20, 11, {"raw_fields": {1: 400}})
        assert logs == []

    @pytest.mark.parametrize("cmd", [8, 9, 10])
    def test_feed_family_opcode_still_extracts_error_code(self, cmd):
        ret, logs = self._convert(cmd, 11, bytes([0x08, 0x02]))

        assert ret == {"id": 11, "_cmd": cmd, "code": 2, "msg": "error_2",
                       "result": {"raw_fields": {1: 2}}}
        assert logs == []
        # A clean ack (field 1 = 0) is not an error.
        ok, ok_logs = self._convert(cmd, 11, bytes([0x08, 0x00]))
        assert ok == self._ok(cmd, 11, {"raw_fields": {1: 0}})
        assert ok_logs == []

    def test_feed_family_non_integer_field1_is_not_an_error(self):
        ret, logs = self._convert(8, 11, bytes([0x0A, 0x01, 0x02]))

        assert ret == self._ok(8, 11, {"raw_fields": {1: "hex:02"}})
        assert logs == []

    def test_unmapped_opcode_empty_payload_no_raw_fields(self):
        ret, logs = self._convert(20, 11, b"")

        assert ret == self._ok(20, 11, {})
        assert logs == []


class TestDecodeFrames:
    @staticmethod
    def _decode(buffer: bytearray, logger: Optional[AceLogger] = None
                ) -> Tuple[List[Dict[str, Any]], List[Tuple[str, str]]]:
        """
        :param buffer: received bytes, consumed in place
        :param logger: logger handed to decode_frames, None for the module's
        :return tuple: (the decoded responses, the "AFC_ACE2" log lines written)
        """
        with capture_log("AFC_ACE2") as log:
            results = decode_frames(buffer, logger)
        return results, log.messages

    @staticmethod
    def _temp(seq: int, box1: int) -> Dict[str, Any]:
        """
        :param seq: echoed sequence id
        :param box1: the only channel sent
        :return dict: the decoded GET_TEMP reply
        """
        return {"id": seq, "_cmd": 64, "code": 0, "msg": "success",
                "result": {"box1_temp": box1, "box2_temp": 0.0, "ptc1_temp": 0.0,
                           "ptc2_temp": 0.0, "env_temp": 0.0, "env_humidity": 0.0}}

    def test_short_buffer_returns_empty(self):
        # Nine bytes with no preamble: without the length guard the
        # no-preamble path would clear the buffer.
        buf = bytearray(b"\x11" * 9)

        assert self._decode(buf) == ([], [])
        assert buf == bytearray(b"\x11" * 9)

    def test_no_preamble_ending_in_ff_keeps_last_byte(self):
        # The trailing FF may be the first half of the next preamble.
        buf = bytearray(b"\x11" * 9 + b"\xff")

        assert self._decode(buf) == ([], [])
        assert buf == bytearray(b"\xff")

    def test_no_preamble_clears_buffer(self):
        buf = bytearray(b"\x11" * 10)

        assert self._decode(buf) == ([], [])
        assert buf == bytearray()

    def test_leading_garbage_before_preamble_is_dropped(self):
        buf = bytearray(b"\x00\x00" + Ace2Wire.reply(3, 64, bytes([0x08, 0x14])))

        assert self._decode(buf) == ([self._temp(3, 20)], [])
        assert buf == bytearray()

    def test_preamble_then_too_short_header_breaks(self):
        buf = bytearray(b"\x00" * 8 + b"\xff\xaa")

        assert self._decode(buf) == ([], [])
        assert buf == bytearray(b"\xff\xaa")

    def test_oversize_payload_len_resyncs(self):
        # A length byte of 101 cannot be a real frame: skip the preamble and
        # rescan, leaving eight bytes, too few for another frame.
        buf = bytearray(b"\xff\xaa" + bytes([0x80, 0x00, 0x00, 0x40, 101]) + b"\x00" * 3)

        assert self._decode(buf) == ([], [])
        assert buf == bytearray(bytes([0x80, 0x00, 0x00, 0x40, 101]) + b"\x00" * 3)

    def test_incomplete_frame_is_retained(self):
        # The header promises five payload bytes; three bytes follow it.
        partial = b"\xff\xaa" + bytes([0x80, 0x00, 0x00, 0x40, 0x05]) + b"\x00" * 3
        buf = bytearray(partial)

        assert self._decode(buf) == ([], [])
        assert buf == bytearray(partial)

    def test_bad_end_marker_resyncs(self):
        frame = bytearray(Ace2Wire.reply(3, 64, bytes([0x08, 0x14])))
        frame[-1] = 0x00
        good = Ace2Wire.reply(4, 64, bytes([0x08, 0x15]))
        buf = frame + bytearray(good)

        # The bad frame is skipped and the next frame still decodes.
        assert self._decode(buf) == ([self._temp(4, 21)], [])
        assert buf == bytearray()

    def test_crc_mismatch_is_dropped_and_logged(self):
        logger = AceLogger()
        # A complete frame hides in the bad frame's payload; only dropping the
        # whole bad frame (not resyncing past its preamble) keeps it hidden.
        inner = Ace2Wire.reply(9, 64, bytes([0x08, 0x16]))
        frame = bytearray(Ace2Wire.reply(3, 64, inner))
        frame[-3] ^= 0xFF
        buf = frame + bytearray(Ace2Wire.reply(4, 64, bytes([0x08, 0x15])))

        assert self._decode(buf, logger) == ([self._temp(4, 21)], [])
        assert logger.messages == [("debug", "ACE2 CRC mismatch, dropping frame")]
        assert buf == bytearray()

    def test_crc_mismatch_without_logger_uses_module_logger(self):
        frame = bytearray(Ace2Wire.reply(3, 64, bytes([0x08, 0x14])))
        frame[10] ^= 0xFF

        assert self._decode(frame) == ([], [("debug", "ACE2 CRC mismatch, dropping frame")])
        assert frame == bytearray()

    def test_request_frame_is_skipped(self):
        # A well-formed request (no response flag) is consumed, not returned.
        buf = bytearray(Ace2Wire.frame(3, 6) + Ace2Wire.reply(5, 64, bytes([0x08, 0x16])))

        assert self._decode(buf) == ([self._temp(5, 22)], [])
        assert buf == bytearray()

    def test_valid_response_frame_decoded(self):
        buf = bytearray(Ace2Wire.reply(7, 64, bytes([0x08, 0x15])))

        assert self._decode(buf) == ([self._temp(7, 21)], [])
        assert buf == bytearray()

    def test_two_frames_decoded_in_order(self):
        buf = bytearray(Ace2Wire.reply(1, 64, bytes([0x08, 0x0A]))
                        + Ace2Wire.reply(0x0102, 64, bytes([0x08, 0x14])))

        assert self._decode(buf) == ([self._temp(1, 10), self._temp(258, 20)], [])
        assert buf == bytearray()


class TestAce2ScanCandidates:
    def test_resolves_real_paths_in_sorted_glob_order(self, monkeypatch):
        # glob order is deliberately not sorted, to prove the sorted() wrapper
        # (not glob's own order) decides the result order.
        monkeypatch.setattr(afc_ace2_module.glob, "glob",
                            lambda pattern: ["/dev/by-id/2", "/dev/by-id/1"])
        monkeypatch.setattr(afc_ace2_module.os.path, "realpath",
                            lambda p: p.replace("by-id", "real"))

        assert _ace2_scan_candidates() == ["/dev/real/1", "/dev/real/2"]

    def test_realpath_failure_falls_back_to_raw_path(self, monkeypatch):
        monkeypatch.setattr(afc_ace2_module.glob, "glob", lambda pattern: ["/dev/by-id/0"])

        def boom(path: str) -> str:
            """
            :param path: the candidate path
            :return str: never; always raises
            """
            error_str = "no such path"
            raise OSError(error_str)

        monkeypatch.setattr(afc_ace2_module.os.path, "realpath", boom)

        assert _ace2_scan_candidates() == ["/dev/by-id/0"]

    def test_no_devices_returns_empty_list(self, monkeypatch):
        monkeypatch.setattr(afc_ace2_module.glob, "glob", lambda pattern: [])

        assert _ace2_scan_candidates() == []


class TestAce2TopologyKey:
    def test_matching_bypath_zero_pads_digit_runs(self, monkeypatch):
        monkeypatch.setattr(
            afc_ace2_module.glob, "glob",
            lambda pattern: ["/dev/serial/by-path/a1b22c333"])
        monkeypatch.setattr(afc_ace2_module.os.path, "realpath",
                            lambda p: "/dev/ttyACM5")

        # "1", "22" and "333" each zero-pad out to 6 digits.
        assert _ace2_topology_key("/dev/ttyACM5") == "a000001b000022c000333"

    def test_no_match_falls_back_to_zero_padded_real_tty(self, monkeypatch):
        monkeypatch.setattr(
            afc_ace2_module.glob, "glob",
            lambda pattern: ["/dev/serial/by-path/other"])
        monkeypatch.setattr(afc_ace2_module.os.path, "realpath", lambda p: "/dev/ttyACM9")

        # No by-path entry resolves to the real tty, so bypath stays empty and
        # the ternary falls back to the (zero-padded) real_tty argument.
        assert _ace2_topology_key("/dev/ttyACM7") == "/dev/ttyACM000007"

    def test_glob_exception_falls_back_to_zero_padded_real_tty(self, monkeypatch):
        def boom(pattern: str) -> List[str]:
            """
            :param pattern: the glob pattern
            :return list: never; always raises
            """
            error_str = "no /dev/serial/by-path"
            raise OSError(error_str)

        monkeypatch.setattr(afc_ace2_module.glob, "glob", boom)

        assert _ace2_topology_key("/dev/ttyACM7") == "/dev/ttyACM000007"

    def test_realpath_exception_on_one_entry_is_suppressed(self, monkeypatch):
        # The first by-path entry's realpath blows up; contextlib.suppress
        # swallows it and the loop still finds the second, matching entry.
        monkeypatch.setattr(
            afc_ace2_module.glob, "glob",
            lambda pattern: ["/dev/serial/by-path/bad", "/dev/serial/by-path/a1b22c333"])

        def realpath(path: str) -> str:
            """
            :param path: the by-path entry
            :return str: the resolved tty, or raises for the first entry
            """
            if path.endswith("bad"):
                error_str = "unreadable symlink"
                raise OSError(error_str)
            return "/dev/ttyACM5"

        monkeypatch.setattr(afc_ace2_module.os.path, "realpath", realpath)

        assert _ace2_topology_key("/dev/ttyACM5") == "a000001b000022c000333"


class TestAce2ExtractUid:
    UID = (2403054933, 129011976, 892745291)

    @classmethod
    def _discover_reply(cls, uid: Tuple[int, int, int] = UID) -> bytes:
        """
        :param uid: the unit's STM32 UID words
        :return bytes: the discover_device response frame carrying it
        """
        return Ace2Wire.reply(0, 0, Ace2Wire.message((1, uid[0]), (2, uid[1]), (3, uid[2])))

    def test_extract_uid_whole_frame(self):
        assert _ace2_extract_uid(bytearray(self._discover_reply())) == self.UID

    def test_extract_uid_tolerates_garbage_prefix(self):
        buf = bytearray(b"\x00\x11" + self._discover_reply((1, 2, 3)))

        assert _ace2_extract_uid(buf) == (1, 2, 3)

    def test_extract_uid_truncated_none(self):
        # No preamble yet, then a header cut short.
        assert _ace2_extract_uid(bytearray(b"\x00\x01")) is None
        assert _ace2_extract_uid(bytearray(self._discover_reply()[:6])) is None

    def test_extract_uid_incomplete_frame_none(self):
        # Header complete, end marker not yet arrived.
        assert _ace2_extract_uid(bytearray(self._discover_reply()[:-1])) is None

    def test_extract_uid_ignores_request_frame(self):
        frame = Ace2Wire.frame(0, 0, Ace2Wire.message((1, 9), (2, 9), (3, 9)))

        assert _ace2_extract_uid(bytearray(frame)) is None

    def test_extract_uid_ignores_other_opcode_reply(self):
        # A get_info reply is a response, but not the discover answer.
        frame = Ace2Wire.reply(0, 7, Ace2Wire.message((1, 9), (2, 9), (3, 9)))

        assert _ace2_extract_uid(bytearray(frame)) is None

    def test_extract_uid_missing_words_read_zero(self):
        frame = Ace2Wire.reply(0, 0, Ace2Wire.message((1, 5)))

        assert _ace2_extract_uid(bytearray(frame)) == (5, 0, 0)

    def test_extract_uid_unreadable_word_none(self):
        # A first word that is not a number cannot be a UID.
        frame = Ace2Wire.reply(0, 0, Ace2Wire.message((1, b"ab")))

        assert _ace2_extract_uid(bytearray(frame)) is None

    def test_extract_uid_field1_none_returns_none(self, monkeypatch):
        # _fval's own default (0) keeps field 1 from ever decoding to None in
        # practice; this proves the defensive "u1 is None" guard still returns
        # None on its own if that ever changed.
        monkeypatch.setattr(
            afc_ace2_module, "_fval",
            lambda fields, num, default=0: None if num == 1 else default)

        assert _ace2_extract_uid(bytearray(self._discover_reply())) is None


class TestProbeAce2Uid:
    class FakeSerialModule:
        """pyserial module stand-in for sys.modules['serial']: Serial(...)
        returns the given port, or raises open_error instead."""

        def __init__(self, serial: Optional[FakeSerial] = None,
                    open_error: Optional[BaseException] = None) -> None:
            """
            :param serial: the port object Serial() returns
            :param open_error: raised by Serial() instead, when set
            """
            self.serial = serial if serial is not None else FakeSerial()
            self.open_error = open_error
            self.opened: List[Tuple[str, int]] = []

        def Serial(self, port: str, baudrate: int, timeout: float,
                  write_timeout: float) -> FakeSerial:
            """
            :param port: tty path
            :param baudrate: baud rate
            :param timeout: read timeout
            :param write_timeout: write timeout
            :return FakeSerial: the opened port
            """
            self.opened.append((port, baudrate))
            if self.open_error is not None:
                raise self.open_error
            return self.serial

    class ChunkedSerial(FakeSerial):
        """A FakeSerial whose read() hands out one scripted chunk per call."""

        def __init__(self, chunks: List[bytes]) -> None:
            """
            :param chunks: bytes returned by successive read() calls
            """
            super().__init__()
            self._chunks = list(chunks)

        def read(self, size: int = 1) -> bytes:
            """
            :param size: unused; scripted chunks ignore it
            :return bytes: the next scripted chunk, b"" once exhausted
            """
            return self._chunks.pop(0) if self._chunks else b""

    class PreloadedSerial(FakeSerial):
        """A FakeSerial whose reset_input_buffer() leaves a pre-loaded .rx
        alone, as a real port's would if the reply already arrived."""

        def reset_input_buffer(self) -> None:
            """No-op: keeps .rx intact instead of clearing it."""

    class FlakySerial(FakeSerial):
        """A FakeSerial whose reset_input_buffer() and close() both raise."""

        def reset_input_buffer(self) -> None:
            """Never succeeds."""
            error_str = "reset failed"
            raise OSError(error_str)

        def close(self) -> None:
            """Never succeeds."""
            error_str = "close failed"
            raise OSError(error_str)

    class Clock:
        """Stands in for the module's time: time() reads .now, sleep() moves it."""

        def __init__(self, start: float = 1000.0) -> None:
            """
            :param start: initial clock value
            """
            self.now = start
            self.sleeps: List[float] = []

        def time(self) -> float:
            """
            :return float: the clock
            """
            return self.now

        def sleep(self, seconds: float) -> None:
            """
            :param seconds: how far to move the clock
            """
            self.sleeps.append(seconds)
            self.now += seconds

    @staticmethod
    def _discover_reply(uid: Tuple[int, int, int] = (11, 22, 33)) -> bytes:
        """
        :param uid: the unit's STM32 UID words
        :return bytes: the discover_device response frame carrying it
        """
        return Ace2Wire.reply(0, Ace2Wire.DISCOVER_DEVICE,
                              Ace2Wire.message((1, uid[0]), (2, uid[1]), (3, uid[2])))

    def test_pyserial_not_installed_returns_none(self, monkeypatch):
        monkeypatch.setitem(sys.modules, "serial", None)

        assert probe_ace2_uid("/dev/ttyACM0", 230400) is None

    def test_open_failure_returns_none(self, monkeypatch):
        module = self.FakeSerialModule(open_error=OSError("port busy"))
        monkeypatch.setitem(sys.modules, "serial", module)

        assert probe_ace2_uid("/dev/ttyACM0", 230400) is None

        # Serial() was reached (and raised) before any ser.close() could run.
        assert module.opened == [("/dev/ttyACM0", 230400)]

    def test_success_on_first_chunk_writes_discover_and_closes(self, monkeypatch):
        # PreloadedSerial: probe_ace2_uid resets the input buffer right after
        # opening, which would wipe a plain FakeSerial's pre-loaded .rx.
        serial = self.PreloadedSerial()
        serial.rx += self._discover_reply()
        module = self.FakeSerialModule(serial=serial)
        monkeypatch.setitem(sys.modules, "serial", module)

        assert probe_ace2_uid("/dev/ttyACM0", 230400) == (11, 22, 33)

        assert serial.frames == [Ace2Wire.frame(0, Ace2Wire.DISCOVER_DEVICE)]
        assert serial.closed is True

    def test_partial_frame_then_completion_returns_uid(self, monkeypatch):
        reply = self._discover_reply((5, 6, 7))
        serial = self.ChunkedSerial([reply[:6], reply[6:]])
        module = self.FakeSerialModule(serial=serial)
        monkeypatch.setitem(sys.modules, "serial", module)

        assert probe_ace2_uid("/dev/ttyACM0", 230400) == (5, 6, 7)

    def test_no_data_times_out_and_returns_none(self, monkeypatch):
        clock = self.Clock()
        monkeypatch.setattr(afc_ace2_module, "time", clock)
        serial = FakeSerial()
        module = self.FakeSerialModule(serial=serial)
        monkeypatch.setitem(sys.modules, "serial", module)

        assert probe_ace2_uid("/dev/ttyACM0", 230400, timeout=0.05) is None

        # Three empty reads sleep 0.02s each before the clock passes deadline.
        assert clock.sleeps == [0.02, 0.02, 0.02]
        assert serial.closed is True

    def test_reset_and_close_exceptions_are_suppressed(self, monkeypatch):
        serial = self.FlakySerial()
        serial.rx += self._discover_reply((9, 8, 7))
        module = self.FakeSerialModule(serial=serial)
        monkeypatch.setitem(sys.modules, "serial", module)

        assert probe_ace2_uid("/dev/ttyACM0", 230400) == (9, 8, 7)


class TestResolveAce2Port:
    class Clock:
        """Stands in for the module's time: time() reads .now, sleep() moves it."""

        def __init__(self) -> None:
            """Start at 1000s with no sleeps."""
            self.now = 1000.0
            self.sleeps: List[float] = []

        def time(self) -> float:
            """
            :return float: the clock
            """
            return self.now

        def sleep(self, seconds: float) -> None:
            """
            :param seconds: how far to move the clock
            """
            self.sleeps.append(seconds)
            self.now += seconds

    class Bus:
        """The CH34x devices on USB: which ports exist when, and their UIDs."""

        def __init__(self, clock: "TestResolveAce2Port.Clock",
                     uid_by_port: Dict[str, Optional[Tuple[int, int, int]]],
                     topology: Optional[Dict[str, str]] = None,
                     appear_at: Optional[Dict[str, float]] = None) -> None:
            """
            :param clock: the patched clock
            :param uid_by_port: each port's discover UID, None for a non-ACE 2 device
            :param topology: each port's USB-topology sort key, the port name if absent
            :param appear_at: clock time a port enumerates at, present from the start if absent
            """
            self.clock = clock
            self.uid_by_port = uid_by_port
            self.topology = topology or {}
            self.appear_at = appear_at or {}
            self.probes: List[Tuple[str, int]] = []

        def scan(self) -> List[str]:
            """
            :return list: the ports enumerated now
            """
            return [port for port in self.uid_by_port
                    if self.appear_at.get(port, 0.0) <= self.clock.now]

        def probe(self, port: str, baud: int,
                  timeout: float = 1.5) -> Optional[Tuple[int, int, int]]:
            """
            :param port: port probed
            :param baud: baud rate
            :param timeout: probe timeout
            :return Optional[tuple]: the port's UID
            """
            self.probes.append((port, baud))
            return self.uid_by_port[port]

        def key(self, port: str) -> str:
            """
            :param port: port path
            :return str: its topology sort key
            """
            return self.topology.get(port, port)

    @pytest.fixture(autouse=True)
    def _isolated(self) -> Iterator[None]:
        """
        Start and end each test with no port claimed by another unit.

        :return Iterator[None]: the test's run
        """
        reset_ace_globals()
        yield
        reset_ace_globals()

    def _bus(self, monkeypatch: pytest.MonkeyPatch,
             uid_by_port: Dict[str, Optional[Tuple[int, int, int]]],
             **kwargs: Any) -> "TestResolveAce2Port.Bus":
        """
        Patch the CH34x scan, the discover probe, the topology key and the clock.

        :param monkeypatch: pytest's monkeypatch
        :param uid_by_port: each port's UID, None for a device that is not an ACE 2
        :param kwargs: Bus keywords (topology, appear_at)
        :return Bus: the bus, recording each probe
        """
        bus = self.Bus(self.Clock(), uid_by_port, **kwargs)
        monkeypatch.setattr(afc_ace2_module, "_ace2_scan_candidates", bus.scan)
        monkeypatch.setattr(afc_ace2_module, "probe_ace2_uid", bus.probe)
        monkeypatch.setattr(afc_ace2_module, "_ace2_topology_key", bus.key)
        monkeypatch.setattr(afc_ace2_module, "time", bus.clock)
        return bus

    def test_resolve_by_topology_cable_order(self, monkeypatch):
        bus = self._bus(monkeypatch, {"/dev/ttyACM9": (11, 0, 0), "/dev/ttyACM2": (22, 0, 0)},
                        topology={"/dev/ttyACM2": "usb-0:2.2", "/dev/ttyACM9": "usb-0:2.4"})

        # ace_index counts in cable (topology) order, not by tty number.
        assert resolve_ace2_port(1, 230400, settle=0.0) == "/dev/ttyACM2"
        assert resolve_ace2_port(2, 230400, settle=0.0) == "/dev/ttyACM9"
        assert resolve_ace2_port(3, 230400, settle=0.0) is None
        assert resolve_ace2_port(0, 230400, settle=0.0) is None
        # Each call probes each unit once and waits out the 0.5s minimum window.
        assert bus.probes == [("/dev/ttyACM9", 230400), ("/dev/ttyACM2", 230400)] * 4
        assert bus.clock.sleeps == [0.5] * 4

    def test_resolve_by_ace_uid_pin(self, monkeypatch):
        bus = self._bus(monkeypatch, {"/dev/ttyACM2": (11, 0, 0), "/dev/ttyACM9": (22, 33, 44)})

        # The pinned UID binds as soon as it answers, whatever its order.
        assert resolve_ace2_port(1, 230400, ace_uid=(22, 33, 44), settle=0.0) == "/dev/ttyACM9"
        assert bus.clock.sleeps == []
        assert resolve_ace2_port(1, 230400, ace_uid=(1, 2, 3), settle=0.0) is None
        assert bus.clock.sleeps == [0.5]

    def test_resolve_skips_claimed_but_keeps_its_topology_slot(self, monkeypatch):
        bus = self._bus(monkeypatch, {"/dev/ttyACM2": (11, 0, 0), "/dev/ttyACM9": (22, 0, 0)},
                        topology={"/dev/ttyACM2": "a", "/dev/ttyACM9": "b"})
        afc_ace2_module._ACE_CLAIMED_PORTS.add("/dev/ttyACM2")

        # The claimed port is never re-probed, but it still holds position 1
        # by topology, so the free unit stays at its real index 2 -- not
        # reassigned to index 1 just because the other unit is unavailable.
        assert resolve_ace2_port(2, 230400, settle=0.0) == "/dev/ttyACM9"
        assert bus.probes == [("/dev/ttyACM9", 230400)]

    def test_resolve_to_a_claimed_slot_returns_none(self, monkeypatch):
        """Asking for the index that maps to an already-claimed port must not
        hand back a port another unit's connection already has open."""
        bus = self._bus(monkeypatch, {"/dev/ttyACM2": (11, 0, 0), "/dev/ttyACM9": (22, 0, 0)},
                        topology={"/dev/ttyACM2": "a", "/dev/ttyACM9": "b"})
        afc_ace2_module._ACE_CLAIMED_PORTS.add("/dev/ttyACM2")

        assert resolve_ace2_port(1, 230400, settle=0.0) is None
        assert bus.probes == [("/dev/ttyACM9", 230400)]

    def test_resolve_ignores_non_ace2(self, monkeypatch):
        bus = self._bus(monkeypatch, {"/dev/ttyACM0": None, "/dev/ttyACM3": (7, 0, 0)},
                        topology={"/dev/ttyACM3": "a"})

        assert resolve_ace2_port(1, 230400, settle=0.0) == "/dev/ttyACM3"
        # A port that did not answer is probed again on the next pass.
        assert bus.probes == [("/dev/ttyACM0", 230400), ("/dev/ttyACM3", 230400),
                              ("/dev/ttyACM0", 230400)]

    def test_no_unit_found_returns_none(self, monkeypatch):
        self._bus(monkeypatch, {"/dev/ttyACM0": None})

        assert resolve_ace2_port(1, 230400, settle=0.0) is None

    def test_settle_window_rescans_for_late_units(self, monkeypatch):
        # The second unit enumerates 2s in, as after a watchdog reset.
        bus = self._bus(monkeypatch, {"/dev/ttyACM0": (1, 0, 0), "/dev/ttyACM1": (2, 0, 0)},
                        appear_at={"/dev/ttyACM1": 1002.0})

        assert resolve_ace2_port(2, 115200, settle=6.0) == "/dev/ttyACM1"
        # Passes every 0.5s until the window ends at 1006s; each unit probed once.
        assert bus.clock.sleeps == [0.5] * 12
        assert bus.probes == [("/dev/ttyACM0", 115200), ("/dev/ttyACM1", 115200)]

    def test_logs_each_discovered_unit(self, monkeypatch):
        self._bus(monkeypatch, {"/dev/ttyACM2": (11, 0, 0), "/dev/ttyACM0": None,
                                "/dev/ttyACM9": (22, 33, 44)})
        logger = AceLogger()

        assert resolve_ace2_port(1, 230400, settle=0.0, logger=logger) == "/dev/ttyACM2"
        assert logger.messages == [
            ("info", "ACE2 autodetect: /dev/ttyACM2 -> uid (11, 0, 0)"),
            ("info", "ACE2 autodetect: /dev/ttyACM9 -> uid (22, 33, 44)")]


class TestACE2ConnectionResolveConnectPort:
    def test_not_auto_returns_configured_port(self):
        # ace2_link's default serial_port ("/dev/ttyACM0") is not "auto".
        printer, conn = ace2_link()

        assert conn._resolve_connect_port() == "/dev/ttyACM0"

    def test_auto_no_cached_port_resolves_fresh_with_default_logger(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = None
        conn._ace_index = 3
        conn._ace_uid = None
        calls = []

        def fake_resolve(ace_index, baud_rate, ace_uid=None, logger=None):
            """
            :param ace_index: unit index passed through
            :param baud_rate: baud rate passed through
            :param ace_uid: UID pin passed through
            :param logger: logger passed through
            :return str: a fixed resolved port
            """
            calls.append((ace_index, baud_rate, ace_uid, logger))
            return "/dev/ttyACM7"

        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port", fake_resolve)

        assert conn._resolve_connect_port() == "/dev/ttyACM7"
        # No logger given, so the connection's own logger is passed through.
        assert calls == [(3, conn._baud_rate, None, conn._logger)]

    def test_logger_argument_overrides_connection_logger(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = None
        calls = []
        given_logger = AceLogger()

        def fake_resolve(ace_index, baud_rate, ace_uid=None, logger=None):
            """
            :param ace_index: unit index, unused here
            :param baud_rate: baud rate, unused here
            :param ace_uid: UID pin, unused here
            :param logger: logger passed through
            :return str: a fixed resolved port
            """
            calls.append(logger)
            return "/dev/ttyACM7"

        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port", fake_resolve)

        assert conn._resolve_connect_port(logger=given_logger) == "/dev/ttyACM7"
        assert calls == [given_logger]
        assert given_logger is not conn._logger

    def test_auto_resolve_fails_raises_without_uid_in_message(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = None
        conn._ace_index = 2
        conn._ace_uid = None
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port", lambda *a, **k: None)

        with pytest.raises(ACESerialError) as excinfo:
            conn._resolve_connect_port()

        assert str(excinfo.value) == (
            "ACE2 autodetect: no unit found for ace_index 2 (serial_port: auto). "
            "Is it plugged in / powered?")

    def test_auto_resolve_fails_with_uid_in_message(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = None
        conn._ace_index = 4
        conn._ace_uid = (1, 2, 3)
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port", lambda *a, **k: None)

        with pytest.raises(ACESerialError) as excinfo:
            conn._resolve_connect_port()

        assert str(excinfo.value) == (
            "ACE2 autodetect: no unit found for ace_index 4 / ace_uid (1, 2, 3) "
            "(serial_port: auto). Is it plugged in / powered?")

    def test_auto_resolve_succeeds_returns_port(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = None
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port",
                            lambda *a, **k: "/dev/ttyACM8")

        assert conn._resolve_connect_port() == "/dev/ttyACM8"
        # Binding happens later from the discover_device handshake once
        # connected (see TestACE2ConnectionPreInfoHandshake), not here.
        assert conn._bound_uid is None

    def test_cached_port_probe_exception_falls_through_to_resolve(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = "/dev/ttyACM2"
        monkeypatch.setattr(afc_ace2_module, "_ace2_scan_candidates",
                            lambda: ["/dev/ttyACM2"])
        conn._ace_uid = None

        def boom(port, baud):
            """
            :param port: probed port, unused here
            :param baud: baud rate, unused here
            :return None: never; always raises
            """
            error_str = "probe failed"
            raise OSError(error_str)

        monkeypatch.setattr(afc_ace2_module, "probe_ace2_uid", boom)
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port",
                            lambda *a, **k: "/dev/ttyACM9")

        assert conn._resolve_connect_port() == "/dev/ttyACM9"

    def test_cached_port_probe_returns_none_falls_through_to_resolve(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = "/dev/ttyACM2"
        monkeypatch.setattr(afc_ace2_module, "_ace2_scan_candidates",
                            lambda: ["/dev/ttyACM2"])
        conn._ace_uid = None
        monkeypatch.setattr(afc_ace2_module, "probe_ace2_uid", lambda port, baud: None)
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port",
                            lambda *a, **k: "/dev/ttyACM9")

        assert conn._resolve_connect_port() == "/dev/ttyACM9"

    def test_cached_port_with_bound_uid_and_no_pin_reuses_cached_port(self, monkeypatch):
        """With no ace_uid configured, the cache hit needs a uid bound from a
        previous successful connect (_bound_uid) to trust against -- simulated
        here directly, since it's normally set from the discover_device
        handshake reply once connected (see TestACE2ConnectionPreInfoHandshake)."""
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = "/dev/ttyACM2"
        monkeypatch.setattr(afc_ace2_module, "_ace2_scan_candidates",
                            lambda: ["/dev/ttyACM2"])
        conn._ace_uid = None
        conn._bound_uid = (1, 2, 3)
        monkeypatch.setattr(afc_ace2_module, "probe_ace2_uid", lambda port, baud: (1, 2, 3))
        resolve_calls = []
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port",
                            lambda *a, **k: resolve_calls.append(1))

        assert conn._resolve_connect_port() == "/dev/ttyACM2"
        # The cheap cache hit short-circuits before the full scan ever runs.
        assert resolve_calls == []
        assert conn._bound_uid == (1, 2, 3)

    def test_cached_port_with_no_pin_and_no_bound_uid_falls_through_to_resolve(self, monkeypatch):
        """Nothing to validate the cached port against yet (no ace_uid, no
        prior bind), so even a successful probe must not short-circuit the
        full scan."""
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = "/dev/ttyACM2"
        monkeypatch.setattr(afc_ace2_module, "_ace2_scan_candidates",
                            lambda: ["/dev/ttyACM2"])
        conn._ace_uid = None
        assert conn._bound_uid is None
        monkeypatch.setattr(afc_ace2_module, "probe_ace2_uid", lambda port, baud: (1, 2, 3))
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port",
                            lambda *a, **k: "/dev/ttyACM9")

        assert conn._resolve_connect_port() == "/dev/ttyACM9"

    def test_cached_port_uid_matches_pin_reuses_cached_port(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = "/dev/ttyACM2"
        monkeypatch.setattr(afc_ace2_module, "_ace2_scan_candidates",
                            lambda: ["/dev/ttyACM2"])
        conn._ace_uid = (1, 2, 3)
        monkeypatch.setattr(afc_ace2_module, "probe_ace2_uid", lambda port, baud: (1, 2, 3))
        resolve_calls = []
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port",
                            lambda *a, **k: resolve_calls.append(1))

        assert conn._resolve_connect_port() == "/dev/ttyACM2"
        assert resolve_calls == []
        assert conn._bound_uid == (1, 2, 3)

    def test_cached_port_uid_mismatch_falls_through_to_resolve(self, monkeypatch):
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = "/dev/ttyACM2"
        monkeypatch.setattr(afc_ace2_module, "_ace2_scan_candidates",
                            lambda: ["/dev/ttyACM2"])
        conn._ace_uid = (9, 9, 9)
        monkeypatch.setattr(afc_ace2_module, "probe_ace2_uid", lambda port, baud: (1, 2, 3))
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port",
                            lambda *a, **k: "/dev/ttyACM9")

        assert conn._resolve_connect_port() == "/dev/ttyACM9"

    def test_cached_port_no_longer_an_ace2_is_not_probed(self, monkeypatch):
        """The unit is gone and its ttyACM number now belongs to another USB
        serial device (a BoxTurtle, say): the retry must not open it and send
        it V2 frames, even with a pinned uid."""
        printer, conn = ace2_link()
        conn._auto = True
        conn._resolved_port = "/dev/ttyACM2"
        conn._ace_uid = (1, 2, 3)
        monkeypatch.setattr(afc_ace2_module, "_ace2_scan_candidates", lambda: [])
        probes = []
        monkeypatch.setattr(afc_ace2_module, "probe_ace2_uid",
                            lambda port, baud: probes.append(port) or (1, 2, 3))
        monkeypatch.setattr(afc_ace2_module, "resolve_ace2_port",
                            lambda *a, **k: None)

        with pytest.raises(ACESerialError):
            conn._resolve_connect_port()
        assert probes == []


class TestACE2ConnectionPreInfoHandshake:
    def test_sends_discover_device(self):
        printer, conn = ace2_link()
        ace2_link_answers(conn, _cmd=0, code=0, msg="success",
                          result={"uid1": 1, "uid2": 2, "uid3": 3})

        conn._pre_info_handshake()

        assert conn._serial.frames == [Ace2Wire.frame(0, Ace2Wire.DISCOVER_DEVICE)]
        assert conn._pending == {}
        assert conn._timeout_timestamps == []
        assert printer.logger.messages == [("debug", "ACE2 TX: id=0 discover_device {}")]
        # The discover reply's uid is bound for later cache-hit checks in
        # _resolve_connect_port, at no extra serial-open cost.
        assert conn._bound_uid == (1, 2, 3)

    def test_exception_is_swallowed_and_logged(self):
        # The unit never answers: the discover times out after its 3s, and
        # that is logged rather than raised.
        printer, conn = ace2_link()

        conn._pre_info_handshake()

        assert printer.reactor.now == 103.0
        assert conn._timeout_timestamps == [103.0]
        assert printer.logger.messages == [
            ("debug", "ACE2 TX: id=0 discover_device {}"),
            ("debug", "ACE2 discover_device failed (non-fatal): ACE2 command "
                      "'discover_device' (id=0) timed out after 3.0s")]
        assert conn._bound_uid is None

    def test_reply_missing_a_uid_field_does_not_bind(self):
        """Covers the all-present guard: a reply with only some of
        uid1/uid2/uid3 must not bind a partial uid."""
        printer, conn = ace2_link()
        ace2_link_answers(conn, _cmd=0, code=0, msg="success",
                          result={"uid1": 1, "uid2": 2})

        conn._pre_info_handshake()

        assert conn._bound_uid is None

    def test_non_dict_reply_does_not_bind(self, monkeypatch):
        """Covers the isinstance guard: some other command's decode shape
        (not a dict) must not be treated as a uid-bearing reply."""
        printer, conn = ace2_link()
        monkeypatch.setattr(conn, "send_command", lambda *a, **k: None)

        conn._pre_info_handshake()

        assert conn._bound_uid is None


class TestACE2ConnectionPollExtras:
    def test_polls_temp_and_sensor_state(self):
        """Both routine polls are sent quiet=True, so they must not spam a
        TX debug line every heartbeat (GH report: ACE continuously logs to
        AFC.log)."""
        printer, conn = ace2_link(next_id=4)

        conn._poll_extras()

        assert conn._serial.frames == [Ace2Wire.frame(4, Ace2Wire.GET_TEMP),
                                       Ace2Wire.frame(5, Ace2Wire.GET_SENSOR_STATE)]
        assert list(conn._async_ids) == [4, 5]
        assert conn._quiet_async_ids == {4, 5}
        assert printer.logger.messages == []


class TestACE2ConnectionSendCommand:
    def test_not_connected_flag_raises(self):
        printer, conn = ace2_link()
        conn._connected = False

        with pytest.raises(ACESerialError) as excinfo:
            conn.send_command("get_status")

        assert str(excinfo.value) == "ACE2 not connected"
        # Refused before taking a request id.
        assert conn._next_request_id == 0
        assert conn._serial.frames == []
        assert printer.logger.messages == []

    def test_serial_none_raises(self):
        printer, conn = ace2_link()
        conn._serial = None

        with pytest.raises(ACESerialError) as excinfo:
            conn.send_command("get_status")

        assert str(excinfo.value) == "ACE2 not connected"
        assert conn._next_request_id == 0
        assert conn._pending == {}
        assert printer.logger.messages == []

    def test_encode_failure_raises_serial_error(self):
        printer, conn = ace2_link()

        # A 200-character name overflows the 100-byte frame payload.
        with pytest.raises(ACESerialError) as excinfo:
            conn.send_command("set_material_name", {"index": 0, "name": "x" * 200})

        assert str(excinfo.value) == ("ACE2 encode failed for 'set_material_name': "
                                      "V2 payload exceeds 100 bytes for opcode 18")
        assert conn._next_request_id == 1
        assert conn._serial.frames == []
        assert conn._pending == {}
        assert conn._pending_cmd == {}
        assert printer.logger.messages == []

    def test_write_failure_reconnects_and_raises(self):
        serial = FakeSerial(write_error=OSError("cable"))
        printer, conn = ace2_link(serial=serial, reconnect_enabled=True)

        with pytest.raises(ACESerialError) as excinfo:
            conn.send_command("get_status")

        assert str(excinfo.value) == "ACE2 write failed: cable"
        assert conn._timeout_timestamps == [100.0]
        # Reconnected at once: the port is closed and a retry timer is due in 5s.
        assert conn.connected is False
        assert conn._serial is None
        assert serial.closed is True
        assert conn._reconnect_backoff == 7.5
        assert [timer.waketime for timer in printer.reactor.timers] == [105.0]
        assert printer.logger.messages == [
            ("info", "ACE serial disconnected"),
            ("info", "ACE scheduling reconnect in 5s (next backoff: 8s)")]

    def test_write_failure_pops_only_its_own_pending(self):
        printer, conn = ace2_link(serial=FakeSerial(write_error=OSError("cable")))
        other = printer.reactor.completion()
        conn._pending[9] = other
        conn._pending_cmd[9] = Ace2Wire.GET_TEMP

        with pytest.raises(ACESerialError) as excinfo:
            conn.send_command("get_status")

        assert str(excinfo.value) == "ACE2 write failed: cable"
        # Another request in flight keeps its entries.
        assert conn._pending == {9: other}
        assert conn._pending_cmd == {9: Ace2Wire.GET_TEMP}
        assert conn._timeout_timestamps == [100.0]
        assert conn.connected is True
        assert printer.logger.messages == []

    def test_timeout_raises_and_tracks(self):
        printer, conn = ace2_link(next_id=5)

        with pytest.raises(ACETimeoutError) as excinfo:
            conn.send_command("get_status", timeout=2.5)

        assert str(excinfo.value) == "ACE2 command 'get_status' (id=5) timed out after 2.5s"
        assert printer.reactor.now == 102.5
        assert conn._timeout_timestamps == [102.5]
        assert conn._pending == {}
        assert conn._pending_cmd == {}
        assert conn._serial.frames == [Ace2Wire.frame(5, Ace2Wire.GET_STATUS)]
        assert printer.logger.messages == [("debug", "ACE2 TX: id=5 get_status {}")]

    def test_success_returns_result_and_logs_tx(self):
        printer, conn = ace2_link(next_id=5)
        ace2_link_answers(conn, _cmd=6, code=0, msg="success", result={"status": "ready"})

        assert conn.send_command("get_status") == {"status": "ready"}

        assert conn._next_request_id == 6
        assert conn._pending == {}
        assert conn._pending_cmd == {}
        assert conn._timeout_timestamps == []
        assert printer.reactor.now == 100.0
        assert printer.logger.messages == [("debug", "ACE2 TX: id=5 get_status {}")]

    def test_params_are_encoded_and_logged(self):
        printer, conn = ace2_link()
        ace2_link_answers(conn, _cmd=14, code=0, msg="success", result={})

        assert conn.send_command("set_rfid_enable", {"index": 2, "enable": False}) == {}

        assert conn._serial.frames == [Ace2Wire.frame(0, Ace2Wire.SET_RFID_ENABLE,
                                                      bytes([0x08, 0x02, 0x10, 0x00]))]
        assert printer.logger.messages == [
            ("debug", "ACE2 TX: id=0 set_rfid_enable {'index': 2, 'enable': False}")]

    def test_error_code_raises(self):
        printer, conn = ace2_link(next_id=5)
        ace2_link_answers(conn, _cmd=6, code=2, msg="error_2", result={})

        with pytest.raises(ACESerialError) as excinfo:
            conn.send_command("get_status")

        assert str(excinfo.value) == "ACE2 command 'get_status' failed: code=2, msg=error_2"
        assert conn._pending == {}
        assert conn._pending_cmd == {}
        assert printer.logger.messages == [("debug", "ACE2 TX: id=5 get_status {}")]

    def test_error_code_without_msg_reads_error(self):
        printer, conn = ace2_link()
        ace2_link_answers(conn, _cmd=6, code=5)

        with pytest.raises(ACESerialError) as excinfo:
            conn.send_command("get_status")

        assert str(excinfo.value) == "ACE2 command 'get_status' failed: code=5, msg=error"
        assert printer.logger.messages == [("debug", "ACE2 TX: id=0 get_status {}")]

    def test_dict_without_code_or_result_returned_whole(self):
        printer, conn = ace2_link()
        ace2_link_answers(conn)

        assert conn.send_command("get_status") == {"id": 0}
        assert printer.logger.messages == [("debug", "ACE2 TX: id=0 get_status {}")]

    def test_non_dict_result_returned_verbatim(self):
        printer, conn = ace2_link(next_id=5)

        def complete(frame: bytes) -> None:
            """
            :param frame: the request frame just written
            """
            conn._pending[frame[3] | (frame[4] << 8)].complete(4242)

        conn._serial.on_write = complete

        assert conn.send_command("get_status") == 4242
        assert conn._pending == {}
        assert printer.logger.messages == [("debug", "ACE2 TX: id=5 get_status {}")]

    def test_send_command_completes_after_wrap(self):
        # Past id 65535 the wire id wraps: 86480 goes out, and is echoed, as 20944.
        printer, conn = ace2_link(next_id=86480)
        ace2_link_answers(conn, code=0, result={"ok": 1})

        assert conn.send_command("get_status", timeout=1.0) == {"ok": 1}

        assert conn._serial.frames == [Ace2Wire.frame(20944, Ace2Wire.GET_STATUS)]
        assert conn._next_request_id == 86481
        assert conn._pending == {}
        assert printer.logger.messages == [("debug", "ACE2 TX: id=20944 get_status {}")]

    def test_reply_with_mismatched_opcode_is_dropped(self):
        # A stale reply landing on a reused id, for another opcode (8, a feed),
        # must not complete this get_status (opcode 6); it times out instead.
        printer, conn = ace2_link(next_id=86480)
        ace2_link_answers(conn, _cmd=8, code=0, result={"stale": 1})

        with pytest.raises(ACETimeoutError) as excinfo:
            conn.send_command("get_status", timeout=1.0)

        assert str(excinfo.value) == ("ACE2 command 'get_status' (id=20944) timed out "
                                      "after 1.0s")
        assert conn._pending == {}
        assert conn._pending_cmd == {}
        assert printer.logger.messages == [
            ("debug", "ACE dropping mismatched reply for id=20944"),
            ("debug", "ACE2 TX: id=20944 get_status {}")]

    def test_reply_with_matching_opcode_completes(self):
        printer, conn = ace2_link(next_id=86480)
        ace2_link_answers(conn, _cmd=6, code=0, result={"ok": 1})

        assert conn.send_command("get_status", timeout=1.0) == {"ok": 1}
        assert printer.logger.messages == [("debug", "ACE2 TX: id=20944 get_status {}")]

    def test_send_command_pending_keyed_by_masked_id(self):
        printer, conn = ace2_link(next_id=86480)
        seen: Dict[str, Any] = {}

        def capture(frame: bytes) -> None:
            """
            :param frame: the request frame just written
            """
            seen["pending"] = list(conn._pending)
            seen["pending_cmd"] = dict(conn._pending_cmd)

        conn._serial.on_write = capture

        with pytest.raises(ACETimeoutError) as excinfo:
            conn.send_command("get_status")

        # Keyed by the 16-bit id the unit will echo, with the opcode sent.
        assert seen == {"pending": [20944], "pending_cmd": {20944: 6}}
        assert str(excinfo.value) == ("ACE2 command 'get_status' (id=20944) timed out "
                                      "after 5.0s")
        assert conn._pending == {}
        assert conn._pending_cmd == {}
        assert printer.logger.messages == [("debug", "ACE2 TX: id=20944 get_status {}")]


class TestACE2ConnectionSendCommandAsync:
    def test_not_connected_flag_returns_early(self):
        printer, conn = ace2_link()
        conn._connected = False

        conn.send_command_async("get_status")

        assert conn._next_request_id == 0
        assert list(conn._async_ids) == []
        assert conn._serial.frames == []
        assert printer.logger.messages == []

    def test_serial_none_returns_early(self):
        printer, conn = ace2_link()
        conn._serial = None

        conn.send_command_async("get_status")

        assert conn._next_request_id == 0
        assert list(conn._async_ids) == []
        assert printer.logger.messages == []

    def test_success_writes_frame_and_tracks_id(self):
        printer, conn = ace2_link()

        conn.send_command_async("get_status")

        assert conn._serial.frames == [Ace2Wire.frame(0, Ace2Wire.GET_STATUS)]
        assert list(conn._async_ids) == [0]
        assert conn._next_request_id == 1
        assert printer.logger.messages == [("debug", "ACE2 TX (async): id=0 get_status")]

    def test_encode_failure_logged_and_swallowed(self):
        printer, conn = ace2_link()

        conn.send_command_async("set_material_name", {"index": 0, "name": "x" * 200})

        assert conn._serial.frames == []
        # The id was taken and tracked before the encode failed.
        assert list(conn._async_ids) == [0]
        assert conn._next_request_id == 1
        assert printer.logger.messages == [
            ("debug", "ACE2 async encode failed: V2 payload exceeds 100 bytes for opcode 18")]

    def test_write_failure_reconnects_and_logs(self):
        serial = FakeSerial(write_error=OSError("cable"))
        printer, conn = ace2_link(serial=serial, reconnect_enabled=True)

        conn.send_command_async("get_status")

        assert conn.connected is False
        assert serial.closed is True
        assert list(conn._async_ids) == []
        assert [timer.waketime for timer in printer.reactor.timers] == [105.0]
        # No TX line: it returns after asking for the reconnect.
        assert printer.logger.messages == [
            ("debug", "ACE2 async write failed: cable"),
            ("info", "ACE serial disconnected"),
            ("info", "ACE scheduling reconnect in 5s (next backoff: 8s)")]

    def test_async_id_tracked_masked_and_recognised(self):
        printer, conn = ace2_link(next_id=86480)

        conn.send_command_async("get_status")

        assert list(conn._async_ids) == [20944]
        assert conn._serial.frames == [Ace2Wire.frame(20944, Ace2Wire.GET_STATUS)]
        # The reply with the echoed 16-bit id is recognised as this request's,
        # not counted or logged as an unknown request.
        conn._handle_response({"id": 20944, "_cmd": 6, "code": 0, "msg": "success",
                               "result": {"status": "ready"}})
        assert list(conn._async_ids) == []
        assert conn._unsolicited_timestamps == []
        assert printer.logger.messages == [("debug", "ACE2 TX (async): id=20944 get_status")]

    def test_pre_wrap_ids_unaffected(self):
        printer, conn = ace2_link(next_id=5)

        conn.send_command_async("get_status")

        assert list(conn._async_ids) == [5]
        assert conn._serial.frames == [Ace2Wire.frame(5, Ace2Wire.GET_STATUS)]
        assert conn._next_request_id == 6
        assert printer.logger.messages == [("debug", "ACE2 TX (async): id=5 get_status")]

    def test_quiet_true_skips_tx_log(self):
        """Covers quiet's True branch: the TX debug line must not fire
        (GH report: ACE continuously logs to AFC.log)."""
        printer, conn = ace2_link()

        conn.send_command_async("get_status", quiet=True)

        assert list(conn._async_ids) == [0]
        assert printer.logger.messages == []

    def test_quiet_true_records_quiet_async_id(self):
        printer, conn = ace2_link()

        conn.send_command_async("get_status", quiet=True)

        assert conn._quiet_async_ids == {0}

    def test_quiet_false_does_not_record_quiet_async_id(self):
        """Covers quiet's False branch, independent of the True case above."""
        printer, conn = ace2_link()

        conn.send_command_async("get_status", quiet=False)

        assert conn._quiet_async_ids == set()

    def test_debug_true_logs_tx_even_when_quiet(self):
        """debug=True must override quiet's TX suppression too."""
        printer, conn = ace2_link()
        conn._debug = True

        conn.send_command_async("get_status", quiet=True)

        assert printer.logger.messages == [("debug", "ACE2 TX (async): id=0 get_status")]

    def test_evicts_quiet_metadata_for_id_dropped_by_full_deque(self):
        """When _async_ids is full, the id it drops must leave the quiet maps too."""
        printer, conn = ace2_link()
        for request_id in range(conn._async_ids.maxlen):
            conn._async_ids.append(request_id)
        conn._quiet_async_ids.add(0)
        conn._quiet_request_methods[0] = "get_status"
        conn._next_request_id = conn._async_ids.maxlen

        conn.send_command_async("get_temp", quiet=True)

        assert 0 not in conn._quiet_async_ids
        assert 0 not in conn._quiet_request_methods
        assert conn._quiet_async_ids == {conn._async_ids.maxlen}
        assert conn._quiet_request_methods == {conn._async_ids.maxlen: "get_temp"}

    def test_does_not_evict_quiet_metadata_when_deque_not_full(self):
        """No eviction should happen before _async_ids reaches its maxlen."""
        printer, conn = ace2_link()
        conn._quiet_async_ids.add(0)
        conn._quiet_request_methods[0] = "get_status"
        conn._next_request_id = 1

        conn.send_command_async("get_temp", quiet=True)

        assert conn._quiet_async_ids == {0, 1}
        assert conn._quiet_request_methods == {0: "get_status", 1: "get_temp"}


class TestACE2ConnectionResponseMatchesPending:
    def test_no_recorded_opcode_accepts(self):
        printer, conn = ace2_link()

        assert conn._response_matches_pending(9, {"_cmd": 6}) is True
        assert printer.logger.messages == []

    def test_non_dict_response_accepts(self):
        printer, conn = ace2_link()
        conn._pending_cmd[9] = 6

        assert conn._response_matches_pending(9, "not-a-dict") is True
        assert printer.logger.messages == []

    def test_dict_without_cmd_accepts(self):
        printer, conn = ace2_link()
        conn._pending_cmd[9] = 6

        assert conn._response_matches_pending(9, {"code": 0}) is True
        assert printer.logger.messages == []

    def test_matching_opcode_accepts(self):
        printer, conn = ace2_link()
        conn._pending_cmd[9] = 6

        assert conn._response_matches_pending(9, {"_cmd": 6}) is True
        assert printer.logger.messages == []

    def test_mismatched_opcode_rejected(self):
        printer, conn = ace2_link()
        conn._pending_cmd[9] = 6

        assert conn._response_matches_pending(9, {"_cmd": 8}) is False
        assert printer.logger.messages == []


class TestACE2ConnectionParseFrames:
    def test_complete_frame_routed_and_buffer_consumed(self):
        printer, conn = ace2_link()
        completion = printer.reactor.completion()
        conn._pending[7] = completion
        conn._pending_cmd[7] = Ace2Wire.GET_TEMP
        conn._read_buffer = Ace2Wire.reply(7, Ace2Wire.GET_TEMP, bytes([0x08, 0x15]))

        conn._parse_frames()

        expected = {"id": 7, "_cmd": 64, "code": 0, "msg": "success",
                    "result": {"box1_temp": 21, "box2_temp": 0.0, "ptc1_temp": 0.0,
                               "ptc2_temp": 0.0, "env_temp": 0.0, "env_humidity": 0.0}}
        assert completion.done is True
        assert completion.result == expected
        assert conn._read_buffer == b""
        assert printer.logger.messages == [(
            "debug", "ACE2 RX: {'id': 7, '_cmd': 64, 'code': 0, 'msg': 'success', "
                     "'result': {'box1_temp': 21, 'box2_temp': 0.0, 'ptc1_temp': 0.0, "
                     "'ptc2_temp': 0.0, 'env_temp': 0.0, 'env_humidity': 0.0}}")]

    def test_partial_frame_retained_in_buffer(self):
        printer, conn = ace2_link()
        # The header promises five payload bytes; three have arrived.
        partial = b"\xff\xaa" + bytes([0x80, 0x00, 0x00, 0x40, 0x05]) + b"\x00" * 3
        conn._read_buffer = partial

        conn._parse_frames()

        assert conn._read_buffer == partial
        assert printer.logger.messages == []

    def test_quiet_async_id_first_reply_logs_and_caches(self):
        """The first reply to a quiet=True request has nothing to compare
        against yet, so it must log (and cache its payload for next time)."""
        printer, conn = ace2_link()
        conn._async_ids.append(7)
        conn._quiet_async_ids.add(7)
        conn._quiet_request_methods[7] = "get_sensor_state"
        conn._read_buffer = Ace2Wire.reply(7, Ace2Wire.GET_TEMP, bytes([0x08, 0x15]))

        conn._parse_frames()

        expected = {"_cmd": 64, "code": 0, "msg": "success",
                    "result": {"box1_temp": 21, "box2_temp": 0.0, "ptc1_temp": 0.0,
                               "ptc2_temp": 0.0, "env_temp": 0.0, "env_humidity": 0.0}}
        assert printer.logger.messages == [(
            "debug", "ACE2 RX: {'id': 7, '_cmd': 64, 'code': 0, 'msg': 'success', "
                     "'result': {'box1_temp': 21, 'box2_temp': 0.0, 'ptc1_temp': 0.0, "
                     "'ptc2_temp': 0.0, 'env_temp': 0.0, 'env_humidity': 0.0}}")]
        assert conn._quiet_last_payload == {"get_sensor_state": expected}

    def test_quiet_async_id_unchanged_payload_skips_rx_log(self):
        """A reply whose payload matches the last one logged for that method
        must be skipped (GH report: ACE continuously logs to AFC.log)."""
        printer, conn = ace2_link()
        conn._quiet_last_payload["get_sensor_state"] = {
            "_cmd": 64, "code": 0, "msg": "success",
            "result": {"box1_temp": 21, "box2_temp": 0.0, "ptc1_temp": 0.0,
                      "ptc2_temp": 0.0, "env_temp": 0.0, "env_humidity": 0.0}}
        conn._async_ids.append(7)
        conn._quiet_async_ids.add(7)
        conn._quiet_request_methods[7] = "get_sensor_state"
        conn._read_buffer = Ace2Wire.reply(7, Ace2Wire.GET_TEMP, bytes([0x08, 0x15]))

        conn._parse_frames()

        assert printer.logger.messages == []

    def test_quiet_async_id_changed_payload_logs_and_updates_cache(self):
        """A reply whose payload differs from the last one logged for that
        method must log, and the cache must advance to the new value."""
        printer, conn = ace2_link()
        conn._quiet_last_payload["get_sensor_state"] = {"_cmd": 64, "code": 0, "msg": "success",
                                                        "result": {"box1_temp": 99}}
        conn._async_ids.append(7)
        conn._quiet_async_ids.add(7)
        conn._quiet_request_methods[7] = "get_sensor_state"
        conn._read_buffer = Ace2Wire.reply(7, Ace2Wire.GET_TEMP, bytes([0x08, 0x15]))

        conn._parse_frames()

        expected = {"_cmd": 64, "code": 0, "msg": "success",
                    "result": {"box1_temp": 21, "box2_temp": 0.0, "ptc1_temp": 0.0,
                               "ptc2_temp": 0.0, "env_temp": 0.0, "env_humidity": 0.0}}
        assert printer.logger.messages == [(
            "debug", "ACE2 RX: {'id': 7, '_cmd': 64, 'code': 0, 'msg': 'success', "
                     "'result': {'box1_temp': 21, 'box2_temp': 0.0, 'ptc1_temp': 0.0, "
                     "'ptc2_temp': 0.0, 'env_temp': 0.0, 'env_humidity': 0.0}}")]
        assert conn._quiet_last_payload == {"get_sensor_state": expected}

    def test_get_temp_reply_never_logs_even_when_changed(self):
        """get_temp's reading drifts continuously, so even a changed payload
        must stay suppressed (it's in _NEVER_LOG_QUIET_METHODS)."""
        printer, conn = ace2_link()
        conn._quiet_last_payload["get_temp"] = {"_cmd": 64, "code": 0, "msg": "success",
                                                "result": {"box1_temp": 99}}
        conn._async_ids.append(7)
        conn._quiet_async_ids.add(7)
        conn._quiet_request_methods[7] = "get_temp"
        conn._read_buffer = Ace2Wire.reply(7, Ace2Wire.GET_TEMP, bytes([0x08, 0x15]))

        conn._parse_frames()

        assert printer.logger.messages == []
        # The cache is left untouched since the reply was never evaluated against it.
        assert conn._quiet_last_payload == {"get_temp": {"_cmd": 64, "code": 0, "msg": "success",
                                                          "result": {"box1_temp": 99}}}

    def test_debug_true_logs_get_temp_reply(self):
        """debug=True must override every quiet suppression, including
        _NEVER_LOG_QUIET_METHODS."""
        printer, conn = ace2_link()
        conn._debug = True
        conn._quiet_last_payload["get_temp"] = {"_cmd": 64, "code": 0, "msg": "success",
                                                "result": {"box1_temp": 99}}
        conn._async_ids.append(7)
        conn._quiet_async_ids.add(7)
        conn._quiet_request_methods[7] = "get_temp"
        conn._read_buffer = Ace2Wire.reply(7, Ace2Wire.GET_TEMP, bytes([0x08, 0x15]))

        conn._parse_frames()

        assert printer.logger.messages == [(
            "debug", "ACE2 RX: {'id': 7, '_cmd': 64, 'code': 0, 'msg': 'success', "
                     "'result': {'box1_temp': 21, 'box2_temp': 0.0, 'ptc1_temp': 0.0, "
                     "'ptc2_temp': 0.0, 'env_temp': 0.0, 'env_humidity': 0.0}}")]

    def test_non_quiet_id_still_logs_rx(self):
        """Covers the quiet-id check's False branch independently: a reply
        whose id isn't in _quiet_async_ids still logs normally."""
        printer, conn = ace2_link()
        conn._async_ids.append(7)
        conn._quiet_async_ids.add(99)
        conn._read_buffer = Ace2Wire.reply(7, Ace2Wire.GET_TEMP, bytes([0x08, 0x15]))

        conn._parse_frames()

        assert printer.logger.messages == [(
            "debug", "ACE2 RX: {'id': 7, '_cmd': 64, 'code': 0, 'msg': 'success', "
                     "'result': {'box1_temp': 21, 'box2_temp': 0.0, 'ptc1_temp': 0.0, "
                     "'ptc2_temp': 0.0, 'env_temp': 0.0, 'env_humidity': 0.0}}")]


class TestACE2ConnectionFeedFilament:
    def test_sends_a_feed_and_returns_its_result(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [ACE2_MOVE_STARTED]})

        assert conn.feed_filament(1, 600, 100) == {"ack": 1}

        assert conn._serial.frames == [ace2_move_frame(0, 1, 600, 100)]
        assert printer.reactor.now == 100.0
        assert printer.logger.messages == [
            ("debug", "ACE2 TX: id=0 feed_filament {'index': 1, 'length': 600, 'speed': 100}")]

    def test_a_feeding_slot_is_a_started_feed(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {
            Ace2Wire.FEED_OR_ROLLBACK: [None],
            Ace2Wire.GET_STATUS: [ace2_slot_states("ready", "feeding", "ready", "ready")]})

        assert conn.feed_filament(1, 600, 100) == {}

        assert conn._serial.frames == [ace2_move_frame(0, 1, 600, 100),
                                       Ace2Wire.frame(1, Ace2Wire.GET_STATUS)]
        assert printer.logger.messages == [
            ("debug", "ACE2 TX: id=0 feed_filament {'index': 1, 'length': 600, 'speed': 100}"),
            ("debug", "ACE2 TX: id=1 get_status {}"),
            ("debug", "ACE2 feed_filament on slot 1 got no answer, but the slot is moving")]


class TestACE2ConnectionUnwindFilament:
    def test_sends_an_unwind_and_returns_its_result(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [ACE2_MOVE_STARTED]})

        assert conn.unwind_filament(2, 700, 100) == {"ack": 1}

        assert conn._serial.frames == [ace2_move_frame(0, 2, 700, 100, mode=1)]
        assert printer.reactor.now == 100.0
        assert printer.logger.messages == [
            ("debug", "ACE2 TX: id=0 unwind_filament "
                      "{'index': 2, 'length': 700, 'speed': 100, 'mode': 'normal'}")]

    def test_passes_the_mode(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [ACE2_MOVE_STARTED]})

        assert conn.unwind_filament(2, 700, 100, "fast") == {"ack": 1}

        assert printer.logger.messages == [
            ("debug", "ACE2 TX: id=0 unwind_filament "
                      "{'index': 2, 'length': 700, 'speed': 100, 'mode': 'fast'}")]

    def test_an_unwinding_slot_is_a_started_unwind(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {
            Ace2Wire.FEED_OR_ROLLBACK: [None],
            Ace2Wire.GET_STATUS: [ace2_slot_states("ready", "ready", "rollback", "ready")]})

        assert conn.unwind_filament(2, 700, 100) == {}

        assert conn._serial.frames == [ace2_move_frame(0, 2, 700, 100, mode=1),
                                       Ace2Wire.frame(1, Ace2Wire.GET_STATUS)]
        assert printer.logger.messages == [
            ("debug", "ACE2 TX: id=0 unwind_filament "
                      "{'index': 2, 'length': 700, 'speed': 100, 'mode': 'normal'}"),
            ("debug", "ACE2 TX: id=1 get_status {}"),
            ("debug", "ACE2 unwind_filament on slot 2 got no answer, but the slot is moving")]


class TestACE2ConnectionSendMove:
    FEED = {"index": 0, "length": 600, "speed": 100}
    FEED_TX = ("debug", "ACE2 TX: id=0 feed_filament {'index': 0, 'length': 600, 'speed': 100}")
    IDLE = ace2_slot_states("ready", "ready", "ready", "ready")
    FEEDING = ace2_slot_states("feeding", "ready", "ready", "ready")
    RESEND = ("info", "ACE2 feed_filament on slot 0 got no answer and the slot is not "
                      "moving, sending it again")
    MOVING = ("debug", "ACE2 feed_filament on slot 0 got no answer, but the slot is moving")

    def test_short_move_answered(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [ACE2_MOVE_STARTED]})

        result = conn._send_move("feed_filament", "feeding",
                                 {"index": 0, "length": 100, "speed": 50})

        assert result == {"ack": 1}
        assert conn._serial.frames == [ace2_move_frame(0, 0, 100, 50)]

    def test_short_move_waits_its_whole_time_and_is_not_sent_again(self):
        # 2s of motion: it could end before a status check, so it waits 2 + 10s.
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None]})

        with pytest.raises(ACETimeoutError) as excinfo:
            conn._send_move("feed_filament", "feeding", {"index": 0, "length": 100, "speed": 50})

        assert str(excinfo.value) == "ACE2 command 'feed_filament' (id=0) timed out after 12.0s"
        assert printer.reactor.now == 112.0
        assert conn._serial.frames == [ace2_move_frame(0, 0, 100, 50)]
        assert printer.logger.messages == [
            ("debug", "ACE2 TX: id=0 feed_filament {'index': 0, 'length': 100, 'speed': 50}")]

    def test_speed_below_one_counts_as_one(self):
        # 4mm at "0" mm/s is taken as 4s of motion, a short move waiting 14s.
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None]})

        with pytest.raises(ACETimeoutError) as excinfo:
            conn._send_move("feed_filament", "feeding", {"index": 0, "length": 4, "speed": 0})

        assert str(excinfo.value) == "ACE2 command 'feed_filament' (id=0) timed out after 14.0s"
        assert printer.reactor.now == 114.0

    def test_five_seconds_of_motion_is_a_long_move(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None],
                                Ace2Wire.GET_STATUS: [self.FEEDING]})

        result = conn._send_move("feed_filament", "feeding",
                                 {"index": 0, "length": 500, "speed": 100})

        assert result == {}
        assert printer.reactor.now == 103.0

    def test_long_move_answered_at_once(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [ACE2_MOVE_STARTED]})

        assert conn._send_move("feed_filament", "feeding", self.FEED) == {"ack": 1}

        assert printer.reactor.now == 100.0
        assert conn._serial.frames == [ace2_move_frame(0, 0, 600, 100)]
        assert printer.logger.messages == [self.FEED_TX]

    def test_lost_answer_of_a_running_move_returns_empty(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None],
                                Ace2Wire.GET_STATUS: [self.FEEDING]})

        assert conn._send_move("feed_filament", "feeding", self.FEED) == {}

        # The answer was given 3s, then the status came back at once.
        assert printer.reactor.now == 103.0
        assert conn._timeout_timestamps == [103.0]
        assert conn._serial.frames == [ace2_move_frame(0, 0, 600, 100),
                                       Ace2Wire.frame(1, Ace2Wire.GET_STATUS)]
        assert printer.logger.messages == [
            self.FEED_TX, ("debug", "ACE2 TX: id=1 get_status {}"), self.MOVING]

    def test_lost_command_is_sent_again(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None, ACE2_MOVE_STARTED],
                                Ace2Wire.GET_STATUS: [self.IDLE]})

        assert conn._send_move("feed_filament", "feeding", self.FEED) == {"ack": 1}

        assert printer.reactor.now == 103.0
        assert conn._serial.frames == [ace2_move_frame(0, 0, 600, 100),
                                       Ace2Wire.frame(1, Ace2Wire.GET_STATUS),
                                       ace2_move_frame(2, 0, 600, 100)]
        assert printer.logger.messages == [
            self.FEED_TX,
            ("debug", "ACE2 TX: id=1 get_status {}"),
            self.RESEND,
            ("debug", "ACE2 TX: id=2 feed_filament {'index': 0, 'length': 600, 'speed': 100}")]

    def test_another_slot_moving_does_not_count(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {
            Ace2Wire.FEED_OR_ROLLBACK: [None, ACE2_MOVE_STARTED],
            Ace2Wire.GET_STATUS: [ace2_slot_states("rollback", "feeding", "ready", "ready")]})

        # Slot 0 is unwinding and slot 1 feeding: neither is slot 0 feeding.
        assert conn._send_move("feed_filament", "feeding", self.FEED) == {"ack": 1}

        assert conn._serial.frames == [ace2_move_frame(0, 0, 600, 100),
                                       Ace2Wire.frame(1, Ace2Wire.GET_STATUS),
                                       ace2_move_frame(2, 0, 600, 100)]

    def test_slot_without_a_motor_state_is_not_moving(self):
        printer, conn = ace2_link()
        bare = {"code": 0, "msg": "success",
                "result": {"status": "ready", "slots": [{"index": 0, "status": "ready"}]}}
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None, ACE2_MOVE_STARTED],
                                Ace2Wire.GET_STATUS: [bare]})

        assert conn._send_move("feed_filament", "feeding", self.FEED) == {"ack": 1}

        assert printer.logger.messages[2] == self.RESEND

    def test_second_answer_lost_while_moving_returns_empty(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None],
                                Ace2Wire.GET_STATUS: [self.IDLE, self.FEEDING]})

        assert conn._send_move("feed_filament", "feeding", self.FEED) == {}

        assert printer.reactor.now == 106.0
        assert conn._serial.frames == [ace2_move_frame(0, 0, 600, 100),
                                       Ace2Wire.frame(1, Ace2Wire.GET_STATUS),
                                       ace2_move_frame(2, 0, 600, 100),
                                       Ace2Wire.frame(3, Ace2Wire.GET_STATUS)]
        assert printer.logger.messages == [
            self.FEED_TX,
            ("debug", "ACE2 TX: id=1 get_status {}"),
            self.RESEND,
            ("debug", "ACE2 TX: id=2 feed_filament {'index': 0, 'length': 600, 'speed': 100}"),
            ("debug", "ACE2 TX: id=3 get_status {}"),
            self.MOVING]

    def test_never_started_raises_the_second_timeout(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None],
                                Ace2Wire.GET_STATUS: [self.IDLE]})

        with pytest.raises(ACETimeoutError) as excinfo:
            conn._send_move("feed_filament", "feeding", self.FEED)

        assert str(excinfo.value) == "ACE2 command 'feed_filament' (id=2) timed out after 3.0s"
        # Two 3s waits; sent twice and no more.
        assert printer.reactor.now == 106.0
        assert conn._timeout_timestamps == [103.0, 106.0]
        assert conn._serial.frames == [ace2_move_frame(0, 0, 600, 100),
                                       Ace2Wire.frame(1, Ace2Wire.GET_STATUS),
                                       ace2_move_frame(2, 0, 600, 100),
                                       Ace2Wire.frame(3, Ace2Wire.GET_STATUS)]
        assert printer.logger.messages == [
            self.FEED_TX,
            ("debug", "ACE2 TX: id=1 get_status {}"),
            self.RESEND,
            ("debug", "ACE2 TX: id=2 feed_filament {'index': 0, 'length': 600, 'speed': 100}"),
            ("debug", "ACE2 TX: id=3 get_status {}")]

    def test_unanswered_status_raises_its_timeout(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {Ace2Wire.FEED_OR_ROLLBACK: [None],
                                Ace2Wire.GET_STATUS: [None]})

        with pytest.raises(ACETimeoutError) as excinfo:
            conn._send_move("feed_filament", "feeding", self.FEED)

        assert str(excinfo.value) == "ACE2 command 'get_status' (id=1) timed out after 2.0s"
        assert printer.reactor.now == 105.0
        # The move is not sent again without knowing the slot's state.
        assert conn._serial.frames == [ace2_move_frame(0, 0, 600, 100),
                                       Ace2Wire.frame(1, Ace2Wire.GET_STATUS)]
        assert printer.logger.messages == [self.FEED_TX,
                                           ("debug", "ACE2 TX: id=1 get_status {}")]

    def test_refused_move_raises_without_a_status_check(self):
        printer, conn = ace2_link()
        ace2_link_script(conn, {
            Ace2Wire.FEED_OR_ROLLBACK: [{"code": 1, "msg": "FORBIDDEN", "result": {}}]})

        with pytest.raises(ACESerialError) as excinfo:
            conn._send_move("feed_filament", "feeding", self.FEED)

        assert str(excinfo.value) == "ACE2 command 'feed_filament' failed: code=1, msg=FORBIDDEN"
        assert conn._serial.frames == [ace2_move_frame(0, 0, 600, 100)]
        assert printer.logger.messages == [self.FEED_TX]


class TestACE2ConnectionEnableRfid:
    def test_sends_nothing(self):
        # The ACE 2 has no firmware tag reader; opcode 14 is set_identify's.
        printer, conn = ace2_link()

        conn.enable_rfid()

        assert conn._serial.frames == []
        assert printer.logger.messages == []


class TestACE2ConnectionSetIdentify:
    def test_on_for_every_slot(self):
        printer, conn = ace2_link()

        conn.set_identify(True)

        assert conn._serial.frames == [
            Ace2Wire.frame(slot, Ace2Wire.SET_RFID_ENABLE, bytes([0x08, slot, 0x10, 0x01]))
            for slot in range(4)]
        assert list(conn._async_ids) == [0, 1, 2, 3]
        assert printer.logger.messages == [
            ("debug", "ACE2 TX (async): id=0 set_rfid_enable"),
            ("debug", "ACE2 TX (async): id=1 set_rfid_enable"),
            ("debug", "ACE2 TX (async): id=2 set_rfid_enable"),
            ("debug", "ACE2 TX (async): id=3 set_rfid_enable")]

    def test_follows_slot_count(self):
        printer, conn = ace2_link()
        conn.slot_count = 2

        conn.set_identify(True)

        assert conn._serial.frames == [
            Ace2Wire.frame(0, Ace2Wire.SET_RFID_ENABLE, bytes([0x08, 0x00, 0x10, 0x01])),
            Ace2Wire.frame(1, Ace2Wire.SET_RFID_ENABLE, bytes([0x08, 0x01, 0x10, 0x01]))]
        assert list(conn._async_ids) == [0, 1]

    def test_off_for_every_slot(self):
        printer, conn = ace2_link()

        conn.set_identify(False)

        assert conn._serial.frames == [
            Ace2Wire.frame(slot, Ace2Wire.SET_RFID_ENABLE, bytes([0x08, slot, 0x10, 0x00]))
            for slot in range(4)]
        assert list(conn._async_ids) == [0, 1, 2, 3]


class TestAfcACE2Init:
    def test_ace_uid_non_integer_raises_config_error(self):
        # "abc" cannot parse as int: the except ValueError branch leaves nums
        # empty, which then also fails the length-3 check below it.
        with pytest.raises(configparser.Error) as excinfo:
            make_ace2_unit(values={"ace_uid": "11,abc,33"})

        assert str(excinfo.value) == (
            "[AFC_ACE2 Ace2_1] ace_uid must be three integers 'uid1,uid2,uid3' "
            "(copy them from the discover line in AFC_ACE_serial.log); "
            "got '11,abc,33'")

    def test_ace_uid_wrong_count_raises_config_error(self):
        # Two valid integers parse fine, but still fail the length-3 check
        # without ever raising ValueError.
        with pytest.raises(configparser.Error) as excinfo:
            make_ace2_unit(values={"ace_uid": "11,22"})

        assert str(excinfo.value) == (
            "[AFC_ACE2 Ace2_1] ace_uid must be three integers 'uid1,uid2,uid3' "
            "(copy them from the discover line in AFC_ACE_serial.log); "
            "got '11,22'")


class TestLoadConfigPrefix:
    def test_returns_configured_afcace2_instance(self):
        # Reuses the first unit's already-registered hub/extruder section
        # names; load_config_prefix only constructs the instance, it does not
        # dereference them (that happens later, on handle_connect).
        unit = make_ace2_unit()
        printer = unit.printer
        cfg = {"serial_port": "/dev/ttyACM9", "hub": f"{unit.name}_hub",
              "extruder": "extruder", "ace_index": 3}
        config = AceConfig("AFC_ACE2 Ace2_2", printer, cfg)

        result = load_config_prefix(config)

        assert isinstance(result, afcACE2)
        assert result.name == "Ace2_2"
        assert result.serial_port == "/dev/ttyACM9"
        assert result.ace_index == 3


class TestAfcACE2ApplyFeedCheck:
    class RefusingLink(FakeAce2Connection):
        """A scripted link whose fire-and-forget sends raise, as a wedged port does."""
        error: Optional[BaseException] = None

        def send_command_async(self, method: str,
                               params: Optional[Dict[str, Any]] = None) -> None:
            """
            Record the send as the scripted link does, then raise .error.

            :param method: method name
            :param params: params dict
            """
            super().send_command_async(method, params)
            if self.error is not None:
                raise self.error

    def test_no_ace_returns_without_send(self):
        unit = make_ace2_unit(connection=None)

        unit._apply_feed_check()

        # Neither the info line of a send nor the warning of a failed one.
        assert unit.printer.logger.messages == []
        assert unit.printer.timeline == []

    def test_success_sends_and_logs_info(self):
        unit = make_ace2_unit(values={"feed_check_length": 150, "feed_error_length": 130})

        unit._apply_feed_check()

        assert unit._ace.async_commands == [
            ("set_feed_check", {"check_length": 150, "error_length": 130})]
        assert unit.printer.logger.messages == [
            ("info", "ACE2 Ace2_1: feed check set check_length=150 error_length=130")]

    def test_send_failure_logs_warning(self):
        printer = AcePrinter()
        link = make_fake_ace_connection(ace2=True, printer=printer, cls=self.RefusingLink)
        link.error = RuntimeError("serial down")
        unit = make_ace2_unit(printer=printer, connection=link)

        unit._apply_feed_check()

        assert link.async_commands == [
            ("set_feed_check", {"check_length": 200, "error_length": 185})]
        assert printer.logger.messages == [
            ("warning", "ACE2 Ace2_1: set_feed_check failed (non-fatal): serial down")]


class TestAfcACE2Staging:
    OFF = [("set_rfid_enable", {"index": s, "enable": False}) for s in range(4)]

    def test_defaults_skip_the_factory_autostage(self):
        unit = make_ace2_unit()
        assert (unit.skip_factory_autostage, unit.stage_initial_dist) == (True, 330.0)
        # Derived default: stage_initial_dist - 25.
        assert unit.eject_buffer == 305.0

    def test_eject_buffer_override_wins_over_the_derived_default(self):
        unit = make_ace2_unit(values={"eject_buffer": 200.0})
        assert (unit.stage_initial_dist, unit.eject_buffer) == (330.0, 200.0)

    def test_short_stage_initial_dist_clamps_eject_buffer_to_zero(self):
        # stage_initial_dist - 25 would be negative; the derived default clamps
        # to 0 instead of handing getfloat's minval=0.0 a rejected default.
        unit = make_ace2_unit(values={"stage_initial_dist": 5.0})
        assert (unit.stage_initial_dist, unit.eject_buffer) == (5.0, 25.0)

    def test_factory_staging_has_no_initial_load(self):
        unit = make_ace2_unit(values={"skip_factory_autostage": False,
                                      "stage_initial_dist": 300.0})
        assert unit.stage_initial_dist == 0.0
        # Factory autostaging (stage_initial_dist 0) keeps afcACE's own eject_buffer
        # default rather than deriving one from stage_initial_dist.
        assert unit.eject_buffer == 475.0

    def test_the_rfid_section_still_sets_them_for_the_unit(self):
        printer = AcePrinter()
        printer.add_section("AFC_ACE2_rfid", object(), {"skip_factory_autostage": False,
                                                        "stage_initial_dist": 300.0})
        unit = make_ace2_unit(printer=printer)
        # Its skip_factory_autostage False leaves staging to the firmware, so no distance.
        assert (unit.skip_factory_autostage, unit.stage_initial_dist) == (False, 0.0)

    def test_the_rfid_sections_distance_when_the_unit_skips(self):
        printer = AcePrinter()
        printer.add_section("AFC_ACE2_rfid", object(), {"stage_initial_dist": 300.0})
        unit = make_ace2_unit(printer=printer)
        assert (unit.skip_factory_autostage, unit.stage_initial_dist) == (True, 300.0)

    def test_the_unit_wins_over_the_rfid_section(self):
        printer = AcePrinter()
        printer.add_section("AFC_ACE2_rfid", object(), {"skip_factory_autostage": False,
                                                        "stage_initial_dist": 300.0})
        unit = make_ace2_unit(printer=printer, values={"skip_factory_autostage": True,
                                                       "stage_initial_dist": 400.0})
        assert (unit.skip_factory_autostage, unit.stage_initial_dist) == (True, 400.0)

    def test_identify_off_on_every_slot(self):
        unit = make_ace2_unit()

        unit._handle_ace_connected(unit, False)

        assert unit._ace.async_commands == self.OFF
        assert unit.printer.logger.messages == [
            ("info", "ACE2 Ace2_1: factory identify off for every slot")]

    def test_factory_staging_turns_identify_on(self):
        unit = make_ace2_unit(values={"skip_factory_autostage": False})

        unit._handle_ace_connected(unit, False)

        assert unit._ace.async_commands == [
            ("set_rfid_enable", {"index": s, "enable": True}) for s in range(4)]
        assert unit.printer.logger.messages == [
            ("info", "ACE2 Ace2_1: factory identify on for every slot")]

    def test_identify_left_alone_while_disconnected(self):
        unit = make_ace2_unit(connection=None)

        unit._handle_ace_connected(unit, False)

        assert unit._ace is None
        assert unit.printer.logger.messages == []

    def test_identify_failure_is_logged(self):
        printer = AcePrinter()
        link = make_fake_ace_connection(ace2=True, printer=printer,
                                        cls=TestAfcACE2ApplyFeedCheck.RefusingLink)
        link.error = RuntimeError("serial down")
        unit = make_ace2_unit(printer=printer, connection=link)

        unit._handle_ace_connected(unit, False)

        # The first send raised, so the rest of the slots were not sent.
        assert link.async_commands == [self.OFF[0]]
        assert printer.logger.messages == [
            ("warning", "ACE2 Ace2_1: factory identify off failed (non-fatal): serial down")]

    def test_another_units_connect_is_left_alone(self):
        unit = make_ace2_unit()

        unit._handle_ace_connected(object(), False)

        assert unit._ace.async_commands == []

    def test_connect_turns_identify_off(self):
        unit = make_ace2_unit(connect=False)

        with unit.printer.connections.routed():
            unit._deferred_ace_connect(unit.printer.reactor.monotonic())

        sent = [cmd for cmd in unit._ace.async_commands if cmd[0] == "set_rfid_enable"]
        assert sent == self.OFF
        assert ("afc_ace:connected", (unit, False)) in unit.printer.events

    @pytest.mark.parametrize("values,initial", [
        ({}, 330.0), ({"stage_initial_dist": 250.0}, 250.0),
        ({"skip_factory_autostage": False}, 0.0)])
    def test_staging_starts_from_the_initial_load(self, values, initial):
        unit = make_ace2_unit(lanes=[LaneSpec("lane0", prep=True)], values=values)
        seen = []

        def begin(lane: Any, ctx: Dict[str, Any]) -> None:
            """
            :param lane: lane being staged
            :param ctx: the stage context
            """
            seen.append(ctx["initial"])
            ctx["removed"] = True                        # stop before any feed

        unit.printer.register_event_handler("afc_ace:stage_probe_begin", begin)

        assert unit._feed_to_hub_probing(unit.lanes["lane0"], 0, dist_hub=200.0) is False
        assert seen == [initial]


class TestAfcACE2CheckStuck:
    STUCK = "stuck spool (encoder saw no movement while feeding)"

    @staticmethod
    def _unit(**kwargs: Any) -> afcACE2:
        """
        :param kwargs: make_ace2_unit keywords over the defaults
        :return afcACE2: printing, lane1 (slot 0) loaded in the tool, lane2 (slot 1) prepped
        """
        options: Dict[str, Any] = {
            "lanes": [LaneSpec("lane1", prep=True, tool_loaded=True),
                      LaneSpec("lane2", prep=True)],
            "in_print": True}
        options.update(kwargs)
        return make_ace2_unit(**options)

    @staticmethod
    def _status(*slot_states: str) -> Dict[str, Any]:
        """
        :param slot_states: each slot's slot_status
        :return dict: a decoded GET_STATUS result
        """
        return {"status": "ready",
                "slots": [{"index": index, "slot_status": state}
                          for index, state in enumerate(slot_states)]}

    def test_jam_on_active_slot_schedules_handler_once(self):
        unit = self._unit(feed_assist_active=[0])
        printer = unit.printer

        unit._check_stuck(self._status("stuck_error", "ready"))
        unit._check_stuck(self._status("stuck_error", "ready"))

        assert unit._stuck_tripped is True
        # Deferred once for both heartbeats, and nothing paused yet.
        assert len(printer.reactor.pending) == 1
        assert printer.afc.error.AFC_error.calls == []
        printer.reactor.run_callbacks()
        assert unit._ace.commands == [("get_status", {}), ("stop_feed_assist", {"index": 0})]
        assert printer.afc.error.AFC_error.calls == [
            ((ace2_jam_message("lane1", self.STUCK),), {"pause": True, "gcmd": "callback"})]
        assert printer.logger.messages == []

    @pytest.mark.parametrize("state,what", [
        ("stuck_error", STUCK),
        ("tangled_error", "tangled spool"),
        ("assist_error", "feed-assist slip (encoder fell behind the motor)"),
        ("motor_error", "motor error"),
    ])
    def test_all_jam_states_trip(self, state, what):
        unit = self._unit()

        unit._check_stuck(self._status(state, "ready"))

        assert unit._stuck_tripped is True
        assert len(unit.printer.reactor.pending) == 1
        # The deferred handler is told the lane and the state that tripped.
        unit.printer.reactor.run_callbacks()
        assert unit.printer.afc.error.AFC_error.calls == [
            ((ace2_jam_message("lane1", what),), {"pause": True, "gcmd": "callback"})]
        assert unit.printer.logger.messages == []

    def test_recovery_rearms_latch(self):
        unit = self._unit()

        unit._check_stuck(self._status("tangled_error"))
        assert unit._stuck_tripped is True
        unit._check_stuck(self._status("ready"))
        assert unit._stuck_tripped is False
        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is True
        assert len(unit.printer.reactor.pending) == 2
        assert unit.printer.logger.messages == []

    @pytest.mark.parametrize("state", [
        "ready", "assisting", "feeding", "feed_error", "rollback_error", "preload_error",
        "unknown"])
    def test_healthy_slot_never_trips(self, state):
        # Feed, rollback and preload errors belong to loading, not to a jam.
        unit = self._unit()
        unit._stuck_tripped = True

        unit._check_stuck(self._status(state))

        # Re-armed for the next jam.
        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_idle_slot_error_never_trips(self):
        # Only the active lane's slot counts: a stale error on idle lane2
        # cannot pause a healthy print.
        unit = self._unit()
        unit._stuck_tripped = True

        unit._check_stuck(self._status("ready", "stuck_error"))

        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_detection_disabled_by_config(self):
        # Not printing, so reaching the print-state check would clear the latch.
        unit = self._unit(values={"stuck_spool_detection": False}, in_print=False)
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is True
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_not_printing_resets_and_skips(self):
        unit = self._unit(in_print=False)
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_paused_print_resets_and_skips(self):
        unit = self._unit(paused=True)
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_no_active_lane_resets_and_skips(self):
        unit = self._unit(lanes=[LaneSpec("lane1", prep=True), LaneSpec("lane2", prep=True)])
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        assert unit._stuck_tripped is False
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_active_lane_missing_from_slot_map_skips(self):
        unit = self._unit()
        del unit._slot_map["lane1"]
        unit._stuck_tripped = True

        unit._check_stuck(self._status("stuck_error"))

        # Returned without touching the latch: no slot to read.
        assert unit._stuck_tripped is True
        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []

    def test_malformed_status_is_ignored(self):
        unit = self._unit()
        unit._stuck_tripped = True

        # Each returns without reading a state, so the latch is not re-armed:
        # no slots key, slots not a list (even a tuple of healthy entries), the
        # active slot out of range, and a slot entry that is not a dict.
        for result in ({}, {"slots": "garbage"}, {"slots": ({"slot_status": "ready"},)},
                       {"slots": []}, {"slots": ["not-a-dict"]}):
            unit._check_stuck(result)
            assert unit._stuck_tripped is True

        assert unit.printer.reactor.pending == []
        assert unit.printer.logger.messages == []


class TestAfcACE2HandleEncoderJam:
    class UnreadableLink(FakeAce2Connection):
        """A scripted link whose state cannot be read, as a port torn down mid-call."""

        @property
        def connected(self) -> bool:
            """
            :return bool: never; reading it raises
            """
            error_str = "link state unreadable"
            raise OSError(error_str)

    @staticmethod
    def _unit(**kwargs: Any) -> afcACE2:
        """
        :param kwargs: make_ace2_unit keywords over the defaults
        :return afcACE2: lane1 (slot 0) and lane2 (slot 1), both assisting
        """
        options: Dict[str, Any] = {
            "lanes": [LaneSpec("lane1", prep=True, tool_loaded=True),
                      LaneSpec("lane2", prep=True)],
            "in_print": True, "feed_assist_active": [0, 1]}
        options.update(kwargs)
        return make_ace2_unit(**options)

    def test_stuck_error_stops_assist_and_pauses_via_afc(self):
        unit = self._unit()
        printer = unit.printer
        message = ace2_jam_message(
            "lane1", "stuck spool (encoder saw no movement while feeding)")

        unit._handle_encoder_jam("lane1", 0, "stuck_error")

        # Assist on the jammed slot stops before the pause.
        assert unit._feed_assist_active == {1}
        assert printer.timeline == [("send_command", ("get_status", {})),
                                    ("send_command", ("stop_feed_assist", {"index": 0})),
                                    ("AFC_error", message)]
        assert printer.afc.error.AFC_error.calls == [
            ((message,), {"pause": True, "gcmd": "callback"})]
        assert printer.gcode.run_script_from_command.calls == []
        assert printer.logger.messages == []

    @pytest.mark.parametrize("state,what", [
        ("tangled_error", "tangled spool"),
        ("assist_error", "feed-assist slip (encoder fell behind the motor)"),
        ("motor_error", "motor error"),
        ("weird_error", "weird_error"),
    ])
    def test_pretty_message_per_state(self, state, what):
        # An unknown state is named as the firmware gave it.
        unit = self._unit()

        unit._handle_encoder_jam("lane2", 1, state)

        assert unit._feed_assist_active == {0}
        assert unit.printer.afc.error.AFC_error.calls == [
            ((ace2_jam_message("lane2", what),), {"pause": True, "gcmd": "callback"})]
        assert unit.printer.logger.messages == []

    def test_stop_assist_exception_is_swallowed(self):
        printer = AcePrinter()
        link = make_fake_ace_connection(ace2=True, printer=printer, cls=self.UnreadableLink)
        unit = self._unit(printer=printer, connection=link)

        unit._handle_encoder_jam("lane1", 0, "stuck_error")

        # Stopping assist raised, and the pause still went through AFC.
        assert unit._feed_assist_active == {0, 1}
        assert link.commands == []
        assert printer.afc.error.AFC_error.calls == [
            ((ace2_jam_message("lane1", "stuck spool (encoder saw no movement while "
                                        "feeding)"),), {"pause": True, "gcmd": "callback"})]
        assert printer.gcode.run_script_from_command.calls == []
        assert printer.logger.messages == []

    def test_afc_error_failure_falls_back_to_gcode_pause(self):
        unit = self._unit()
        printer = unit.printer
        printer.afc.error.AFC_error.raises = RuntimeError("afc down")
        message = ace2_jam_message(
            "lane1", "stuck spool (encoder saw no movement while feeding)")

        unit._handle_encoder_jam("lane1", 0, "stuck_error")

        assert printer.afc.error.AFC_error.calls == [
            ((message,), {"pause": True, "gcmd": "callback"})]
        assert printer.logger.messages == [("error", message)]
        assert printer.gcode.run_script_from_command.calls == [(("PAUSE",), {})]
        assert printer.gcode.run_script.calls == []
        assert unit._feed_assist_active == {1}


class TestAfcACE2MakeConnection:
    def test_builds_ace2_connection(self):
        unit = make_ace2_unit(values={"ace_index": 2, "ace_uid": "11, 22, 33"})
        printer = unit.printer

        conn = unit._make_connection(printer.reactor, "/dev/ttyACE2", printer.logger, 230400)

        assert type(conn) is ACE2Connection
        assert conn._serial_port == "/dev/ttyACE2"
        assert conn._baud_rate == 230400
        # The unit's autodetect binding travels with the connection.
        assert conn._ace_index == 2
        assert conn._ace_uid == (11, 22, 33)
        assert conn._reactor is printer.reactor
        assert conn._logger is printer.logger
        assert conn.connected is False
        assert printer.logger.messages == []


class TestAfcACE2ReaderSiblingSlot:
    def test_pairs_within_range(self):
        # Two readers: slots 0 and 1 share one, slots 2 and 3 the other.
        unit = make_ace2_unit()

        assert [unit._reader_sibling_slot(slot) for slot in range(4)] == [1, 0, 3, 2]

    def test_out_of_range_sibling_returns_none(self):
        unit = make_ace2_unit()

        assert unit._reader_sibling_slot(100) is None
        assert unit._reader_sibling_slot(4) is None
        assert unit._reader_sibling_slot(-1) is None


class TestAce2EncoderScale:
    def test_encoder_scale_constant(self):
        # The encoder reads 1.2342 per commanded mm, so at feed_error_length 185
        # it reaches 228.3: a feed_check_length of 228 fits, 229 never could.
        unit = make_ace2_unit(values={"feed_check_length": 228, "feed_error_length": 185})
        assert (unit.feed_check_length, unit.feed_error_length) == (228, 185)

        with pytest.raises(configparser.Error) as excinfo:
            make_ace2_unit(values={"feed_check_length": 229, "feed_error_length": 185})

        assert str(excinfo.value) == (
            "[AFC_ACE2 Ace2_1] feed_check_length (229) must be < feed_error_length * 1.2342 "
            "= 228, otherwise the encoder can never reach it and every feed raises "
            "FEED_ERROR. Lower feed_check_length to widen tolerance (tolerance_mm ~= "
            "feed_error_length - feed_check_length / 1.2342).")


class TestAfcACE2UsesFirmwareRfid:
    def test_v2_uses_firmware_rfid_false(self):
        # The ACE 2 reads tags host-side, so even on a live link with tag data
        # to give, the startup inventory sends no firmware get_filament_info.
        unit = make_ace2_unit(lanes=["lane1", "lane2"])
        unit._ace.set_reply("get_filament_info", {"index": 0, "sku": "PLA-1", "type": "PLA"})

        unit._sync_inventory()

        assert unit._ace.connected is True
        assert unit._ace.commands == []
        assert unit._slot_inventory == [{}, {}, {}, {}]
        assert unit.printer.logger.messages == []


class TestAfcACE2CmdIdentify:
    def test_registered_for_the_unit(self):
        unit = make_ace2_unit()

        handler = unit.printer.gcode.mux_commands[("AFC_ACE_IDENTIFY", "UNIT", "Ace2_1")]

        assert handler == unit.cmd_AFC_ACE_IDENTIFY

    def test_not_connected(self):
        unit = make_ace2_unit()
        unit._ace.connected = False
        gcmd = make_gcmd()

        unit.cmd_AFC_ACE_IDENTIFY(gcmd)

        assert gcmd.messages == [("info", "ACE not connected")]
        assert unit._ace.commands == []

    def test_without_link(self):
        unit = make_ace2_unit(connection=None)
        gcmd = make_gcmd()

        unit.cmd_AFC_ACE_IDENTIFY(gcmd)

        assert gcmd.messages == [("info", "ACE not connected")]

    def test_success_sends_flash_led(self):
        unit = make_ace2_unit()
        gcmd = make_gcmd()

        unit.cmd_AFC_ACE_IDENTIFY(gcmd)

        assert unit._ace.commands == [("flash_led", {})]
        assert gcmd.messages == [("info", "Ace2_1: blinking its lane LEDs")]
        assert unit.printer.logger.messages == []

    def test_error(self):
        unit = make_ace2_unit()
        unit._ace.set_reply("flash_led", RuntimeError("timed out"))
        gcmd = make_gcmd()

        unit.cmd_AFC_ACE_IDENTIFY(gcmd)

        assert gcmd.messages == [("info", "Error blinking Ace2_1: timed out")]
        assert unit._ace.commands == [("flash_led", {})]


class TestAfcACE2ClearTipSnag:
    #: GET_SENSOR_STATE with slot 3 dragged to the full end, then back at rest.
    CAUGHT = {"slot_sensors": [{"buf_rst": True, "buf_back": False}] * 3
              + [{"buf_rst": False, "buf_back": False}], "buf_feed": True}
    REST = {"slot_sensors": [{"buf_rst": True, "buf_back": False}] * 4, "buf_feed": False}

    @staticmethod
    def _unit(**values: Any) -> Tuple[afcACE2, Any]:
        """
        :param values: [AFC_ACE2] options
        :return tuple: the unit and lane3 (slot 3)
        """
        unit = make_ace2_unit(lanes=[LaneSpec("lane3", slot=3, prep=True)], values=values)
        return unit, unit.lanes["lane3"]

    def test_backs_off_and_logs_the_buffer_before_and_after(self):
        unit, lane = self._unit()
        unit._ace.set_reply("get_sensor_state", self.CAUGHT, self.REST)

        unit._clear_tip_snag(3, lane)

        assert [c for c in unit._ace.commands if c[0] == "unwind_filament"] == [
            ("unwind_filament", {"index": 3, "length": 5.0, "speed": 100.0, "mode": "normal"})]
        assert unit.logger.messages == [
            ("info", "ACE load: lane3 backing off 5mm to free a caught tip "
                     "(buffer buf_rst=0 buf_back=0 bit16=1)"),
            ("debug", "ACE wait: slot 3 short move (5mm) completed before motion was "
                      "observed, treating as done"),
            ("info", "ACE load: lane3 after back-off, buffer buf_rst=1 buf_back=0 bit16=0")]

    def test_settles_before_the_second_read(self):
        unit, lane = self._unit()
        unit._ace.set_reply("get_sensor_state", self.CAUGHT)
        start = unit.afc.reactor.monotonic()

        unit._clear_tip_snag(3, lane)

        reads = [c for c in unit._ace.commands if c[0] == "get_sensor_state"]
        assert len(reads) == 2
        assert unit.afc.reactor.monotonic() - start >= 0.5
        assert unit.logger.messages[-1] == (
            "info", "ACE load: lane3 after back-off, buffer buf_rst=0 buf_back=0 bit16=1")

    def test_unreadable_sensors_still_back_off(self):
        unit, lane = self._unit()
        unit._ace.set_reply("get_sensor_state", RuntimeError("no reply"), self.REST)

        unit._clear_tip_snag(3, lane)

        assert [c[0] for c in unit._ace.commands].count("unwind_filament") == 1
        assert unit.logger.messages[0] == (
            "info", "ACE load: lane3 backing off 5mm to free a caught tip (buffer unread)")

    def test_failed_back_off_warns_and_returns(self):
        unit, lane = self._unit()
        unit._ace.set_reply("get_sensor_state", self.REST)
        unit._ace.set_reply("unwind_filament", RuntimeError("refused"))

        unit._clear_tip_snag(3, lane)

        assert unit.logger.messages[-1] == (
            "warning", "ACE load: lane3 back-off failed: refused")

    def test_zero_length_turns_it_off(self):
        unit, lane = self._unit(snag_backoff_length=0)

        unit._clear_tip_snag(3, lane)

        assert unit._ace.commands == []
        assert unit.logger.messages == []

    def test_not_connected_does_nothing(self):
        unit, lane = self._unit()
        unit._ace.connected = False

        unit._clear_tip_snag(3, lane)

        assert unit._ace.commands == []
        assert unit.logger.messages == []

    def test_load_backs_off_before_each_resend(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane = self._unit(load_approach_length=0, load_retry_timeout=1.0, feed_speed=80)
        lane.hub_obj.afc_bowden_length = 3900.0
        unit._ace.set_reply("get_sensor_state", self.REST)

        def on_move(method: str, params: Dict[str, Any]) -> None:
            """
            :param method: the move
            :param params: its params
            """
            if len([m for m in wire.moves() if m[0] == "feed_filament"]) == 2:
                lane.extruder_obj.tool_start_state = True
        wire = AceP1Wire(unit, on_move=on_move)
        wire.stall(True, False, False)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        feed = ("feed_filament", {"index": 3, "length": 3960.0, "speed": 80.0})
        back = ("unwind_filament", {"index": 3, "length": 5.0, "speed": 100.0, "mode": "normal"})
        push = ("feed_filament", {"index": 3, "length": 20.0, "speed": 25.0})
        assert wire.moves() == [feed, back, feed, push]


class RamStubBuffer:
    """An [AFC_buffer] with type: ace as _ram_to_buffer reads it."""

    type = "ace"

    def __init__(self, **values: Any) -> None:
        self.approach_length = 100.0
        self.poll_interval = 0.1
        self.still_seconds = 0.3
        self.still_eps_mm = 1.0
        self.stall_seconds = 3.0
        self.max_extra_length = 150.0
        self.arrival_timeout = 30.0
        self.engage_extra_seconds = 2.0
        self.engage_push_length = 50.0
        self.engage_retries = 2
        self.advance_state = False
        self.__dict__.update(values)
        self.arrivals: List[Tuple[str, int, float]] = []

    def mark_arrival(self, lane: Any, unit: Any, slot: int, pushed_mm: float) -> None:
        self.arrivals.append((lane.name, slot, pushed_mm))


class TestAfcACE2RamToBuffer:
    @staticmethod
    def sensors(full: bool) -> Dict[str, Any]:
        """
        :param full: the shared full switch
        :return dict: a GET_SENSOR_STATE result
        """
        return {"slot_sensors": [{"buf_rst": not full, "buf_back": False}] * 4,
                "buf_feed": full}

    @staticmethod
    def held(pressed: bool) -> Dict[str, Any]:
        """
        :param pressed: slot 3's own buffer is pressed forward
        :return dict: a GET_SENSOR_STATE result with slot 1 resting full, which holds
            the shared full switch on
        """
        rest = {"buf_rst": True, "buf_back": False}
        forward = {"buf_rst": False, "buf_back": False}
        return {"slot_sensors": [rest, forward, rest, forward if pressed else rest],
                "buf_feed": True}

    @staticmethod
    def feed(*decoders: int) -> List[Dict[str, Any]]:
        """
        :param decoders: slot 3's encoder count, one per read
        :return list: GET_FEED_INFO results
        """
        return [{"feed_info": [{}, {}, {}, {"length": d, "decoder": d, "steps": 0}]}
                for d in decoders]

    def _unit(self, **values: Any) -> Tuple[afcACE2, Any, RamStubBuffer]:
        """
        :param values: RamStubBuffer overrides
        :return tuple: the unit, lane3 and its buffer
        """
        unit = make_ace2_unit(lanes=[LaneSpec("lane3", slot=3, prep=True)])
        lane = unit.lanes["lane3"]
        buf = RamStubBuffer(**values)
        lane.buffer_obj = buf
        lane.extruder_obj.tool_start = "buffer"
        return unit, lane, buf

    def test_ram_buffer_only_for_an_ace_buffer_as_tool_start(self):
        unit, lane, buf = self._unit()
        assert unit._ram_buffer(lane) is buf

        lane.extruder_obj.tool_start = "tool_start_pin"
        assert unit._ram_buffer(lane) is None

        lane.extruder_obj.tool_start = "buffer"
        buf.type = "FPS_PSF"
        assert unit._ram_buffer(lane) is None

    def test_full_and_still_is_arrival(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", *([self.sensors(False)] * 3
                                                 + [self.sensors(True)]))
        unit._ace.set_reply("get_feed_info", *self.feed(0, 20, 40, 45, 45, 45, 45, 45))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 45.0)]
        assert ("start_feed_assist", {"index": 3}) in unit._ace.commands
        assert ("info", "ACE Ace2_1: lane3 reached the extruder, buffer full after 45mm "
                        "of feed assist") in unit.logger.messages

    def test_an_impossible_encoder_read_is_skipped(self):
        # The unit once answered the first read of an assist with its motor at
        # 0 and its encoder at 80883mm.
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", *([self.sensors(False)] * 4
                                                 + [self.sensors(True)]))
        bad = {"feed_info": [{}, {}, {}, {"steps": 6, "decoder": 80883}]}
        unit._ace.set_reply("get_feed_info", *(self.feed(0) + [bad]
                                               + self.feed(20, 40, 45, 45, 45, 45, 45)))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 45.0)]

    def test_another_lane_resting_full_is_not_arrival(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", *([self.held(False)] * 9 + [self.held(True)]))
        # the pause at 10mm is long enough to count as still
        unit._ace.set_reply("get_feed_info",
                            *self.feed(0, 10, 10, 10, 10, 10, 10, 10, 30, 45, 45))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 45.0)]
        assert ("info", "ACE Ace2_1: lane3 reached the extruder, buffer full after 45mm "
                        "of feed assist") in unit.logger.messages

    def test_full_while_still_moving_is_not_arrival_yet(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(True))
        unit._ace.set_reply("get_feed_info", *self.feed(0, 10, 20, 30, 30, 30, 30, 30))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 30.0)]

    def test_a_new_push_counting_from_zero_adds_on(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", *([self.sensors(False)] * 4
                                                 + [self.sensors(True)]))
        unit._ace.set_reply("get_feed_info", *self.feed(0, 20, 25, 5, 12, 12, 12, 12, 12))

        assert unit._ram_to_buffer(3, lane, 100.0) == ""

        assert buf.arrivals == [("lane3", 3, 37.0)]

    def test_still_without_full_is_a_jam(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(False))
        unit._ace.set_reply("get_feed_info", *self.feed(0, 15, 15))

        reason = unit._ram_to_buffer(3, lane, 100.0)

        assert reason == ("the filament stopped after 15mm of feed assist without filling "
                          "the buffer, check for a jam")
        assert buf.arrivals == []
        assert ("stop_feed_assist", {"index": 3}) in unit._ace.commands

    def test_pushing_past_the_approach_gives_up(self):
        unit, lane, buf = self._unit(max_extra_length=20.0)
        unit._ace.set_reply("get_sensor_state", self.sensors(False))
        unit._ace.set_reply("get_feed_info", *self.feed(*range(0, 400, 10)))

        reason = unit._ram_to_buffer(3, lane, 50.0)

        assert reason == ("feed assist pushed 80mm without filling the buffer, check the "
                          "bowden length")
        assert buf.arrivals == []

    def test_times_out_without_readings(self):
        unit, lane, buf = self._unit(arrival_timeout=2.0)
        unit._ace.set_reply("get_sensor_state", RuntimeError("no reply"))

        assert unit._ram_to_buffer(3, lane, 100.0) == (
            "the buffer did not fill within 2s (0mm pushed)")

    def test_assist_that_will_not_start(self):
        unit, lane, buf = self._unit()
        unit._ace.connected = False

        assert unit._ram_to_buffer(3, lane, 100.0) == "feed assist would not start on slot 3"

    def test_load_stops_short_and_skips_the_retry_pulses(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = self._unit()
        unit.load_approach_length = 30.0
        lane.hub_obj.afc_bowden_length = 1800.0
        rams: List[float] = []

        def ram(slot: int, cur_lane: Any, approach: float) -> str:
            rams.append(approach)
            buf.advance_state = True
            return ""
        unit._ram_to_buffer = ram
        unit._confirm_engaged = lambda slot, cur_lane, distance, speed: ""
        wire = AceP1Wire(unit)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        feeds = [m for m in wire.moves() if m[0] == "feed_filament"]
        # The bowden feed stops approach_length short; no approach feed or pulses follow.
        assert [m[1]["length"] for m in feeds] == [1760.0]
        assert rams == [100.0]

    def test_load_fails_when_the_ram_does(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = self._unit()
        lane.hub_obj.afc_bowden_length = 1800.0
        unit._ram_to_buffer = lambda slot, cur_lane, approach: "jammed"
        AceP1Wire(unit)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is False

        failures = unit.afc.error.handle_lane_failure.calls
        assert failures[-1][0][1] == "lane3 did not reach the extruder: jammed"


class TestAfcACE2AdvanceToolStn:
    @staticmethod
    def _unit() -> Tuple[afcACE2, Any, List[Tuple[Any, ...]]]:
        """
        :return tuple: the unit, lane3 with the unit's buffer as its toolhead sensor, and
            the extruder moves made
        """
        unit, lane, _buf = TestAfcACE2RamToBuffer()._unit()
        moves: List[Tuple[Any, ...]] = []
        unit.afc.move_e_pos = lambda *args: moves.append(args)
        return unit, lane, moves

    def test_a_lane_on_the_buffer_gets_the_extruder_move_and_no_feed(self):
        unit, lane, moves = self._unit()
        unit._feed_assist_active.add(3)

        unit._advance_tool_stn(lane, lane.extruder_obj, 3, 72.0)

        assert moves == [(72.0, 25.0, "tool stn")]
        assert unit._ace.commands == []
        assert unit._feed_assist_active == {3}
        assert unit.logger.messages == []

    def test_a_lane_with_its_own_toolhead_sensor_is_fed_alongside(self):
        unit, lane, moves = self._unit()
        lane.extruder_obj.tool_start = "tool_start_pin"

        unit._advance_tool_stn(lane, lane.extruder_obj, 3, 72.0)

        assert moves == [(72.0, 25.0, "tool stn")]
        assert unit._ace.commands[:2] == [
            ("get_status", {}),
            ("feed_filament", {"index": 3, "length": 20.0, "speed": 25.0})]
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 short move (20mm) completed before motion was "
                      "observed, treating as done")]


class TestAfcACE2ConfirmEngaged:
    sensors = staticmethod(TestAfcACE2RamToBuffer.sensors)
    feed = staticmethod(TestAfcACE2RamToBuffer.feed)

    def _unit(self) -> Tuple[afcACE2, Any, RamStubBuffer]:
        """
        :return tuple: the unit, lane3 with assist running on slot 3, and its buffer
        """
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        unit._feed_assist_active.add(3)
        unit._ace.set_reply("get_feed_info", *self.feed(10))
        return unit, lane, buf

    def test_a_drain_confirms_it(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(True), self.sensors(True),
                            self.sensors(False))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == ""

        assert ("info", "ACE Ace2_1: lane3 taken by the extruder, the buffer drained"
                ) in unit.logger.messages

    def test_a_drain_shows_while_another_lane_holds_the_full_switch(self):
        unit, lane, buf = self._unit()
        held = TestAfcACE2RamToBuffer.held
        unit._ace.set_reply("get_sensor_state", held(True), held(True), held(False))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == ""

        assert not [c for c in unit._ace.commands if c[0] == "feed_filament"]
        assert ("info", "ACE Ace2_1: lane3 taken by the extruder, the buffer drained"
                ) in unit.logger.messages

    def test_staying_full_pushes_again_then_fails(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", self.sensors(True))
        moves: List[Tuple[float, float, str]] = []
        unit.afc.move_e_pos = lambda dist, speed, label="", wait_tool=False: moves.append(
            (dist, speed, label))
        start = unit.afc.reactor.monotonic()

        reason = unit._confirm_engaged(3, lane, 36.0, 25.0)

        assert reason == ("the buffer stayed full while the extruder pulled 36mm and after "
                          "2 more pushes, so the filament is stopped short of the gears "
                          "(check for a catch or snag)")
        assert moves == [(36.0, 25.0, "engage retry"), (36.0, 25.0, "engage check")] * 2
        pushes = [c for c in unit._ace.commands if c[0] == "feed_filament"]
        assert pushes == [("feed_filament", {"index": 3, "length": 50.0, "speed": 50.0})] * 2
        # each watch gave the whole tool_stn move (1.44s) plus engage_extra_seconds
        assert unit.afc.reactor.monotonic() - start >= 3 * 3.44
        assert unit._ace.commands[-1] == ("stop_feed_assist", {"index": 3})
        assert [m for m in unit.logger.messages if m[0] == "info"] == [
            ("info", "ACE Ace2_1: lane3 not taken by the extruder yet, pushing 50mm again "
                     "(try 1/2)"),
            ("info", "ACE Ace2_1: lane3 not taken by the extruder yet, pushing 50mm again "
                     "(try 2/2)")]

    def test_a_push_that_gets_it_through_passes(self):
        unit, lane, buf = self._unit()
        unit.afc.move_e_pos = lambda *a, **k: None
        full = [self.sensors(True)] * 40
        unit._ace.set_reply("get_sensor_state", *(full + [self.sensors(False)]))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == ""

        assert len([c for c in unit._ace.commands if c[0] == "feed_filament"]) == 1
        assert unit.logger.messages[-1] == (
            "info", "ACE Ace2_1: lane3 taken by the extruder, the buffer drained")

    def test_a_push_that_stalls_is_stopped(self):
        # The filament is against the gears from the start, so the encoder
        # never counts: at 50mm/s the read 0.125s in shows 6mm of motor alone.
        unit, lane, buf = self._unit()
        buf.poll_interval = 0.125
        run = Ace2GearsRun(unit, speed=50.0, gears=0.0)
        unit.afc.move_e_pos = lambda *a, **k: None

        reason = unit._confirm_engaged(3, lane, 36.0, 25.0)

        assert reason == ("the buffer stayed full while the extruder pulled 36mm and after "
                          "2 more pushes, so the filament is stopped short of the gears "
                          "(check for a catch or snag)")
        push = ("feed_filament", {"index": 3, "length": 50.0, "speed": 50.0})
        assert [c for c in unit._ace.commands
                if c[0] in ("feed_filament", "stop_feed_filament")] == [push, FEED_STOP] * 2
        assert run.count == 6.0

    def test_a_push_that_moves_the_filament_runs_its_length(self):
        unit, lane, buf = self._unit()
        buf.poll_interval = 0.125
        run = Ace2GearsRun(unit, speed=50.0, switches=Ace2GearsRun.FORWARD)
        unit.afc.move_e_pos = lambda *a, **k: None

        unit._confirm_engaged(3, lane, 36.0, 25.0)

        assert len(run.moves()) == 2
        assert run.sent("stop_feed_filament") == 0
        assert (run.count, run.decoder) == (50.0, 50.0)

    def test_no_retries_fails_at_once(self):
        unit, lane, buf = self._unit()
        buf.engage_retries = 0
        unit._ace.set_reply("get_sensor_state", self.sensors(True))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == (
            "the buffer stayed full while the extruder pulled 36mm, so the filament is "
            "stopped short of the gears (check for a catch or snag)")
        assert not [c for c in unit._ace.commands if c[0] == "feed_filament"]

    def test_no_readings_fails(self):
        unit, lane, buf = self._unit()
        unit._ace.set_reply("get_sensor_state", RuntimeError("no reply"))

        assert unit._confirm_engaged(3, lane, 36.0, 25.0) == (
            "the unit's buffer could not be read")

    def test_no_tool_stn_warns_and_passes(self):
        unit, lane, buf = self._unit()

        assert unit._confirm_engaged(3, lane, 0.0, 25.0) == ""

        assert unit.logger.messages[0] == (
            "warning", "ACE Ace2_1: lane3 has no tool_stn move, so there is nothing to "
                       "confirm the extruder took it")

    def test_no_tool_stn_stops_an_assist_the_lane_does_not_keep(self):
        unit, lane, buf = self._unit()
        lane.use_feed_assist = False

        assert unit._confirm_engaged(3, lane, 0.0, 25.0) == ""

        assert unit._ace.commands[-1] == ("stop_feed_assist", {"index": 3})

    def test_a_push_that_fails_is_logged_and_the_check_goes_on(self):
        unit, lane, buf = self._unit()
        buf.engage_retries = 1
        unit._ace.set_reply("get_sensor_state", self.sensors(True))

        def no_move(*args: Any, **kwargs: Any) -> None:
            raise RuntimeError("no extruder")
        unit.afc.move_e_pos = no_move

        reason = unit._confirm_engaged(3, lane, 36.0, 25.0)

        assert reason == ("the buffer stayed full while the extruder pulled 36mm and after "
                          "1 more push, so the filament is stopped short of the gears "
                          "(check for a catch or snag)")
        assert ("warning", "ACE Ace2_1: lane3 push retry failed: no extruder"
                ) in unit.logger.messages
        assert not [c for c in unit._ace.commands if c[0] == "feed_filament"]

    def test_load_fails_when_the_extruder_did_not_take_it(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        lane.hub_obj.afc_bowden_length = 1800.0

        def ram(slot: int, cur_lane: Any, approach: float) -> str:
            buf.advance_state = True
            return ""
        unit._ram_to_buffer = ram
        unit._confirm_engaged = lambda slot, cur_lane, distance, speed: "stayed full"
        AceP1Wire(unit)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is False

        failures = unit.afc.error.handle_lane_failure.calls
        assert failures[-1][0][1] == "lane3 did not take the filament: stayed full"

    @pytest.mark.parametrize("load_to_gears, pulled", [(False, 36.0), (True, 0)])
    def test_load_confirms_over_what_the_extruder_pulled(self, load_to_gears, pulled):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        lane.hub_obj.afc_bowden_length = 1800.0
        lane.extruder_obj.tool_stn = 36.0
        confirmed: List[float] = []

        def ram(slot: int, cur_lane: Any, approach: float) -> str:
            buf.advance_state = True
            return ""

        def confirm(slot: int, cur_lane: Any, distance: float, speed: float) -> str:
            confirmed.append(distance)
            return ""
        unit._ram_to_buffer = ram
        unit._confirm_engaged = confirm
        AceP1Wire(unit)

        assert unit._ace_load_inner(lane, lane.extruder_obj, load_to_gears,
                                    gcmd=make_gcmd()) is True

        # A gear-only load makes no tool_stn move, so it has no pull to confirm.
        assert confirmed == [pulled]


class Ace2GearsRun:
    """
    An ACE 2 feeding slot 3 toward a stop on its path (the extruder gears),
    on the reactor's clock. A feed's motor count runs speed mm a second from
    its command until its length is done, a stop is sent or it reaches
    errors_at, where the slot goes to feed_error. The filament tip follows
    the motor as far as gears, and the encoder counts what the tip moved. Slot
    3's buffer reads pressed forward, with the full switch on, while the tip
    is at the gears (switches instead, when given). An unwind pulls the tip
    back at once and shows as moving for one get_status poll.
    """
    REST = {"buf_rst": True, "buf_back": False}
    FORWARD = {"buf_rst": False, "buf_back": False}
    BACK = {"buf_rst": False, "buf_back": True}

    def __init__(self, unit: afcACE2, speed: float = 80.0, gears: Optional[float] = None,
                 switches: Optional[Dict[str, bool]] = None, starts: bool = True,
                 errors_at: Optional[float] = None) -> None:
        """
        :param unit: unit whose scripted link to drive
        :param speed: mm of motor count a second
        :param gears: mm from the tip's start to the stop, None for no stop
        :param switches: slot 3's buffer switches whatever the tip does
        :param starts: False for a unit that accepts a feed and never runs it
        :param errors_at: motor count at which the feed ends in feed_error
        """
        self.clock = unit.afc.reactor
        self.link = unit._ace
        self.speed = speed
        self.gears = gears
        self.switches = switches
        self.starts = starts
        self.errors_at = errors_at
        self.tip = 0.0
        self.count = 0.0
        self.decoder = 0.0
        self.errored = False
        self._feed: Optional[Tuple[float, float, int, float]] = None
        self._unwind_polls = 0
        self.link.set_reply("feed_filament", self._start_feed)
        self.link.set_reply("unwind_filament", self._unwind)
        self.link.set_reply("get_status", self._status)
        self.link.set_reply("get_sensor_state", self._sensors)
        self.link.set_reply("get_feed_info", self._feed_info)

    def moves(self) -> List[Tuple[str, Dict[str, Any]]]:
        """
        :return list: the feed and unwind commands sent
        """
        return [(m, p) for m, p in self.link.commands
                if m in ("feed_filament", "unwind_filament")]

    def sent(self, method: str) -> int:
        """
        :param method: a command name
        :return int: how many of them were sent
        """
        return len([m for m, _ in self.link.commands if m == method])

    def _advance(self) -> None:
        """
        Bring the running feed up to the reactor's clock.
        """
        if self._feed is None:
            return
        began, total, mark, tip = self._feed
        if any(m == "stop_feed_filament" for m, _ in self.link.commands[mark:]):
            self._feed = None
            return
        count = min(float(int((self.clock.monotonic() - began) * self.speed + 1e-6)), total)
        if (self.errors_at is not None
            and count >= self.errors_at):
            count = self.errors_at
            self.errored = True
        self.count = count
        self.decoder = count if self.gears is None else min(count, max(self.gears - tip, 0.0))
        self.tip = tip + self.decoder
        if (self.errored
            or count >= total):
            self._feed = None

    def _start_feed(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: the feed's params
        :return dict: an empty result
        """
        self._advance()
        self.count = 0.0
        self.decoder = 0.0
        self.errored = False
        self._feed = None
        if self.starts:
            self._feed = (self.clock.monotonic(), float(params["length"]),
                          len(self.link.commands), self.tip)
        return {}

    def _unwind(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: the unwind's params
        :return dict: an empty result
        """
        self._advance()
        self._feed = None
        self.tip -= float(params["length"])
        self._unwind_polls = 1
        return {}

    def _status(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_status params, unused
        :return dict: the unit's status now
        """
        self._advance()
        slots: List[Dict[str, Any]] = [{"index": i, "status": "ready"} for i in range(4)]
        if self.errored:
            slots[3]["slot_status"] = "feed_error"
        if self._unwind_polls:
            self._unwind_polls -= 1
            slots[3]["slot_status"] = "rollback"
            return {"status": "busy", "slots": slots}
        if self._feed is not None:
            slots[3]["slot_status"] = "feeding"
            return {"status": "busy", "slots": slots}
        return {"status": "ready", "slots": slots}

    def _sensors(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_sensor_state params, unused
        :return dict: the buffer switches now
        """
        self._advance()
        at_gears = self.gears is not None and self.tip >= self.gears
        slot = self.switches or (self.FORWARD if at_gears else self.REST)
        return {"slot_sensors": [self.REST] * 3 + [slot], "buf_feed": slot == self.FORWARD}

    def _feed_info(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_feed_info params, unused
        :return dict: slot 3's counts for its current feed
        """
        self._advance()
        return {"feed_info": [{}, {}, {}, {"length": self.count, "decoder": self.decoder}]}


#: _stop_feed_at_sensor's line once a stopped feed reads idle.
FEED_STOPPED = ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor")
FEED_STOP = ("stop_feed_filament", {"index": 3})


def ace2_ram_unit(**values: Any) -> Tuple[afcACE2, Any, RamStubBuffer]:
    """
    :param values: RamStubBuffer overrides
    :return tuple: a unit, its lane3 (slot 3) and the lane's buffer, read
        every 0.125s so a simulated feed's counts come out whole
    """
    return TestAfcACE2RamToBuffer()._unit(**{"poll_interval": 0.125, **values})


class TestAfcACE2WaitForFeedComplete:
    def test_move_without_a_lane_waits_as_the_base_does(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = ace2_ram_unit()
        AceP1Wire(unit)
        unit._ace.unwind_filament(3, 50.0, 100.0)

        assert unit._wait_for_feed_complete(3, 50.0, 100.0) is True

        assert not [c for c in unit._ace.commands if c[0] == "get_feed_info"]

    def test_lane_with_a_toolhead_sensor_waits_as_the_base_does(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = ace2_ram_unit()
        lane.extruder_obj.tool_start = "tool_start_pin"
        AceP1Wire(unit)
        unit._ace.feed_filament(3, 50.0, 100.0)

        assert unit._wait_for_feed_complete(3, 50.0, 100.0, lane) is True

        assert not [c for c in unit._ace.commands if c[0] == "get_feed_info"]

    def test_feed_that_runs_out_is_done(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit)
        unit._ace.feed_filament(3, 200.0, 80.0)

        assert unit._wait_for_feed_complete(3, 200.0, 80.0, lane) is True

        assert run.sent("get_feed_info") > 0
        assert run.sent("stop_feed_filament") == 0
        assert unit._last_move_error is None
        assert unit.logger.messages == []

    def test_feed_that_never_starts_fails(self):
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit, starts=False)
        unit._ace.feed_filament(3, 500.0, 80.0)

        assert unit._wait_for_feed_complete(3, 500.0, 80.0, lane) is False

        assert unit._last_move_error is None
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    @pytest.mark.parametrize("max_extra_length", [150.0, 30.0])
    def test_stall_near_the_end_of_the_feed_is_the_extruder(self, max_extra_length):
        # The gears stop the filament at 1000mm; the next read, at 1010mm, shows it.
        unit, lane, buf = ace2_ram_unit(max_extra_length=max_extra_length)
        run = Ace2GearsRun(unit, gears=1000.0)
        unit._ace.feed_filament(3, 1040.0, 80.0)

        assert unit._wait_for_feed_complete(3, 1040.0, 80.0, lane) is True

        assert run.sent("stop_feed_filament") == 1
        assert unit._last_move_error is None
        assert unit.logger.messages == [
            FEED_STOPPED,
            ("info", "ACE Ace2_1: lane3 stopped by the extruder 30mm before the end of its "
                     "feed")]

    def test_stall_further_from_the_end_is_a_feed_error(self):
        unit, lane, buf = ace2_ram_unit(max_extra_length=29.0)
        run = Ace2GearsRun(unit, gears=1000.0)
        unit._ace.feed_filament(3, 1040.0, 80.0)

        assert unit._wait_for_feed_complete(3, 1040.0, 80.0, lane) is True

        assert run.sent("stop_feed_filament") == 1
        assert unit._last_move_error == "feed_error"
        assert unit.logger.messages == [
            FEED_STOPPED,
            ("warning", "ACE Ace2_1: lane3 stalled against its buffer 1010mm into a 1040mm "
                        "feed")]

    def _load_unit(self, bowden: float) -> Tuple[afcACE2, Any, List[float]]:
        """
        :param bowden: lane3's hub afc_bowden_length
        :return tuple: a unit feeding at 80mm/s, its lane3 and the approach
            lengths _ram_to_buffer was called with
        """
        unit, lane, buf = ace2_ram_unit()
        unit.feed_speed = 80.0
        lane.hub_obj.afc_bowden_length = bowden
        rams: List[float] = []

        def ram(slot: int, cur_lane: Any, approach: float) -> str:
            rams.append(approach)
            buf.advance_state = True
            return ""
        unit._ram_to_buffer = ram
        unit._confirm_engaged = lambda slot, cur_lane, distance, speed: ""
        return unit, lane, rams

    def test_load_takes_a_stall_at_the_extruder_as_arrival(self):
        # lane3 is not staged, so its 60mm dist_hub is added: a 1000mm feed
        # that the gears stop at 980mm.
        unit, lane, rams = self._load_unit(1040.0)
        run = Ace2GearsRun(unit, gears=980.0)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        assert run.moves() == [("feed_filament", {"index": 3, "length": 1000.0, "speed": 80.0})]
        assert run.sent("stop_feed_filament") == 1
        assert rams == [100.0]
        assert ("info", "ACE Ace2_1: lane3 stopped by the extruder 10mm before the end of its "
                        "feed") in unit.logger.messages

    def test_load_backs_off_and_resends_after_a_stall_far_from_the_end(self):
        # A 1900mm feed the gears stop at 1000mm: stopped at 1010mm, backed off
        # 5mm, and each resend of what is left stalls 20mm in.
        unit, lane, rams = self._load_unit(1940.0)
        run = Ace2GearsRun(unit, gears=1000.0)

        assert unit._ace_load_inner(lane, lane.extruder_obj, gcmd=make_gcmd()) is True

        back = ("unwind_filament", {"index": 3, "length": 5.0, "speed": 100.0, "mode": "normal"})
        assert run.moves() == [
            ("feed_filament", {"index": 3, "length": 1900.0, "speed": 80.0}), back,
            ("feed_filament", {"index": 3, "length": 890.0, "speed": 80.0}), back,
            ("feed_filament", {"index": 3, "length": 870.0, "speed": 80.0})]
        assert run.sent("stop_feed_filament") == 3
        assert rams == [100.0]
        infos = [m for level, m in unit.logger.messages
                 if level == "info" and "feed error" in m]
        assert infos == [
            "ACE load: lane3 hit a feed error after 1010mm, feeding the remaining 890mm again",
            "ACE load: lane3 hit a feed error after 20mm, feeding the remaining 870mm again"]


class TestAfcACE2WatchFeed:
    @staticmethod
    def frame(moving: bool, error: bool = False) -> Dict[str, Any]:
        """
        :param moving: slot 3 is feeding
        :param error: slot 3 reports feed_error
        :return dict: a get_status result
        """
        slots: List[Dict[str, Any]] = [{"index": i, "status": "ready"} for i in range(4)]
        if moving:
            slots[3]["slot_status"] = "feeding"
        if error:
            slots[3]["slot_status"] = "feed_error"
        return {"status": "busy" if moving else "ready", "slots": slots}

    def test_stall_with_the_buffer_pressed_stops_the_feed(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, gears=200.0)
        unit._last_move_error = "feed_error"
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 500.0, 80.0)

        done, stall = unit._watch_feed(3, 500.0, 80.0, buf)

        # 10mm a read: the read at 210mm is the first with the encoder stopped.
        assert done is True
        assert stall == {"full": True, "rest": False, "back": False, "decoder": 200,
                         "length": 210.0}
        assert run.sent("stop_feed_filament") == 1
        # 21 reads apart 0.125s, then the 0.3s the stop takes to confirm.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(2.925)
        assert unit._last_move_error is None
        assert unit.logger.messages == [FEED_STOPPED]

    @pytest.mark.parametrize("switches", [Ace2GearsRun.REST, Ace2GearsRun.BACK])
    def test_stall_without_the_buffer_pressed_runs_on(self, switches):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, gears=200.0, switches=switches)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 300.0, 80.0)

        assert unit._watch_feed(3, 300.0, 80.0, buf) == (True, None)

        assert run.sent("stop_feed_filament") == 0
        assert run.count == 300.0
        # The motor is done at 3.75s; the polls at 4.0s and 4.5s read idle.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(4.5)
        assert unit.logger.messages == []

    def test_buffer_pressed_with_the_filament_moving_runs_on(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, switches=Ace2GearsRun.FORWARD)
        unit._ace.feed_filament(3, 300.0, 80.0)

        assert unit._watch_feed(3, 300.0, 80.0, buf) == (True, None)

        assert run.sent("stop_feed_filament") == 0
        assert (run.count, run.decoder) == (300.0, 300.0)

    def test_unreadable_buffer_runs_on(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, gears=200.0)
        unit._ace.set_reply("get_sensor_state", RuntimeError("no answer"))
        unit._ace.feed_filament(3, 300.0, 80.0)

        assert unit._watch_feed(3, 300.0, 80.0, buf) == (True, None)

        assert run.sent("stop_feed_filament") == 0
        assert unit.logger.messages == []

    def test_link_down_fails_at_once(self):
        unit, lane, buf = ace2_ram_unit()
        unit._last_move_error = "feed_error"
        unit._ace.connected = False

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (False, None)

        assert unit._last_move_error is None
        assert unit._ace.commands == []

    def test_no_link_fails_at_once(self):
        unit, lane, buf = ace2_ram_unit()
        start = unit.afc.reactor.monotonic()
        unit._ace = None

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (False, None)

        assert unit.afc.reactor.monotonic() == start

    def test_feed_that_never_moves_fails_after_the_departure_timeout(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, starts=False)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 500.0, 80.0)

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (False, None)

        assert unit.afc.reactor.monotonic() - start == pytest.approx(3.0)
        # Before motion shows the status is due every 0.2s, so on every other read.
        assert run.sent("get_status") == 13
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    @pytest.mark.parametrize("length", [20.0, 160.0])
    def test_short_feed_that_was_never_seen_moving_is_done(self, length):
        # Up to 2s of feed at 80mm/s can run between two reads of a slow link.
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit, starts=False)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, length, 80.0)

        assert unit._watch_feed(3, length, 80.0, buf) == (True, None)

        assert unit.afc.reactor.monotonic() - start == pytest.approx(3.0)
        assert unit.logger.messages == [
            ("debug", f"ACE wait: slot 3 short feed ({int(length)}mm) completed before motion "
                      f"was observed, treating as done")]

    def test_short_feed_with_the_slot_in_error_fails(self):
        unit, lane, buf = ace2_ram_unit()
        unit._ace.set_reply("get_status", self.frame(False, error=True))

        assert unit._watch_feed(3, 20.0, 80.0, buf) == (False, None)

        assert unit._last_move_error == "feed_error"
        assert unit.logger.messages == [
            ("warning", "ACE Ace2_1: slot 3 reported feed_error"),
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    def test_short_feed_with_the_status_unreadable_fails(self):
        unit, lane, buf = ace2_ram_unit()
        unit._ace.set_reply("get_status", RuntimeError("no answer"))

        assert unit._watch_feed(3, 20.0, 80.0, buf) == (False, None)

        assert unit._last_move_error is None
        assert unit.logger.messages == [
            ("debug", "ACE wait: slot 3 never reported motion after its feed command")]

    def test_error_the_unit_reports_during_the_feed_is_noted(self):
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit, errors_at=100.0)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 500.0, 80.0)

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (True, None)

        # The unit ends the feed at 1.25s; the polls at 1.5s and 2.0s read idle.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(2.0)
        assert run.sent("stop_feed_filament") == 0
        assert unit._last_move_error == "feed_error"
        assert unit.logger.messages == [("warning", "ACE Ace2_1: slot 3 reported feed_error")]

    def test_error_only_the_heartbeat_saw_is_noted(self):
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit)
        unit._cached_hw_status = self.frame(False, error=True)
        unit._hw_status_time = unit.afc.reactor.monotonic() + 0.001
        unit._ace.feed_filament(3, 100.0, 80.0)

        assert unit._watch_feed(3, 100.0, 80.0, buf) == (True, None)

        assert unit._last_move_error == "feed_error"
        assert unit.logger.messages == [("warning", "ACE Ace2_1: slot 3 reported feed_error")]

    @pytest.mark.parametrize("age", [0.0, None])
    def test_heartbeat_frame_from_before_the_feed_is_ignored(self, age):
        unit, lane, buf = ace2_ram_unit()
        Ace2GearsRun(unit)
        unit._cached_hw_status = self.frame(False, error=True)
        unit._hw_status_time = None if age is None else unit.afc.reactor.monotonic() - age
        unit._ace.feed_filament(3, 100.0, 80.0)

        assert unit._watch_feed(3, 100.0, 80.0, buf) == (True, None)

        assert unit._last_move_error is None
        assert unit.logger.messages == []

    @pytest.mark.parametrize("speed, max_wait", [
        (500.0, 16.5),      # bounded by the 100mm/s ceiling: 1s of feed
        (50.0, 18.0),       # 2s of feed
        (0.5, 165.0),       # never slower than 1mm/s: 100s of feed
    ])
    def test_feed_that_never_ends_times_out(self, speed, max_wait):
        unit, lane, buf = ace2_ram_unit()
        unit._ace.set_reply("get_status", self.frame(True))
        start = unit.afc.reactor.monotonic()

        assert unit._watch_feed(3, 100.0, speed, buf) == (False, None)

        # The first read past half as long again as the feed should take, plus 15s.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(max_wait + 0.125)
        assert unit.logger.messages == [
            ("debug", f"ACE wait: timeout waiting for slot 3 movement ({max_wait}s)")]

    def test_one_idle_read_between_moving_ones_does_not_end_it(self):
        unit, lane, buf = ace2_ram_unit()
        unit._ace.set_reply("get_status", self.frame(True), self.frame(False), self.frame(True),
                            self.frame(False))
        start = unit.afc.reactor.monotonic()

        assert unit._watch_feed(3, 500.0, 80.0, buf) == (True, None)

        # Polled every 0.5s once moving: the fourth and fifth polls read idle.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(2.0)
        assert len([c for c in unit._ace.commands if c[0] == "get_status"]) == 5

    @pytest.mark.parametrize("poll_interval, polls, seconds", [(0.5, 7, 3.0), (1.0, 5, 4.0)])
    def test_status_is_polled_at_the_poll_interval_once_moving(self, poll_interval, polls,
                                                                seconds):
        # A 200mm feed is done at 2.5s; two idle polls after that end the wait.
        unit, lane, buf = ace2_ram_unit()
        run = Ace2GearsRun(unit)
        start = unit.afc.reactor.monotonic()
        unit._ace.feed_filament(3, 200.0, 80.0)

        assert unit._watch_feed(3, 200.0, 80.0, buf, poll_interval) == (True, None)

        assert unit.afc.reactor.monotonic() - start == pytest.approx(seconds)
        assert run.sent("get_status") == polls

    @pytest.mark.parametrize("read_every, reads", [(0.125, 25), (0.25, 13)])
    def test_buffer_is_read_at_its_own_poll_interval(self, read_every, reads):
        unit, lane, buf = ace2_ram_unit(poll_interval=read_every)
        run = Ace2GearsRun(unit)
        unit._ace.feed_filament(3, 200.0, 80.0)

        assert unit._watch_feed(3, 200.0, 80.0, buf) == (True, None)

        # 3s of waiting, read at both ends.
        assert run.sent("get_feed_info") == reads


class TestAfcACE2CalibrateBowdenInner:
    def _unit(self, staged: bool = True) -> Tuple[afcACE2, Any, RamStubBuffer, List[Any]]:
        """
        A unit whose feed to the gears and measured unwind are stand-ins: the
        filament touches the gears 1735mm into the feed, the encoder counts
        1669mm in all, and an unwind covers 1mm for every 1.02 it is told.

        :param staged: lane3 is staged at its hub
        :return tuple: the unit, lane3, its buffer and the stand-ins' calls
        """
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit(approach_length=30.0)
        lane.loaded_to_hub = staged
        lane.hub_obj.fullname = "AFC_hub Ace2_1_hub"
        calls: List[Any] = []

        def feed_to_gears(slot: int, buffer: Any, max_distance: float) -> Tuple[float, float, str]:
            calls.append(("feed", slot, buffer, max_distance))
            return 1735.0, 1669.0, ""

        def unwind_measured(slot: int, distance: float) -> float:
            calls.append(("unwind", slot, distance))
            return 1.02
        unit._feed_to_gears = feed_to_gears
        unit._unwind_measured = unwind_measured
        return unit, lane, buf, calls

    def test_lane_with_a_toolhead_sensor_calibrates_to_it(self):
        unit, lane, buf, calls = self._unit()
        lane.extruder_obj.tool_start = "tool_start_pin"
        lane.extruder_obj.fila_tool_start = types.SimpleNamespace(
            runout_buttun_state=1, runout_helper=types.SimpleNamespace(filament_present=False))

        result = unit._calibrate_bowden_inner(lane, lane.hub_obj, 3)

        # The base calibration ran and found its sensor already triggered.
        assert result == (False, "Toolhead sensor already triggered, unload first", 0)
        assert calls == []

    def test_filament_already_at_the_extruder_bails(self):
        unit, lane, buf, calls = self._unit()
        buf.advance_state = True

        result = unit._calibrate_bowden_inner(lane, lane.hub_obj, 3)

        assert result == (False, "Filament is already at the extruder, unload first", 0)
        assert calls == []
        assert unit.logger.messages == []

    def test_staged_lane_saves_both_lengths(self):
        unit, lane, buf, calls = self._unit()
        hub = lane.hub_obj

        ok, msg, dist = unit._calibrate_bowden_inner(lane, hub, 3)

        # Load: contact 1735 + 35 of press + the 30mm approach the load holds back.
        # Unload: (1669 counted - 40 of take-up) * 1.02.
        assert (ok, dist) == (True, 1800.0)
        assert msg == ("afc_bowden_length calibration: 1800.0mm (was 900.0mm), "
                       "afc_unload_bowden_length: 1661.58mm (was 900.0mm)")
        assert hub.afc_bowden_length == 1800.0
        assert hub.afc_unload_bowden_length == 1661.58
        # All the encoder counted is unwound, then the 2% that unwind fell short.
        assert calls == [("feed", 3, buf, 6000), ("unwind", 3, 1669.0),
                         ("unwind", 3, pytest.approx(33.38))]
        assert unit.afc.function.ConfigRewrite.calls == [
            (("AFC_hub Ace2_1_hub", "afc_bowden_length", 1800.0,
              "\n afc_bowden_length: New: 1800.0 Old: 900.0"), {}),
            (("AFC_hub Ace2_1_hub", "afc_unload_bowden_length", 1661.58,
              "\n afc_unload_bowden_length: New: 1661.58 Old: 900.0"), {})]
        assert unit.logger.messages == [
            ("raw", "Calibrating afc_bowden_length for lane3 on its buffer and encoder "
                    "(max 6000mm)")]

    def test_lane_not_staged_takes_dist_hub_off_both(self):
        unit, lane, buf, calls = self._unit(staged=False)
        hub = lane.hub_obj

        ok, msg, dist = unit._calibrate_bowden_inner(lane, hub, 3)

        # Its loads and unloads add dist_hub (60) to the saved lengths.
        assert (ok, dist) == (True, 1740.0)
        assert hub.afc_bowden_length == 1740.0
        assert hub.afc_unload_bowden_length == 1601.58

    def test_failed_feed_unwinds_and_saves_nothing(self):
        unit, lane, buf, calls = self._unit()
        hub = lane.hub_obj
        unit._feed_to_gears = lambda slot, buffer, max_distance: (
            820.0, 790.0, "the feed stopped after 830mm")

        result = unit._calibrate_bowden_inner(lane, hub, 3)

        assert result == (
            False, "lane3 did not reach the extruder: the feed stopped after 830mm", 820.0)
        assert calls == [("unwind", 3, 790.0), ("unwind", 3, pytest.approx(15.8))]
        assert hub.afc_bowden_length == 900.0
        assert hub.afc_unload_bowden_length == 900.0
        assert unit.afc.function.ConfigRewrite.calls == []

    def test_stops_feed_assist_on_the_other_slots_only(self):
        unit, lane, buf, calls = self._unit()
        unit._feed_assist_active.update({1, 3})

        unit._calibrate_bowden_inner(lane, lane.hub_obj, 3)

        assert [c for c in unit._ace.commands if c[0] == "stop_feed_assist"] == [
            ("stop_feed_assist", {"index": 1})]
        assert unit._feed_assist_active == {3}


class TestAfcACE2FeedToGears:
    REST = {"buf_rst": True, "buf_back": False}
    FORWARD = {"buf_rst": False, "buf_back": False}
    BACK = {"buf_rst": False, "buf_back": True}
    #: The feed a calibration sends: the whole cap at the default feed_speed.
    FEED = ("feed_filament", {"index": 3, "length": 6000, "speed": 100.0})
    STOPPED = ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor")

    def _unit(self, switches: List[Dict[str, bool]], counts: List[Tuple[int, int]],
              after_stop: Tuple[int, int] = (0, 0)) -> Tuple[afcACE2, RamStubBuffer, Any]:
        """
        A unit with lane3 on slot 3 whose buffer and feed counts are read from
        the lists, one entry per read with the last repeating. The first read
        is the one before the feed.

        :param switches: slot 3's buffer switches per read
        :param counts: slot 3's (length, decoder) per read
        :param after_stop: its (length, decoder) once the feed is stopped
        :return tuple: the unit, lane3's buffer and the wire
        """
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        wire = AceP1Wire(unit)
        queue = list(counts)

        def feed_info(params: Dict[str, Any]) -> Dict[str, Any]:
            if ("stop_feed_filament", {"index": 3}) in unit._ace.commands:
                length, decoder = after_stop
            else:
                length, decoder = queue.pop(0) if len(queue) > 1 else queue[0]
            return {"feed_info": [{}, {}, {}, {"length": length, "decoder": decoder}]}
        unit._ace.set_reply("get_sensor_state", *[
            {"slot_sensors": [self.REST] * 3 + [state], "buf_feed": False} for state in switches])
        unit._ace.set_reply("get_feed_info", feed_info)
        return unit, buf, wire

    def test_pressed_with_the_encoder_stopped_under_the_motor_is_arrival(self):
        # Free to 200mm, pressed by drag at 300mm, then the encoder all but
        # stops while the motor runs on.
        unit, buf, wire = self._unit(
            [self.REST, self.REST, self.REST, self.FORWARD],
            [(0, 0), (100, 96), (200, 192), (300, 288), (310, 290), (320, 291), (330, 291),
             (340, 291), (350, 291), (360, 291)],
            after_stop=(365, 292))

        # 300mm is the last count with the filament moving freely; the encoder's
        # total is read once the feed has stopped.
        assert unit._feed_to_gears(3, buf, 6000) == (300.0, 292.0, "")

        assert wire.moves() == [self.FEED]
        assert ("stop_feed_filament", {"index": 3}) in unit._ace.commands
        assert unit.logger.messages == [self.STOPPED]

    def test_a_check_that_sees_the_filament_ends_the_feed(self):
        unit, buf, wire = self._unit(
            [self.REST], [(0, 0), (100, 96), (200, 192), (300, 288)], after_stop=(215, 205))
        looks = iter([False, False, True])

        # Seen on the third look, after two reads of filament that moves freely.
        assert unit._feed_to_gears(3, buf, 6000, lambda: next(looks)) == (200.0, 205.0, "")

        assert wire.moves() == [self.FEED]
        assert ("stop_feed_filament", {"index": 3}) in unit._ace.commands
        assert unit.logger.messages == [self.STOPPED]

    def test_a_check_that_sees_nothing_leaves_the_feed_to_end_at_the_gears(self):
        unit, buf, wire = self._unit(
            [self.REST, self.REST, self.REST, self.FORWARD],
            [(0, 0), (100, 96), (200, 192), (300, 288), (310, 290), (320, 291), (330, 291),
             (340, 291), (350, 291), (360, 291)],
            after_stop=(365, 292))

        assert unit._feed_to_gears(3, buf, 6000, lambda: False) == (300.0, 292.0, "")

    def test_buffer_not_at_rest_before_the_feed_bails(self):
        unit, buf, wire = self._unit([self.FORWARD], [(0, 0)])

        assert unit._feed_to_gears(3, buf, 6000) == (
            0.0, 0.0, "its buffer is not at rest, unload the lane first")

        assert wire.moves() == []
        assert unit.logger.messages == []

    def test_unreadable_buffer_before_the_feed_bails(self):
        unit, buf, wire = self._unit([self.REST], [(0, 0)])
        unit._ace.set_reply("get_sensor_state", RuntimeError("no answer"))

        assert unit._feed_to_gears(3, buf, 6000) == (
            0.0, 0.0, "its buffer is not at rest, unload the lane first")

        assert wire.moves() == []

    def test_refused_feed_is_reported(self):
        unit, buf, wire = self._unit([self.REST], [(0, 0)])
        wire.fail("feed_filament", RuntimeError("FORBIDDEN"))

        assert unit._feed_to_gears(3, buf, 6000) == (
            0.0, 0.0, "the feed did not start: FORBIDDEN")

        assert ("stop_feed_filament", {"index": 3}) not in unit._ace.commands

    def test_encoder_stopping_with_the_motor_is_not_arrival(self):
        # The unit ends the feed at 500mm with the buffer pressed by drag: the
        # motor and the encoder stop together, so nothing slipped.
        unit, buf, wire = self._unit(
            [self.REST, self.REST, self.FORWARD],
            [(0, 0), (250, 240), (500, 480)], after_stop=(500, 480))

        assert unit._feed_to_gears(3, buf, 6000) == (
            500.0, 480.0, "the feed stopped after 500mm")

        assert unit.logger.messages == [self.STOPPED]

    def test_slipping_without_the_buffer_pressed_is_not_arrival(self):
        # The motor runs on to 530mm with the encoder stopped and the buffer at
        # rest: the filament is held before the buffer, not at the gears.
        unit, buf, wire = self._unit(
            [self.REST],
            [(0, 0), (250, 240), (500, 480), (510, 480), (520, 480), (530, 480)],
            after_stop=(530, 480))

        assert unit._feed_to_gears(3, buf, 6000) == (
            500.0, 480.0, "the feed stopped after 530mm")

    def test_buffer_pulled_back_is_not_pressed(self):
        unit, buf, wire = self._unit(
            [self.REST, self.REST, self.BACK],
            [(0, 0), (250, 240), (500, 480), (510, 480), (520, 480), (530, 480)],
            after_stop=(530, 480))

        assert unit._feed_to_gears(3, buf, 6000) == (
            500.0, 480.0, "the feed stopped after 530mm")

    def test_slip_that_ends_starts_the_wait_over(self):
        # One slow read at 310mm, then the filament moves freely again to 500mm
        # before it stops for good.
        unit, buf, wire = self._unit(
            [self.REST, self.FORWARD],
            [(0, 0), (300, 288), (310, 290), (400, 380), (500, 476), (510, 477), (520, 477),
             (530, 477), (540, 477), (550, 477), (560, 477)],
            after_stop=(565, 478))

        assert unit._feed_to_gears(3, buf, 6000) == (500.0, 478.0, "")

    def test_unreadable_reads_are_skipped(self):
        unit, buf, wire = self._unit(
            [self.REST, self.FORWARD],
            [(0, 0), (300, 288), (310, 290), (320, 291), (330, 291), (340, 291), (350, 291),
             (360, 291)],
            after_stop=(365, 292))
        sensors = {"slot_sensors": [self.REST] * 3 + [self.FORWARD], "buf_feed": False}
        rest = {"slot_sensors": [self.REST] * 4, "buf_feed": False}
        unit._ace.set_reply("get_sensor_state", rest, sensors, RuntimeError("no answer"),
                            sensors)

        assert unit._feed_to_gears(3, buf, 6000) == (300.0, 292.0, "")

    def test_buffer_never_readable_gives_up_at_the_deadline(self):
        unit, buf, wire = self._unit([self.REST], [(0, 0)])
        rest = {"slot_sensors": [self.REST] * 4, "buf_feed": False}
        unit._ace.set_reply("get_sensor_state", rest, RuntimeError("no answer"))
        start = unit.afc.reactor.monotonic()

        assert unit._feed_to_gears(3, buf, 100) == (
            0.0, 0.0, "no arrival after 0mm, the unit's buffer could not be read")

        # Twice the 1s the feed should take, plus 15s, then the 0.3s stop check.
        assert unit.afc.reactor.monotonic() - start == pytest.approx(17.4, abs=0.15)
        assert ("stop_feed_filament", {"index": 3}) in unit._ace.commands

    def test_unreadable_after_the_stop_keeps_the_last_count(self):
        unit, buf, wire = self._unit(
            [self.REST, self.FORWARD],
            [(0, 0), (300, 288), (310, 290), (320, 291), (330, 291), (340, 291), (350, 291),
             (360, 291)])
        feed_info = unit._ace.replies["get_feed_info"][0]

        def until_stopped(params: Dict[str, Any]) -> Dict[str, Any]:
            if ("stop_feed_filament", {"index": 3}) in unit._ace.commands:
                raise RuntimeError("no answer")
            return feed_info(params)
        unit._ace.set_reply("get_feed_info", until_stopped)

        assert unit._feed_to_gears(3, buf, 6000) == (300.0, 291.0, "")


class TestAfcACE2UnwindMeasured:
    UNWIND = ("unwind_filament", {"index": 3, "length": 1000.0, "speed": 100.0,
                                  "mode": "normal"})

    def _unit(self, decoder: Any = -980) -> Tuple[afcACE2, Any]:
        """
        :param decoder: slot 3's encoder count read after the unwind
        :return tuple: the unit with lane3 on slot 3, and the wire
        """
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        wire = AceP1Wire(unit)
        unit._ace.set_reply("get_sensor_state", TestAfcACE2ClearTipSnag.REST)
        # The unit counts the 1000mm unwind on its motor as well.
        unit._ace.set_reply("get_feed_info", {"feed_info": [{}, {}, {},
                                                            {"length": 1000, "decoder": decoder}]})
        return unit, wire

    def test_under_a_millimetre_is_left(self):
        unit, wire = self._unit()

        assert unit._unwind_measured(3, 0.5) == 1.0

        assert wire.moves() == []
        assert unit.logger.messages == []

    def test_returns_commanded_per_counted(self):
        unit, wire = self._unit(decoder=-980)

        # Told 1000mm, the encoder counted 980 back.
        assert unit._unwind_measured(3, 1000.0) == 1000.0 / 980.0

        assert wire.moves() == [self.UNWIND]
        assert unit.logger.messages == [("info", "ACE calibrate: unwinding 1000mm")]

    def test_reads_the_count_as_the_unit_reports_it(self):
        # A backwards count arrives wrapped as an unsigned 64-bit value.
        unit, wire = self._unit(decoder=(1 << 64) - 980)

        assert unit._unwind_measured(3, 1000.0) == 1000.0 / 980.0

    def test_failed_unwind_is_logged(self):
        unit, wire = self._unit()
        wire.fail("unwind_filament", RuntimeError("unwind boom"))

        assert unit._unwind_measured(3, 1000.0) == 1.0

        assert unit.logger.messages == [
            ("info", "ACE calibrate: unwinding 1000mm"),
            ("error", "ACE calibrate: unwind failed: unwind boom")]

    def test_unreadable_count_reads_one(self):
        unit, wire = self._unit()
        unit._ace.set_reply("get_feed_info", RuntimeError("no answer"))

        assert unit._unwind_measured(3, 1000.0) == 1.0

        assert wire.moves() == [self.UNWIND]

    def test_count_that_did_not_go_back_reads_one(self):
        unit, wire = self._unit(decoder=12)

        assert unit._unwind_measured(3, 1000.0) == 1.0

    @pytest.mark.parametrize("decoder", [-1200, -800])
    def test_implausible_count_reads_one(self, decoder):
        # More than a tenth over or under what the unwind was told.
        unit, wire = self._unit(decoder=decoder)

        assert unit._unwind_measured(3, 1000.0) == 1.0


class Ace2HubRun:
    """
    An ACE 2 moving slot 3's filament past a real hub switch, a step per
    get_status poll: each poll of a running move covers per_poll mm until the
    move's length is done or a stop was sent, and the switch reads pressed
    while the tip is at or past it. get_feed_info reports the unit's count of
    the move on slot 3.
    """
    _MOVES = ("feed_filament", "unwind_filament")

    def __init__(self, unit: afcACE2, hub: Any, switch_at: float, tip: float = 0.0,
                 per_poll: float = 10.0, starts: bool = True) -> None:
        """
        :param unit: unit whose scripted link to drive
        :param hub: hub whose state the switch drives
        :param switch_at: mm from the slot to the switch
        :param tip: mm from the slot to the tip at the start
        :param per_poll: mm a running move covers per get_status poll
        :param starts: False for a unit that accepts a move and never runs it
        """
        self.link = unit._ace
        self.hub = hub
        self.switch_at = switch_at
        self.tip = tip
        self.per_poll = per_poll
        self.starts = starts
        self.count = 0.0
        self._move: Optional[List[Any]] = None
        hub.state = tip >= switch_at
        for method in self._MOVES:
            self.link.set_reply(method, self._mover(method))
        self.link.set_reply("get_status", self.status)
        self.link.set_reply("get_feed_info", self._feed_info)

    def moves(self) -> List[Tuple[str, Dict[str, Any]]]:
        """
        :return list: the feed and unwind commands sent
        """
        return [(m, p) for m, p in self.link.commands if m in self._MOVES]

    def sent(self, method: str) -> int:
        """
        :param method: a command name
        :return int: how many of them were sent
        """
        return len([m for m, _ in self.link.commands if m == method])

    def _mover(self, method: str) -> Any:
        """
        :param method: the move method the reply answers
        :return Callable: the scripted reply
        """
        def reply(params: Dict[str, Any]) -> Dict[str, Any]:
            """
            :param params: the move's params
            :return dict: an empty result
            """
            self.count = 0.0
            if self.starts:
                direction = 1.0 if method == "feed_filament" else -1.0
                self._move = [direction, float(params["length"]), len(self.link.commands)]
            return {}
        return reply

    def status(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_status params, unused
        :return dict: the unit's status now, after the running move's next step
        """
        slots: List[Dict[str, Any]] = [{"index": i, "status": "ready"} for i in range(4)]
        if self._move is not None:
            direction, left, mark = self._move
            stopped = any(m == "stop_feed_filament" for m, _ in self.link.commands[mark:])
            step = min(self.per_poll, left)
            if (stopped
                or step <= 0):
                self._move = None
            else:
                self.tip += direction * step
                self.count += step
                self._move[1] = left - step
                self.hub.state = self.tip >= self.switch_at
                slots[3]["slot_status"] = "feeding" if direction > 0 else "rollback"
                return {"status": "busy", "slots": slots}
        return {"status": "ready", "slots": slots}

    def _feed_info(self, params: Dict[str, Any]) -> Dict[str, Any]:
        """
        :param params: get_feed_info params, unused
        :return dict: slot 3's count of its last move
        """
        return {"feed_info": [{}, {}, {}, {"length": self.count}]}


def ace2_real_hub_unit(staged: bool = False, clear: float = 65.0,
                       **kwargs: Any) -> Tuple[afcACE2, Any]:
    """
    :param staged: lane3 is staged at its hub
    :param clear: the hub's hub_clear_move_dis
    :param kwargs: make_ace2_unit keywords
    :return tuple: a unit whose lane3 (slot 3, dist_hub 250) runs through a
        hub with a real switch, and lane3
    """
    printer = make_ace_printer()
    printer.add_hub("hub1", switch_pin="PA1", hub_clear_move_dis=clear)
    unit = make_ace2_unit(lanes=[LaneSpec("lane3", slot=3, prep=True, load=staged,
                                          values={"hub": "hub1", "dist_hub": 250})],
                          printer=printer, **kwargs)
    return unit, unit.lanes["lane3"]


class TestAfcACE2CalibrateHubInner:
    #: The first line of every counted pass.
    START = ("raw", "Calibrating dist_hub for lane3 on the unit's feed count (max 4000mm)")
    UNREPORTED = (False, "The unit did not report how far it moved the lane, dist_hub is "
                         "unchanged.", 0.0)

    @staticmethod
    def _unit(runs: List[Tuple[Optional[float], bool]], staged: bool = False,
              clear: float = 65.0, **kwargs: Any) -> Tuple[afcACE2, Any, List[Any]]:
        """
        A unit whose moves to the hub switch are stand-ins: each answers with
        the next entry of runs, the mm the unit counted and the switch's
        state once the move is over.

        :param runs: (count, switch state after the move) per move, in order
        :param staged: lane3 is staged at its hub
        :param clear: the hub's hub_clear_move_dis
        :param kwargs: make_ace2_unit keywords
        :return tuple: the unit, lane3 and the stand-in's calls
        """
        unit, lane = ace2_real_hub_unit(staged=staged, clear=clear, **kwargs)
        calls: List[Any] = []
        queue = list(runs)

        def run(slot: int, hub: Any, distance: float, speed: float,
                until: Optional[bool]) -> Optional[float]:
            calls.append((slot, hub, distance, speed, until))
            count, hub.state = queue.pop(0)
            return count
        unit._run_to_hub_switch = run
        return unit, lane, calls

    def test_virtual_hub_is_left_to_the_base(self):
        unit = make_ace2_unit(lanes=[LaneSpec("lane3", slot=3, prep=True)])
        lane = unit.lanes["lane3"]

        assert unit._calibrate_hub_inner(lane) == (
            False, "Physical hub sensor required for calibration", 0)

        assert unit._ace.commands == []
        assert unit.logger.messages == []

    def test_switch_already_pressed_is_left_to_the_base(self):
        unit, lane, calls = self._unit([])
        lane.hub_obj.state = True

        assert unit._calibrate_hub_inner(lane) == (
            False, "Hub sensor already triggered, clear the hub first", 0)

        assert calls == []
        assert unit._ace.commands == []
        assert unit.logger.messages == []

    def test_down_link_is_left_to_the_base(self):
        unit, lane, calls = self._unit([])
        unit._ace.connected = False

        assert unit._calibrate_hub_inner(lane) == (False, "ACE not connected", 0)

        assert calls == []
        assert unit.logger.messages == []

    def test_no_link_is_left_to_the_base(self):
        unit, lane, calls = self._unit([], connection=None)

        assert unit._calibrate_hub_inner(lane) == (False, "ACE not connected", 0)

        assert calls == []
        assert unit.logger.messages == []

    def test_unstaged_lane_saves_the_counted_parked_spot(self):
        unit, lane, calls = self._unit([(812.0, True), (14.0, False), (62.0, False)])
        hub = lane.hub_obj

        result = unit._calibrate_hub_inner(lane)

        # 812 counted out from the slot, 14 and 62 back, less the 330 an
        # insert is fed before dist_hub.
        assert result == (True, "dist_hub calibration: 406.0mm (was 250.0mm)", 406.0)
        assert lane.dist_hub == 406.0
        assert lane.loaded_to_hub is True
        assert unit.printer.afc.save_vars.call_count == 1
        # A feed stopped on the pressed switch, a slow unwind stopped once it
        # is clear, then hub_clear_move_dis (65) run to its end.
        assert calls == [(3, hub, 4000, 100.0, True), (3, hub, -300.0, 25.0, False),
                         (3, hub, -65.0, 100.0, None)]
        assert unit.printer.afc.function.ConfigRewrite.calls == [
            (("AFC_lane lane3", "dist_hub", 406.0, "\n dist_hub: New: 406.0 Old: 250.0"), {})]
        assert unit.logger.messages == [
            self.START,
            ("info", "ACE hub calibrate: switch tripped 812.0mm out, cleared 14.0mm back")]

    def test_staged_lane_measures_from_its_staged_spot(self):
        unit, lane, calls = self._unit([(150.0, True), (14.0, False), (62.0, False)],
                                       staged=True)

        result = unit._calibrate_hub_inner(lane)

        # It started dist_hub (250) out: 250 + 150 - 14 - 62.
        assert result == (True, "dist_hub calibration: 324.0mm (was 250.0mm)", 324.0)
        assert lane.dist_hub == 324.0
        assert lane.loaded_to_hub is True
        assert unit.printer.afc.function.ConfigRewrite.calls == [
            (("AFC_lane lane3", "dist_hub", 324.0, "\n dist_hub: New: 324.0 Old: 250.0"), {})]
        assert unit.logger.messages == [
            self.START,
            ("info", "ACE hub calibrate: switch tripped 150.0mm out, cleared 14.0mm back")]

    def test_spot_short_of_the_staging_feed_saves_zero(self):
        unit, lane, calls = self._unit([(100.0, True), (14.0, False), (62.0, False)])

        result = unit._calibrate_hub_inner(lane)

        # Parked 24mm from the slot, short of the 330 every insert is fed.
        assert result == (True, "dist_hub calibration: 0.0mm (was 250.0mm)", 0.0)
        assert lane.dist_hub == 0.0
        assert unit.logger.messages == [
            self.START,
            ("info", "ACE hub calibrate: switch tripped 100.0mm out, cleared 14.0mm back")]

    def test_no_clear_distance_skips_the_last_unwind(self):
        unit, lane, calls = self._unit([(812.0, True), (14.0, False)], clear=0.0)
        hub = lane.hub_obj

        result = unit._calibrate_hub_inner(lane)

        assert result == (True, "dist_hub calibration: 468.0mm (was 250.0mm)", 468.0)
        assert lane.dist_hub == 468.0
        assert calls == [(3, hub, 4000, 100.0, True), (3, hub, -300.0, 25.0, False)]
        assert unit.logger.messages == [
            self.START,
            ("info", "ACE hub calibrate: switch tripped 812.0mm out, cleared 14.0mm back")]

    def test_stops_feed_assist_on_the_other_slots_only(self):
        unit, lane, calls = self._unit([(812.0, True), (14.0, False), (62.0, False)])
        unit._feed_assist_active.update({1, 3})

        unit._calibrate_hub_inner(lane)

        assert [c for c in unit._ace.commands if c[0] == "stop_feed_assist"] == [
            ("stop_feed_assist", {"index": 1})]
        assert unit._feed_assist_active == {3}

    def test_switch_never_tripped_unwinds_the_feed(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, calls = self._unit([(4000.0, False)])
        wire = AceP1Wire(unit)

        result = unit._calibrate_hub_inner(lane)

        assert result == (False, "Hub sensor did not trigger after 4000mm. Check filament "
                                 "path and hub sensor wiring.", 4000.0)
        assert calls == [(3, lane.hub_obj, 4000, 100.0, True)]
        assert wire.moves() == [("unwind_filament", {"index": 3, "length": 4000.0,
                                                     "speed": 100.0, "mode": "normal"})]
        assert lane.dist_hub == 250.0
        assert lane.loaded_to_hub is False
        assert unit.printer.afc.save_vars.call_count == 0
        assert unit.printer.afc.function.ConfigRewrite.calls == []
        assert unit.logger.messages == [self.START]

    def test_refused_feed_reports_no_trigger(self):
        from tests.test_AFC_ACE import AceP1Wire
        unit, lane, calls = self._unit([(None, False)])
        wire = AceP1Wire(unit)

        result = unit._calibrate_hub_inner(lane)

        assert result == (False, "Hub sensor did not trigger after 0mm. Check filament "
                                 "path and hub sensor wiring.", 0.0)
        # Nothing went out, so nothing is unwound.
        assert wire.moves() == []
        assert lane.dist_hub == 250.0
        assert unit.printer.afc.function.ConfigRewrite.calls == []
        assert unit.logger.messages == [self.START]

    @pytest.mark.parametrize("fed, reported", [(812.0, 812.0), (None, 0.0)])
    def test_switch_that_stays_pressed_fails(self, fed, reported):
        unit, lane, calls = self._unit([(fed, True), (300.0, True)])
        hub = lane.hub_obj

        result = unit._calibrate_hub_inner(lane)

        assert result == (False, "Hub sensor did not clear while backing off it. Check "
                                 "the hub for stuck filament.", reported)
        assert calls == [(3, hub, 4000, 100.0, True), (3, hub, -300.0, 25.0, False)]
        assert lane.dist_hub == 250.0
        assert lane.loaded_to_hub is False
        assert unit.printer.afc.save_vars.call_count == 0
        assert unit.printer.afc.function.ConfigRewrite.calls == []
        assert unit.logger.messages == [self.START]

    @pytest.mark.parametrize("counts", [(None, 14.0, 62.0), (812.0, None, 62.0),
                                        (812.0, 14.0, None)])
    def test_move_the_unit_did_not_count_saves_nothing(self, counts):
        fed, backed, cleared = counts
        unit, lane, calls = self._unit([(fed, True), (backed, False), (cleared, False)])

        result = unit._calibrate_hub_inner(lane)

        assert result == self.UNREPORTED
        assert len(calls) == 3
        assert lane.dist_hub == 250.0
        assert lane.loaded_to_hub is False
        assert unit.printer.afc.save_vars.call_count == 0
        assert unit.printer.afc.function.ConfigRewrite.calls == []
        assert unit.logger.messages == [self.START]

    def test_whole_pass_against_a_moving_unit(self):
        unit, lane = ace2_real_hub_unit()
        run = Ace2HubRun(unit, lane.hub_obj, switch_at=595.0)

        result = unit._calibrate_hub_inner(lane)

        # The feed is stopped 600mm out, the first poll past the switch, the
        # slow unwind 10mm back, and 65 more parks the tip 525mm from the
        # slot: the 330 an insert is fed, plus 195.
        assert result == (True, "dist_hub calibration: 195.0mm (was 250.0mm)", 195.0)
        assert run.tip == 525.0
        assert lane.hub_obj.state is False
        assert lane.dist_hub == 195.0
        assert lane.loaded_to_hub is True
        assert run.moves() == [
            ("feed_filament", {"index": 3, "length": 4000, "speed": 100.0}),
            ("unwind_filament", {"index": 3, "length": 300.0, "speed": 25.0, "mode": "normal"}),
            ("unwind_filament", {"index": 3, "length": 65.0, "speed": 100.0, "mode": "normal"})]
        assert unit.logger.messages == [
            self.START,
            TestAfcACE2RunUntilHubState.STOPPED,
            TestAfcACE2RunUntilHubState.STOPPED,
            TestAfcACE2RunUntilHubState.STOPPED,
            ("info", "ACE hub calibrate: switch tripped 600.0mm out, cleared 10.0mm back")]


class TestAfcACE2RunUntilHubState:
    STOPPED = ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor")
    #: The test reactor's clock when a unit is built.
    T0 = 100.0

    @staticmethod
    def _unit(switch_at: float, **kwargs: Any) -> Tuple[afcACE2, Any, Ace2HubRun]:
        """
        :param switch_at: mm from the slot to the hub's switch
        :param kwargs: Ace2HubRun keywords
        :return tuple: the unit, lane3's hub and the unit's moves
        """
        unit, lane = ace2_real_hub_unit()
        return unit, lane.hub_obj, Ace2HubRun(unit, lane.hub_obj, switch_at, **kwargs)

    def test_feed_is_stopped_when_the_switch_trips(self):
        unit, hub, run = self._unit(95.0)

        # 10mm a poll: the tenth poll is the first with the tip past 95mm.
        assert unit._run_until(3, 4000.0, 100.0, lambda: bool(hub.state) is True) == 100.0

        assert run.tip == 100.0
        assert hub.state is True
        assert run.moves() == [("feed_filament", {"index": 3, "length": 4000.0, "speed": 100.0})]
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    def test_unwind_is_stopped_when_the_switch_clears(self):
        unit, hub, run = self._unit(95.0, tip=110.0)

        # 100mm still holds the switch, 90mm is clear.
        assert unit._run_until(3, -300.0, 25.0, lambda: bool(hub.state) is False) == 20.0

        assert run.tip == 90.0
        assert hub.state is False
        assert run.moves() == [("unwind_filament", {"index": 3, "length": 300.0, "speed": 25.0,
                                                    "mode": "normal"})]
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    def test_switch_already_as_wanted_stops_the_move_at_once(self):
        unit, hub, run = self._unit(95.0)

        assert unit._run_until(3, -300.0, 25.0, lambda: bool(hub.state) is False) == 0.0

        assert run.tip == 0.0
        # One status read before the move and one to confirm the stop, none between.
        assert run.sent("get_status") == 2
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    @pytest.mark.parametrize("departure, low, high", [(3.0, 3.5, 4.2), (1.0, 1.5, 2.2)])
    def test_move_with_no_switch_to_wait_for_runs_out(self, departure, low, high):
        unit, hub, run = self._unit(95.0, tip=300.0)
        unit.feed_departure_timeout = departure

        assert unit._run_until(3, -65.0, 100.0, lambda: bool(hub.state) is None) == 65.0

        assert run.tip == 235.0
        assert run.moves() == [("unwind_filament", {"index": 3, "length": 65.0, "speed": 100.0,
                                                    "mode": "normal"})]
        # Seven polls cover the 65mm; the move is over once the slot has shown
        # no motion for the unit's departure timeout, well inside the 16s the
        # move is given.
        assert low < unit.afc.reactor.now - self.T0 < high
        assert unit.logger.messages == [self.STOPPED]

    def test_move_that_never_starts_ends_on_the_departure_timeout(self):
        unit, hub, run = self._unit(95.0, starts=False)

        assert unit._run_until(3, 4000.0, 100.0, lambda: bool(hub.state) is True) == 0.0

        assert run.tip == 0.0
        assert hub.state is False
        assert 3.0 <= unit.afc.reactor.now - self.T0 < 3.6
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    @pytest.mark.parametrize("distance, speed, per_poll, given", [
        (100.0, 100.0, 0.1, 16.5),     # 1.5 x 100mm / 100mm/s + 15
        (100.0, 200.0, 0.1, 16.5),     # no faster than the unit's 100mm/s ceiling
        (2.0, 0.5, 0.005, 18.0),       # no slower than 1mm/s
    ])
    def test_move_still_running_is_stopped_at_its_deadline(self, distance, speed, per_poll,
                                                           given):
        unit, hub, run = self._unit(5000.0, per_poll=per_poll)

        result = unit._run_until(3, distance, speed, lambda: bool(hub.state) is True)

        # The stop and its 0.3s check come right after the deadline's poll.
        assert given + 0.3 < unit.afc.reactor.now - self.T0 < given + 0.6
        assert run.sent("stop_feed_filament") == 1
        assert hub.state is False
        assert result == run.count
        assert 0.0 < result < distance
        assert unit.logger.messages == [self.STOPPED]

    def test_unanswered_status_reads_as_still_moving(self):
        unit, hub, run = self._unit(95.0, tip=300.0)
        reads = []

        def status(params: Dict[str, Any]) -> Dict[str, Any]:
            reads.append(1)
            # 5s without an answer, after the move's seven polls and one idle one.
            if 10 <= len(reads) < 60:
                raise RuntimeError("no answer")
            return run.status(params)
        unit._ace.set_reply("get_status", status)

        assert unit._run_until(3, -65.0, 100.0, lambda: bool(hub.state) is None) == 65.0

        # Read as idle, those 5s would have ended the move after 3.
        assert 8.0 < unit.afc.reactor.now - self.T0 < 9.5
        assert run.tip == 235.0
        assert unit.logger.messages == [self.STOPPED]

    @pytest.mark.parametrize("method, distance", [("feed_filament", 4000.0),
                                                  ("unwind_filament", -300.0)])
    def test_refused_move_is_logged(self, method, distance):
        unit, hub, run = self._unit(95.0, tip=50.0)
        unit._ace.set_reply(method, RuntimeError("FORBIDDEN"))

        assert unit._run_until(3, distance, 100.0, lambda: bool(hub.state) is True) is None

        assert run.tip == 50.0
        assert run.sent("stop_feed_filament") == 0
        assert run.sent("get_feed_info") == 0
        assert unit.logger.messages == [
            ("error", "ACE Ace2_1: move on slot 3 failed: FORBIDDEN")]

    def test_count_the_unit_can_not_give_is_none(self):
        unit, hub, run = self._unit(95.0)
        unit._ace.set_reply("get_feed_info", RuntimeError("no answer"))

        assert unit._run_until(3, 4000.0, 100.0, lambda: bool(hub.state) is True) is None

        assert run.tip == 100.0
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]


class TestAfcACE2RunUntil:
    STOPPED = ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor")

    @staticmethod
    def _unit(**kwargs: Any) -> Tuple[afcACE2, Ace2HubRun]:
        """
        :param kwargs: Ace2HubRun keywords
        :return tuple: the unit and its moves, with no switch on the way
        """
        unit, lane = ace2_real_hub_unit()
        return unit, Ace2HubRun(unit, lane.hub_obj, 5000.0, **kwargs)

    def test_feed_is_stopped_once_the_check_says_so(self):
        unit, run = self._unit()

        # 10mm a poll: the fifth poll is the first with the tip past 45mm.
        assert unit._run_until(3, 4000.0, 100.0, lambda: run.tip >= 45.0) == 50.0

        assert run.moves() == [("feed_filament", {"index": 3, "length": 4000.0, "speed": 100.0})]
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    def test_unwind_is_stopped_the_same_way(self):
        unit, run = self._unit(tip=110.0)

        # 100mm and 90mm are not yet back to 85mm, 80mm is.
        assert unit._run_until(3, -300.0, 25.0, lambda: run.tip <= 85.0) == 30.0

        assert run.tip == 80.0
        assert run.moves() == [("unwind_filament", {"index": 3, "length": 300.0, "speed": 25.0,
                                                    "mode": "normal"})]
        assert run.sent("stop_feed_filament") == 1

    def test_check_that_is_true_at_once_stops_the_move_before_a_poll(self):
        unit, run = self._unit()

        assert unit._run_until(3, 4000.0, 100.0, lambda: True) == 0.0

        assert run.tip == 0.0
        assert run.sent("stop_feed_filament") == 1
        assert unit.logger.messages == [self.STOPPED]

    def test_refused_move_is_logged_and_not_counted(self):
        unit, run = self._unit()
        unit._ace.set_reply("feed_filament", RuntimeError("FORBIDDEN"))

        assert unit._run_until(3, 4000.0, 100.0, lambda: False) is None

        assert run.sent("stop_feed_filament") == 0
        assert unit.logger.messages == [
            ("error", "ACE Ace2_1: move on slot 3 failed: FORBIDDEN")]


class TestAfcACE2FeedTo:
    def _unit(self, ram: bool = True, reason: str = ""
              ) -> Tuple[afcACE2, Any, RamStubBuffer, List[Any]]:
        """
        A unit whose feeds and measured unwind are stand-ins: a feed towards
        the gears has the encoder count 640mm, one towards the toolhead sensor
        512mm, and an unwind covers 1mm for every 1.02 it is told.

        :param ram: lane3's toolhead sensor is the unit's buffer
        :param reason: why a feed ended early, '' for one that did not; such
            a feed counted nothing
        :return tuple: the unit, lane3 (dist_hub 60, a 900mm tube), its buffer
            and the stand-ins' calls
        """
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        if not ram:
            lane.extruder_obj.tool_start = "tool_start_pin"
        calls: List[Any] = []

        def feed_to_gears(slot: int, buffer: Any, max_distance: float,
                          seen: Any) -> Tuple[float, float, str]:
            calls.append(("gears", slot, buffer, max_distance, seen, unit._operation_active))
            return (0.0, 0.0, reason) if reason else (600.0, 640.0, "")

        def feed_to_sensor(slot: int, cur_lane: Any, max_distance: float,
                           seen: Any) -> Tuple[float, str]:
            calls.append(("sensor", slot, cur_lane, max_distance, seen,
                          unit._operation_active))
            return (0.0, reason) if reason else (512.0, "")

        def unwind_measured(slot: int, distance: float) -> float:
            calls.append(("unwind", slot, distance))
            return 1.02
        unit._feed_to_gears = feed_to_gears
        unit._feed_to_sensor = feed_to_sensor
        unit._unwind_measured = unwind_measured
        return unit, lane, buf, calls

    @staticmethod
    def _seen(found: bool = True) -> Any:
        """
        :param found: what the check answers
        :return Callable: a check that counts its looks in `looks`
        """
        def seen() -> bool:
            seen.looks += 1
            return found
        seen.looks = 0
        return seen

    def test_lane_on_the_units_buffer_is_fed_towards_the_gears_and_unwound(self):
        unit, lane, buf, calls = self._unit()
        seen = self._seen()

        assert unit.feed_to(lane, seen, make_gcmd()) is True

        # At the most dist_hub 60 + the 900mm tube + 500mm past it, inside an
        # operation. All the encoder counted is unwound, then the 2% that
        # unwind fell short.
        assert calls == [("gears", 3, buf, 1460.0, seen, True), ("unwind", 3, 640.0),
                         ("unwind", 3, pytest.approx(12.8))]
        # The stand-in feed never looked: the one look is the answer.
        assert seen.looks == 1
        assert unit.logger.messages == []
        assert unit._operation_active is False
        assert unit._prev_states_stale is True

    def test_lane_with_a_toolhead_sensor_is_fed_towards_it(self):
        unit, lane, buf, calls = self._unit(ram=False)
        seen = self._seen()

        assert unit.feed_to(lane, seen, make_gcmd()) is True

        assert calls == [("sensor", 3, lane, 1460.0, seen, True), ("unwind", 3, 512.0),
                         ("unwind", 3, pytest.approx(10.24))]

    def test_lane_without_a_hub_is_fed_500mm_past_its_dist_hub(self):
        unit, lane, buf, calls = self._unit()
        lane.hub_obj = None

        unit.feed_to(lane, self._seen(), make_gcmd())

        assert calls[0][3] == 560.0

    def test_lane_nothing_saw_is_unwound_all_the_same(self):
        unit, lane, buf, calls = self._unit()

        assert unit.feed_to(lane, self._seen(False), make_gcmd()) is False

        assert calls[1:] == [("unwind", 3, 640.0), ("unwind", 3, pytest.approx(12.8))]
        assert unit.logger.messages == []

    @pytest.mark.parametrize("ram", [True, False])
    def test_why_a_feed_ended_early_is_warned_of(self, ram):
        unit, lane, buf, calls = self._unit(ram=ram, reason="the feed did not start: FORBIDDEN")

        assert unit.feed_to(lane, self._seen(False), make_gcmd()) is False

        # Nothing was counted, so there is nothing to unwind or to cover.
        assert calls[1:] == [("unwind", 3, 0.0), ("unwind", 3, 0.0)]
        assert unit.logger.messages == [
            ("warning", "ACE Ace2_1: feed of lane3 to a sensor: the feed did not start: "
                        "FORBIDDEN")]

    def test_stops_feed_assist_on_the_other_slots_only(self):
        unit, lane, buf, calls = self._unit()
        unit._feed_assist_active.update({1, 3})

        unit.feed_to(lane, self._seen(), make_gcmd())

        assert [c for c in unit._ace.commands if c[0] == "stop_feed_assist"] == [
            ("stop_feed_assist", {"index": 1})]
        assert unit._feed_assist_active == {3}

    def test_unit_with_no_link_feeds_nothing(self):
        unit, lane, buf, calls = self._unit()
        unit._ace = None
        seen = self._seen()

        assert unit.feed_to(lane, seen, make_gcmd()) is False

        assert (calls, seen.looks) == ([], 0)
        assert unit.logger.messages == [
            ("warning", "ACE Ace2_1: not connected, lane3 is not fed")]

    def test_unit_whose_link_is_down_feeds_nothing(self):
        unit, lane, buf, calls = self._unit()
        unit._ace.connected = False
        seen = self._seen()

        assert unit.feed_to(lane, seen, make_gcmd()) is False

        assert (calls, seen.looks) == ([], 0)
        assert unit.logger.messages == [
            ("warning", "ACE Ace2_1: not connected, lane3 is not fed")]


class TestAfcACE2FeedToSensor:
    @staticmethod
    def _unit(moved: Optional[float] = 530.0) -> Tuple[afcACE2, Any, List[Any]]:
        """
        A unit whose move is a stand-in, and whose encoder reads 512mm once
        the move is over.

        :param moved: mm the unit counts for the move, None for one it does
            not report
        :return tuple: the unit, lane3 and the stand-in's calls
        """
        unit, lane, buf = TestAfcACE2RamToBuffer()._unit()
        unit._ace.set_reply("get_sensor_state", TestAfcACE2ClearTipSnag.REST)
        unit._ace.set_reply("get_feed_info", {"feed_info": [{}, {}, {}, {"length": 530,
                                                                       "decoder": 512}]})
        calls: List[Any] = []

        def run_until(slot: int, distance: float, speed: float, stop: Any) -> Optional[float]:
            calls.append((slot, distance, speed, stop))
            return moved
        unit._run_until = run_until
        return unit, lane, calls

    def test_the_encoders_count_of_the_feed_is_what_was_fed(self):
        unit, lane, calls = self._unit()

        # The unit's own count of 530mm runs ahead of the encoder's.
        assert unit._feed_to_sensor(3, lane, 1460.0, lambda: False) == (512.0, "")

        # One feed of the whole distance at the default feed_speed.
        assert [call[:3] for call in calls] == [(3, 1460.0, 100.0)]

    def test_the_feed_is_stopped_by_the_check_and_by_the_lanes_toolhead_sensor(self):
        unit, lane, calls = self._unit()
        reads = {"check": False, "toolhead": False}
        lane.get_toolhead_pre_sensor_state = lambda: reads["toolhead"]

        unit._feed_to_sensor(3, lane, 1460.0, lambda: reads["check"])

        stop = calls[0][3]
        assert stop() is False
        reads["check"] = True
        assert stop() is True
        reads.update(check=False, toolhead=True)
        assert stop() is True

    def test_feed_the_unit_did_not_report_leaves_nothing_to_unwind(self):
        unit, lane, calls = self._unit(moved=None)

        assert unit._feed_to_sensor(3, lane, 1460.0, lambda: False) == (
            0.0, "the unit did not report its feed, so nothing is unwound")

        assert [c for c in unit._ace.commands if c[0] == "get_feed_info"] == []

    def test_encoder_that_cannot_be_read_leaves_the_units_own_count(self):
        unit, lane, calls = self._unit()
        unit._ace.set_reply("get_feed_info", RuntimeError("no answer"))

        assert unit._feed_to_sensor(3, lane, 1460.0, lambda: False) == (530.0, "")


class TestAfcACE2FedFarEnough:
    @pytest.mark.parametrize("seen, toolhead, enough", [
        (False, False, False), (True, False, True), (False, True, True), (0, 0, False),
        (1, 0, True), (0, 1, True)])
    def test_the_check_or_the_lanes_toolhead_sensor_ends_a_feed(self, seen, toolhead, enough):
        lane = types.SimpleNamespace(get_toolhead_pre_sensor_state=lambda: toolhead)

        assert afcACE2._fed_far_enough(lane, lambda: seen) is enough


class TestAfcACE2Park:
    STOPPED = ("debug", "ACE Ace2_1: feed on slot 3 stopped at the toolhead sensor")
    PARKED = ("info", "ACE Ace2_1: lane3 is parked clear of the filament switch, 430mm short "
                      "of a whole unload, until it loads again or another lane of its inlet "
                      "needs the way")

    @staticmethod
    def _unit(tip: float = 2000.0, per_poll: float = 10.0) -> Tuple[afcACE2, Any, Ace2HubRun]:
        """
        :param tip: mm from slot 3 to lane3's tip at the start
        :param per_poll: mm a running move covers per poll
        :return tuple: the unit, its lane3 on slot 3, and the unit's moves
        """
        unit, lane = ace2_real_hub_unit()
        return unit, lane, Ace2HubRun(unit, lane.hub_obj, 5000.0, tip=tip, per_poll=per_poll)

    def test_an_unwind_that_may_park_stops_the_hubs_clear_move_past_the_switch(self):
        unit, lane, run = self._unit()
        # The switch reads the lane until its tip is back to 1500mm from the slot.
        unit._parking = (lane, lambda: run.tip <= 1500.0)
        unit._ace.unwind_filament(3, 1000.0, 100.0)

        assert unit._wait_for_feed_complete(3, 1000.0, 100.0) is True

        # Clear 500mm into the unwind, then the hub's 65mm clear move a poll at a time.
        assert run.tip == 1430.0
        assert run.sent("stop_feed_filament") == 1
        assert unit._parked_ahead == {"lane3": 430.0}
        # A later long unwind of the same unload is not stopped.
        assert unit._parking == (lane, None)
        assert unit.parked_ahead(lane) == 430.0
        assert unit.logger.messages == [self.STOPPED, self.PARKED]

    def test_an_unwind_whose_lane_never_leaves_the_switch_parks_nothing(self):
        unit, lane, run = self._unit()
        unit._parking = (lane, lambda: False)
        unit._ace.unwind_filament(3, 300.0, 100.0)

        assert unit._wait_for_feed_complete(3, 300.0, 100.0) is True

        assert run.tip == 1700.0
        assert unit._parked_ahead == {}
        assert unit.parked_ahead(lane) is None

    def test_a_later_long_unwind_of_the_unload_takes_the_lane_home(self):
        unit, lane, run = self._unit()
        unit._parked_ahead["lane3"] = 430.0
        unit._parking = (lane, None)
        unit._ace.unwind_filament(3, 300.0, 100.0)

        assert unit._wait_for_feed_complete(3, 300.0, 100.0) is True

        assert run.tip == 1700.0
        assert unit._parked_ahead == {}

    @pytest.mark.parametrize("slot, length", [(3, 10.0), (2, 1000.0)])
    def test_a_short_unwind_or_another_slots_waits_as_ever(self, slot, length):
        unit, lane, run = self._unit()
        check = lambda: True  # noqa: E731
        unit._parking = (lane, check)
        unit._ace.unwind_filament(3, 300.0, 100.0)

        unit._wait_for_feed_complete(slot, length, 100.0)

        assert unit._parking == (lane, check)
        assert unit._parked_ahead == {}

    def test_an_unload_a_switch_parks_has_its_unwind_watched(self, monkeypatch):
        unit, lane, _ = self._unit()
        check = lambda: True  # noqa: E731
        unit.printer.register_event_handler("afc:unload_park", lambda cur_lane: check)
        during = []

        def unload(self: afcACE2, cur_lane: Any, cur_extruder: Any, gcmd: Any) -> bool:
            during.append(self._parking)
            self._parked_ahead[cur_lane.name] = 430.0
            return True

        monkeypatch.setattr(afcACE, "unit_unload_lane", unload)
        unit._parked_ahead["lane3"] = 120.0

        assert unit.unit_unload_lane(lane, None, None) is True

        assert during == [(lane, check)]
        assert unit._parking is None
        assert unit._parked_ahead == {"lane3": 430.0}

    def test_an_unload_no_switch_parks_is_not_watched(self, monkeypatch):
        unit, lane, _ = self._unit()
        unit.printer.register_event_handler("afc:unload_park", lambda cur_lane: None)
        during = []
        monkeypatch.setattr(afcACE, "unit_unload_lane",
                            lambda self, *args: during.append(self._parking) or True)

        assert unit.unit_unload_lane(lane, None, None) is True

        assert during == [None]

    def test_an_unload_that_fails_leaves_the_lane_parked_nowhere(self, monkeypatch):
        unit, lane, _ = self._unit()
        unit.printer.register_event_handler("afc:unload_park", lambda cur_lane: lambda: True)

        def unload(self: afcACE2, cur_lane: Any, cur_extruder: Any, gcmd: Any) -> bool:
            self._parked_ahead[cur_lane.name] = 430.0
            return False

        monkeypatch.setattr(afcACE, "unit_unload_lane", unload)

        assert unit.unit_unload_lane(lane, None, None) is False

        assert (unit._parking, unit._parked_ahead) == (None, {})

    def test_a_parked_lane_loads_that_much_shorter(self, monkeypatch):
        unit, lane, _ = self._unit()
        unit._parked_ahead["lane3"] = 430.0
        during = []
        monkeypatch.setattr(afcACE, "unit_load_lane",
                            lambda self, *args, **kwargs: during.append(self._load_ahead) or True)

        assert unit.unit_load_lane(lane, None, gcmd=None) is True

        assert during == [430.0]
        assert (unit._load_ahead, unit._parked_ahead) == (0.0, {})

    def test_each_fast_feed_of_a_parked_lanes_load_is_shorter(self, monkeypatch):
        unit, lane, _ = self._unit()
        feeds = []
        monkeypatch.setattr(afcACE, "_ace_feed_attempt",
                            lambda self, slot, dist, speed, cur_lane: (
                                feeds.append((dist, speed)) or (False, True)))
        unit._load_ahead = 430.0

        assert unit._ace_feed_attempt(3, 1000.0, unit.feed_speed, lane) == (False, True)
        assert unit._ace_feed_attempt(3, 1000.0, unit.feed_speed, lane) == (False, True)
        # The slow approach to the toolhead runs as ever.
        assert unit._ace_feed_attempt(3, 50.0, unit.feed_speed / 2, lane) == (False, True)

        assert feeds == [(570.0, unit.feed_speed)] * 2 + [(50.0, unit.feed_speed / 2)]

    def test_a_fast_feed_the_park_covers_is_not_sent(self, monkeypatch):
        unit, lane, _ = self._unit()
        feeds = []
        monkeypatch.setattr(afcACE, "_ace_feed_attempt",
                            lambda self, *args: feeds.append(args) or (False, True))
        unit._load_ahead = 430.0

        assert unit._ace_feed_attempt(3, 430.0, unit.feed_speed, lane) == (False, True)

        assert feeds == []

    def test_a_lane_that_is_not_parked_loads_as_ever(self, monkeypatch):
        unit, lane, _ = self._unit()
        feeds = []
        monkeypatch.setattr(afcACE, "_ace_feed_attempt",
                            lambda self, slot, dist, speed, cur_lane: (
                                feeds.append(dist) or (False, True)))

        unit._ace_feed_attempt(3, 1000.0, unit.feed_speed, lane)

        assert feeds == [1000.0]

    def test_a_lane_whose_slot_was_emptied_is_parked_no_more_once_afc_is_up(self):
        unit, lane, _ = self._unit()
        unit.keep_parked(lane, 430.0)
        lane.loaded_to_hub = False
        unit.afc.prep_done = False
        # Until then the slot may not have read yet.
        assert unit.parked(lane) is True
        unit.afc.prep_done = True
        assert unit.parked(lane) is False
        assert unit._parked_ahead == {}

    def test_a_lane_staged_at_its_hub_stays_parked(self):
        unit, lane, _ = self._unit()
        unit.keep_parked(lane, 430.0)
        lane.loaded_to_hub = True
        unit.afc.prep_done = True
        assert unit.parked(lane) is True
        assert unit.parked_ahead(lane) == 430.0

    def test_a_parked_lane_is_unwound_the_rest_of_a_whole_unload(self):
        unit, lane, run = self._unit(tip=1430.0, per_poll=43.0)
        unit.keep_parked(lane, 430.0)

        assert unit.unpark(lane, make_gcmd()) is True

        assert run.moves() == [("unwind_filament", {"index": 3, "length": 430.0,
                                                    "speed": unit.retract_speed,
                                                    "mode": "normal"})]
        assert run.tip == 1000.0
        assert unit._parked_ahead == {}

    def test_a_lane_that_is_not_parked_needs_no_unwind(self):
        unit, lane, run = self._unit()

        assert unit.unpark(lane, make_gcmd()) is True

        assert run.moves() == []

    def test_a_unit_that_is_not_connected_does_not_unwind_a_parked_lane(self):
        unit, lane, _ = self._unit()
        unit.keep_parked(lane, 430.0)
        unit._ace = None

        assert unit.unpark(lane, make_gcmd()) is False

        assert unit._parked_ahead == {"lane3": 430.0}

    def test_an_unwind_that_fails_leaves_the_lane_parked(self):
        unit, lane, _ = self._unit()
        unit.keep_parked(lane, 430.0)
        unit._ace.set_reply("unwind_filament", RuntimeError("refused"))

        assert unit.unpark(lane, make_gcmd()) is False

        assert unit._parked_ahead == {"lane3": 430.0}
        assert unit.logger.messages[-1] == (
            "error", "ACE Ace2_1: reeling lane3 back failed: refused")

    @pytest.mark.parametrize("unparks", [True, False])
    def test_a_parked_lane_is_ejected_once_it_is_unwound(self, monkeypatch, unparks):
        unit, lane, _ = self._unit()
        ejected = []
        monkeypatch.setattr(afcACE, "eject_lane",
                            lambda self, cur_lane, gcmd: ejected.append(cur_lane))
        unit.unpark = lambda cur_lane, gcmd: unparks

        unit.eject_lane(lane, make_gcmd())

        assert ejected == ([lane] if unparks else [])
