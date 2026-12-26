"""
The Elegoo, QIDI, TigerTag, OpenSpool, FilaMan, OpenTag3D and SpoolEase decoders
in lib/src/afc_lib/rfid/readers.py, run on tags recorded by OpenRFID.

Expected values are OpenRFID's for the same dumps (its test/tags/*.yml), so
a tag reads the same through AFC as on a Snapmaker U1. Where AFC differs on
purpose it says so: OpenRFID fills bed and drying temperatures a tag does not
carry from a per-material table, and AFC leaves them unset for its own
filament defaults to supply.
"""

from __future__ import annotations

import json
import struct
from pathlib import Path
from typing import List, Optional

import pytest

import afc_lib.rfid.readers as readers_mod
from afc_lib.rfid.core import map_tag_to_slot_info
from afc_lib.rfid.readers import (
    NTAG_MAX_BYTES,
    decode_ndef,
    decode_openspool,
    decode_opentag3d,
    decode_qidi,
    decode_spoolease,
    decode_tigertag,
    encode_tag_payload,
    ndef_bytes_needed,
    ndef_records,
    read_tag,
)
from tests.lib.rfid.test_rfid_readers import RfidSimLink, RfidSimTag

TAGS = Path(__file__).parents[2] / "fixtures" / "rfid_tags"


def _dump(name: str) -> bytes:
    """
    :param name: fixture file name
    :return bytes: the recorded tag image, from byte 0
    """
    return (TAGS / name).read_bytes()


def _ntag(image: bytes) -> RfidSimTag:
    """
    An NTAG215 holding a recorded image. NTAG pages 0-2 carry the 7-byte UID
    (BCC0 at byte 3); a dump with a blank UID area gets a placeholder.

    :param image: NTAG image
    :return RfidSimTag: the tag
    """
    uid = image[0:3] + image[4:8]
    if not any(uid):
        uid = bytes.fromhex("04112233445566")
    return RfidSimTag(uid, image, ntag=True, pages=135)


def _ndef_image(*records: bytes) -> bytes:
    """
    An NTAG image whose NDEF message holds the given encoded records.

    :param records: short records, each from _record()
    :return bytes: image from page 0
    """
    msg = b"".join(records)
    length = (bytes([len(msg)]) if len(msg) < 0xFF
              else b"\xff" + struct.pack(">H", len(msg)))
    return (bytes(12) + b"\xe1\x10\x3e\x00" + b"\x03" + length
            + msg + b"\xfe").ljust(540, b"\x00")


def _record(tnf: int, rtype: bytes, payload: bytes, last: bool = True) -> bytes:
    """
    :return bytes: one NDEF record, short form when the payload fits
    """
    hdr = tnf | (0x40 if last else 0)
    if len(payload) < 0x100:
        return bytes([hdr | 0x10, len(rtype), len(payload)]) + rtype + payload
    return (bytes([hdr, len(rtype)]) + struct.pack(">I", len(payload))
            + rtype + payload)


def _openspool(**fields) -> bytes:
    """
    :return bytes: an NTAG image carrying an OpenSpool JSON record
    """
    data = {"protocol": "openspool", "version": "1.0", **fields}
    return _ndef_image(_record(0x02, b"application/json",
                               json.dumps(data).encode()))


class _FakeNtag:
    """A MifareClassic whose read_ntag hands back the given pages."""

    def __init__(self, more: Optional[bytes]) -> None:
        """:param more: what read_ntag returns"""
        self.more = more
        self.calls: List[tuple] = []

    def read_ntag(self, nbytes: int, start_page: int = 0) -> Optional[bytes]:
        """:return Optional[bytes]: the scripted pages"""
        self.calls.append((nbytes, start_page))
        return self.more


class TestReadTag:
    """read_tag on tags recorded by OpenRFID, through the simulated reader."""

    def test_openspool_generic_magenta(self):
        res = read_tag(RfidSimLink(_ntag(_dump("openspool_generic_pla_magenta.bin"))))
        fil = res["filament"]
        assert fil == {
            "manufacturer": "Generic", "type": "PLA", "detailed": "",
            "color_argb": 0xFFF330F9, "sku": "", "diameter_mm": 1.75,
            "hotend_min_c": 180, "hotend_max_c": 210,
            # Not on this tag. OpenRFID fills weight 1000 g, bed 60 C and drying
            # 50 C / 8 h from its defaults; AFC leaves them unset, as the U1's own
            # OpenSpool reader does for weight.
            "weight_g": None, "bed_temp_c": None,
        }

    def test_openspool_spoolpainter(self):
        fil = read_tag(RfidSimLink(_ntag(_dump("openspool_elegoo_pla_grey.bin"))))["filament"]
        assert (fil["manufacturer"], fil["type"], fil["color_argb"]) == (
            "Elegoo", "PLA", 0xFFA5A5A5)
        assert (fil["hotend_min_c"], fil["hotend_max_c"]) == (200, 230)

    def test_openspool_silk_gradient(self):
        res = read_tag(RfidSimLink(_ntag(_dump("openspool_generic_pla_silk_gradient.bin"))))
        info = map_tag_to_slot_info(res)
        assert (info["brand"], info["material"], info["sub_type"]) == ("Generic", "PLA", "Silk")
        assert info["multi_color"] == ["ff0000", "0000ff"]
        assert info["multi_color_direction"] == "longitudinal"

    def test_openspool_on_a_chip_with_every_user_byte_given_to_ndef(self):
        res = read_tag(RfidSimLink(_ntag(_dump("openspool_geeetech_pla.bin"))))
        assert (res["chip"], res["user_bytes"]) == ("NTAG215", 504)
        assert (res["filament"]["manufacturer"], res["filament"]["color_argb"]) == (
            "Geeetech", 0xFFFFC5AB)

    def test_filaman_elegoo_grey(self):
        fil = read_tag(RfidSimLink(_ntag(_dump("filaman_elegoo_pla_grey.bin"))))["filament"]
        assert fil == {
            "manufacturer": "Elegoo", "type": "PLA", "detailed": "",
            "color_argb": 0xFFA5A5A5, "sku": "", "diameter_mm": 1.75, "weight_g": 1000,
            "hotend_min_c": 200, "hotend_max_c": 230, "bed_temp_c": None}

    def test_elegoo_grey(self):
        # Its NDEF message is only the address of Elegoo's website.
        fil = read_tag(RfidSimLink(_ntag(_dump("elegoo_pla_grey.bin"))))["filament"]
        assert fil == {
            "manufacturer": "Elegoo", "type": "PLA", "detailed": "",
            "color_argb": 0xFF747C7E, "diameter_mm": 1.75, "weight_g": 1000,
            "hotend_min_c": 190, "hotend_max_c": 230}

    def test_tigertag_elegoo_grey(self):
        fil = read_tag(RfidSimLink(_ntag(_dump("tigertag_elegoo_pla_grey.bin"))))["filament"]
        assert (fil["manufacturer"], fil["type"], fil["detailed"]) == (
            "ELEGOO", "PLA", "Basic")
        assert fil["color_argb"] == 0xFFBCBCBC
        assert fil["weight_g"] == 1000 and fil["diameter_mm"] == 1.75
        assert (fil["hotend_min_c"], fil["hotend_max_c"]) == (190, 240)
        assert (fil["drying_temp_c"], fil["drying_time_h"]) == (50, 8)
        assert fil["production"] == "2026-04-03"

    def test_opentag3d_polar_light_blue(self):
        fil = read_tag(RfidSimLink(_ntag(_dump("opentag3d_polar_pla_light_blue.bin"))))["filament"]
        assert (fil["manufacturer"], fil["type"], fil["detailed"]) == (
            "Polar Filament", "PLA", "Pure")
        assert fil["weight_g"] == 1000
        assert (fil["hotend_min_c"], fil["hotend_max_c"], fil["bed_temp_c"]) == (
            205, 245, 60)
        assert fil["drying_temp_c"] == 65
        assert fil["production"] == "2026-04-03"

    def test_spoolease_esun_multicolor(self):
        res = read_tag(RfidSimLink(_ntag(_dump("spoolease_esun_pla_plus_multi.bin"))))
        info = map_tag_to_slot_info(res)
        assert (info["brand"], info["material"], info["sub_type"]) == (
            "eSUN", "PLA", "Plus")
        assert info["multi_color"] == ["b87333", "50c878", "d4af37"]
        assert info["color_count"] == 3
        assert (info["extruder_temp_min"], info["extruder_temp_max"]) == (190, 240)

    def test_qidi_petg_red(self):
        image = _dump("qidi_petg_red.bin")
        link = RfidSimLink(RfidSimTag(image[:4], image))
        fil = read_tag(link)["filament"]
        assert fil == {"manufacturer": "QIDI", "type": "PETG", "detailed": "",
                       # QIDI's table is bare RRGGBB; read as opaque.
                       "color_argb": 0xFFFF362D, "diameter_mm": 1.75}
        # Snapmaker is turned away at sector 0. BTT shares the default key, so it
        # reads its blocks through 20 before its fingerprint says no. QIDI then
        # reads its one sector.
        assert [e for e in link.trace if e.startswith("AUTH")] == [
            "AUTH 0", "AUTH 0", "AUTH 4", "AUTH 8", "AUTH 16", "AUTH 20", "AUTH 4"]

    def test_a_long_ndef_message_is_read_to_its_end_and_no_further(self):
        image = _dump("openspool_generic_pla_magenta.bin")
        assert ndef_bytes_needed(image) == 161          # past the 128-byte first read
        link = RfidSimLink(_ntag(image))
        assert read_tag(link)["filament"]["manufacturer"] == "Generic"
        # Pages 0-31 (the first read), then 32-40 for the rest of the message.
        # The AFC block (pages 32-39) comes out of those bytes, not a second read.
        assert [e for e in link.trace if e.startswith("READ")] == [
            f"READ {p}" for p in range(0, 44, 4)]

    def test_a_short_tag_reads_no_further_than_before(self):
        link = RfidSimLink(_ntag(_dump("tigertag_elegoo_pla_grey.bin")))
        read_tag(link)
        # The 128-byte read and the AFC block probe, as for any NTAG.
        assert [e for e in link.trace if e.startswith("READ")] == [
            f"READ {p}" for p in range(0, 32, 4)] + ["READ 32", "READ 36"]

    def test_an_afc_written_tag_still_reads_as_before(self):
        image = bytes(16) + encode_tag_payload(
            weight_g=750, ftype="PETG", manufacturer="Anycubic",
            color_argb=0xFF00FF00)
        tag = RfidSimTag(bytes.fromhex("04112233445566"), image, ntag=True, pages=135)
        fil = read_tag(RfidSimLink(tag))["filament"]
        assert (fil["manufacturer"], fil["type"], fil["weight_g"]) == (
            "Anycubic", "PETG", 750)

    def test_a_blank_classic_tag_decodes_as_nothing(self):
        fil = read_tag(RfidSimLink(RfidSimTag(bytes.fromhex("01020304"))))["filament"]
        assert fil is None


class TestNdefBytesNeeded:
    @pytest.mark.parametrize("tlvs, needed", [
        (b"\x03\x10", 16 + 2 + 0x10),                      # short length
        (b"\x00\x00\x03\x05", 16 + 4 + 5),                 # NULL TLVs skipped
        (b"\x01\x03\xa0\x0c\x34\x03\x08", 16 + 5 + 2 + 8),  # lock TLV stepped over
        (b"\x03\xff\x01\x00", 16 + 4 + 0x100),             # three-byte length
        (b"\x03\xff\x7f\xff", NTAG_MAX_BYTES),             # capped at NTAG216
        (b"\xfe", None),                                   # terminator first
        (b"\x7b\x00\x65\x00", None),                       # not NDEF (Anycubic)
    ])
    def test_ndef_bytes_needed(self, tlvs, needed):
        assert ndef_bytes_needed(bytes(16) + tlvs + bytes(16)) == needed


class TestDecodeNdef:
    def test_the_first_read_alone_would_have_cut_the_message_short(self):
        image = _dump("openspool_generic_pla_magenta.bin")
        assert decode_ndef(image[:128]) is None
        assert decode_ndef(image[:161]) is not None

    def test_openspool_u1_extended_fields(self):
        fil = decode_ndef(_openspool(
            brand="Elegoo", type="petg", subtype="Rapid", color_hex="#AFAFAF",
            alpha="80", additional_color_hexes=["EEFFEE", "nope", "FF00FF"],
            min_temp="230", max_temp="260", bed_min_temp=0, bed_max_temp=80,
            weight=750, diameter="2.85"))
        assert fil == {
            "manufacturer": "Elegoo", "type": "PETG", "detailed": "Rapid",
            "color_argb": 0x80AFAFAF, "sku": "", "diameter_mm": 2.85, "weight_g": 750,
            "hotend_min_c": 230, "hotend_max_c": 260, "bed_temp_c": 80,
            "color_count": 3, "colors_argb": [0x80AFAFAF, 0xFFEEFFEE, 0xFFFF00FF],
        }

    def test_ndef_finds_a_format_in_any_record(self):
        other = _record(0x01, b"U", b"\x04example.com", last=False)
        spool = _record(0x02, b"application/json",
                        b'{"protocol": "openspool", "type": "abs", "color_hex": "112233"}')
        fil = decode_ndef(_ndef_image(other, spool))
        assert (fil["type"], fil["color_argb"]) == ("ABS", 0xFF112233)

    def test_no_records_is_none(self):
        assert decode_ndef(bytes(64)) is None

    def test_opentag3d_when_no_openspool(self):
        p = bytearray(0xE0)
        struct.pack_into(">H", p, 0, 2000)
        p[2:5] = b"ASA"
        fil = decode_ndef(_ndef_image(_record(0x02, b"application/opentag3d", bytes(p))))
        assert fil["type"] == "ASA"

    def test_spoolease_when_neither_other(self):
        fil = decode_ndef(_ndef_image(_record(0x01, b"U", b"\x04tag.spoolease.io/S1?M=PA-S")))
        assert fil["type"] == "PA"

    def test_records_no_format_knows_are_none(self):
        assert decode_ndef(_ndef_image(_record(0x01, b"T", b"hello"))) is None


class TestDecodeOpenspool:
    def test_openspool_needs_its_protocol_field(self):
        records = ndef_records(_ndef_image(_record(
            0x02, b"application/json", b'{"protocol": "other", "type": "PLA"}')))
        assert decode_openspool(records) is None

    @staticmethod
    def _records(**fields: object) -> list:
        return ndef_records(_openspool(**fields))

    def test_the_defaults_for_a_bare_record(self):
        assert decode_openspool(self._records()) == {
            "manufacturer": "Generic", "type": "PLA", "detailed": "",
            "color_argb": 0xFFFFFFFF, "sku": "", "diameter_mm": 1.75, "weight_g": None,
            "hotend_min_c": None, "hotend_max_c": None, "bed_temp_c": None}

    def test_filaman_has_the_same_fields(self):
        fields = dict(type="petg", color_hex="112233", weight=750, sku="AB12")
        fil = decode_openspool(self._records(protocol="filaman", **fields))
        assert (fil["type"], fil["color_argb"], fil["weight_g"], fil["sku"]) == (
            "PETG", 0xFF112233, 750, "AB12")
        assert fil == decode_openspool(self._records(**fields))

    @pytest.mark.parametrize("color_type, direction", [
        (0, "longitudinal"), (1, "coaxial"), ("1", "coaxial"), (2, None), (None, None)])
    def test_the_color_type_says_how_the_colors_run(self, color_type, direction):
        fil = decode_openspool(self._records(additional_color_hexes=["112233"],
                                             color_type=color_type))
        assert fil["color_count"] == 2
        assert fil.get("multi_color_direction") == direction

    def test_one_color_has_no_color_list(self):
        fil = decode_openspool(self._records(color_hex="112233", color_type=1))
        assert "color_count" not in fil
        assert "multi_color_direction" not in fil

    @pytest.mark.parametrize("more", [7, "112233", {"112233": 1}, None])
    def test_extra_colors_that_are_no_list_are_ignored(self, more):
        fil = decode_openspool(self._records(color_hex="445566", additional_color_hexes=more))
        assert fil["color_argb"] == 0xFF445566
        assert "color_count" not in fil

    def test_alpha_as_a_number_is_clamped(self):
        assert decode_openspool(self._records(alpha=300))["color_argb"] == 0xFFFFFFFF
        assert decode_openspool(self._records(alpha=-4))["color_argb"] == 0x00FFFFFF
        assert decode_openspool(self._records(alpha=16))["color_argb"] == 0x10FFFFFF

    def test_bad_alpha_is_opaque(self):
        assert decode_openspool(self._records(alpha="zz"))["color_argb"] == 0xFFFFFFFF
        assert decode_openspool(self._records(alpha=None))["color_argb"] == 0xFFFFFFFF
        assert decode_openspool(self._records(alpha=float("inf")))["color_argb"] == 0xFFFFFFFF

    def test_at_most_four_extra_colors(self):
        fil = decode_openspool(self._records(
            color_hex="000001", additional_color_hexes=["000002", "000003", "000004",
                                                        "000005", "000006"]))
        assert fil["colors_argb"] == [0xFF000001, 0xFF000002, 0xFF000003, 0xFF000004,
                                      0xFF000005]
        assert fil["color_count"] == 5

    def test_a_bad_or_zero_diameter_is_the_default(self):
        assert decode_openspool(self._records(diameter="wide"))["diameter_mm"] == 1.75
        assert decode_openspool(self._records(diameter=0))["diameter_mm"] == 1.75
        assert decode_openspool(self._records(diameter="nan"))["diameter_mm"] == 1.75

    def test_the_bed_minimum_wins_over_its_maximum(self):
        fil = decode_openspool(self._records(bed_min_temp=55, bed_max_temp=70))
        assert fil["bed_temp_c"] == 55

    def test_other_records_are_skipped(self):
        records = ndef_records(_ndef_image(
            _record(0x01, b"application/json", b"{}", last=False),
            _record(0x02, b"text/plain", b"{}", last=False),
            _record(0x02, b"application/json", b"\xff\xfe", last=False),
            _record(0x02, b"application/json", b"not json", last=False),
            _record(0x02, b"application/json", b"[1, 2]", last=False),
            _record(0x02, b"application/json",
                    b'{"protocol": "openspool", "type": "petg"}')))
        assert decode_openspool(records)["type"] == "PETG"

    def test_no_openspool_record_is_none(self):
        assert decode_openspool([]) is None


class TestDecodeSpoolease:
    def test_spoolease_url_with_rgba_colors(self):
        url = b"tag.spoolease.io/S1?M=PLA-S&MS=Matte&B=Acme&CC=FF000080;00FF00&NN=190&NX=220&WL=500"
        fil = decode_spoolease(ndef_records(_ndef_image(_record(0x01, b"U", b"\x04" + url))))
        assert (fil["type"], fil["detailed"]) == ("PLA", "Matte")   # PLA-S is PLA
        assert fil["colors_argb"] == [0x80FF0000, 0xFF00FF00]
        assert (fil["hotend_min_c"], fil["hotend_max_c"], fil["weight_g"]) == (190, 220, 500)

    def test_spoolease_ignores_other_urls(self):
        rec = _record(0x01, b"U", b"\x04example.com/S1?M=PLA")
        assert decode_spoolease(ndef_records(_ndef_image(rec))) is None

    @staticmethod
    def _records(query: bytes, prefix: int = 0x04, host: bytes = b"tag.spoolease.io/S1?"
                 ) -> list:
        return ndef_records(_ndef_image(_record(0x01, b"U", bytes([prefix]) + host + query)))

    def test_the_defaults_for_a_bare_url(self):
        assert decode_spoolease(self._records(b"")) == {
            "manufacturer": "Generic", "type": "PLA", "detailed": "",
            "color_argb": 0xFFFFFFFF, "diameter_mm": 1.75, "weight_g": None,
            "hotend_min_c": None, "hotend_max_c": None}

    def test_one_color_has_no_color_list(self):
        fil = decode_spoolease(self._records(b"M=petg&CC=%23112233"))
        assert (fil["type"], fil["color_argb"]) == ("PETG", 0xFF112233)
        assert "color_count" not in fil

    def test_bad_and_odd_length_colors_are_skipped(self):
        fil = decode_spoolease(self._records(b"CC=ZZZZZZ;12345;AABBCC;112233"))
        assert fil["colors_argb"] == [0xFFAABBCC, 0xFF112233]

    def test_an_unknown_prefix_byte_reads_as_no_prefix(self):
        fil = decode_spoolease(self._records(b"M=ABS-S", prefix=0x7F,
                                             host=b"https://TAG.spoolease.io/S1?"))
        assert fil["type"] == "ABS"

    @pytest.mark.parametrize("material, ftype, sub_type", [
        (b"ABS-S", "ABS", "Support"), (b"PA-S", "PA", "Support"), (b"PLA-S", "PLA", "Support"),
        (b"TPU-AMS", "TPU", "AMS"), (b"PLA-CF", "PLA-CF", "")])
    def test_an_ams_only_material_is_its_base_material(self, material, ftype, sub_type):
        fil = decode_spoolease(self._records(b"M=" + material))
        assert (fil["type"], fil["detailed"]) == (ftype, sub_type)

    def test_a_url_that_does_not_parse_is_skipped(self):
        records = ndef_records(_ndef_image(
            _record(0x01, b"U", b"\x04[tag.spoolease.io/S1?M=ABS", last=False),
            _record(0x01, b"U", b"\x04tag.spoolease.io/S1?M=PETG")))
        assert decode_spoolease(records)["type"] == "PETG"

    def test_another_path_is_skipped(self):
        assert decode_spoolease(self._records(b"M=PLA", host=b"tag.spoolease.io/S2?")) is None

    def test_other_records_are_skipped(self):
        records = ndef_records(_ndef_image(
            _record(0x02, b"U", b"\x04tag.spoolease.io/S1?M=ABS", last=False),
            _record(0x01, b"T", b"\x04tag.spoolease.io/S1?M=ABS", last=False),
            _record(0x01, b"U", b"", last=False),
            _record(0x01, b"U", b"\x04tag.spoolease.io/S1?M=TPU-AMS")))
        assert decode_spoolease(records)["type"] == "TPU"


class TestDecodeOpentag3d:
    def test_opentag3d_v1_is_not_read_with_the_v2_map(self):
        payload = struct.pack(">H", 1000) + b"PLA"
        rec = _record(0x02, b"application/opentag3d", payload)
        assert decode_opentag3d(ndef_records(_ndef_image(rec))) is None

    @staticmethod
    def _payload(**fields: bytes) -> bytearray:
        p = bytearray(0xE0)
        struct.pack_into(">H", p, 0, 2000)
        for off, raw in fields.items():
            start = int(off[1:], 16)
            p[start:start + len(raw)] = raw
        return p

    def test_every_field(self):
        p = self._payload(
            x02=b"PETG", x07=b"HF", x0C=b"Acme", x4C=b"SN1", x6C=b"SKU9",
            x84=struct.pack(">H", 2025) + b"\x07\x09", x8C=struct.pack(">H", 2850),
            x91=bytes([42]), x92=bytes([50]), x94=bytes([16]), x9A=bytes([13]),
            x9B=bytes([6]), x9C=struct.pack(">H", 1270), x9E=struct.pack(">H", 750),
            xA7=bytes([35]), x3C=b"\x11\x22\x33\xff", x44=b"\x00\x00\x01\x00")
        rec = _record(0x02, b"application/opentag3d", bytes(p))
        assert decode_opentag3d(ndef_records(_ndef_image(rec))) == {
            "manufacturer": "Acme", "type": "PETG", "detailed": "HF",
            "color_argb": 0xFF112233, "diameter_mm": 2.85, "density": 1.27,
            "weight_g": 750, "hotend_min_c": 210, "hotend_max_c": 250, "bed_temp_c": 80,
            "drying_temp_c": 65, "drying_time_h": 6, "serial": "SN1", "sku": "SKU9",
            "production": "2025-07-09", "td": 3.5, "color_count": 2,
            "colors_argb": [0xFF112233, 0x00000001]}

    def test_a_short_payload_reads_its_one_temperature_and_defaults(self):
        p = self._payload(x02=b"PLA", x90=bytes([40]))[:0x91]
        rec = _record(0x02, b"application/opentag3d", bytes(p))
        assert decode_opentag3d(ndef_records(_ndef_image(rec))) == {
            "manufacturer": "", "type": "PLA", "detailed": "", "color_argb": 0,
            "diameter_mm": 1.75, "density": None, "weight_g": None,
            "hotend_min_c": 200, "hotend_max_c": 200, "bed_temp_c": None,
            "drying_temp_c": None, "drying_time_h": None, "serial": "", "sku": "",
            "production": "", "td": None}

    def test_a_date_missing_its_day_is_blank(self):
        p = self._payload(x84=struct.pack(">H", 2025) + b"\x07\x00")
        rec = _record(0x02, b"application/opentag3d", bytes(p))
        assert decode_opentag3d(ndef_records(_ndef_image(rec)))["production"] == ""

    def test_other_records_are_skipped(self):
        good = bytes(self._payload(x02=b"ASA"))
        records = ndef_records(_ndef_image(
            _record(0x01, b"application/opentag3d", good, last=False),
            _record(0x02, b"application/json", good, last=False),
            _record(0x02, b"application/opentag3d", b"\x07", last=False),
            _record(0x02, b"application/opentag3d", good)))
        assert decode_opentag3d(records)["type"] == "ASA"


class TestDecodeQidi:
    def test_qidi_needs_known_codes_and_a_clean_sector(self):
        image = bytearray(1024)
        image[64:67] = bytes([0x29, 0x12, 0x01])
        assert decode_qidi(bytes(image))["type"] == "PETG"
        image[70] = 1                                       # trailing data: not QIDI
        assert decode_qidi(bytes(image)) is None
        image[70] = 0
        image[64] = 0x7F                                    # unknown material
        assert decode_qidi(bytes(image)) is None

    def test_a_known_tag_decodes(self):
        image = bytearray(112)
        image[64:67] = bytes([0x02, 0x01, 0x01])
        assert decode_qidi(bytes(image)) == {
            "manufacturer": "QIDI", "type": "PLA", "detailed": "Matte",
            "color_argb": 0xFFFAFAFA, "diameter_mm": 1.75}

    def test_too_short_is_none(self):
        image = bytearray(111)
        image[64:67] = bytes([0x02, 0x01, 0x01])
        assert decode_qidi(bytes(image)) is None

    def test_each_code_must_be_set(self):
        for blank in (0, 1, 2):
            codes = [0x02, 0x01, 0x01]
            codes[blank] = 0
            image = bytearray(112)
            image[64:67] = bytes(codes)
            assert decode_qidi(bytes(image)) is None

    def test_an_unknown_color_is_none(self):
        image = bytearray(112)
        image[64:67] = bytes([0x02, 0xFE, 0x01])
        assert decode_qidi(bytes(image)) is None


class TestDecodeTigertag:
    def test_tigertag_unknown_ids_still_decode(self):
        u = bytearray(48)
        struct.pack_into(">I", u, 0, 0x5BF59264)
        struct.pack_into(">H", u, 8, 9999)                 # material not in table
        struct.pack_into(">H", u, 14, 9999)                # brand not in table
        u[20:24] = bytes([0, 1, 0, 35])                    # 1 kg
        fil = decode_tigertag(bytes(16) + bytes(u))
        assert (fil["manufacturer"], fil["type"], fil["weight_g"]) == (
            "Unknown(9999)", "Unknown(9999)", 256000)

    def test_tigertag_needs_its_id(self):
        assert decode_tigertag(bytes(16) + bytes(48)) is None

    @staticmethod
    def _user(**fields: int) -> bytearray:
        """:return bytearray: TigerTag user memory (from page 4), 48 bytes"""
        u = bytearray(48)
        struct.pack_into(">I", u, 0, 0xBC0FCB97)
        for off, value in fields.items():
            u[int(off[1:])] = value
        return u

    def test_every_field(self):
        u = self._user()
        struct.pack_into(">H", u, 8, 3368)                 # PC / PC-ABS
        u[10], u[11] = 64, 99                              # Glitter, unknown aspect
        u[13] = 221                                        # 2.85 mm
        struct.pack_into(">H", u, 14, 1068)                # SainSmart
        u[16:20] = bytes([0x11, 0x22, 0x33, 0x80])         # R G B A
        u[20:24] = bytes([0, 0, 2, 2])                     # 2 kg
        struct.pack_into(">H", u, 24, 250)
        struct.pack_into(">H", u, 26, 270)
        u[28], u[29], u[30], u[31] = 70, 6, 0, 90          # bed from its max
        struct.pack_into(">I", u, 32, 86400)               # 2000-01-02
        struct.pack_into(">H", u, 44, 42)                  # td 4.2
        assert decode_tigertag(bytes(16) + bytes(u)) == {
            "manufacturer": "SainSmart", "type": "PC", "detailed": "PC-ABS Glitter",
            "color_argb": 0x80112233, "weight_g": 2000, "diameter_mm": 2.85,
            "density": 1.19, "hotend_min_c": 250, "hotend_max_c": 270,
            "drying_temp_c": 70, "drying_time_h": 6, "bed_temp_c": 90,
            "production": "2000-01-02", "td": 4.2}

    def test_unset_fields_are_none(self):
        u = self._user()
        struct.pack_into(">H", u, 8, 425)                  # ABS-CF, name same as type
        u[30] = 80
        fil = decode_tigertag(bytes(16) + bytes(u[:46]))
        assert fil == {
            "manufacturer": "Unknown(0)", "type": "ABS-CF", "detailed": "",
            "color_argb": 0, "weight_g": None, "diameter_mm": 1.75, "density": 1.04,
            "hotend_min_c": None, "hotend_max_c": None, "drying_temp_c": None,
            "drying_time_h": None, "bed_temp_c": 80, "production": "", "td": None}

    def test_a_unit_that_is_no_weight_gives_no_weight(self):
        u = self._user()
        u[20:24] = bytes([0, 1, 0, 77])
        assert decode_tigertag(bytes(16) + bytes(u))["weight_g"] is None

    @pytest.mark.parametrize("aspects, colors, direction", [
        ((104, 252), 2, "coaxial"),                        # Basic, Bicolor
        ((104, 24), 3, "coaxial"),                         # Basic, Tricolor
        ((104, 145), 3, "longitudinal"),                   # Basic, Rainbow
        ((252, 104), 2, "coaxial"),
        ((24, 252), 2, "coaxial"),                         # both say: the second one
    ])
    def test_every_color_and_how_they_run(self, aspects, colors, direction):
        u = self._user()
        u[10], u[11] = aspects
        u[16:20] = b"\x11\x22\x33\x80"
        u[36:39] = b"\x44\x55\x66"
        u[40:43] = b"\x77\x88\x99"
        fil = decode_tigertag(bytes(16) + bytes(u))
        assert fil["colors_argb"] == [0x80112233, 0x80445566, 0x80778899][:colors]
        assert (fil["color_count"], fil["multi_color_direction"]) == (colors, direction)

    def test_one_color_leaves_the_other_two_out(self):
        u = self._user(x10=104, x11=92)                    # Basic, Silk
        u[36:39] = b"\x44\x55\x66"
        fil = decode_tigertag(bytes(16) + bytes(u))
        assert "colors_argb" not in fil
        assert "multi_color_direction" not in fil

    def test_an_aspect_the_name_already_says_is_not_repeated(self):
        u = self._user(x10=92, x11=252)                    # Silk, Bicolor
        struct.pack_into(">H", u, 8, 10602)                # PLA / PLA Silk
        fil = decode_tigertag(bytes(16) + bytes(u))
        assert (fil["type"], fil["detailed"]) == ("PLA", "PLA Silk Bicolor")

    def test_no_material_has_no_name(self):
        u = self._user(x8=0xFF, x9=0xFF)
        fil = decode_tigertag(bytes(16) + bytes(u))
        assert (fil["type"], fil["detailed"], fil["density"]) == ("", "", None)

    def test_too_short_is_none(self):
        u = self._user()
        assert decode_tigertag(bytes(16) + bytes(u[:45])) is None

    def test_a_date_the_clock_cannot_hold_is_blank(self, monkeypatch):
        class _Clock:
            @staticmethod
            def fromtimestamp(stamp: float, tz: object = None) -> None:
                raise OverflowError("year out of range")

        monkeypatch.setattr(readers_mod, "datetime", _Clock)
        u = self._user()
        struct.pack_into(">I", u, 32, 86400)
        assert decode_tigertag(bytes(16) + bytes(u))["production"] == ""


class TestU16be:
    def test_big_endian(self):
        assert readers_mod._u16be(b"\x00\x12\x34", 1) == 0x1234


class TestNdefTlv:
    def test_finds_the_message_after_null_and_lock_tlvs(self):
        image = bytes(16) + b"\x00\x01\x03\xa0\x0c\x34\x03\x05" + bytes(8)
        assert readers_mod._ndef_tlv(image) == (24, 5)

    def test_a_three_byte_length(self):
        assert readers_mod._ndef_tlv(bytes(16) + b"\x03\xff\x01\x00") == (20, 0x100)

    def test_a_truncated_three_byte_length_is_none(self):
        assert readers_mod._ndef_tlv(bytes(16) + b"\x03\xff\x01") is None

    def test_a_terminator_is_none(self):
        assert readers_mod._ndef_tlv(bytes(16) + b"\xfe\x03\x05") is None

    def test_a_tlv_without_its_length_is_none(self):
        assert readers_mod._ndef_tlv(bytes(16) + b"\x00\x03") is None

    def test_running_off_the_end_is_none(self):
        assert readers_mod._ndef_tlv(bytes(16) + b"\x01\x08\x00") is None
        assert readers_mod._ndef_tlv(bytes(16)) is None


class TestNdefRecords:
    def test_reads_each_record_to_the_message_end(self):
        image = _ndef_image(_record(0x01, b"U", b"\x04a", last=False),
                            _record(0x02, b"x/y", b"{}"),
                            _record(0x01, b"T", b"never"))
        assert ndef_records(image) == [(0x01, "U", b"\x04a"), (0x02, "x/y", b"{}")]

    def test_a_long_record_and_an_id(self):
        payload = bytes(range(256)) + b"!"
        rec = bytes([0x02 | 0x40 | 0x08, 1]) + struct.pack(">I", len(payload)) + b"\x03" \
            + b"T" + b"abc" + payload
        assert ndef_records(_ndef_image(rec)) == [(0x02, "T", payload)]

    def test_records_without_a_message_end_run_to_the_last_one(self):
        image = _ndef_image(_record(0x01, b"U", b"a", last=False),
                            _record(0x01, b"U", b"b", last=False))
        assert ndef_records(image) == [(0x01, "U", b"a"), (0x01, "U", b"b")]

    def test_a_truncated_long_header_ends_the_list(self):
        image = _ndef_image(_record(0x01, b"U", b"a", last=False), b"\x02\x01\x00\x00")
        assert ndef_records(image) == [(0x01, "U", b"a")]

    def test_a_missing_id_length_ends_the_list(self):
        image = _ndef_image(_record(0x01, b"U", b"a", last=False), b"\x59\x01\x00")
        assert ndef_records(image) == [(0x01, "U", b"a")]

    def test_a_truncated_payload_ends_the_list(self):
        assert ndef_records(_ndef_image(b"\xd1\x01\x09U\x04ab")) == []

    def test_a_message_too_short_for_a_record_is_empty(self):
        assert ndef_records(_ndef_image(b"\xd1\x01")) == []

    def test_no_message_is_empty(self):
        assert ndef_records(bytes(32)) == []


class TestFloatOr:
    def test_numbers_and_numeric_strings(self):
        assert readers_mod._float_or("2.85") == 2.85
        assert readers_mod._float_or(7) == 7.0

    def test_anything_else_is_the_default(self):
        assert readers_mod._float_or(None) is None
        assert readers_mod._float_or("wide", 1.75) == 1.75
        assert readers_mod._float_or([1], 1.75) == 1.75

    @pytest.mark.parametrize("value", ["inf", "-inf", "nan", 10 ** 400])
    def test_a_number_that_is_not_finite_is_the_default(self, value):
        assert readers_mod._float_or(value) is None
        assert readers_mod._float_or(value, 1.75) == 1.75


class TestIntOr:
    def test_numbers_and_numeric_strings(self):
        assert readers_mod._int_or("230") == 230
        assert readers_mod._int_or("2.9") == 2
        assert readers_mod._int_or(7.5) == 7

    def test_anything_else_is_the_default(self):
        assert readers_mod._int_or(None) is None
        assert readers_mod._int_or("hot", 0) == 0
        assert readers_mod._int_or([1], 5) == 5
        assert readers_mod._int_or("inf", 0) == 0


class TestHexRgb:
    def test_six_hex_digits_with_or_without_a_hash(self):
        assert readers_mod._hex_rgb("#A1b2C3") == 0xA1B2C3
        assert readers_mod._hex_rgb(" 00ff00 ") == 0x00FF00

    def test_the_wrong_length_is_none(self):
        assert readers_mod._hex_rgb("FFF") is None
        assert readers_mod._hex_rgb("FF00FF80") is None
        assert readers_mod._hex_rgb(None) is None

    def test_non_hex_is_none(self):
        assert readers_mod._hex_rgb("GG0000") is None


class TestNtagNdef:
    #: An OpenSpool record that runs past the first 128-byte read.
    LONG = dict(type="abs", color_hex="112233", brand="B" * 150)

    def test_reads_on_to_the_end_of_the_message(self):
        image = _openspool(**self.LONG)
        need = ndef_bytes_needed(image)
        mc = _FakeNtag(image[128:need])
        fil, data = readers_mod._ntag_ndef(mc, image[:128])
        assert (fil["type"], fil["color_argb"]) == ("ABS", 0xFF112233)
        assert data == image[:need]
        assert mc.calls == [(need - 128, 32)]

    def test_a_message_already_read_reads_nothing_more(self):
        image = _openspool(type="abs")
        mc = _FakeNtag(None)
        fil, data = readers_mod._ntag_ndef(mc, image)
        assert fil["type"] == "ABS"
        assert data == image
        assert mc.calls == []

    def test_a_failed_read_on_is_none_with_what_was_read(self):
        image = _openspool(**self.LONG)
        mc = _FakeNtag(None)
        assert readers_mod._ntag_ndef(mc, image[:128]) == (None, image[:128])
        assert len(mc.calls) == 1

    def test_no_message_decodes_nothing(self):
        mc = _FakeNtag(None)
        assert readers_mod._ntag_ndef(mc, bytes(64)) == (None, bytes(64))
        assert mc.calls == []


class TestMapTagToSlotInfo:
    """map_tag_to_slot_info (afc_lib/rfid/core.py) on a decoded tag."""

    def test_td_reaches_slot_info(self):
        info = map_tag_to_slot_info({"uid": "01", "filament": {"type": "PLA", "td": 4.2}})
        assert info["td"] == 4.2
