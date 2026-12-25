"""AFC_BAMBU_FLASH must send each bridge an image built for its chip.

A Pico bridge takes a .uf2, flattened; the BridgeBox S3 and C3 take their
ESP-IDF app .bin unchanged. Both arrive through firmware_image(), which also names the
chip so the flash command can refuse a mismatch before a byte is sent. The
S3 firmware reports "ESP32S3" in `info`; that name is not cross-checked here
because this test ships with the module and the firmware tree does not (see
test_repo_boundary.py).
"""
from __future__ import annotations

import struct

import pytest

from extras.AFC_BambuAMS import firmware_image


def _esp_header(chip_id: int) -> bytes:
    """The first 24 bytes of an ESP-IDF app image for `chip_id`."""
    hdr = bytearray(24)
    hdr[0] = 0xE9                        # image magic
    hdr[1] = 4                           # segment count
    struct.pack_into("<H", hdr, 12, chip_id)
    return bytes(hdr)


class TestFirmwareImage:
    NOT_AN_IMAGE = "the file is not a BridgeBox firmware image; download it again"

    def test_s3_image_passes_through_unchanged(self) -> None:
        blob = _esp_header(9) + bytes(range(256)) * 4
        img, chip = firmware_image(blob)
        assert img == blob
        assert chip == "ESP32S3"

    def test_c3_image_passes_through_unchanged(self) -> None:
        blob = _esp_header(5) + bytes(range(256)) * 4
        img, chip = firmware_image(blob)
        assert img == blob
        assert chip == "ESP32C3"

    def test_esp_image_for_an_unknown_chip_is_refused(self) -> None:
        # 2 is the ESP32-S2, which no bridge uses.
        with pytest.raises(ValueError) as raised:
            firmware_image(_esp_header(2) + bytes(64))
        assert str(raised.value) == "an ESP image for chip id 2, which no BridgeBox uses"

    def test_anything_else_goes_to_the_uf2_reader(self) -> None:
        # Not an ESP image, and not whole UF2 blocks either: the UF2 reader's
        # own complaint, which proves the dispatch took that path.
        with pytest.raises(ValueError) as raised:
            firmware_image(b"\x00" * 100)
        assert str(raised.value) == self.NOT_AN_IMAGE

    def test_esp_magic_in_a_blob_too_short_for_a_header_goes_to_the_uf2_reader(
            self) -> None:
        # The magic byte alone is not enough: a blob under 24 bytes has no
        # chip id to read, so it is handed to the UF2 reader.
        with pytest.raises(ValueError) as raised:
            firmware_image(b"\xE9" + bytes(9))
        assert str(raised.value) == self.NOT_AN_IMAGE
