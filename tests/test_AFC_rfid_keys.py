"""Unit tests for extras/AFC_rfid_keys.py."""

from __future__ import annotations

import configparser
from typing import Dict, Optional

import pytest

from extras.AFC_rfid_keys import (
    AFC_rfid_keys,
    decode_key,
    lane_slots,
    load_config,
    option_name,
    slot_list,
)
from tests.conftest import MockConfig


KEY = "00112233445566778899aabbccddeeff"
KEY_BYTES = b"\x00\x11\x22\x33\x44\x55\x66\x77\x88\x99\xaa\xbb\xcc\xdd\xee\xff"


class RfidKeysConfigError(configparser.Error):
    """The section's ``config.error``, kept distinct so a test can see an error came through it."""


class RfidKeysSectionConfig(MockConfig):
    """
    The ``[AFC_rfid_keys]`` section. Klipper's ConfigWrapper.error is the
    exception class, so ``config.error(msg)`` only builds the error and the
    caller has to raise it; MockConfig.error would raise on its own.
    """

    error = RfidKeysConfigError

    def __init__(self, values: Optional[Dict[str, Optional[str]]] = None,
                 name: str = "AFC_rfid_keys") -> None:
        """
        :param values: option values as written in the section; unset when absent
        :param name: the section's name
        """
        super().__init__(name=name, values=values)


class TestOptionName:
    def test_it_names_the_section_and_the_option(self):
        config = RfidKeysSectionConfig(name="AFC_BoxTurtle_rfid reader0")
        assert option_name(config, "lanes") == "[AFC_BoxTurtle_rfid reader0] lanes"


class TestDecodeKey:
    @pytest.mark.parametrize("value", [KEY, f"  {KEY.upper()} ", "0011 2233 4455 6677 8899 aabb "
                                                                 "ccdd eeff"])
    def test_a_key_is_16_bytes(self, value):
        assert decode_key(RfidKeysSectionConfig({"k": value}), "k") == KEY_BYTES

    @pytest.mark.parametrize("values", [{}, {"k": None}, {"k": ""}, {"k": "   "}])
    def test_a_key_that_is_not_set_is_none(self, values):
        assert decode_key(RfidKeysSectionConfig(values), "k") is None

    @pytest.mark.parametrize("value, problem", [
        ("0" * 30, "but has 30"), ("0" * 31, "but has 31"), ("0" * 34, "but has 34"),
        ("0" * 31 + "g", "but has other characters in it"),
        ("0x" + "0" * 30, "but has other characters in it")])
    def test_anything_else_is_a_config_error_that_does_not_print_it(self, value, problem):
        with pytest.raises(RfidKeysConfigError) as raised:
            decode_key(RfidKeysSectionConfig({"creality_key": value}), "creality_key")
        assert str(raised.value) == (
            f"[AFC_rfid_keys] creality_key must be 32 hex characters, {problem}")


class TestSlotList:
    @pytest.mark.parametrize("values, slots", [
        ({"slots": "0, 1"}, [0, 1]), ({"slots": " , 3 ,, 2 , "}, [3, 2]), ({"slots": ""}, []),
        ({"slots": None}, []), ({}, [])])
    def test_lists_the_slots_as_written(self, values, slots):
        assert slot_list(RfidKeysSectionConfig(values)) == slots

    @pytest.mark.parametrize("entry", ["x", "-1", "1.5"])
    def test_a_bad_entry_is_a_config_error(self, entry):
        config = RfidKeysSectionConfig({"slots": f"0, {entry}"}, name="AFC_Vivid_rfid reader0")
        with pytest.raises(RfidKeysConfigError) as raised:
            slot_list(config)
        assert str(raised.value) == (
            f"[AFC_Vivid_rfid reader0] slots: '{entry}' is not a slot number")


class TestLaneSlots:
    @pytest.mark.parametrize("values, found", [
        ({"lane_slot_map": "lane1:0, lane2 : 3,,"}, {"lane1": 0, "lane2": 3}),
        ({"lane_slot_map": ""}, {}), ({"lane_slot_map": None}, {}), ({}, {})])
    def test_maps_each_lane_to_its_slot(self, values, found):
        assert lane_slots(RfidKeysSectionConfig(values)) == found

    @pytest.mark.parametrize("entry", ["lane2", "lane2:", ":1", "lane2:x", "lane2:-1", "lane2:0:1"])
    def test_a_bad_entry_is_a_config_error(self, entry):
        config = RfidKeysSectionConfig({"lane_slot_map": f"lane1:0, {entry}"},
                                       name="AFC_Vivid_rfid")
        with pytest.raises(RfidKeysConfigError) as raised:
            lane_slots(config)
        assert str(raised.value) == (f"[AFC_Vivid_rfid] lane_slot_map: '{entry}' is not a lane "
                                     f"and its slot number, such as lane1:0")


class TestAFCrfidkeysInit:
    def test_each_key_comes_from_its_own_option(self):
        keys = AFC_rfid_keys(RfidKeysSectionConfig({
            "bambu_master_key": "01" * 16,
            "creality_key": "02" * 16,
            "creality_encryption_key": "03" * 16,
        }))
        assert vars(keys) == {
            "bambu_master_key": b"\x01" * 16,
            "creality_key": b"\x02" * 16,
            "creality_encryption_key": b"\x03" * 16,
        }

    def test_a_key_left_out_is_none(self):
        keys = AFC_rfid_keys(RfidKeysSectionConfig({"bambu_master_key": KEY}))
        assert vars(keys) == {
            "bambu_master_key": KEY_BYTES,
            "creality_key": None,
            "creality_encryption_key": None,
        }


class TestLoadConfig:
    def test_load_config_returns_keys_object(self):
        keys = load_config(RfidKeysSectionConfig({"creality_key": KEY}))
        assert type(keys) is AFC_rfid_keys
        assert vars(keys) == {
            "bambu_master_key": None,
            "creality_key": KEY_BYTES,
            "creality_encryption_key": None,
        }
