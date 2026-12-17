"""Unit tests for extras/AFC_RFID.py and the rfid: True dispatch (afc_lib/rfid/units.py)."""

from __future__ import annotations

import configparser
from typing import Any, Dict, List, Optional

import pytest

from afc_lib.rfid import units as rfid_units
from afc_lib.rfid.config import SHARED_OPTIONS, PrefixedConfig
from extras.AFC_RFID import AFC_RFID, _hex_key, load_config
from tests.conftest import MockConfig


class RfidSectionConfigError(configparser.Error):
    """The section's ``config.error``, kept distinct so a test can see an error came through it."""


class RfidSectionConfig(MockConfig):
    """
    The ``[AFC_RFID]`` section. Klipper's ConfigWrapper.error is the
    exception class, so ``config.error(msg)`` only builds the error and the
    caller has to raise it; MockConfig.error would raise on its own.
    """

    error = RfidSectionConfigError

    def __init__(self, values: Optional[Dict[str, Any]] = None,
                 name: str = "AFC_RFID", sections: List[str] = ()) -> None:
        """
        :param values: option values as written in the section; unset when absent
        :param name: the section's name
        :param sections: other sections the printer config has
        """
        super().__init__(name=name, values=values)
        for section in sections:
            self.fileconfig.add_section(section)


class TestHexKey:
    def test_hex_key_parses_to_bytes(self):
        config = RfidSectionConfig({"k": "aabbcc"})
        assert _hex_key(config, "k") == b"\xaa\xbb\xcc"

    def test_hex_key_unset_is_none(self):
        # Also pins that a default is passed: MockConfig raises on an unset option without one.
        assert _hex_key(RfidSectionConfig(), "missing") is None
        # Whitespace alone strips to unset; bytes.fromhex would read it as b"".
        assert _hex_key(RfidSectionConfig({"k": "   "}), "k") is None

    def test_hex_key_none_value_is_none(self):
        # A wrapper handing back None for the option reads as unset, not a crash.
        assert _hex_key(RfidSectionConfig({"k": None}), "k") is None

    def test_hex_key_bad_hex_raises_config_error(self):
        config = RfidSectionConfig({"bambu_master_key": "nothex!"})
        with pytest.raises(configparser.Error) as raised:
            _hex_key(config, "bambu_master_key")
        assert type(raised.value) is RfidSectionConfigError
        assert str(raised.value) == (
            "AFC_RFID: 'bambu_master_key' must be hex characters, got 'nothex!'")


class TestAFCRFIDInit:
    def test_keys_parsed_from_section(self):
        section = AFC_RFID(RfidSectionConfig({
            "bambu_master_key": "00112233445566778899aabbccddeeff",
            "creality_key": "0f0e0d",
            # creality_encryption_key left unset
        }))
        assert section.bambu_master_key == (b"\x00\x11\x22\x33\x44\x55\x66\x77"
                                            b"\x88\x99\xaa\xbb\xcc\xdd\xee\xff")
        assert section.creality_key == b"\x0f\x0e\x0d"
        assert section.creality_encryption_key is None
        assert section.auto_spoolman_create is False
        assert section.u1 is None

    def test_status_says_what_is_set_without_the_keys(self):
        section = load_config(RfidSectionConfig({
            "bambu_master_key": "01", "creality_key": "02", "creality_encryption_key": "03",
            "auto_spoolman_create": True}))
        assert type(section) is AFC_RFID
        assert section.get_status() == {"bambu_key": True, "creality_keys": True,
                                        "auto_spoolman_create": True, "u1_reader": False}


class TestPrefixedConfig:
    def _unit(self, values: Dict[str, Any]) -> RfidSectionConfig:
        return RfidSectionConfig(values, name="AFC_BoxTurtle Turtle_1")

    def test_reads_the_prefixed_option_under_the_reader_name(self):
        cfg = PrefixedConfig(self._unit({"rfid_serial": "/dev/x", "serial": "/dev/unit"}),
                             "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.get_name() == "AFC_BoxTurtle_rfid"
        assert cfg.get("serial") == "/dev/x"
        assert cfg.get("missing", "dflt") == "dflt"

    def test_a_shared_option_falls_back_to_the_shared_section(self):
        shared = RfidSectionConfig({"bambu_master_key": "aa", "auto_spoolman_create": True})
        cfg = PrefixedConfig(self._unit({"rfid_auto_spoolman_create": False}), "rfid_",
                             "AFC_BoxTurtle_rfid", shared=shared, shared_options=SHARED_OPTIONS)
        assert cfg.get("bambu_master_key", "") == "aa"
        # The unit's own value wins over [AFC_RFID]'s.
        assert cfg.getboolean("auto_spoolman_create", False) is False

    def test_an_unshared_option_never_reads_the_shared_section(self):
        shared = RfidSectionConfig({"serial": "/dev/shared"})
        cfg = PrefixedConfig(self._unit({}), "rfid_", "AFC_BoxTurtle_rfid",
                             shared=shared, shared_options=SHARED_OPTIONS)
        assert cfg.get("serial", None) is None

    def test_prefix_options_drop_the_unit_prefix(self):
        cfg = PrefixedConfig(self._unit({"rfid_reader0_bus": 0, "rfid_reader1_bus": 1,
                                         "reader9": 1}), "rfid_", "AFC_BoxTurtle_rfid")
        assert sorted(cfg.get_prefix_options("reader")) == ["reader0_bus", "reader1_bus"]


class TestUnitDispatch:
    def test_a_unit_type_without_a_reader_is_a_config_error(self):
        config = RfidSectionConfig({"rfid": True}, name="AFC_NightOwl Owl_1")
        with pytest.raises(configparser.Error) as raised:
            rfid_units.attach(object(), config)
        assert str(raised.value).startswith(
            "[AFC_NightOwl Owl_1]: 'rfid: True' is set, but AFC_NightOwl units have no RFID "
            "reader.")

    def test_a_known_unit_type_goes_to_its_module(self, monkeypatch):
        seen = []

        class _Module:
            @staticmethod
            def attach(unit, config):
                seen.append((unit, config.get_name()))
                return "reader"

        monkeypatch.setitem(rfid_units.READERS, "AFC_Test", "tests.fake_rfid_module")
        monkeypatch.setattr(rfid_units.importlib, "import_module",
                            lambda name: _Module if name == "tests.fake_rfid_module" else None)
        unit = object()
        assert rfid_units.attach(unit, RfidSectionConfig(name="AFC_Test T1")) == "reader"
        assert seen == [(unit, "AFC_Test T1")]

    def test_a_usb_boxturtle_gets_the_boxturtle_reader(self):
        assert rfid_units.READERS["AFC_BoxTurtleUSB"] == rfid_units.READERS["AFC_BoxTurtle"]
