"""Unit tests for extras/AFC_RFID.py and the rfid: True dispatch (afc_lib/rfid/units.py)."""

from __future__ import annotations

import configparser
import importlib.util
import sys
from typing import Any, Dict, List, Optional

import pytest

from afc_lib.rfid import units as rfid_units
from afc_lib.rfid.config import (SHARED_OPTIONS, PrefixedConfig, decode_key, lane_slots,
                                 option_name, reader_indexes, shared_section, slot_list,
                                 unit_reader_config)
import extras.AFC_RFID as afc_rfid_mod
from extras.AFC_RFID import AFC_RFID, load_config
from tests.conftest import MockConfig


#: A made-up decode key and its 16 bytes.
KEY = "00112233445566778899aabbccddeeff"
KEY_BYTES = b"\x00\x11\x22\x33\x44\x55\x66\x77\x88\x99\xaa\xbb\xcc\xdd\xee\xff"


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


class TestAFCRFIDInit:
    def test_keys_parsed_from_section(self):
        section = AFC_RFID(RfidSectionConfig({
            "bambu_master_key": KEY,
            "creality_key": "0f" * 16,
            # creality_encryption_key left unset
        }))
        assert section.bambu_master_key == KEY_BYTES
        assert section.creality_key == b"\x0f" * 16
        assert section.creality_encryption_key is None
        assert section.auto_spoolman_create is False
        assert section.u1 is None

    @pytest.mark.parametrize("option", ["bambu_master_key", "creality_key",
                                        "creality_encryption_key"])
    def test_a_key_of_the_wrong_length_is_a_config_error(self, option):
        with pytest.raises(RfidSectionConfigError) as raised:
            AFC_RFID(RfidSectionConfig({option: "0102"}))
        assert str(raised.value) == f"[AFC_RFID] {option} must be 32 hex characters, but has 4"


class TestAFCRFIDGetStatus:
    def test_status_says_what_is_set_without_the_keys(self):
        section = load_config(RfidSectionConfig({
            "bambu_master_key": KEY, "creality_key": KEY, "creality_encryption_key": KEY,
            "auto_spoolman_create": True}))
        assert type(section) is AFC_RFID
        assert section.get_status() == {"bambu_key": True, "creality_keys": True,
                                        "auto_spoolman_create": True, "u1_reader": False}

    def test_nothing_set_reports_all_false(self):
        section = AFC_RFID(RfidSectionConfig())
        assert section.get_status() == {"bambu_key": False, "creality_keys": False,
                                        "auto_spoolman_create": False, "u1_reader": False}

    def test_creality_keys_need_the_key(self):
        section = AFC_RFID(RfidSectionConfig({"creality_encryption_key": KEY}))
        assert section.get_status()["creality_keys"] is False

    def test_creality_keys_need_the_encryption_key(self):
        section = AFC_RFID(RfidSectionConfig({"creality_key": KEY}))
        assert section.get_status()["creality_keys"] is False

    def test_a_running_u1_reader_is_reported(self):
        section = AFC_RFID(RfidSectionConfig())
        section.u1 = object()
        assert section.get_status()["u1_reader"] is True


class TestLoadConfig:
    def test_returns_the_section_object_built_from_the_config(self):
        config = RfidSectionConfig({"creality_key": KEY})
        section = load_config(config)
        assert type(section) is AFC_RFID
        assert section.printer is config.get_printer()
        assert section.creality_key == KEY_BYTES


def _exec_afc_rfid_with_blocked_import(monkeypatch: pytest.MonkeyPatch, blocked: str) -> None:
    """
    Run a throwaway copy of extras/AFC_RFID.py with one dependency made unimportable.

    :param monkeypatch: restores the blocked sys.modules entry afterward
    :param blocked: module name whose import should fail
    """
    monkeypatch.setitem(sys.modules, blocked, None)
    spec = importlib.util.spec_from_file_location("extras._afc_rfid_import_guard_probe",
                                                  afc_rfid_mod.__file__)
    spec.loader.exec_module(importlib.util.module_from_spec(spec))


class TestAFCRFIDModuleImportGuards:
    def test_rfid_config_import_failure_raises_config_error(self, monkeypatch):
        with pytest.raises(configparser.Error) as exc_info:
            _exec_afc_rfid_with_blocked_import(monkeypatch, "afc_lib.rfid.config")
        assert str(exc_info.value).startswith(
            "Error when trying to import afc_lib.rfid.config\nTraceback")


class _RecordingSection:
    """
    A section that answers every read with a tagged value and records the call, so a test can
    see which section an option was read from, under which name, and with which arguments.
    """

    error = RfidSectionConfigError

    def __init__(self, tag: str, values: Optional[Dict[str, Any]] = None) -> None:
        """
        :param tag: what this section's answers start with
        :param values: options ``get(name, None)`` finds set; any other reads as unset
        """
        self.tag = tag
        self.values = values or {}
        self.calls: List[tuple] = []

    def _answer(self, kind: str, name: str, args: tuple, kwargs: dict) -> Any:
        self.calls.append((kind, name, args, kwargs))
        return f"{self.tag}:{kind}:{name}"

    def get(self, name, *args, **kwargs):
        if args == (None,) and not kwargs:
            self.calls.append(("get", name, args, kwargs))
            return self.values.get(name)
        return self._answer("get", name, args, kwargs)

    def getint(self, name, *args, **kwargs):
        return self._answer("getint", name, args, kwargs)

    def getfloat(self, name, *args, **kwargs):
        return self._answer("getfloat", name, args, kwargs)

    def getboolean(self, name, *args, **kwargs):
        return self._answer("getboolean", name, args, kwargs)

    def getlist(self, name, *args, **kwargs):
        return self._answer("getlist", name, args, kwargs)

    def getchoice(self, name, *args, **kwargs):
        return self._answer("getchoice", name, args, kwargs)

    def getsection(self, section):
        self.calls.append(("getsection", section, (), {}))
        return f"{self.tag}:section:{section}"

    def get_printer(self):
        return f"{self.tag}:printer"

    def get_prefix_options(self, prefix):
        self.calls.append(("get_prefix_options", prefix, (), {}))
        return [opt for opt in sorted(self.values) if opt.startswith(prefix)]


def _unit_section(values: Dict[str, Any]) -> RfidSectionConfig:
    """:return RfidSectionConfig: a BoxTurtle unit's section with the given options"""
    return RfidSectionConfig(values, name="AFC_BoxTurtle Turtle_1")


class TestPrefixedConfigInit:
    def test_keeps_the_section_and_its_error_class(self):
        unit = _unit_section({})
        shared = RfidSectionConfig()
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid", shared=shared,
                             shared_options=["creality_key", "creality_key"])
        assert cfg._config is unit
        assert cfg._prefix == "rfid_"
        assert cfg._name == "AFC_BoxTurtle_rfid"
        assert cfg._shared is shared
        assert cfg._shared_options == frozenset({"creality_key"})
        assert cfg.error is RfidSectionConfigError
        assert cfg.fileconfig is unit.fileconfig

    def test_a_section_without_a_fileconfig_has_none(self):
        cfg = PrefixedConfig(_RecordingSection("unit"), "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.fileconfig is None
        assert cfg._shared is None
        assert cfg._shared_options == frozenset()


class TestPrefixedConfigGetPrinter:
    def test_returns_the_sections_printer(self):
        unit = _unit_section({})
        assert PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid").get_printer() is (
            unit.get_printer())


class TestPrefixedConfigGetName:
    def test_answers_to_the_readers_section_name(self):
        cfg = PrefixedConfig(_unit_section({}), "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.get_name() == "AFC_BoxTurtle_rfid"


class TestPrefixedConfigSource:
    def test_no_shared_section_reads_the_prefixed_option(self):
        unit = _RecordingSection("unit")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid",
                             shared_options=SHARED_OPTIONS)
        assert cfg._source("creality_key") == (unit, "rfid_creality_key")
        assert unit.calls == []

    def test_an_unshared_option_reads_the_prefixed_option(self):
        unit = _RecordingSection("unit")
        shared = _RecordingSection("shared")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid", shared=shared,
                             shared_options=SHARED_OPTIONS)
        assert cfg._source("serial") == (unit, "rfid_serial")
        assert unit.calls == []

    def test_a_shared_option_the_unit_sets_reads_the_unit(self):
        unit = _RecordingSection("unit", {"rfid_creality_key": "aa"})
        shared = _RecordingSection("shared")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid", shared=shared,
                             shared_options=SHARED_OPTIONS)
        assert cfg._source("creality_key") == (unit, "rfid_creality_key")
        assert unit.calls == [("get", "rfid_creality_key", (None,), {})]

    @pytest.mark.parametrize("values", [{}, {"rfid_creality_key": ""}])
    def test_a_shared_option_the_unit_leaves_out_or_empty_reads_the_shared_section(self, values):
        unit = _RecordingSection("unit", values)
        shared = _RecordingSection("shared")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid", shared=shared,
                             shared_options=SHARED_OPTIONS)
        assert cfg._source("creality_key") == (shared, "creality_key")
        assert shared.calls == []


class TestPrefixedConfigGet:
    def test_reads_the_prefixed_option_under_the_reader_name(self):
        cfg = PrefixedConfig(_unit_section({"rfid_serial": "/dev/x", "serial": "/dev/unit"}),
                             "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.get_name() == "AFC_BoxTurtle_rfid"
        assert cfg.get("serial") == "/dev/x"
        assert cfg.get("missing", "dflt") == "dflt"

    def test_a_shared_option_falls_back_to_the_shared_section(self):
        shared = RfidSectionConfig({"bambu_master_key": "aa", "auto_spoolman_create": True})
        cfg = PrefixedConfig(_unit_section({"rfid_auto_spoolman_create": False}), "rfid_",
                             "AFC_BoxTurtle_rfid", shared=shared, shared_options=SHARED_OPTIONS)
        assert cfg.get("bambu_master_key", "") == "aa"
        # The unit's own value wins over [AFC_RFID]'s.
        assert cfg.getboolean("auto_spoolman_create", False) is False

    def test_an_unshared_option_never_reads_the_shared_section(self):
        shared = RfidSectionConfig({"serial": "/dev/shared"})
        cfg = PrefixedConfig(_unit_section({}), "rfid_", "AFC_BoxTurtle_rfid",
                             shared=shared, shared_options=SHARED_OPTIONS)
        assert cfg.get("serial", None) is None

    def test_passes_its_arguments_through(self):
        unit = _RecordingSection("unit")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.get("serial", "dflt", note=1) == "unit:get:rfid_serial"
        assert unit.calls == [("get", "rfid_serial", ("dflt",), {"note": 1})]


class TestPrefixedConfigGetint:
    def test_reads_the_prefixed_option_as_an_int(self):
        unit = _RecordingSection("unit")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.getint("baud", 115200, minval=1) == "unit:getint:rfid_baud"
        assert unit.calls == [("getint", "rfid_baud", (115200,), {"minval": 1})]

    def test_a_shared_option_left_out_reads_the_shared_section(self):
        unit = _RecordingSection("unit")
        shared = _RecordingSection("shared")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid", shared=shared,
                             shared_options=["retries"])
        assert cfg.getint("retries", 3) == "shared:getint:retries"
        assert shared.calls == [("getint", "retries", (3,), {})]


class TestPrefixedConfigGetfloat:
    def test_reads_the_prefixed_option_as_a_float(self):
        unit = _RecordingSection("unit")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.getfloat("speed", 40.0, above=0.0) == "unit:getfloat:rfid_speed"
        assert unit.calls == [("getfloat", "rfid_speed", (40.0,), {"above": 0.0})]


class TestPrefixedConfigGetboolean:
    def test_reads_the_prefixed_option_as_a_bool(self):
        unit = _RecordingSection("unit")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.getboolean("debug", False) == "unit:getboolean:rfid_debug"
        assert unit.calls == [("getboolean", "rfid_debug", (False,), {})]


class TestPrefixedConfigGetlist:
    def test_reads_the_prefixed_option_as_a_list(self):
        unit = _RecordingSection("unit")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.getlist("lanes", None, sep=",") == "unit:getlist:rfid_lanes"
        assert unit.calls == [("getlist", "rfid_lanes", (None,), {"sep": ","})]


class TestPrefixedConfigGetchoice:
    def test_reads_the_prefixed_option_as_a_choice(self):
        unit = _RecordingSection("unit")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid")
        choices = {"a": 1, "b": 2}
        assert cfg.getchoice("mode", choices, "a") == "unit:getchoice:rfid_mode"
        assert unit.calls == [("getchoice", "rfid_mode", (choices, "a"), {})]


class TestPrefixedConfigGetsection:
    def test_reads_the_named_section_unprefixed(self):
        unit = _RecordingSection("unit")
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.getsection("AFC_RFID") == "unit:section:AFC_RFID"
        assert unit.calls == [("getsection", "AFC_RFID", (), {})]


class TestPrefixedConfigGetPrefixOptions:
    def test_prefix_options_drop_the_unit_prefix(self):
        cfg = PrefixedConfig(_unit_section({"rfid_reader0_bus": 0, "rfid_reader1_bus": 1,
                                            "reader9": 1}), "rfid_", "AFC_BoxTurtle_rfid")
        assert sorted(cfg.get_prefix_options("reader")) == ["reader0_bus", "reader1_bus"]

    def test_no_matching_options_is_empty(self):
        unit = _RecordingSection("unit", {"serial": "x"})
        cfg = PrefixedConfig(unit, "rfid_", "AFC_BoxTurtle_rfid")
        assert cfg.get_prefix_options("reader") == []
        assert unit.calls == [("get_prefix_options", "rfid_reader", (), {})]


class _SectionLookupConfig(RfidSectionConfig):
    """A section that can hand back another section by name, as ConfigWrapper.getsection."""

    def getsection(self, section: str) -> str:
        return f"section:{section}"


class TestSharedSection:
    def test_no_fileconfig_is_none(self):
        assert shared_section(_RecordingSection("unit")) is None

    def test_no_afc_rfid_section_is_none(self):
        config = _SectionLookupConfig(name="AFC_BoxTurtle Turtle_1", sections=["AFC_vivid V1"])
        assert shared_section(config) is None

    def test_returns_the_afc_rfid_section(self):
        config = _SectionLookupConfig(name="AFC_BoxTurtle Turtle_1", sections=["AFC_RFID"])
        assert shared_section(config) == "section:AFC_RFID"


class TestUnitReaderConfig:
    def test_with_an_afc_rfid_section_shares_its_options(self):
        config = _SectionLookupConfig(name="AFC_BoxTurtle Turtle_1", sections=["AFC_RFID"])
        cfg = unit_reader_config(config, "AFC_BoxTurtle_rfid")
        assert type(cfg) is PrefixedConfig
        assert cfg._config is config
        assert cfg._prefix == "rfid_"
        assert cfg._name == "AFC_BoxTurtle_rfid"
        assert cfg._shared == "section:AFC_RFID"
        assert cfg._shared_options == frozenset({
            "bambu_master_key", "creality_key", "creality_encryption_key",
            "auto_spoolman_create"})

    def test_without_one_has_no_shared_section_and_takes_a_prefix(self):
        config = _SectionLookupConfig(name="AFC_vivid V1")
        cfg = unit_reader_config(config, "AFC_Vivid_rfid", prefix="tag_")
        assert cfg._shared is None
        assert cfg._prefix == "tag_"


class TestReaderIndexes:
    def test_lists_each_reader_number_once_lowest_first(self):
        config = RfidSectionConfig({"rfid_reader2_bus": 1, "rfid_reader0_bus": 0,
                                    "rfid_reader0_lanes": "lane1", "rfid_reader10_lanes": "x"})
        assert reader_indexes(config) == [0, 2, 10]

    def test_options_without_a_reader_number_are_skipped(self):
        config = RfidSectionConfig({"rfid_readerx_bus": 0, "rfid_reader_bus": 1,
                                    "rfid_reader3bus": 2, "rfid_reader1_bus": 3})
        assert reader_indexes(config) == [1]

    def test_a_custom_prefix(self):
        config = RfidSectionConfig({"u1_reader4_bus": 0, "rfid_reader1_bus": 3})
        assert reader_indexes(config, prefix="u1_reader") == [4]


class TestOptionName:
    def test_a_plain_section(self):
        assert option_name(RfidSectionConfig(), "creality_key") == "[AFC_RFID] creality_key"

    def test_a_readers_option_has_the_units_section_and_its_prefix(self):
        cfg = PrefixedConfig(_unit_section({}), "rfid_reader0_", "AFC_BoxTurtle_rfid reader0")
        assert option_name(cfg, "lanes") == "[AFC_BoxTurtle Turtle_1] rfid_reader0_lanes"

    def test_a_shared_option_is_named_where_it_is_read(self):
        cfg = PrefixedConfig(_unit_section({"rfid_bambu_master_key": KEY}), "rfid_",
                             "AFC_BoxTurtle_rfid", shared=RfidSectionConfig(),
                             shared_options=SHARED_OPTIONS)
        assert option_name(cfg, "creality_key") == "[AFC_RFID] creality_key"
        assert option_name(cfg, "bambu_master_key") == (
            "[AFC_BoxTurtle Turtle_1] rfid_bambu_master_key")


class TestDecodeKey:
    @pytest.mark.parametrize("value", [KEY, f"  {KEY.upper()} ", "0011 2233 4455 6677 8899 aabb "
                                                                 "ccdd eeff"])
    def test_a_key_is_16_bytes(self, value):
        assert decode_key(RfidSectionConfig({"k": value}), "k") == KEY_BYTES

    @pytest.mark.parametrize("values", [{}, {"k": None}, {"k": ""}, {"k": "   "}])
    def test_a_key_that_is_not_set_is_none(self, values):
        assert decode_key(RfidSectionConfig(values), "k") is None

    @pytest.mark.parametrize("value, problem", [
        ("0" * 30, "but has 30"), ("0" * 31, "but has 31"), ("0" * 34, "but has 34"),
        ("0" * 31 + "g", "but has other characters in it"),
        ("0x" + "0" * 30, "but has other characters in it")])
    def test_anything_else_is_a_config_error_that_does_not_print_it(self, value, problem):
        with pytest.raises(RfidSectionConfigError) as raised:
            decode_key(RfidSectionConfig({"creality_key": value}), "creality_key")
        assert str(raised.value) == f"[AFC_RFID] creality_key must be 32 hex characters, {problem}"


class TestSlotList:
    @pytest.mark.parametrize("values, slots", [
        ({"slots": "0, 1"}, [0, 1]), ({"slots": " , 3 ,, 2 , "}, [3, 2]), ({"slots": ""}, []),
        ({"slots": None}, []), ({}, [])])
    def test_lists_the_slots_as_written(self, values, slots):
        assert slot_list(RfidSectionConfig(values)) == slots

    @pytest.mark.parametrize("entry", ["x", "-1", "1.5"])
    def test_a_bad_entry_is_a_config_error(self, entry):
        with pytest.raises(RfidSectionConfigError) as raised:
            slot_list(RfidSectionConfig({"slots": f"0, {entry}"}))
        assert str(raised.value) == f"[AFC_RFID] slots: '{entry}' is not a slot number"


class TestLaneSlots:
    @pytest.mark.parametrize("values, found", [
        ({"lane_slot_map": "lane1:0, lane2 : 3,,"}, {"lane1": 0, "lane2": 3}),
        ({"lane_slot_map": ""}, {}), ({"lane_slot_map": None}, {}), ({}, {})])
    def test_maps_each_lane_to_its_slot(self, values, found):
        assert lane_slots(RfidSectionConfig(values)) == found

    @pytest.mark.parametrize("entry", ["lane2", "lane2:", ":1", "lane2:x", "lane2:-1", "lane2:0:1"])
    def test_a_bad_entry_is_a_config_error(self, entry):
        with pytest.raises(RfidSectionConfigError) as raised:
            lane_slots(RfidSectionConfig({"lane_slot_map": f"lane1:0, {entry}"}))
        assert str(raised.value) == (f"[AFC_RFID] lane_slot_map: '{entry}' is not a lane and its "
                                     f"slot number, such as lane1:0")


class TestAttach:
    """The ``rfid: True`` dispatch in afc_lib/rfid/units.py."""

    def test_a_unit_type_without_a_reader_is_a_config_error(self):
        config = RfidSectionConfig({"rfid": True}, name="AFC_NightOwl Owl_1")
        with pytest.raises(configparser.Error) as raised:
            rfid_units.attach(object(), config)
        assert type(raised.value) is RfidSectionConfigError
        assert str(raised.value) == (
            "[AFC_NightOwl Owl_1]: 'rfid: True' is set, but AFC_NightOwl units have no RFID "
            "reader. Units with one: AFC_ACE2, AFC_BambuAMS, AFC_BoxTurtle, AFC_BoxTurtleUSB, "
            "AFC_OpenAMS, AFC_vivid.")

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
