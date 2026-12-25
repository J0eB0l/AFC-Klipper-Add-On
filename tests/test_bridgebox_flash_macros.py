"""
Tests for the BRIDGEBOX_FLASH macros in firmwares/BridgeBox/bridgebox_flash.cfg.

The ``gcode:`` text is read from the file and rendered as Klipper renders it.
"""

from __future__ import annotations

import configparser
import pathlib
from typing import Any, Dict, List, Optional, Tuple

import jinja2
import pytest

FLASH_CFG = (pathlib.Path(__file__).resolve().parent.parent / "firmwares" / "BridgeBox"
             / "bridgebox_flash.cfg")


class MacroError(Exception):
    """What action_raise_error raises."""


def _unit(port: Optional[str] = "/dev/bb1", chip: Optional[str] = "ESP32S3") -> Dict[str, Any]:
    """
    :param port: the port its BridgeBox is on
    :param chip: the chip its BridgeBox says it has
    :return dict: an AMS unit's status
    """
    return {"bridge_port": port, "bridge_chip": chip}


def _run(macro: str, units: Dict[str, Dict[str, Any]],
         **params: str) -> Tuple[List[str], List[str]]:
    """
    :param macro: the macro to run
    :param units: the printer's AMS units, each with its status
    :param params: the macro's parameters
    :return tuple: the commands it runs and what it says
    """
    config = configparser.RawConfigParser()
    config.read(FLASH_CFG)
    said: List[str] = []

    def raise_error(msg: str) -> None:
        raise MacroError(msg)

    printer = {"toolhead": {}, **{f"AFC_BambuAMS {name}": unit for name, unit in units.items()}}
    template = jinja2.Environment("{%", "%}", "{", "}").from_string(
        config.get(f"gcode_macro {macro}", "gcode"))
    text = template.render(printer=printer, params=params, action_raise_error=raise_error,
                           action_respond_info=lambda msg: said.append(msg) or "")
    return [line.strip() for line in text.splitlines() if line.strip()], said


class TestBridgeboxFlash:
    TWO_BOARDS = {"Bambu_AMS_1": _unit(), "Bambu_AMS_2": _unit("/dev/bb2", "ESP32C3")}

    @staticmethod
    def _refused(units: Dict[str, Dict[str, Any]], **params: str) -> str:
        """:return str: the error the macro raised"""
        with pytest.raises(MacroError) as exc:
            _run("BRIDGEBOX_FLASH", units, **params)
        return str(exc.value)

    @pytest.mark.parametrize("mode, said, apply", [({}, "check", 0),
                                                   ({"MODE": "check"}, "check", 0),
                                                   ({"MODE": "GO"}, "go", 1)],
                             ids=["default", "check", "go"])
    def test_only_go_applies_the_image(self, mode, said, apply):
        assert _run("BRIDGEBOX_FLASH", {"Bambu_AMS_1": _unit()}, **mode) == (
            [f"AFC_BAMBU_FLASH UNIT=Bambu_AMS_1 FILE=signed_s3.bin APPLY={apply}"],
            [f"BridgeBox {said} via Bambu_AMS_1: signed_s3.bin"])

    def test_an_unknown_mode_is_refused(self):
        assert self._refused({"Bambu_AMS_1": _unit()}, MODE="now") == (
            "BRIDGEBOX_FLASH: MODE must be check or go (got 'now')")

    def test_units_on_one_bridgebox_need_no_unit(self):
        units = {"Bambu_AMS_1": _unit(chip="ESP32C3"), "Bambu_AMS_2": _unit(chip="ESP32C3")}
        assert _run("BRIDGEBOX_FLASH", units)[0] == [
            "AFC_BAMBU_FLASH UNIT=Bambu_AMS_1 FILE=signed_c3.bin APPLY=0"]

    def test_the_named_units_bridgebox_is_flashed(self):
        assert _run("BRIDGEBOX_FLASH", self.TWO_BOARDS, UNIT="Bambu_AMS_2")[0] == [
            "AFC_BAMBU_FLASH UNIT=Bambu_AMS_2 FILE=signed_c3.bin APPLY=0"]

    @pytest.mark.parametrize("params", [{}, {"UNIT": "Bambu_AMS_9"}], ids=["none", "unknown"])
    def test_a_second_bridgebox_needs_a_known_unit(self, params):
        assert self._refused(self.TWO_BOARDS, **params) == (
            "BRIDGEBOX_FLASH: name the BridgeBox with UNIT=<any AMS unit on it>. The units are: "
            "Bambu_AMS_1, Bambu_AMS_2")

    @pytest.mark.parametrize("chip", [None, "ESP32S3"])
    @pytest.mark.parametrize("params, file", [({"BOARD": "C3"}, "signed_c3.bin"),
                                              ({"FILE": "Mine.bin"}, "Mine.bin")],
                             ids=["board", "file"])
    def test_a_named_image_is_taken_whatever_the_chip(self, chip, params, file):
        assert _run("BRIDGEBOX_FLASH", {"Bambu_AMS_1": _unit(chip=chip)}, **params)[0] == [
            f"AFC_BAMBU_FLASH UNIT=Bambu_AMS_1 FILE={file} APPLY=0"]

    def test_an_unknown_board_is_refused(self):
        assert self._refused({"Bambu_AMS_1": _unit()}, BOARD="s2") == (
            "BRIDGEBOX_FLASH: BOARD must be s3 or c3 (got 's2')")

    @pytest.mark.parametrize("chip, reason", [
        ("RP2350", "there is no image for this BridgeBox's RP2350; name one with FILE="),
        (None, "the BridgeBox has not said which chip it has yet. Try again once it is "
               "connected")])
    def test_no_image_is_guessed(self, chip, reason):
        assert self._refused({"Bambu_AMS_1": _unit(chip=chip)}) == f"BRIDGEBOX_FLASH: {reason}"


class TestBridgeboxFlashAbort:
    def test_units_on_one_bridgebox_need_no_unit(self):
        units = {"Bambu_AMS_1": _unit(), "Bambu_AMS_2": _unit()}
        assert _run("BRIDGEBOX_FLASH_ABORT", units) == (
            ["AFC_BAMBU_FLASH UNIT=Bambu_AMS_1 ABORT=1"], [])

    def test_the_named_units_bridgebox_is_told(self):
        units = {"Bambu_AMS_1": _unit(), "Bambu_AMS_2": _unit("/dev/bb2")}
        assert _run("BRIDGEBOX_FLASH_ABORT", units, UNIT="Bambu_AMS_2")[0] == [
            "AFC_BAMBU_FLASH UNIT=Bambu_AMS_2 ABORT=1"]

    @pytest.mark.parametrize("params", [{}, {"UNIT": "Bambu_AMS_9"}], ids=["none", "unknown"])
    def test_a_second_bridgebox_needs_a_known_unit(self, params):
        units = {"Bambu_AMS_1": _unit(), "Bambu_AMS_2": _unit("/dev/bb2")}
        with pytest.raises(MacroError) as exc:
            _run("BRIDGEBOX_FLASH_ABORT", units, **params)
        assert str(exc.value) == (
            "BRIDGEBOX_FLASH_ABORT: name the BridgeBox with UNIT=<any AMS unit on it>. The units "
            "are: Bambu_AMS_1, Bambu_AMS_2")
