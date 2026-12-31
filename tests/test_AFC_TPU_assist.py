# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Unit tests for extras/AFC_TPU_assist.py: the TPU feed assist module of the BridgeBox."""

from __future__ import annotations

import json
import types
from typing import Any, Dict, List, Optional, Tuple
from unittest.mock import MagicMock, call

import pytest

from extras import AFC
from extras.AFC_extruder import AFCExtruder
from extras.AFC_lane import AFCLaneState
from extras.AFC_TPU_assist import AFCTPUAssist
from gcode import CommandError
from tests.conftest import MockConfig, MockGCodeCommand, MockLogger, MockPrinter

CLOSE = "RESPOND TYPE=command MSG=action:prompt_end"
END = ("raw", "// action:prompt_end")

#: Options of a toolhead by how AFC senses filament at it.
BUFFER = {"toolchanger_unit": "Tools", "pin_tool_start": "buffer", "tool_stn": 36,
          "tool_stn_unload": 60}
VIRTUAL = {**BUFFER, "pin_tool_start": "virtual"}
U1 = {"toolchanger_unit": "Tools", "u1_filament_sensor_name": "e3_filament",
      "feed_module": "right", "feed_channel": "e3", "tool_stn": 50, "tool_stn_unload": 60,
      "custom_load_cmd": "AFC_STANDALONE_LOAD_U1"}


def _assist(*heads: Dict[str, Any], prep_done: bool = True, **options: Any) -> AFCTPUAssist:
    """
    A TPU assist on a printer with the toolheads e1, e2 and so on.

    :param heads: the options of each toolhead
    :param prep_done: whether AFC's PREP is over
    :param options: `tpu_*` options of the chain
    :return AFCTPUAssist: the assist, off
    """
    printer = MockPrinter()
    afc = AFC.load_config(MockConfig("AFC", printer))
    printer._afc = afc
    afc.logger = MockLogger()
    afc.prep_done = prep_done
    afc.reactor = printer.reactor
    afc.function.in_print.return_value = False
    afc.function.is_printing.return_value = False
    afc.function.check_homed.return_value = True
    afc.function.get_current_extruder.return_value = "extruder9"
    afc.save_vars = MagicMock()
    afc.run_script = MagicMock()
    afc.move_e_pos = MagicMock()
    afc.capture_toolhead_temp = MagicMock(return_value={"target_temp": 0.})
    afc.restore_toolhead_temp = MagicMock()
    afc.gcode_move = types.SimpleNamespace(last_position=[1., 2., 3., 4.],
                                           move_with_transform=MagicMock())
    afc.toolhead = MagicMock()
    afc.toolhead.get_status.return_value = {"axis_minimum": [0., -10., -2.],
                                            "axis_maximum": [270., 290., 250.]}
    afc.bypass = types.SimpleNamespace(name="virtual_bypass")
    for number, values in enumerate(heads, 1):
        afc.snapmaker_printer = "feed_module" in values
        extruder = AFCExtruder(MockConfig(f"AFC_extruder e{number}", printer,
                                          {"extruder_name": f"extruder{number}", **values}))
        extruder.toolhead_extruder = MagicMock(max_e_dist=100.)
        afc.tools[extruder.th_extruder_name] = extruder
        if extruder.tc_lane is not None:
            extruder.tc_lane.extruder_obj = extruder
            extruder.tc_lane.unit_obj = MagicMock(lanes={}, type="Toolchanger")
    afc.logger.messages.clear()
    return AFCTPUAssist(MockConfig("AFC_BridgeBox Chain_1", printer, options))


def _head(assist: AFCTPUAssist, number: int = 1) -> Any:
    """The assist's toolhead of that number."""
    return assist.afc.tools[f"extruder{number}"]


def _unit_lane(assist: AFCTPUAssist, name: str = "lane9") -> Any:
    """A lane of a unit that feeds the first toolhead."""
    lane = types.SimpleNamespace(name=name, extruder_obj=_head(assist), map=[])
    _head(assist).lanes[name] = assist.afc.lanes[name] = lane
    return lane


def _loaded_u1(switch: int) -> AFCTPUAssist:
    """An assist whose U1 toolhead e1 AFC has as loaded, and what its filament switch reads."""
    assist = _assist(U1)
    head = _head(assist)
    head.no_lanes = True
    head.fila_tool_start.runout_buttun_state = switch
    head.lanes["e1"] = assist.afc.lanes["e1"] = head.tc_lane
    head.tc_lane._feed_obj = MagicMock()
    head.tc_lane.tool_loaded = True
    head.lane_loaded = "e1"
    return assist


def _run(assist: AFCTPUAssist, **params: str) -> MockGCodeCommand:
    """Run AFC_TPU_ASSIST with what was logged so far forgotten, and return its command."""
    gcmd = MockGCodeCommand(params)
    assist.logger.messages.clear()
    assist.cmd_AFC_TPU_ASSIST(gcmd)
    return gcmd


def _refused(assist: AFCTPUAssist, **params: str) -> str:
    """Run AFC_TPU_ASSIST, which must refuse, and return what it says."""
    with pytest.raises(CommandError) as info:
        _run(assist, **params)
    return str(info.value)


def _on(*heads: Dict[str, Any], **options: Any) -> AFCTPUAssist:
    """A TPU assist that is on for e1, with what it did so far forgotten."""
    assist = _assist(*(heads or (BUFFER,)), **options)
    _run(assist, EXTRUDER="e1", ACTION="ON")
    assist.logger.messages.clear()
    assist.afc.save_vars.reset_mock()
    assist.afc.run_script.reset_mock()
    assist.afc.spool.reset_mock()
    return assist


def _load(assist: AFCTPUAssist) -> None:
    """Have TPU in the toolhead that is on."""
    _run(assist, ACTION="LOADED")
    assist.logger.messages.clear()
    assist.afc.save_vars.reset_mock()
    assist.afc.restore_toolhead_temp.reset_mock()


def _prompt(title: str, text: str, buttons: List[Tuple[str, str, str]],
            footer: List[Tuple[str, str, str]]) -> List[Tuple[str, str]]:
    """What a prompt logs."""
    lines = [f"begin {title}", *(f"text {line}" for line in text.split("\n")),
             *(f"button {'|'.join(button)}" for button in buttons),
             *(f"footer_button {'|'.join(button)}" for button in footer), "show"]
    return [("raw", f"// action:prompt_{line}") for line in lines]


def _load_prompt() -> List[Tuple[str, str]]:
    """The steps to load e1."""
    return _prompt(
        "TPU assist e1: load",
        "1. Unplug the usual tube at e1's toolhead and pull any other filament clear of it. Plug "
        "the tube from the TPU feed assist module in there.\n"
        "2. Press the feed button on the module. Its light stays on while it assists.\n"
        "3. Push the TPU into the module's inlet. The module drives it to the toolhead's "
        "extruder.\n"
        "4. Choose Load. The toolhead heats, feeds the TPU slowly to the nozzle and asks whether "
        "it came out.",
        [("Load", "AFC_TPU_ASSIST ACTION=FEED", "primary")], [("Later", CLOSE, "info")])


def _unload_prompt() -> List[Tuple[str, str]]:
    """The steps to unload e1."""
    return _prompt(
        "TPU assist e1: unload",
        "1. Press the feed button on the TPU feed assist module so its light goes off.\n"
        "2. Unplug the tube at the toolhead to take the tension off the TPU.\n"
        "3. Choose Unload. The toolhead heats and backs the TPU out of its extruder.",
        [("Unload", "AFC_TPU_ASSIST ACTION=RETRACT", "primary")],
        [("It is out already", "AFC_TPU_ASSIST ACTION=UNLOADED", "info"),
         ("Cancel", CLOSE, "error")])


def _menu_prompt(loaded: bool) -> List[Tuple[str, str]]:
    """The prompt that offers to load, unload or turn off."""
    return _prompt(
        "TPU assist",
        f"TPU assist is on for e1.\n{'TPU is loaded.' if loaded else 'No TPU is loaded.'}",
        [("Load", "AFC_TPU_ASSIST ACTION=LOAD", "info" if loaded else "primary"),
         ("Unload", "AFC_TPU_ASSIST ACTION=UNLOAD", "primary" if loaded else "info"),
         ("Turn off", "AFC_TPU_ASSIST ACTION=OFF", "warning")], [("Close", CLOSE, "info")])


def _off_prompt() -> List[Tuple[str, str]]:
    """The prompt that closes turning off."""
    return _prompt("TPU assist is off", "Plug e1's usual tube back in at the toolhead. AFC loads "
                   "it as before.", [], [("Done", CLOSE, "primary")])


class TestInit:
    """The options and what is registered."""

    def test_defaults(self) -> None:
        assist = _assist(BUFFER)
        assert (assist.load_position, assist.load_speed, assist.unload_speed, assist.load_temp,
                assist.travel_speed) == (None, 1.5, 5., None, 100.)
        assert assist.extruder is None

    def test_options(self) -> None:
        assist = _assist(BUFFER, tpu_load_position="135, 100, 50", tpu_load_speed=2,
                         tpu_unload_speed=6, tpu_load_temp=240, tpu_travel_speed=80)
        assert (assist.load_position, assist.load_speed, assist.unload_speed, assist.load_temp,
                assist.travel_speed) == ((135., 100., 50.), 2., 6., 240., 80.)

    def test_registers_its_command_and_handlers(self) -> None:
        assist = _assist(BUFFER)
        assert assist.afc.gcode._commands["AFC_TPU_ASSIST"] == assist.cmd_AFC_TPU_ASSIST
        handlers = assist.printer._event_handlers
        assert assist._handle_ready in handlers["klippy:ready"]
        assert handlers["afc:save_vars"] == [assist._handle_save_vars]
        assert handlers["afc:tool_load_prepare"] == [assist._handle_tool_load_prepare]
        assert handlers["afc:tool_unload_prepare"] == [assist._handle_tool_unload_prepare]


class TestHandleReady:
    """Klipper being ready."""

    def test_restores_from_the_reactor(self) -> None:
        assist = _assist(BUFFER)
        callback = assist.printer.reactor.register_callback = MagicMock()
        assist._handle_ready()
        callback.assert_called_once_with(assist._restore)


class TestRestore:
    """Setting up again after a restart."""

    @staticmethod
    def _saved(tmp_path: Any, text: Optional[str], *heads: Dict[str, Any]) -> AFCTPUAssist:
        """An assist that restored from the text saved, None for no file."""
        assist = _assist(*heads, prep_done=False)
        assist.afc.VarFile = str(tmp_path / "AFC.var")
        if text is not None:
            (tmp_path / "AFC.var.unit").write_text(text)
        assist._restore(0.)
        return assist

    @pytest.mark.parametrize("text", [None, "{", '{"system": {}}', '{"system": null}'])
    def test_nothing_saved_stays_off(self, tmp_path: Any, text: Optional[str]) -> None:
        assist = self._saved(tmp_path, text, BUFFER)
        assert (assist.extruder, assist.logger.messages) == (None, [])

    def test_toolhead_that_is_gone(self, tmp_path: Any) -> None:
        text = json.dumps({"system": {"tpu_assist": {"extruder": "e7", "loaded": True}}})
        assist = self._saved(tmp_path, text, BUFFER)
        assert assist.extruder is None
        assert assist.logger.messages == [
            ("warning", "TPU assist was on for e7, which is not configured, so it is off now")]

    def test_toolhead_with_its_own_lane(self, tmp_path: Any) -> None:
        text = json.dumps({"system": {"tpu_assist": {"extruder": "e1", "loaded": True}}})
        assist = self._saved(tmp_path, text, BUFFER)
        head = _head(assist)
        assert assist.extruder is head
        assert head.hand_fed is True
        assert assist.afc.lanes == {"e1": head.tc_lane}
        assert assist.logger.messages == [("info", "TPU assist is on for e1")]

    @pytest.mark.parametrize("loaded", [True, False])
    def test_toolhead_on_the_bypass(self, tmp_path: Any, loaded: bool) -> None:
        text = json.dumps({"system": {"tpu_assist": {"extruder": "e1", "loaded": loaded}}})
        assist = self._saved(tmp_path, text, {})
        assert assist.extruder is _head(assist)
        assert assist._loaded(_head(assist)) is loaded
        assert _head(assist).hand_fed is False


class TestHandleSaveVars:
    """What AFC saves."""

    def test_off_adds_nothing(self) -> None:
        data: Dict[str, Any] = {"system": {}}
        _assist(BUFFER)._handle_save_vars(data)
        assert data == {"system": {}}

    def test_on_adds_the_toolhead(self) -> None:
        assist = _on()
        data: Dict[str, Any] = {"system": {}}
        assist._handle_save_vars(data)
        assert data == {"system": {"tpu_assist": {"extruder": "e1", "loaded": False}}}
        _load(assist)
        assist._handle_save_vars(data)
        assert data == {"system": {"tpu_assist": {"extruder": "e1", "loaded": True}}}


class TestHandleToolLoadPrepare:
    """A lane about to load."""

    def test_off_lets_every_lane_load(self) -> None:
        assist = _assist(BUFFER)
        assert assist._handle_tool_load_prepare(_unit_lane(assist), "callback") is True

    def test_other_toolheads_load(self) -> None:
        assist = _on(BUFFER, BUFFER)
        lane = _head(assist, 2).tc_lane
        assert assist._handle_tool_load_prepare(lane, "callback") is True

    def test_a_lane_set_aside_is_refused(self) -> None:
        assist = _on()
        lane = _unit_lane(assist)
        gcmd = MockGCodeCommand()
        assert assist._handle_tool_load_prepare(lane, gcmd) is False
        assist.afc.error.AFC_error.assert_called_once_with(
            "lane9 is not loaded, TPU assist is on for e1. Run AFC_TPU_ASSIST to turn it off.",
            pause=False, gcmd=gcmd)

    def test_its_own_lane_is_refused_without_tpu(self) -> None:
        assist = _on()
        assist.afc.function.in_print.return_value = True
        gcmd = MockGCodeCommand()
        assert assist._handle_tool_load_prepare(_head(assist).tc_lane, gcmd) is False
        assist.afc.error.AFC_error.assert_called_once_with(
            "e1 has no TPU loaded. Run AFC_TPU_ASSIST to load it.", pause=True, gcmd=gcmd)

    def test_its_own_lane_passes_with_tpu(self) -> None:
        assist = _on()
        _load(assist)
        assert assist._handle_tool_load_prepare(_head(assist).tc_lane, "callback") is True
        assist.afc.error.AFC_error.assert_not_called()


class TestHandleToolUnloadPrepare:
    """A lane about to unload."""

    def test_off_lets_every_lane_unload(self) -> None:
        assist = _assist(BUFFER)
        assert assist._handle_tool_unload_prepare(_head(assist).tc_lane, "callback") is True

    def test_other_lanes_unload(self) -> None:
        assist = _on()
        assert assist._handle_tool_unload_prepare(_unit_lane(assist), "callback") is True
        assert assist.logger.messages == []

    def test_tpu_stays(self) -> None:
        assist = _on()
        assert assist._handle_tool_unload_prepare(_head(assist).tc_lane, "callback") is False
        assert assist.logger.messages == [
            ("warning", "The TPU stays in e1. Run AFC_TPU_ASSIST to unload it.")]


class TestHandFeed:
    """Having a toolhead fed by hand."""

    def test_the_toolhead_and_its_lane(self) -> None:
        assist = _assist({**BUFFER, "custom_load_cmd": "LOAD", "custom_unload_cmd": "UNLOAD"})
        head, lane = _head(assist), _head(assist).tc_lane
        lane.buffer_obj = MagicMock()
        assist._hand_feed(head, lane, "callback")
        assert (head.hand_fed, head.no_lanes, head.standalone_auto_load_unload,
                head.tool_start) == (True, True, False, "virtual")
        assert (lane.custom_load_cmd, lane.custom_unload_cmd, lane.buffer_obj, lane.prep_state,
                lane._load_state) == (None, None, None, False, False)

    def test_the_lane_joins_afc(self) -> None:
        assist = _assist(BUFFER)
        head, lane = _head(assist), _head(assist).tc_lane
        assist._hand_feed(head, lane, "callback")
        assert assist.afc.lanes == head.lanes == lane.unit_obj.lanes == {"e1": lane}
        assert assist.printer.objects["AFC_lane e1"] is lane

    def test_the_stand_in_sensor_is_made_once(self) -> None:
        assist = _assist(BUFFER)
        head = _head(assist)
        assist._hand_feed(head, head.tc_lane, "callback")
        sensor = head.fila_tool_start
        assist._give_back(head, head.tc_lane, "callback")
        assert (head.tool_start, head.fila_tool_start) == ("buffer", None)
        assist._hand_feed(head, head.tc_lane, "callback")
        assert head.fila_tool_start is sensor
        assert assist.printer.objects["_filament_switch_sensor e1_tool_start"] is sensor

    def test_a_sensor_of_its_own_stays(self) -> None:
        assist = _assist(U1)
        head, lane = _head(assist), _head(assist).tc_lane
        sensor = head.fila_tool_start
        sensor.runout_buttun_state = 1
        assist._hand_feed(head, lane, "callback")
        assert (head.tool_start, head.fila_tool_start) == (None, sensor)
        assert (lane.prep_state, lane._load_state) == (True, True)

    def test_the_u1_feeder_is_set_aside(self) -> None:
        assist = _assist(U1)
        head, lane = _head(assist), _head(assist).tc_lane
        lane._feed_obj, lane._feed_ch_index = MagicMock(), 1
        assist._hand_feed(head, lane, "callback")
        assert (lane._feed_obj, lane._feed_ch_index) == (None, -1)

    def test_before_prep_the_lane_waits_for_its_saved_values(self) -> None:
        assist = _assist(BUFFER, prep_done=False)
        head, lane = _head(assist), _head(assist).tc_lane
        assist._hand_feed(head, lane, "callback")
        assert lane._afc_prep_done is False
        assist.afc.spool.set_spoolID.assert_not_called()
        assist.afc.function.TcmdAssign.assert_not_called()

    def test_after_prep_the_lane_gets_a_t_number_and_no_spool(self) -> None:
        assist = _assist(BUFFER)
        head, lane = _head(assist), _head(assist).tc_lane
        lane.send_lane_data = MagicMock()
        lane.handle_moonraker_connect = MagicMock()
        lane.material, lane.sub_type = "PLA", "Silk"
        assist._hand_feed(head, lane, "callback")
        assert lane._afc_prep_done is True
        assert (lane.material, lane.sub_type, lane.remember_spool) == ("TPU", "", True)
        assist.afc.spool.set_spoolID.assert_called_once_with(lane, None, gcmd="callback")
        assist.afc.function.TcmdAssign.assert_called_once_with(lane)
        lane.send_lane_data.assert_called_once_with()
        lane.handle_moonraker_connect.assert_not_called()

    def test_a_lane_that_has_its_t_number_keeps_it(self) -> None:
        assist = _assist(BUFFER)
        assist.afc.tool_cmds["T1"] = "e1"
        assist._hand_feed(_head(assist), _head(assist).tc_lane, "callback")
        assist.afc.function.TcmdAssign.assert_not_called()

    @pytest.mark.parametrize("count, calls", [(None, [call()]), (MagicMock(), [])])
    def test_load_statistics_connect_once(self, count: Any, calls: List[Any]) -> None:
        assist = _assist(BUFFER)
        head, lane = _head(assist), _head(assist).tc_lane
        assist.afc.moonraker = MagicMock()
        lane.send_lane_data = MagicMock()
        lane.handle_moonraker_connect = MagicMock()
        lane.lane_load_count = count
        assist._hand_feed(head, lane, "callback")
        assert lane.handle_moonraker_connect.mock_calls == calls


class TestForgetSpool:
    """Clearing the lane's spool."""

    @pytest.mark.parametrize("remember", [True, False])
    def test_a_remembered_spool_is_cleared_too(self, remember: bool) -> None:
        assist = _assist(BUFFER)
        lane = _head(assist).tc_lane
        lane.remember_spool = remember
        seen: List[bool] = []
        assist.afc.spool.set_spoolID.side_effect = (
            lambda lane, spool, gcmd: seen.append(lane.remember_spool))
        assist._forget_spool(lane, "callback")
        assert (seen, lane.remember_spool) == ([False], remember)

    def test_the_flow_k_goes_with_it(self) -> None:
        assist = _assist(BUFFER)
        autocal = assist.printer.objects["AFC_autocal"] = MagicMock()
        assist._forget_spool(_head(assist).tc_lane, "callback")
        assert autocal.mock_calls == [call.forget_lane_k("e1")]


class TestGiveBack:
    """Undoing it."""

    def test_a_standalone_toolhead_keeps_its_lane(self) -> None:
        assist = _assist(U1)
        head, lane = _head(assist), _head(assist).tc_lane
        head.no_lanes = True
        feeder = lane._feed_obj = MagicMock()
        lane._feed_ch_index = 1
        lane.refresh_before_load = MagicMock()
        assist._hand_feed(head, lane, "callback")
        lane.map = ["T1"]
        assist.afc.spool.reset_mock()
        assist._give_back(head, lane, "callback")
        assert (head.hand_fed, head.no_lanes, lane.custom_load_cmd, lane._feed_obj,
                lane._feed_ch_index) == (False, True, "AFC_STANDALONE_LOAD_U1", feeder, 1)
        assert (head.lanes, lane.map, lane.remember_spool) == ({"e1": lane}, ["T1"], None)
        lane.refresh_before_load.assert_called_once_with(gcmd="callback")
        assist.afc.spool.set_spoolID.assert_called_once_with(lane, None, gcmd="callback")

    def test_a_toolhead_with_lanes_drops_its_own_and_its_t_numbers(self) -> None:
        assist = _assist(BUFFER)
        head, lane = _head(assist), _head(assist).tc_lane
        other = _unit_lane(assist)
        assist._hand_feed(head, lane, "callback")
        lane.map, lane.current_map = ["T4", "T5"], "T4"
        assist.afc.tool_cmds = {"T0": "lane9", "T4": "e1", "T5": "lane9"}
        assist.afc.gcode.register_command = MagicMock()
        lane.send_lane_data = MagicMock()
        assist._give_back(head, lane, "callback")
        assert (head.hand_fed, head.no_lanes, head.tool_start) == (False, False, "buffer")
        assert assist.afc.lanes == head.lanes == {"lane9": other}
        assert "AFC_lane e1" not in assist.printer.objects
        assert assist.afc.tool_cmds == {"T0": "lane9", "T5": "lane9"}
        assist.afc.gcode.register_command.assert_called_once_with("T4", None)
        assert (lane.map, lane.current_map) == ([], "")
        lane.send_lane_data.assert_called_once_with()


class TestMark:
    """Recording whether TPU is in the toolhead."""

    def test_the_bypass(self) -> None:
        assist = _on({})
        assist._mark(_head(assist), True, "callback")
        assert assist._loaded(_head(assist)) is True
        assist.afc.save_vars.assert_called_once_with()

    def test_a_lane_that_is_loaded(self) -> None:
        assist = _on()
        head, lane = _head(assist), _head(assist).tc_lane
        lane.need_purge = True
        assist._mark(head, True, "callback")
        assert (head.lane_loaded, head.tool_start_state, lane.prep_state, lane._load_state,
                lane.status, lane.need_purge) == ("e1", True, True, True, AFCLaneState.TOOLED,
                                                  False)
        assist.afc.function.handle_activate_extruder.assert_not_called()
        assist.afc.save_vars.assert_called_once_with()

    def test_a_lane_that_is_unloaded(self) -> None:
        assist = _on()
        head, lane = _head(assist), _head(assist).tc_lane
        assist._mark(head, True, "callback")
        assist._mark(head, False, "callback")
        assert (head.lane_loaded, head.tool_start_state, lane.prep_state, lane._load_state,
                lane.status) == (None, False, False, False, AFCLaneState.NONE)

    def test_the_active_toolhead_is_updated(self) -> None:
        assist = _on()
        assist.afc.function.get_current_extruder.return_value = "extruder1"
        assist._mark(_head(assist), True, "callback")
        assist.afc.function.handle_activate_extruder.assert_called_once_with(0, gcmd="callback")


class TestCmdAFCTPUAssist:
    """The command's answers."""

    def test_an_unknown_action(self) -> None:
        assert _refused(_assist(BUFFER), ACTION="nope") == (
            "ACTION NOPE is not one of ON, LOAD, FEED, LOADED, UNLOAD, RETRACT, UNLOADED, "
            "CANCEL, OFF")

    def test_an_unknown_extruder(self) -> None:
        assert _refused(_assist(BUFFER), EXTRUDER="e7") == "There is no AFC_extruder e7"

    def test_before_prep(self) -> None:
        assert _refused(_assist(BUFFER, prep_done=False)) == (
            "TPU assist works once AFC's PREP is done")

    def test_another_toolhead_while_on(self) -> None:
        assert _refused(_on(BUFFER, BUFFER), EXTRUDER="e2") == (
            "TPU assist is on for e1. Run AFC_TPU_ASSIST to turn it off first.")

    def test_a_step_while_off(self) -> None:
        assert _refused(_assist(BUFFER), ACTION="FEED") == (
            "TPU assist is off. Run AFC_TPU_ASSIST to turn it on.")

    def test_which_toolhead(self) -> None:
        assist = _assist(BUFFER, BUFFER)
        _run(assist)
        assert assist.logger.messages == _prompt(
            "TPU assist", "Which extruder is the TPU feed assist module connected to?",
            [("e1", "AFC_TPU_ASSIST EXTRUDER=e1", "primary"),
             ("e2", "AFC_TPU_ASSIST EXTRUDER=e2", "primary")], [("Cancel", CLOSE, "error")])

    def test_turning_on_without_naming_one_of_several_asks(self) -> None:
        assist = _assist(BUFFER, BUFFER)
        _run(assist, ACTION="ON")
        assert assist.extruder is None

    def test_the_only_toolhead_is_not_asked_for(self) -> None:
        assist = _assist(BUFFER)
        _run(assist)
        assert assist.logger.messages[0] == ("raw", "// action:prompt_begin TPU assist e1")
        assert assist.extruder is None

    def test_a_named_toolhead_is_confirmed(self) -> None:
        assist = _assist(BUFFER, BUFFER)
        _run(assist, EXTRUDER="e2")
        assert assist.logger.messages[0] == ("raw", "// action:prompt_begin TPU assist e2")

    def test_on(self) -> None:
        assist = _assist(BUFFER, BUFFER)
        _run(assist, EXTRUDER="e2", ACTION="on")
        assert assist.extruder is _head(assist, 2)

    @pytest.mark.parametrize("params", [{}, {"EXTRUDER": "e1"}, {"ACTION": "ON"}])
    def test_the_menu_while_on(self, params: Dict[str, str]) -> None:
        assist = _on()
        _run(assist, **params)
        assert assist.logger.messages == _menu_prompt(False)

    def test_a_step_while_on(self) -> None:
        assist = _on()
        _run(assist, ACTION="load")
        assert assist.logger.messages == _load_prompt()


class TestConfirm:
    """Asking before it is turned on."""

    def test_during_a_print(self) -> None:
        assist = _assist(BUFFER)
        assist.afc.function.in_print.return_value = True
        assert _refused(assist) == "TPU assist is not turned on or off during a print"

    def test_a_toolhead_of_several_without_a_lane(self) -> None:
        assert _refused(_assist({}, BUFFER), EXTRUDER="e1") == (
            "[AFC_extruder e1] needs a toolchanger_unit for TPU assist")

    def test_a_bypass_with_a_sensor(self) -> None:
        assist = _assist({})
        assist.afc.bypass.name = "bypass"
        assert _refused(assist) == (
            "This printer has a bypass sensor. Feed the TPU through the bypass instead of TPU "
            "assist.")

    @staticmethod
    def _asked(assist: AFCTPUAssist, more: str, label: str) -> bool:
        """Whether the command asks that."""
        _run(assist)
        text = f"e1 is fed by hand through the module while TPU assist is on.{more}"
        return assist.logger.messages == _prompt(
            "TPU assist e1", text, [(label, "AFC_TPU_ASSIST EXTRUDER=e1 ACTION=ON", "primary")],
            [("Cancel", CLOSE, "error")])

    def test_a_standalone_toolhead(self) -> None:
        assist = _assist(BUFFER)
        _head(assist).lanes["e1"] = _head(assist).tc_lane
        assert self._asked(assist, "", "Turn on")

    def test_the_bypass(self) -> None:
        assert self._asked(_assist({}), "\nAFC loads no lane until it is turned off.", "Turn on")

    def test_a_toolhead_with_lanes(self) -> None:
        assist = _assist(BUFFER)
        _unit_lane(assist)
        _unit_lane(assist, "lane10")
        assert self._asked(assist, "\nIts lanes (lane9, lane10) do not load until it is turned "
                           "off.", "Turn on")

    def test_a_loaded_toolhead(self) -> None:
        assist = _loaded_u1(1)
        _run(assist)
        assert assist.logger.messages == _prompt(
            "TPU assist e1", "e1 is fed by hand through the module while TPU assist is on.\n"
            "AFC has e1 as loaded in the toolhead, so it is unloaded from the toolhead first. It "
            "can stay in its feeder or unit.",
            [("Unload the toolhead and turn on", "AFC_TPU_ASSIST EXTRUDER=e1 ACTION=ON", "primary"),
             ("The toolhead is already empty", "AFC_TPU_ASSIST EXTRUDER=e1 ACTION=ON EMPTY=1",
              "warning")],
            [("Cancel", CLOSE, "error")])

    def test_a_toolhead_whose_switch_is_clear_is_not_unloaded(self) -> None:
        assist = _loaded_u1(0)
        _run(assist)
        assert _head(assist).lane_loaded is None
        assert assist.logger.messages == [
            ("info", "e1 was marked as loaded, but its toolhead is empty"),
            *_prompt("TPU assist e1",
                     "e1 is fed by hand through the module while TPU assist is on.",
                     [("Turn on", "AFC_TPU_ASSIST EXTRUDER=e1 ACTION=ON", "primary")],
                     [("Cancel", CLOSE, "error")])]


class TestLoadedLane:
    """The lane in a toolhead."""

    def test_an_empty_toolhead(self) -> None:
        assist = _assist(BUFFER)
        assert assist._loaded_lane(_head(assist), MockGCodeCommand()) is None

    def test_a_lane_that_is_in_it(self) -> None:
        assist = _loaded_u1(1)
        assert assist._loaded_lane(_head(assist), MockGCodeCommand()) is _head(assist).tc_lane

    def test_a_lane_that_is_gone(self) -> None:
        assist = _loaded_u1(0)
        assert assist._loaded_lane(_head(assist), MockGCodeCommand()) is None
        assert _head(assist).lane_loaded is None


class TestSetEmpty:
    """Recording a toolhead as empty without an unload."""

    @staticmethod
    def _set(current: str) -> AFCTPUAssist:
        """An assist that recorded e1 as empty while that extruder was active."""
        assist = _loaded_u1(1)
        assist.afc.function.get_current_extruder.return_value = current
        lane = _head(assist).tc_lane
        lane.unsync_to_extruder = MagicMock()
        assist._set_empty(_head(assist), lane, "callback")
        assert (_head(assist).lane_loaded, lane.tool_loaded) == (None, False)
        lane.unit_obj.stop_feed_assist.assert_called_once_with(lane)
        lane.unsync_to_extruder.assert_called_once_with(gcmd="callback")
        assert assist.logger.messages == [("info", "e1 is no longer recorded as loaded in e1")]
        return assist

    def test_a_docked_toolhead(self) -> None:
        assist = self._set("extruder2")
        assist.afc.function.handle_activate_extruder.assert_not_called()
        assist.afc.spool.set_active_spool.assert_not_called()
        _head(assist).tc_lane.unit_obj.return_to_home.assert_not_called()

    def test_the_active_toolhead(self) -> None:
        assist = self._set("extruder1")
        assist.afc.function.handle_activate_extruder.assert_called_once_with(0, gcmd="callback")
        assist.afc.spool.set_active_spool.assert_called_once_with(None)
        _head(assist).tc_lane.unit_obj.return_to_home.assert_called_once_with(gcmd="callback")


class TestTurnOn:
    """Turning it on."""

    def test_during_a_print(self) -> None:
        assist = _assist(BUFFER)
        assist.afc.function.in_print.return_value = True
        assert _refused(assist, ACTION="ON") == (
            "TPU assist is not turned on or off during a print")
        assert assist.extruder is None

    def test_a_toolhead_it_cannot_be_on_for(self) -> None:
        assist = _assist({}, BUFFER)
        assert _refused(assist, EXTRUDER="e1", ACTION="ON") == (
            "[AFC_extruder e1] needs a toolchanger_unit for TPU assist")
        assert assist.extruder is None

    def test_an_empty_toolhead(self) -> None:
        assist = _assist(BUFFER)
        _run(assist, ACTION="ON")
        assert assist.extruder is _head(assist)
        assert _head(assist).hand_fed is True
        assist.afc.run_script.assert_not_called()
        assist.afc.save_vars.assert_called_once_with()
        assert assist.logger.messages == [END, ("info", "TPU assist is on for e1"),
                                          *_load_prompt()]

    def test_a_loaded_toolhead_is_unloaded_first(self) -> None:
        assist = _loaded_u1(1)
        head = _head(assist)
        assist.afc.run_script.side_effect = lambda script, gcmd: setattr(
            head, "lane_loaded", None)
        gcmd = _run(assist, ACTION="ON")
        assist.afc.run_script.assert_called_once_with("TOOL_UNLOAD LANE=e1", gcmd=gcmd)
        assert assist.extruder is head

    def test_an_unload_that_fails_leaves_it_off(self) -> None:
        assist = _loaded_u1(1)
        assert _refused(assist, ACTION="ON") == "TPU assist stays off, e1 is still loaded in e1"
        assert (assist.extruder, _head(assist).hand_fed) == (None, False)

    @pytest.mark.parametrize("switch, params", [(1, {"EMPTY": "1"}), (0, {})])
    def test_an_emptied_toolhead_is_not_unloaded(self, switch: int,
                                                 params: Dict[str, str]) -> None:
        assist = _loaded_u1(switch)
        _run(assist, ACTION="ON", **params)
        assist.afc.run_script.assert_not_called()
        assert (assist.extruder, _head(assist).lane_loaded) == (_head(assist), None)

    def test_the_bypass(self) -> None:
        assist = _assist({})
        assist._bypass_loaded = True
        gcmd = _run(assist, ACTION="ON")
        assist.afc.run_script.assert_called_once_with(
            "SET_FILAMENT_SENSOR SENSOR=virtual_bypass ENABLE=1", gcmd=gcmd)
        assert assist._loaded(_head(assist)) is False


class TestTurnOff:
    """Turning it off."""

    def test_during_a_print(self) -> None:
        assist = _on()
        assist.afc.function.in_print.return_value = True
        assert _refused(assist, ACTION="OFF") == (
            "TPU assist is not turned on or off during a print")
        assert assist.extruder is _head(assist)

    def test_loaded_tpu_is_unloaded_first(self) -> None:
        assist = _on()
        _load(assist)
        _run(assist, ACTION="OFF")
        assert assist.logger.messages == _unload_prompt()
        assert assist.extruder is _head(assist)

    def test_a_toolhead_with_its_own_lane(self) -> None:
        assist = _on()
        _run(assist, ACTION="OFF")
        assert (assist.extruder, _head(assist).hand_fed) == (None, False)
        assist.afc.run_script.assert_not_called()
        assist.afc.save_vars.assert_called_once_with()
        assert assist.logger.messages == [("info", "TPU assist is off for e1"), *_off_prompt()]

    def test_the_bypass(self) -> None:
        assist = _on({})
        gcmd = _run(assist, ACTION="OFF")
        assist.afc.run_script.assert_called_once_with(
            "SET_FILAMENT_SENSOR SENSOR=virtual_bypass ENABLE=0", gcmd=gcmd)
        assert assist.extruder is None

    def test_the_hotend_goes_back_to_its_temperature(self) -> None:
        assist = _on()
        assist._temp_state = {"target_temp": 0.}
        _run(assist, ACTION="OFF")
        assist.afc.restore_toolhead_temp.assert_called_once_with({"target_temp": 0.})


class TestMenu:
    """The prompt while it is on."""

    def test_with_tpu(self) -> None:
        assist = _on()
        _load(assist)
        _run(assist)
        assert assist.logger.messages == _menu_prompt(True)


class TestUnloadSteps:
    """The steps to unload."""

    def test_shows_them(self) -> None:
        assist = _on()
        _run(assist, ACTION="UNLOAD")
        assert assist.logger.messages == _unload_prompt()


class TestGoToLoadPosition:
    """Moving to where TPU is loaded."""

    @staticmethod
    def _moves(assist: AFCTPUAssist, z: float) -> List[Tuple[List[float], float]]:
        """The moves it makes from that height."""
        moves: List[Tuple[List[float], float]] = []
        assist.afc.gcode_move.last_position = [1., 2., z, 4.]
        assist.afc.gcode_move.move_with_transform = (
            lambda pos, speed: moves.append((list(pos), speed)))
        assist._go_to_load_position()
        assist.afc.toolhead.wait_moves.assert_called_once_with()
        return moves

    def test_raised_first(self) -> None:
        assist = _assist(BUFFER, tpu_load_position="135, 100, 50", tpu_travel_speed=80)
        assert self._moves(assist, 3.) == [([1., 2., 50., 4.], 80.), ([135., 100., 50., 4.], 80.)]

    def test_never_lowered(self) -> None:
        assist = _assist(BUFFER, tpu_load_position="135, 100, 50")
        assert self._moves(assist, 50.) == [([135., 100., 50., 4.], 100.)]

    def test_the_middle_of_the_bed(self) -> None:
        assert self._moves(_assist(BUFFER), 3.) == [([1., 2., 50., 4.], 100.),
                                                    ([135., 140., 50., 4.], 100.)]

    def test_a_printer_lower_than_the_usual_height(self) -> None:
        assist = _assist(BUFFER)
        assist.afc.toolhead.get_status.return_value["axis_maximum"] = [270., 290., 40.]
        assert self._moves(assist, 3.)[0] == ([1., 2., 40., 4.], 100.)


class TestExtrude:
    """Moving the filament."""

    @pytest.mark.parametrize("limit, distance, moves", [
        (50., 60., [30., 30.]), (50., -60., [-30., -30.]), (50., 50., [50.]), (0., 60., [60.])])
    def test_moves_no_longer_than_the_extruder_takes(self, limit: float, distance: float,
                                                     moves: List[float]) -> None:
        assist = _assist(BUFFER)
        _head(assist).toolhead_extruder.max_e_dist = limit
        assist._extrude(_head(assist), distance, 1.5)
        assert assist.afc.move_e_pos.mock_calls == [
            call(move, 1.5, "TPU assist") for move in moves]
        assist.afc.toolhead.wait_moves.assert_called_once_with()


class TestFeed:
    """Feeding TPU to the nozzle."""

    @staticmethod
    def _asks() -> List[Tuple[str, str]]:
        """The question after a feed of 36 mm."""
        return _prompt("TPU assist e1: load", "Did TPU come out of the nozzle?\n"
                       "Yes ends the load. No feeds 36 mm again.",
                       [("Yes", "AFC_TPU_ASSIST ACTION=LOADED", "primary"),
                        ("No, feed again", "AFC_TPU_ASSIST ACTION=FEED", "warning")],
                       [("Cancel", "AFC_TPU_ASSIST ACTION=CANCEL", "error")])

    def test_heats_feeds_and_asks(self) -> None:
        assist = _on()
        head = _head(assist)
        heaters = assist.printer.lookup_object("heaters")
        gcmd = _run(assist, ACTION="FEED")
        assist.afc.function.check_homed.assert_called_once_with(
            "Please home the printer before a TPU assist move", gcmd=gcmd)
        heaters.set_temperature.assert_called_once_with(head.get_heater(), 230., True)
        assist.afc.move_e_pos.assert_called_once_with(36., 1.5, "TPU assist")
        assist.afc.capture_toolhead_temp.assert_called_once_with(extruder=head)
        assert assist.logger.messages == [
            END, ("info", "Heating e1 to 230 C for TPU"),
            ("info", "Feeding 36 mm of TPU at 1.5 mm/s"), *self._asks()]

    def test_a_second_feed_keeps_the_first_temperature(self) -> None:
        assist = _on()
        _run(assist, ACTION="FEED")
        _run(assist, ACTION="FEED")
        assist.afc.capture_toolhead_temp.assert_called_once_with(extruder=_head(assist))

    @pytest.mark.parametrize("option, spool, temp", [(240., 215., 240.), (None, 215., 215.),
                                                     (None, None, 230.)])
    def test_the_temperature(self, option: Optional[float], spool: Optional[float],
                             temp: float) -> None:
        assist = _on(tpu_load_temp=option)
        _head(assist).tc_lane.extruder_temp = spool
        _run(assist, ACTION="FEED")
        assert assist.logger.messages[1] == ("info", f"Heating e1 to {temp:g} C for TPU")

    def test_picks_the_toolhead_up(self) -> None:
        assist = _on()
        swap = _head(assist).tc_lane.tool_swap = MagicMock()
        gcmd = _run(assist, ACTION="FEED")
        swap.assert_called_once_with(gcmd=gcmd)

    def test_a_toolhead_already_picked_up(self) -> None:
        assist = _on()
        swap = _head(assist).tc_lane.tool_swap = MagicMock()
        assist.afc.function.get_current_extruder.return_value = "extruder1"
        _run(assist, ACTION="FEED")
        swap.assert_not_called()

    def test_the_bypass(self) -> None:
        assist = _on({"tool_stn": 36})
        _run(assist, ACTION="FEED")
        assert assist.logger.messages[1:] == [
            ("info", "Heating e1 to 230 C for TPU"),
            ("info", "Feeding 36 mm of TPU at 1.5 mm/s"), *self._asks()]

    def test_while_printing(self) -> None:
        assist = _on()
        assist.afc.function.is_printing.return_value = True
        assert _refused(assist, ACTION="FEED") == "Pause the print before loading or unloading TPU"

    def test_not_homed(self) -> None:
        assist = _on()
        assist.afc.function.check_homed.return_value = False
        _run(assist, ACTION="FEED")
        assert assist.logger.messages == [END]
        assist.afc.move_e_pos.assert_not_called()

    def test_a_toolhead_sensor_without_filament(self) -> None:
        assist = _on(U1)
        _head(assist).fila_tool_start.runout_buttun_state = 0
        assert _refused(assist, ACTION="FEED") == (
            "e1's toolhead sensor sees no filament. Push the TPU in until it reaches the "
            "toolhead's extruder.")

    def test_a_toolhead_sensor_with_filament(self) -> None:
        assist = _on(U1)
        _head(assist).fila_tool_start.runout_buttun_state = 1
        _run(assist, ACTION="FEED")
        assist.afc.move_e_pos.assert_called_once_with(50., 1.5, "TPU assist")


class TestEndLoad:
    """TPU came out of the nozzle."""

    def test_a_toolhead_with_its_own_lane(self) -> None:
        assist = _on()
        _head(assist).tc_lane.map = ["T4"]
        _run(assist, ACTION="FEED")
        _run(assist, ACTION="LOADED")
        assert assist._loaded(_head(assist)) is True
        assist.afc.restore_toolhead_temp.assert_called_once_with({"target_temp": 0.})
        assert assist._temp_state is None
        assert assist.logger.messages == [END, ("info", "TPU is loaded in e1 as T4")]

    def test_the_bypass(self) -> None:
        assist = _on({})
        _run(assist, ACTION="LOADED")
        assert assist._loaded(_head(assist)) is True
        assert assist.logger.messages == [END, ("info", "TPU is loaded in e1")]


class TestRetract:
    """Backing TPU out of the extruder."""

    def test_heats_retracts_and_lists_the_rest(self) -> None:
        assist = _on(U1)
        _head(assist).fila_tool_start.runout_buttun_state = 0
        _run(assist, ACTION="RETRACT")
        assist.afc.move_e_pos.assert_called_once_with(-60., 5., "TPU assist")
        assert assist.logger.messages == [
            END, ("info", "Heating e1 to 230 C for TPU"),
            ("info", "Backing the TPU out 60 mm at 5 mm/s"),
            *_prompt("TPU assist e1: unload",
                     "4. Press the unload button on the TPU feed assist module. It pulls the TPU "
                     "back slowly. Rewind the spool by hand as it comes.\n"
                     "5. Choose Done when the TPU is out.",
                     [("Done", "AFC_TPU_ASSIST ACTION=UNLOADED", "primary"),
                      ("Back out more", "AFC_TPU_ASSIST ACTION=RETRACT", "warning")],
                     [("Cancel", "AFC_TPU_ASSIST ACTION=CANCEL", "error")])]

    def test_not_homed(self) -> None:
        assist = _on()
        assist.afc.function.check_homed.return_value = False
        _run(assist, ACTION="RETRACT")
        assist.afc.move_e_pos.assert_not_called()


class TestEndUnload:
    """TPU is out."""

    def test_a_stand_in_sensor(self) -> None:
        assist = _on()
        _load(assist)
        assist._temp_state = {"target_temp": 0.}
        _run(assist, ACTION="UNLOADED")
        assert assist._loaded(_head(assist)) is False
        assist.afc.restore_toolhead_temp.assert_called_once_with({"target_temp": 0.})
        assert assist.logger.messages == [("info", "TPU is unloaded from e1"),
                                          *_menu_prompt(False)]

    def test_the_bypass(self) -> None:
        assist = _on({})
        _load(assist)
        _run(assist, ACTION="UNLOADED")
        assert assist._loaded(_head(assist)) is False

    def test_a_toolhead_sensor_that_still_sees_it(self) -> None:
        assist = _on(U1)
        _load(assist)
        _head(assist).fila_tool_start.runout_buttun_state = 1
        assert _refused(assist, ACTION="UNLOADED") == (
            "e1's toolhead sensor still sees filament. Pull the TPU out of the toolhead, then "
            "choose Unload again.")
        assert assist.logger.messages == [END]
        assert assist._loaded(_head(assist)) is True

    def test_a_toolhead_sensor_that_is_clear(self) -> None:
        assist = _on(U1)
        _load(assist)
        _head(assist).fila_tool_start.runout_buttun_state = 0
        _run(assist, ACTION="UNLOADED")
        assert assist._loaded(_head(assist)) is False


class TestCancel:
    """Stopping a load or unload."""

    def test_puts_the_temperature_back(self) -> None:
        assist = _on()
        _run(assist, ACTION="FEED")
        _run(assist, ACTION="CANCEL")
        assist.afc.restore_toolhead_temp.assert_called_once_with({"target_temp": 0.})
        assert assist.logger.messages == [
            END, ("info", "TPU assist canceled the load or unload")]
        assert assist.extruder is _head(assist)

    def test_nothing_heated(self) -> None:
        assist = _on()
        _run(assist, ACTION="CANCEL")
        assist.afc.restore_toolhead_temp.assert_not_called()
