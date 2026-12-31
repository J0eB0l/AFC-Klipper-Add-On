# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""
Turns a TPU feed assist module on and off for one toolhead, and leads through its load and unload.

The module takes its power from the BridgeBox and drives the filament from its inlet to the
toolhead's extruder by itself. It reports nothing, so `AFC_TPU_ASSIST` turns it on and off by hand.
The first `[AFC_BridgeBox]` chain has the command and its options.

While it is on, the toolhead is fed by hand: it has a lane of its own with a T number of its own,
the lanes that feed it otherwise do not load, and nothing but this module's steps feeds or
retracts its filament. A toolhead AFC has no lane for, as on a printer with one extruder and no
toolchanger, uses AFC's virtual bypass instead. What was changed is put back when it is turned
off. Whether it is on is saved with AFC's lanes and is set up again at a restart.
"""

from __future__ import annotations

import json
import math
from typing import TYPE_CHECKING, Any, Callable, Dict, List, Optional, Tuple

from extras.AFC_lane import AFCLaneState
from extras.AFC_respond import AFCprompt
from extras.AFC_utils import VirtualFilamentSensor

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from gcode import GCodeCommand

    from extras.AFC_extruder import AFCExtruder
    from extras.AFC_lane import AFCLane
    from extras.AFC_utils import AFCGcmd

#: Hotend temperature for a load or unload when neither the options nor the lane's spool name one.
_TPU_TEMP = 230.

#: Nozzle height for a load or unload when `tpu_load_position` is not set, in mm.
_LOAD_Z = 50.

#: Closes a prompt from one of its buttons.
_CLOSE = "RESPOND TYPE=command MSG=action:prompt_end"


class AFCTPUAssist:
    """The TPU feed assist module: the toolhead it feeds, and its load and unload."""

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Read the options and register the command.

        :param config: the section of the first `[AFC_BridgeBox]` chain
        """
        self.printer = config.get_printer()
        self.afc = self.printer.lookup_object("AFC")
        self.logger = self.afc.logger
        self.load_position: Optional[Tuple[float, ...]] = config.getfloatlist(
            "tpu_load_position", None, count=3)
        self.load_speed: float = config.getfloat("tpu_load_speed", 1.5, above=0.)
        self.unload_speed: float = config.getfloat("tpu_unload_speed", 5., above=0.)
        self.load_temp: Optional[float] = config.getfloat("tpu_load_temp", None, above=0.)
        self.travel_speed: float = config.getfloat("tpu_travel_speed", 100., above=0.)
        # The toolhead the module feeds, None while it is off.
        self.extruder: Optional[AFCExtruder] = None
        # What was changed on the toolhead and its lane, as (object, attribute, value before).
        self._before: List[Tuple[Any, str, Any]] = []
        # Whether TPU is in a toolhead that has no lane of its own.
        self._bypass_loaded = False
        # The stand-in sensors made so far, by extruder name: Klipper takes each name once.
        self._sensors: Dict[str, VirtualFilamentSensor] = {}
        # The hotend target to go back to once a load or unload is over.
        self._temp_state: Optional[Dict[str, Any]] = None

        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("afc:save_vars", self._handle_save_vars)
        self.printer.register_event_handler("afc:tool_load_prepare",
                                            self._handle_tool_load_prepare)
        self.printer.register_event_handler("afc:tool_unload_prepare",
                                            self._handle_tool_unload_prepare)
        self.afc.gcode.register_command("AFC_TPU_ASSIST", self.cmd_AFC_TPU_ASSIST,
                                        desc=self.cmd_AFC_TPU_ASSIST_help)

    # Saved state

    def _handle_ready(self) -> None:
        """
        Have a toolhead that was on before the restart set up again before PREP restores lanes.
        """
        self.printer.get_reactor().register_callback(self._restore)

    def _restore(self, _eventtime: float) -> None:
        """
        Set the toolhead up that was on before the restart.

        :param _eventtime: reactor time of this firing
        """
        try:
            with open(f"{self.afc.VarFile}.unit") as file:
                saved = json.load(file)["system"]["tpu_assist"]
            name, loaded = str(saved["extruder"]), bool(saved["loaded"])
        except (OSError, ValueError, KeyError, TypeError):
            return
        extruder = self._find(name)
        if extruder is None:
            self.logger.warning(f"TPU assist was on for {name}, which is not configured, so it "
                                "is off now")
            return
        self.extruder = extruder
        self._bypass_loaded = loaded
        if extruder.tc_lane is not None:
            self._hand_feed(extruder, extruder.tc_lane, "callback")
        self.logger.info(f"TPU assist is on for {extruder.name}")

    def _handle_save_vars(self, data: Dict[str, Any]) -> None:
        """
        Add the toolhead that is on to what AFC saves.

        :param data: what AFC is about to save
        """
        if self.extruder is not None:
            data["system"]["tpu_assist"] = {"extruder": self.extruder.name,
                                            "loaded": self._loaded(self.extruder)}

    # Keeping AFC off the toolhead

    def _handle_tool_load_prepare(self, lane: AFCLane, gcmd: AFCGcmd) -> bool:
        """
        Stop a load into the toolhead the module feeds. Its own lane passes while it is loaded,
        which only picks the toolhead up.

        :param lane: the lane about to be loaded
        :param gcmd: command context the load runs through
        :return bool: False stops the load
        """
        extruder = self.extruder
        if (extruder is None
            or lane.extruder_obj is not extruder):
            return True
        if lane is not extruder.tc_lane:
            error_str = (f"{lane.name} is not loaded, TPU assist is on for {extruder.name}. Run "
                         "AFC_TPU_ASSIST to turn it off.")
        elif not self._loaded(extruder):
            error_str = f"{extruder.name} has no TPU loaded. Run AFC_TPU_ASSIST to load it."
        else:
            return True
        self.afc.error.AFC_error(error_str, pause=self.afc.function.in_print(), gcmd=gcmd)
        return False

    def _handle_tool_unload_prepare(self, lane: AFCLane, gcmd: AFCGcmd) -> bool:
        """
        Keep AFC from pulling TPU out of its toolhead against the module.

        :param lane: the lane about to be unloaded
        :param gcmd: command context the unload runs through
        :return bool: False stops the unload
        """
        if (self.extruder is None
            or lane is not self.extruder.tc_lane):
            return True
        self.logger.warning(f"The TPU stays in {self.extruder.name}. Run AFC_TPU_ASSIST to "
                            "unload it.")
        return False

    def _find(self, name: str) -> Optional[AFCExtruder]:
        """
        Look a toolhead up by the name of its `[AFC_extruder]` section.

        :param name: the section's name
        :return AFCExtruder: the toolhead, None when there is none of that name
        """
        extruders: List[AFCExtruder] = list(self.afc.tools.values())
        return next((extruder for extruder in extruders if extruder.name == name), None)

    def _loaded(self, extruder: AFCExtruder) -> bool:
        """
        Whether the toolhead that is on has TPU loaded.

        :param extruder: the toolhead that is on
        :return bool: True when it is loaded
        """
        lane = extruder.tc_lane
        if lane is None:
            return self._bypass_loaded
        return extruder.lane_loaded == lane.name

    def _set(self, obj: Any, name: str, value: Any) -> None:
        """
        Change an attribute until the module is turned off.

        :param obj: the toolhead or its lane
        :param name: the attribute
        :param value: its value while the module is on
        """
        self._before.append((obj, name, getattr(obj, name)))
        setattr(obj, name, value)

    def _hand_feed(self, extruder: AFCExtruder, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """
        Have a toolhead fed by hand: its own lane joins AFC's lanes, and nothing feeds it by
        itself when filament shows at its sensor. A toolhead without a sensor of its own gets one
        that this module sets.

        :param extruder: the toolhead
        :param lane: the lane the toolhead made for itself
        :param gcmd: command context the lane is updated through
        """
        self._set(extruder, "hand_fed", True)
        self._set(extruder, "no_lanes", True)
        self._set(extruder, "standalone_auto_load_unload", False)
        if extruder.fila_tool_start is None:
            if extruder.name not in self._sensors:
                self._sensors[extruder.name] = VirtualFilamentSensor(
                    self.printer, f"{extruder.name}_tool_start", self.logger, show_in_gui=False)
            self._set(extruder, "tool_start", "virtual")
            self._set(extruder, "fila_tool_start", self._sensors[extruder.name])
        self._set(lane, "custom_load_cmd", None)
        self._set(lane, "custom_unload_cmd", None)
        self._set(lane, "buffer_obj", None)
        # Otherwise the lane gets AFC's default material on a load and none on an unload.
        self._set(lane, "remember_spool", True)
        if getattr(lane, "feed_module", None):
            # The U1's feeder must not report the lane's filament while the module feeds it.
            self._set(lane, "_feed_obj", None)
            self._set(lane, "_feed_ch_index", -1)
        lane._load_state = lane.prep_state = lane.get_toolhead_pre_sensor_state()

        self.afc.lanes[lane.name] = lane
        extruder.lanes[lane.name] = lane
        lane.unit_obj.lanes[lane.name] = lane
        self.printer.objects[f"AFC_lane {lane.name}"] = lane
        if not self.afc.prep_done:
            # PREP gives the lane its saved T# and spool.
            return
        lane.set_afc_prep_done()
        if (lane.lane_load_count is None
            and self.afc.moonraker is not None):
            lane.handle_moonraker_connect()
        self._forget_spool(lane, gcmd)
        lane.material, lane.sub_type = "TPU", ""
        # A standalone toolhead's lane has its T# already.
        if lane.name not in self.afc.tool_cmds.values():
            self.afc.function.TcmdAssign(lane)
        lane.send_lane_data()

    def _forget_spool(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """
        Clear the lane's spool and the flow K measured with it, as the TPU and the filament the
        lane has otherwise share neither.

        :param lane: the lane the toolhead made for itself
        :param gcmd: command context the lane is updated through
        """
        remember, lane.remember_spool = lane.remember_spool, False
        self.afc.spool.set_spoolID(lane, None, gcmd=gcmd)
        lane.remember_spool = remember
        autocal = self.printer.lookup_object("AFC_autocal", None)
        if autocal is not None:
            autocal.forget_lane_k(lane.name)

    def _give_back(self, extruder: AFCExtruder, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """
        Undo `_hand_feed`. The toolhead's own lane leaves with its T#s when other lanes feed the
        toolhead.

        :param extruder: the toolhead
        :param lane: the lane the toolhead made for itself
        :param gcmd: command context the lane is updated through
        """
        for obj, name, value in reversed(self._before):
            setattr(obj, name, value)
        self._before = []
        self._forget_spool(lane, gcmd)
        extruder.check_lanes()
        extruder.no_lanes = lane.name in extruder.lanes
        if extruder.no_lanes:
            lane.refresh_before_load(gcmd=gcmd)
            return
        for cmd in lane.map:
            if self.afc.tool_cmds.get(cmd) == lane.name:
                self.afc.tool_cmds.pop(cmd)
                self.afc.gcode.register_command(cmd, None)
        lane.map = list(lane._map)
        lane.current_map = ""
        lane.send_lane_data()

    def _mark(self, extruder: AFCExtruder, loaded: bool, gcmd: AFCGcmd) -> None:
        """
        Record whether TPU is in the toolhead.

        :param extruder: the toolhead that is on
        :param loaded: True when it is
        :param gcmd: command context the lane is updated through
        """
        lane = extruder.tc_lane
        if lane is None:
            self._bypass_loaded = loaded
        else:
            extruder._apply_virtual_tool_start_state(loaded)
            lane._load_state = lane.prep_state = loaded
            extruder._set_standalone_lane_states(loaded, gcmd=gcmd)
            lane.status = AFCLaneState.TOOLED if loaded else AFCLaneState.NONE
            lane.need_purge = False
            if self.afc.function.get_current_extruder() == extruder.th_extruder_name:
                self.afc.function.handle_activate_extruder(0, gcmd=gcmd)
        self.afc.save_vars()

    # The command

    cmd_AFC_TPU_ASSIST_help = ("Turn a TPU feed assist module on or off for a toolhead, and load "
                               "or unload it: AFC_TPU_ASSIST [EXTRUDER=<extruder>] "
                               "[ACTION=<action>] [EMPTY=1]")
    def cmd_AFC_TPU_ASSIST(self, gcmd: GCodeCommand) -> None:
        """
        Turn a TPU feed assist module on or off for a toolhead, and lead through loading and
        unloading it. Everything is done from prompts.

        Without ACTION it asks which toolhead the module feeds, or, while it is on, offers to
        load, unload or turn it off. The prompts' buttons send ACTION: ON, OFF, LOAD, FEED,
        LOADED, UNLOAD, RETRACT, UNLOADED and CANCEL. EMPTY=1 with ACTION=ON skips the unload of a
        toolhead that is empty already.

        Usage
        -----
        `AFC_TPU_ASSIST [EXTRUDER=<extruder>] [ACTION=<action>] [EMPTY=1]`

        Example
        -----
        ```
        AFC_TPU_ASSIST
        ```
        """
        steps: Dict[str, Callable[[AFCExtruder, GCodeCommand], None]] = {
            "LOAD": self._load_steps, "FEED": self._feed, "LOADED": self._end_load,
            "UNLOAD": self._unload_steps, "RETRACT": self._retract,
            "UNLOADED": self._end_unload, "CANCEL": self._cancel, "OFF": self._turn_off}
        name = gcmd.get("EXTRUDER", None)
        action = gcmd.get("ACTION", "").upper()
        wanted = self._find(name) if name is not None else None
        error_str = ""
        if (action
            and action != "ON"
            and action not in steps):
            error_str = f"ACTION {action} is not one of ON, {', '.join(steps)}"
        elif (name is not None
              and wanted is None):
            error_str = f"There is no AFC_extruder {name}"
        elif not self.afc.prep_done:
            error_str = "TPU assist works once AFC's PREP is done"
        elif (self.extruder is not None
              and name not in (None, self.extruder.name)):
            error_str = (f"TPU assist is on for {self.extruder.name}. Run AFC_TPU_ASSIST to turn "
                         "it off first.")
        elif (self.extruder is None
              and action in steps):
            error_str = "TPU assist is off. Run AFC_TPU_ASSIST to turn it on."
        if error_str:
            raise gcmd.error(error_str)
        if self.extruder is not None:
            steps.get(action, self._menu)(self.extruder, gcmd)
            return
        extruders = list(self.afc.tools.values())
        if (wanted is None
            and len(extruders) > 1):
            self._pick(extruders, gcmd)
            return
        extruder = wanted or extruders[0]
        if action == "ON":
            self._turn_on(extruder, gcmd)
        else:
            self._confirm(extruder, gcmd)

    def _prompt(self, title: str, text: str, buttons: List[Tuple[str, str, str]],
                footer: List[Tuple[str, str, str]], gcmd: GCodeCommand) -> None:
        """
        Open a prompt.

        :param title: its title
        :param text: its text
        :param buttons: its buttons, as (label, command, style)
        :param footer: the buttons below them
        :param gcmd: the command the prompt answers
        """
        AFCprompt(gcmd, self.logger).create_custom_p(title, text, buttons, False, None, footer)

    # Turning it on and off

    def _pick(self, extruders: List[AFCExtruder], gcmd: GCodeCommand) -> None:
        """
        Ask which toolhead the module feeds.

        :param extruders: the printer's toolheads
        :param gcmd: the command the prompt answers
        """
        buttons = [(extruder.name, f"AFC_TPU_ASSIST EXTRUDER={extruder.name}", "primary")
                   for extruder in extruders]
        self._prompt("TPU assist", "Which extruder is the TPU feed assist module connected to?",
                     buttons, [("Cancel", _CLOSE, "error")], gcmd)

    def _check_idle(self, gcmd: GCodeCommand) -> None:
        """
        Refuse to turn the module on or off during a print.

        :param gcmd: the command that asked for it
        """
        if self.afc.function.in_print():
            error_str = "TPU assist is not turned on or off during a print"
            raise gcmd.error(error_str)

    def _check_extruder(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Refuse a toolhead that cannot be fed by hand: one with no lane of its own needs AFC's
        virtual bypass, which stops the loads of every toolhead.

        :param extruder: the toolhead
        :param gcmd: the command that asked for it
        """
        if extruder.tc_lane is not None:
            return
        error_str = ""
        if len(self.afc.tools) > 1:
            error_str = (f"[AFC_extruder {extruder.name}] needs a toolchanger_unit for TPU "
                         "assist")
        elif "virtual" not in self.afc.bypass.name:
            error_str = ("This printer has a bypass sensor. Feed the TPU through the bypass "
                         "instead of TPU assist.")
        if error_str:
            raise gcmd.error(error_str)

    def _loaded_lane(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> Optional[AFCLane]:
        """
        Look up the lane in a toolhead, once a lane that can tell its toolhead is empty has
        cleared its record.

        :param extruder: the toolhead
        :param gcmd: command context the lane is updated through
        :return AFCLane: the lane, None when the toolhead is empty
        """
        lane: Optional[AFCLane] = self.afc.lanes.get(extruder.lane_loaded)
        if lane is not None:
            lane.refresh_before_load(gcmd=gcmd)
        return lane if extruder.lane_loaded else None

    def _set_empty(self, extruder: AFCExtruder, lane: AFCLane, gcmd: GCodeCommand) -> None:
        """
        Record a toolhead as empty without an unload, for filament that was taken out by hand.

        :param extruder: the toolhead
        :param lane: the lane AFC has as loaded in it
        :param gcmd: command context the lane is updated through
        """
        active = self.afc.function.get_current_extruder() == extruder.th_extruder_name
        lane.unit_obj.stop_feed_assist(lane)
        lane.unsync_to_extruder(gcmd=gcmd)
        lane.set_tool_unloaded(normal_toolchange=active, gcmd=gcmd)
        if active:
            lane.unit_obj.return_to_home(gcmd=gcmd)
            self.afc.function.handle_activate_extruder(0, gcmd=gcmd)
        self.logger.info(f"{lane.name} is no longer recorded as loaded in {extruder.name}")

    def _confirm(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Say what turning the module on does and ask to go on.

        :param extruder: the toolhead
        :param gcmd: the command the prompt answers
        """
        self._check_idle(gcmd)
        self._check_extruder(extruder, gcmd)
        text = f"{extruder.name} is fed by hand through the module while TPU assist is on."
        turn_on = f"AFC_TPU_ASSIST EXTRUDER={extruder.name} ACTION=ON"
        buttons = [("Turn on", turn_on, "primary")]
        others = [name for name in extruder.lanes if name != extruder.name]
        if extruder.tc_lane is None:
            text += "\nAFC loads no lane until it is turned off."
        elif others:
            text += f"\nIts lanes ({', '.join(others)}) do not load until it is turned off."
        lane = self._loaded_lane(extruder, gcmd)
        if lane is not None:
            text += (f"\nAFC has {lane.name} as loaded in the toolhead, so it is unloaded from the "
                     "toolhead first. It can stay in its feeder or unit.")
            buttons = [("Unload the toolhead and turn on", turn_on, "primary"),
                       ("The toolhead is already empty", f"{turn_on} EMPTY=1", "warning")]
        self._prompt(f"TPU assist {extruder.name}", text, buttons,
                     [("Cancel", _CLOSE, "error")], gcmd)

    def _turn_on(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Unload the toolhead when a lane is in it, have it fed by hand and show the steps to load.
        With EMPTY=1 the lane was taken out by hand and is not unloaded.

        :param extruder: the toolhead
        :param gcmd: the command that asked for it
        """
        self._check_idle(gcmd)
        self._check_extruder(extruder, gcmd)
        AFCprompt(gcmd, self.logger).p_end()
        lane = self._loaded_lane(extruder, gcmd)
        if (lane is not None
            and gcmd.get_int("EMPTY", 0)):
            self._set_empty(extruder, lane, gcmd)
        elif lane is not None:
            self.afc.run_script(f"TOOL_UNLOAD LANE={lane.name}", gcmd=gcmd)
            if extruder.lane_loaded:
                error_str = f"TPU assist stays off, {lane.name} is still loaded in {extruder.name}"
                raise gcmd.error(error_str)
        self.extruder = extruder
        self._bypass_loaded = False
        if extruder.tc_lane is None:
            self._set_bypass(True, gcmd)
        else:
            self._hand_feed(extruder, extruder.tc_lane, gcmd)
        self.afc.save_vars()
        self.logger.info(f"TPU assist is on for {extruder.name}")
        self._load_steps(extruder, gcmd)

    def _set_bypass(self, enable: bool, gcmd: AFCGcmd) -> None:
        """
        Switch AFC's virtual bypass.

        :param enable: True to turn it on
        :param gcmd: command context it is switched through
        """
        self.afc.run_script(f"SET_FILAMENT_SENSOR SENSOR={self.afc.bypass.name} "
                            f"ENABLE={int(enable)}", gcmd=gcmd)

    def _turn_off(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Give the toolhead back to its lanes. TPU that is still loaded is unloaded first.

        :param extruder: the toolhead that is on
        :param gcmd: the command that asked for it
        """
        self._check_idle(gcmd)
        if self._loaded(extruder):
            self._unload_steps(extruder, gcmd)
            return
        self.extruder = None
        if extruder.tc_lane is None:
            self._set_bypass(False, gcmd)
        else:
            self._give_back(extruder, extruder.tc_lane, gcmd)
        self._restore_temp()
        self.afc.save_vars()
        self.logger.info(f"TPU assist is off for {extruder.name}")
        self._prompt("TPU assist is off", f"Plug {extruder.name}'s usual tube back in at the "
                     "toolhead. AFC loads it as before.", [], [("Done", _CLOSE, "primary")], gcmd)

    def _menu(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Offer to load, unload or turn the module off.

        :param extruder: the toolhead that is on
        :param gcmd: the command the prompt answers
        """
        loaded = self._loaded(extruder)
        text = (f"TPU assist is on for {extruder.name}.\n"
                f"{'TPU is loaded.' if loaded else 'No TPU is loaded.'}")
        buttons = [("Load", "AFC_TPU_ASSIST ACTION=LOAD", "info" if loaded else "primary"),
                   ("Unload", "AFC_TPU_ASSIST ACTION=UNLOAD", "primary" if loaded else "info"),
                   ("Turn off", "AFC_TPU_ASSIST ACTION=OFF", "warning")]
        self._prompt("TPU assist", text, buttons, [("Close", _CLOSE, "info")], gcmd)

    # Load and unload

    def _load_steps(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        List the steps to load and offer to start.

        :param extruder: the toolhead that is on
        :param gcmd: the command the prompt answers
        """
        text = (f"1. Unplug the usual tube at {extruder.name}'s toolhead and pull any other "
                "filament clear of it. Plug the tube from the TPU feed assist module in there.\n"
                "2. Press the feed button on the module. Its light stays on while it assists.\n"
                "3. Push the TPU into the module's inlet. The module drives it to the "
                "toolhead's extruder.\n"
                "4. Choose Load. The toolhead heats, feeds the TPU slowly to the nozzle and "
                "asks whether it came out.")
        self._prompt(f"TPU assist {extruder.name}: load", text,
                     [("Load", "AFC_TPU_ASSIST ACTION=FEED", "primary")],
                     [("Later", _CLOSE, "info")], gcmd)

    def _unload_steps(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        List the steps to unload and offer to start.

        :param extruder: the toolhead that is on
        :param gcmd: the command the prompt answers
        """
        text = ("1. Press the feed button on the TPU feed assist module so its light goes off.\n"
                "2. Unplug the tube at the toolhead to take the tension off the TPU.\n"
                "3. Choose Unload. The toolhead heats and backs the TPU out of its extruder.")
        self._prompt(f"TPU assist {extruder.name}: unload", text,
                     [("Unload", "AFC_TPU_ASSIST ACTION=RETRACT", "primary")],
                     [("It is out already", "AFC_TPU_ASSIST ACTION=UNLOADED", "info"),
                      ("Cancel", _CLOSE, "error")], gcmd)

    def _start(self, extruder: AFCExtruder, need_filament: bool, gcmd: GCodeCommand) -> bool:
        """
        Close the prompt, pick the toolhead up, move it to the load position and heat it.

        :param extruder: the toolhead that is on
        :param need_filament: True for a load, which needs filament at a real toolhead sensor
        :param gcmd: the command that asked for the load or unload
        :return bool: False when the printer is not homed and AFC does not home it
        """
        lane = extruder.tc_lane
        error_str = ""
        if self.afc.function.is_printing():
            error_str = "Pause the print before loading or unloading TPU"
        elif (need_filament
              and lane is not None
              and extruder.tool_start != "virtual"
              and not lane.get_toolhead_pre_sensor_state()):
            error_str = (f"{extruder.name}'s toolhead sensor sees no filament. Push the TPU in "
                         "until it reaches the toolhead's extruder.")
        if error_str:
            raise gcmd.error(error_str)
        AFCprompt(gcmd, self.logger).p_end()
        if not self.afc.function.check_homed("Please home the printer before a TPU assist move",
                                             gcmd=gcmd):
            return False
        if (lane is not None
            and self.afc.function.get_current_extruder() != extruder.th_extruder_name):
            lane.tool_swap(gcmd=gcmd)
        self._go_to_load_position()
        if self._temp_state is None:
            self._temp_state = self.afc.capture_toolhead_temp(extruder=extruder)
        temp = self.load_temp or (lane.extruder_temp if lane is not None else None) or _TPU_TEMP
        self.logger.info(f"Heating {extruder.name} to {temp:g} C for TPU")
        self.printer.lookup_object("heaters").set_temperature(extruder.get_heater(), temp, True)
        return True

    def _go_to_load_position(self) -> None:
        """
        Move the toolhead to `tpu_load_position`, or over the middle of the bed without one. It
        is raised first when it is lower and is never lowered.
        """
        position = self.load_position
        if position is None:
            status = self.afc.toolhead.get_status(self.printer.get_reactor().monotonic())
            low, high = status["axis_minimum"], status["axis_maximum"]
            position = ((low[0] + high[0]) / 2., (low[1] + high[1]) / 2., min(_LOAD_Z, high[2]))
        gcode_move = self.afc.gcode_move
        pos = gcode_move.last_position
        if pos[2] < position[2]:
            pos[2] = position[2]
            gcode_move.move_with_transform(pos, self.travel_speed)
        pos[:2] = position[:2]
        gcode_move.move_with_transform(pos, self.travel_speed)
        self.afc.toolhead.wait_moves()

    def _extrude(self, extruder: AFCExtruder, distance: float, speed: float) -> None:
        """
        Move the filament, in moves no longer than the extruder's `max_extrude_only_distance`.

        :param extruder: the toolhead that is on
        :param distance: how far in mm, negative to retract
        :param speed: how fast in mm/s
        """
        limit = extruder.toolhead_extruder.max_e_dist
        moves = math.ceil(abs(distance) / limit) if limit else 1
        for _ in range(moves):
            self.afc.move_e_pos(distance / moves, speed, "TPU assist")
        self.afc.toolhead.wait_moves()

    def _restore_temp(self) -> None:
        """
        Put the hotend back to the temperature it had before the load or unload.
        """
        if self._temp_state is not None:
            self.afc.restore_toolhead_temp(self._temp_state)
        self._temp_state = None

    def _feed(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Feed `tool_stn` slowly to the nozzle, then ask whether TPU came out.

        :param extruder: the toolhead that is on
        :param gcmd: the command that asked for the feed
        """
        if not self._start(extruder, True, gcmd):
            return
        distance = extruder.tool_stn
        self.logger.info(f"Feeding {distance:g} mm of TPU at {self.load_speed:g} mm/s")
        self._extrude(extruder, distance, self.load_speed)
        text = ("Did TPU come out of the nozzle?\n"
                f"Yes ends the load. No feeds {distance:g} mm again.")
        self._prompt(f"TPU assist {extruder.name}: load", text,
                     [("Yes", "AFC_TPU_ASSIST ACTION=LOADED", "primary"),
                      ("No, feed again", "AFC_TPU_ASSIST ACTION=FEED", "warning")],
                     [("Cancel", "AFC_TPU_ASSIST ACTION=CANCEL", "error")], gcmd)

    def _end_load(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Record the toolhead as loaded and put its hotend's temperature back.

        :param extruder: the toolhead that is on
        :param gcmd: the command that ended the load
        """
        AFCprompt(gcmd, self.logger).p_end()
        self._mark(extruder, True, gcmd)
        self._restore_temp()
        lane = extruder.tc_lane
        where = f" as {lane.map_to_string()}" if lane is not None else ""
        self.logger.info(f"TPU is loaded in {extruder.name}{where}")

    def _retract(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Back the TPU out of the extruder by `tool_stn_unload`, then list the steps that take it
        out of the tube.

        :param extruder: the toolhead that is on
        :param gcmd: the command that asked for the retract
        """
        if not self._start(extruder, False, gcmd):
            return
        distance = extruder.tool_stn_unload
        self.logger.info(f"Backing the TPU out {distance:g} mm at {self.unload_speed:g} mm/s")
        self._extrude(extruder, -distance, self.unload_speed)
        text = ("4. Press the unload button on the TPU feed assist module. It pulls the TPU back "
                "slowly. Rewind the spool by hand as it comes.\n"
                "5. Choose Done when the TPU is out.")
        self._prompt(f"TPU assist {extruder.name}: unload", text,
                     [("Done", "AFC_TPU_ASSIST ACTION=UNLOADED", "primary"),
                      ("Back out more", "AFC_TPU_ASSIST ACTION=RETRACT", "warning")],
                     [("Cancel", "AFC_TPU_ASSIST ACTION=CANCEL", "error")], gcmd)

    def _end_unload(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Record the toolhead as empty, put its hotend's temperature back and offer what is next.

        :param extruder: the toolhead that is on
        :param gcmd: the command that ended the unload
        """
        lane = extruder.tc_lane
        self._restore_temp()
        if (lane is not None
            and extruder.tool_start != "virtual"
            and lane.get_toolhead_pre_sensor_state()):
            AFCprompt(gcmd, self.logger).p_end()
            error_str = (f"{extruder.name}'s toolhead sensor still sees filament. Pull the TPU "
                         "out of the toolhead, then choose Unload again.")
            raise gcmd.error(error_str)
        self._mark(extruder, False, gcmd)
        self.logger.info(f"TPU is unloaded from {extruder.name}")
        self._menu(extruder, gcmd)

    def _cancel(self, extruder: AFCExtruder, gcmd: GCodeCommand) -> None:
        """
        Close the prompt and put the hotend's temperature back.

        :param extruder: the toolhead that is on
        :param gcmd: the command that canceled the load or unload
        """
        AFCprompt(gcmd, self.logger).p_end()
        self._restore_temp()
        self.logger.info("TPU assist canceled the load or unload")
