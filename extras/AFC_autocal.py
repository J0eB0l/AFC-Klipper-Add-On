# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# AFC AutoCal: per-spool pressure advance, keyed off a lane's spool_id and stored in the Spoolman
# extra field 'flow_k', so a K calibrated on one printer applies on every printer sharing that
# Spoolman.


from __future__ import annotations
import threading
import traceback
import chelper
from typing import Any, Callable, Dict, Optional, Set, Tuple, TYPE_CHECKING

from extras.AFC_RFID import SpoolmanClient, SpoolmanLookupError
from extras.AFC import State

if TYPE_CHECKING:
    from extras.AFC_utils import AFCGcmd
    from configfile import ConfigWrapper
    from gcode import GCodeCommand


class AFC_autocal:
    """
    Per-spool flow calibration (K): applies a spool's stored K on load and optionally
    auto-calibrates spools that have none, persisting the result to the spool's 'flow_k' Spoolman
    extra field.
    """

    def __init__(self, config: ConfigWrapper) -> None:
        """
        Sets up the autocal module: wires up the two toggles (apply_stored_k and auto_calibrate, or
        the ``enabled`` back-compat master that turns both on), registers the AFC/homing event
        handlers, and adds the two manual gcode commands.

        :param config: The Klipper config object for the [AFC_autocal] section
        """
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.afc: Any = self.printer.load_object(config, 'AFC')
        self.logger = self.afc.logger
        self._lane_flow_k: Dict[str, Tuple[Optional[int], float]] = {}
        self._k_fetch_inflight: Set[str] = set()
        self._staged_handled: Dict[str, int] = {}
        self._staged_pending: Set[str] = set()
        self._cal_pending: Set[str] = set()
        # Consumer mode only (no flow_calibrator).
        self._managed_extruders: Set[str] = set()
        self._wrapped_extruders: Set[str] = set()

        # 'enabled' is a back-compat master that defaults both on.
        master = config.getboolean('enabled', None)
        dflt = master if master is not None else False
        self.apply_stored_k = config.getboolean('apply_stored_k', dflt)
        self.auto_calibrate = config.getboolean('auto_calibrate', dflt)
        self.calibrate_gcode = config.get('calibrate_gcode', 'FLOW_CALIBRATE')
        # Suppress auto-calibration for this many seconds after klippy:ready so the startup prep
        # reconcile (which fires once prep_done flips) doesn't kick off a calibration.
        self._startup_cal_grace = config.getfloat('startup_cal_grace', 30.0)
        self._ready_time = 0.0

        self.printer.register_event_handler('klippy:ready', self._handle_ready)
        self.printer.register_event_handler('afc:prep', self._handle_prep)
        self.printer.register_event_handler('afc:tool_loaded', self._handle_tool_loaded)
        self.printer.register_event_handler('afc:spool_assigned', self._handle_spool_assigned)
        self.printer.register_event_handler('homing:home_rails_end', self._handle_home_rails_end)
        self.printer.register_event_handler('extruder:activate_extruder',
                                            self._handle_activate_extruder)

        self.gcode.register_command('AFC_APPLY_LANE_FLOW_K', self.cmd_APPLY_LANE_FLOW_K,
                                    desc=self.cmd_APPLY_LANE_FLOW_K_help)
        self.gcode.register_command('AFC_CALIBRATE_LANE_FLOW_K', self.cmd_CALIBRATE_LANE_FLOW_K,
                                    desc=self.cmd_CALIBRATE_LANE_FLOW_K_help)

    def _handle_ready(self) -> None:
        """
        Runs once Klipper is ready.
        """
        self._ready_time = self.reactor.monotonic()
        # Consumer mode only.
        if (self.apply_stored_k
            and self._flow_calibrator() is None):
            self._wrap_pa_handlers()

    def _handle_prep(self, gcmd: AFCGcmd) -> None:
        """
        Apply the stored K of each lane still in a toolhead from before the restart, since no load
        announces it. PREP has given the lanes their spools back by now. Consumer mode only.

        :param gcmd: the PREP command, unused
        """
        if self._flow_calibrator() is not None:
            return
        for extruder in self.afc.tools.values():
            self._handle_tool_loaded(self.afc.lanes.get(extruder.lane_loaded))

    def _spoolman(self) -> Optional[SpoolmanClient]:
        """
        Build a SpoolmanClient from the AFC moonraker handle.

        :return Optional[SpoolmanClient]: the client, or None if unavailable
        """
        if (self.afc.moonraker is None
            or self.afc.spoolman is None):
            return None
        return SpoolmanClient(self.afc.moonraker)

    def _flow_calibrator(self) -> Optional[Any]:
        """
        Return the flow_calibrator object, or None on a consumer printer.

        :return Optional[Any]: the flow_calibrator, or None
        """
        return self.printer.lookup_object('flow_calibrator', None)

    def _can_calibrate(self) -> bool:
        """
        True only where auto-calibration is both enabled and possible (U1).

        :return bool: True if auto_calibrate is on and a flow_calibrator exists
        """
        return (self.auto_calibrate
                and self._flow_calibrator() is not None)

    def _apply_gate_ok(self, lane: Any) -> bool:
        """
        Whether it's safe to apply K to this lane right now.

        :param lane: The lane object to check
        :return bool: True if K may be applied for this lane now
        """
        if self._flow_calibrator() is None:
            return True
        return self._lane_on_active_toolhead(lane)

    @staticmethod
    def _norm_spool_id(sid: Any) -> Optional[int]:
        """
        Normalize a raw spool id to an int, or None when it's empty/invalid.

        :param sid: The raw spool id value to normalize
        :return Optional[int]: the id as an int, or None
        """
        if sid in (None, "", 0, "0"):
            return None
        try:
            return int(sid)
        except (ValueError, TypeError):
            return None

    @staticmethod
    def _extruder_name(lane: Optional[Any]) -> str:
        """
        Klipper name of the extruder a lane feeds. It differs from the AFC_extruder section's name
        when `extruder_name` renames it.

        :param lane: The lane object, or None
        :return str: the name, "extruder" without a lane
        """
        return lane.extruder_obj.th_extruder_name if lane is not None else "extruder"

    def _set_lane_k(self, lane: Any, k: float) -> None:
        """
        Cache a lane's K keyed to its current spool id.

        :param lane: The lane object to cache K for
        :param k: The flow K value to store
        """
        self._lane_flow_k[lane.name] = (self._norm_spool_id(lane.spool_id), k)

    def forget_lane_k(self, lane_name: str) -> None:
        """
        Drop a lane's cached K, for a filament change that leaves the lane's spool id as it was.

        :param lane_name: The name of the lane
        """
        self._lane_flow_k.pop(lane_name, None)

    def _get_lane_k(self, lane: Any) -> Optional[float]:
        """
        Return a lane's cached K, dropping it if the spool has since changed.

        :param lane: The lane object to look up
        :return Optional[float]: the cached K, or None
        """
        entry = self._lane_flow_k.get(lane.name)
        if entry is None:
            return None
        stored, k = entry
        if stored != self._norm_spool_id(lane.spool_id):
            del self._lane_flow_k[lane.name]
            return None
        return k

    def get_status(self, eventtime: Optional[float] = None) -> Dict[str, Any]:
        """
        Report each lane's cached K, so a slicer can show the K of a lane with no Spoolman spool.

        :param eventtime: The Klipper event time (unused)
        :return Dict[str, Any]: {"lane_k": {lane name: K}}
        """
        lane_k: Dict[str, float] = {}
        for name, (stored, k) in self._lane_flow_k.items():
            lane = self.afc.lanes.get(name)
            if (lane is not None
                and stored == self._norm_spool_id(lane.spool_id)):
                lane_k[name] = k
        return {"lane_k": lane_k}

    @staticmethod
    def _read_k(client: SpoolmanClient, sid: int) -> Tuple[Optional[float], bool]:
        """
        Read a spool's stored K. It waits for Spoolman, so a thread or a command calls it.

        :param client: The Spoolman client
        :param sid: The normalized spool id
        :return Tuple[Optional[float], bool]: the K, None without one, and whether Spoolman answered
        """
        try:
            return client.read_flow_k(sid), True
        except SpoolmanLookupError:
            return None, False

    def _write_k_to_spoolman(self, lane: Any, k: float) -> None:
        """
        Persist a lane's K to its Spoolman spool.

        :param lane: The lane object whose spool to write
        :param k: The flow K value to persist
        """
        sid = self._norm_spool_id(lane.spool_id)
        if sid is None:
            return
        client = self._spoolman()
        if client is not None:
            client.write_flow_k(sid, k)

    def _apply_lane_k(self, lane_name: str) -> Optional[str]:
        """
        Apply a lane's cached K, dispatching on the printer mode.

        :param lane_name: The name of the lane whose K to apply
        :return Optional[str]: a status message, or None if nothing was applied
        """
        entry = self._lane_flow_k.get(lane_name)
        if entry is None:
            return None
        _, k = entry
        return self._put_k(lane_name, k)

    def _put_k(self, lane_name: str, k: float, what: str = "K") -> Optional[str]:
        """
        Set K for a lane, dispatching on the printer mode.

        :param lane_name: The name of the lane the K is for
        :param k: The flow K value to set
        :param what: What the K is, for the log ("K" or "default K")
        :return Optional[str]: a status message, or None if nothing was applied
        """
        flow_cal = self._flow_calibrator()
        if flow_cal is None:
            return self._apply_k_stepper(lane_name, k, what)
        ext = self.printer.lookup_object('toolhead').get_extruder()
        ext_name = ext.get_name()
        flow_cal._set_pressure_advance(ext, k)
        flow_cal._current_k[ext_name] = k
        msg = f"AFC autocal: applied {what}={k:.6f} for {lane_name} on {ext_name}"
        self.logger.debug(msg)
        return msg

    def _default_k(self, lane: Any) -> Optional[float]:
        """
        The K for a lane with none stored.

        :param lane: The lane object to find a default K for
        :return Optional[float]: the K, or None when there is none to find
        """
        if self._flow_calibrator() is None:
            printer_ext = self.printer.lookup_object(self._extruder_name(lane), None)
            estepper = getattr(printer_ext, 'extruder_stepper', None)
            k = getattr(estepper, 'config_pa', None)
            return float(k) if isinstance(k, (int, float)) else None
        params = self.printer.lookup_object('filament_parameters', None)
        ext = self.printer.lookup_object('toolhead').get_extruder()
        if params is None:
            return None
        k = params.get_flow_k(
            lane.spool_vendor or "Generic",
            lane.material or self.afc.default_material_type or "NONE",
            lane.sub_type or "NONE",
            ext.nozzle_diameter,
            getattr(ext, 'nozzle_volume_type', 'standard'))
        return float(k) if isinstance(k, (int, float)) else None

    def _apply_default_k(self, lane: Any) -> Optional[str]:
        """
        Set the default K for a lane with no stored K, so it doesn't print with the K of the lane
        before it on that toolhead. The slicer's pressure advance counts for it again.

        :param lane: The lane object that was just loaded
        :return Optional[str]: a status message, or None if nothing was applied
        """
        if (not self.apply_stored_k
            or not self._apply_gate_ok(lane)):
            return None
        self._managed_extruders.discard(self._extruder_name(lane))
        try:
            k = self._default_k(lane)
        except Exception as e:
            self.logger.warning(f"AFC autocal: no default K for {lane.name}: {e}")
            self.logger.debug(f"AFC autocal: the default K of {lane.name}",
                              traceback=traceback.format_exc())
            return None
        if k is None:
            return None
        return self._put_k(lane.name, k, "default K")

    def _apply_k_stepper(self, lane_name: str, k: float, what: str = "K") -> Optional[str]:
        """
        Consumer-mode apply: set pressure advance on the lane's extruder stepper.

        :param lane_name: The name of the lane whose K to apply
        :param k: The flow K value to apply
        :param what: What the K is ("K" for a stored one, or "default K")
        :return Optional[str]: a status message, or None if nothing was applied
        """
        ext_name = self._extruder_name(self.afc.lanes.get(lane_name))
        printer_ext = self.printer.lookup_object(ext_name, None)
        if printer_ext is None:
            self.logger.warning(f"AFC autocal: extruder {ext_name} not found")
            return None
        estepper = getattr(printer_ext, 'extruder_stepper', None)
        if estepper is None:
            self.logger.warning(f"AFC autocal: extruder {ext_name} has no extruder_stepper")
            return None
        smooth_time = getattr(estepper, 'config_smooth_time', estepper.pressure_advance_smooth_time)
        estepper._set_pressure_advance(k, smooth_time)
        # Only a stored K beats the slicer's pressure advance.
        if what == "K":
            self._managed_extruders.add(ext_name)
        msg = f"AFC autocal: applied {what}={k:.6f} for {lane_name} on {ext_name}"
        self.logger.debug(msg)
        return msg

    def _wrap_pa_handlers(self) -> None:
        """
        Wrap each per-extruder SET_PRESSURE_ADVANCE handler (consumer mode).
        """
        mux = self.gcode.mux_commands.get("SET_PRESSURE_ADVANCE")
        if mux is None:
            return
        _key, values = mux
        for ext_name, orig_func in list(values.items()):
            if ext_name in self._wrapped_extruders:
                continue
            values[ext_name] = self._make_pa_wrapper(orig_func, ext_name)
            self._wrapped_extruders.add(ext_name)

    def _make_pa_wrapper(self, original: Callable, name: str) -> Callable:
        """
        Build a SET_PRESSURE_ADVANCE wrapper that blocks slicer PA while printing.

        :param original: The original mux handler for this extruder
        :param name: The extruder name this handler serves, None for the default handler that acts
        on the active extruder
        :return Callable: the wrapping handler
        """
        def wrapper(gcmd: GCodeCommand) -> None:
            """
            Ignore slicer PA for a managed extruder while printing, else run the original.

            :param gcmd: the gcode command
            """
            target = name if name is not None else self._active_extruder_name()
            if (target in self._managed_extruders
                and self.afc.function.is_printing()):
                self.logger.debug(f"AFC autocal: slicer PA change ignored for {target} "
                                  f"(flow K managed)")
                gcmd.respond_info("AFC flow K active, slicer pressure advance ignored")
                return
            original(gcmd)
        return wrapper

    def _calibrate(self, cur_lane: Any, gcmd: AFCGcmd,
                   runner: Optional[Callable] = None) -> Optional[float]:
        """
        Run the calibration command, then store/apply/persist the new K.

        :param cur_lane: The lane to calibrate
        :param gcmd: The gcode command the calibration runs through and answers on
        :param runner: Callable used to run ``calibrate_gcode``
        :return Optional[float]: the measured K, or None if none produced
        """
        flow_cal = self._flow_calibrator()
        if flow_cal is None:
            msg = "AFC_autocal: flow_calibrator not found"
            if isinstance(gcmd, str):
                self.logger.warning(msg)
            else:
                gcmd.respond_info(msg)
            return None
        # flow_calibrator keys _current_k by the Klipper extruder name.
        ext_name = self._extruder_name(cur_lane)
        k_before = flow_cal._current_k.get(ext_name)
        run = runner if runner is not None else (lambda s: self.afc.run_script(s, gcmd))
        run(self.calibrate_gcode)
        k_after = flow_cal._current_k.get(ext_name)
        if (k_after is None
            or k_after == k_before):
            self.logger.info(f"{cur_lane.name}: flow calibration gave no new K")
            return None
        self._set_lane_k(cur_lane, k_after)
        self._apply_lane_k(cur_lane.name)
        self._write_k_to_spoolman(cur_lane, k_after)
        self.logger.info(f"{cur_lane.name}: flow K {k_after:.4f} stored")
        return k_after

    def _log_error(self, what: str, error: Exception) -> None:
        """
        Log an error in an event or a callback, where it would stop Klipper, and its traceback.

        :param what: The step it happened in
        :param error: The exception being handled
        """
        self.logger.warning(f"AFC_autocal: {what} error: {error}")
        self.logger.debug(f"AFC_autocal: {what}", traceback=traceback.format_exc())

    def _handle_tool_loaded(self, cur_lane: Any) -> None:
        """
        Fired whenever a lane's tool is loaded.

        :param cur_lane: The lane object that was just loaded
        """
        if cur_lane is None:
            return
        if (not self.apply_stored_k
            and not self._can_calibrate()):
            return
        # The gcode mutex is held mid-toolchange, so defer to the reactor where _do_tool_loaded can
        # use run_script once the load releases it.
        self.reactor.register_callback(
            lambda et, lane=cur_lane: self._do_tool_loaded(lane, "callback"))

    def _do_tool_loaded(self, cur_lane: Any,
                        gcmd: AFCGcmd) -> None:
        """
        Deferred body of the tool-loaded handler.

        :param cur_lane: The lane object that was just loaded
        :param gcmd: command context a calibration runs through
        """
        try:
            # A cached K needs no I/O, so apply it now subject to the mode's apply gate.
            if self._get_lane_k(cur_lane) is not None:
                if (self.apply_stored_k
                    and self._apply_gate_ok(cur_lane)):
                    self._apply_lane_k(cur_lane.name)
                return
            # Uncached: the Spoolman read is blocking HTTP, so run it off the reactor to avoid
            # "Timer too close".
            self._fetch_k_async(cur_lane, gcmd)
        except Exception as e:
            self._log_error("tool_loaded", e)

    def _handle_spool_assigned(self, cur_lane: Any) -> None:
        """
        Fired when a spool is assigned to a lane.

        :param cur_lane: The lane the spool was assigned to
        """
        if not self._can_calibrate():
            return
        # set_spoolID may run with the gcode mutex held, defer to the reactor.
        self.reactor.register_callback(lambda et, lane=cur_lane: self._do_spool_assigned(lane))

    def _do_spool_assigned(self, cur_lane: Any, attempts: int = 0) -> None:
        """
        Auto-load a staged, uncalibrated lane so tool_loaded calibrates it.

        :param cur_lane: The lane the spool was assigned to
        :param attempts: Retry counter for the bounded idle-wait chain
        """
        try:
            name = cur_lane.name
            sid = self._norm_spool_id(cur_lane.spool_id)
            if sid is None:
                self._staged_handled.pop(name, None)
                self._staged_pending.discard(name)
                return
            if (cur_lane.tool_loaded
                or not cur_lane.load_state):
                self._staged_pending.discard(name)
                return
            if self._staged_handled.get(name) == sid:
                return
            if (attempts == 0
                and name in self._staged_pending):
                return
            # Don't auto-load spools already staged at boot.
            now = self.reactor.monotonic()
            if now - self._ready_time < self._startup_cal_grace:
                self._staged_pending.discard(name)
                return
            # The assignment often fires mid staging-load, so wait (bounded) for idle and for any
            # extruder load in flight, which becomes tool_loaded itself.
            if (not self._safe_to_calibrate()
                or self._extruder_load_in_flight(cur_lane)):
                if attempts < 30:
                    self._staged_pending.add(name)
                    self.reactor.register_callback(
                        lambda et, ln=cur_lane, a=attempts + 1:
                            self._do_spool_assigned(ln, a), now + 1.0)
                else:
                    self._staged_pending.discard(name)
                return
            self._staged_pending.discard(name)
            self._staged_handled[name] = sid
            # The K read is a blocking HTTP call, so do it off the reactor.
            self._check_staged_k_async(name, sid)
        except Exception as e:
            self._log_error("spool_assigned", e)

    def _read_k_async(self, client: SpoolmanClient, sid: int, thread_name: str,
                      done: Callable[[Optional[float], bool], None]) -> None:
        """
        Read a spool's stored K in a worker thread, since the read waits for Spoolman.

        :param client: The Spoolman client
        :param sid: The normalized spool id
        :param thread_name: The name the thread gets
        :param done: Runs on the reactor with the K, None without one, and whether Spoolman answered
        """
        def worker() -> None:
            """
            Read the K, then hand it to the reactor.
            """
            try:
                name = threading.current_thread().name
                chelper.get_ffi()[1].set_thread_name(name.encode("utf-8"))
            except Exception:
                pass
            k, read_ok = self._read_k(client, sid)
            self.reactor.register_async_callback(lambda et: done(k, read_ok))

        threading.Thread(target=worker, name=thread_name, daemon=True).start()

    def _check_staged_k_async(self, lane_name: str, sid: int) -> None:
        """
        Read a staged lane's K off-thread, then decide on the reactor.

        :param lane_name: The name of the staged lane
        :param sid: The normalized spool id being checked
        """
        client = self._spoolman()
        # The load homes and moves, so it has to hold the gcode mutex: a command sent meanwhile would
        # otherwise home alongside it, which shuts Klipper down.
        if client is None:
            self._staged_k_ready(lane_name, sid, None, False, "force_acquire")
            return
        self._read_k_async(client, sid, "afc_autocal_stg",
                           lambda k, read_ok: self._staged_k_ready(lane_name, sid, k, read_ok,
                                                                   "force_acquire"))

    def _staged_k_ready(self, lane_name: str, sid: int, k: Optional[float], read_ok: bool,
                        gcmd: AFCGcmd) -> None:
        """
        Runs on the reactor with the staged spool's K.

        :param lane_name: The name of the staged lane
        :param sid: The normalized spool id the read was for
        :param k: The K read from Spoolman, or None
        :param read_ok: Whether Spoolman answered
        :param gcmd: command context the auto-load runs through
        """
        try:
            lane = self.afc.lanes.get(lane_name)
            if (lane is None
                or self._norm_spool_id(lane.spool_id) != sid
                or lane.tool_loaded):
                return
            if k is not None:
                self._set_lane_k(lane, k)
                self.logger.debug(f"AFC autocal: {lane_name} spool {sid} already has "
                                  f"K={k:.6f}, not auto-loading")
                return
            if not read_ok:
                self.logger.debug(f"AFC autocal: {lane_name} spool {sid} K unknown (Spoolman "
                                  f"read failed), not auto-loading")
                return
            if not self._safe_to_calibrate():
                return
            self.logger.info(f"{lane_name}: no flow K for this spool, loading it to measure one")
            self.afc.run_script(f"CHANGE_TOOL LANE={lane_name}", gcmd)
        except Exception as e:
            self._log_error("staged load", e)

    def _fetch_k_async(self, cur_lane: Any, gcmd: AFCGcmd) -> None:
        """
        Read this lane's K from Spoolman in a worker thread, then hand the result to the reactor.

        :param cur_lane: The lane whose K to fetch
        :param gcmd: command context a calibration started here runs through
        """
        lane_name = cur_lane.name
        if lane_name in self._k_fetch_inflight:
            return
        # The default comes first, so an answer that names no K takes nothing back that the slicer
        # set while Spoolman was asked.
        self._apply_default_k(cur_lane)
        sid = self._norm_spool_id(cur_lane.spool_id)
        client = (self._spoolman()
                  if sid is not None
                  and self.apply_stored_k
                  else None)
        if client is None:
            # Nothing to read. The calibration waits for idle and skips during a print.
            if self._can_calibrate():
                self._calibrate_when_loaded(cur_lane, gcmd)
            return
        self._k_fetch_inflight.add(lane_name)
        self._read_k_async(client, sid, "afc_autocal_k",
                           lambda k, read_ok: self._k_applied(lane_name, sid, k, read_ok,
                                                              "callback"))

    def _k_applied(self, lane_name: str, sid: int, k: Optional[float], read_ok: bool,
                   gcmd: AFCGcmd) -> None:
        """
        Runs on the reactor with the K read off-thread.

        :param lane_name: The name of the lane the read was for
        :param sid: The normalized spool id the read was for
        :param k: The K read from Spoolman, or None
        :param read_ok: Whether Spoolman answered
        :param gcmd: command context a calibration started here runs through
        """
        self._k_fetch_inflight.discard(lane_name)
        try:
            lane = self.afc.lanes.get(lane_name)
            if (lane is None
                or self._norm_spool_id(lane.spool_id) != sid):
                return
            if k is not None:
                self._set_lane_k(lane, k)
                # Cache it regardless, but only apply it while the lane's tool may take it.
                if (self.apply_stored_k
                    and self._apply_gate_ok(lane)):
                    self._apply_lane_k(lane_name)
                return
            if not read_ok:
                # The spool may have a K, which a calibration would replace.
                self.logger.debug(f"AFC autocal: {lane_name} spool {sid} K unknown (Spoolman "
                                  f"read failed), so the default K stays")
                return
            # No stored K, so the default K stays. A calibration, which stores and applies one, is
            # gated to prep-done, idle and past the startup grace.
            if self._can_calibrate():
                self._calibrate_when_loaded(lane, gcmd)
        except Exception as e:
            self._log_error("K apply", e)

    def _extruder_load_in_flight(self, lane: Any) -> bool:
        """
        True while the lane's extruder is mid async-load.

        :param lane: The lane whose extruder to check
        :return bool: True if an extruder load is in flight
        """
        return lane.extruder_obj.load_active

    def _calibrate_when_loaded(self, lane: Any, gcmd: AFCGcmd,
                               attempts: int = 0) -> None:
        """
        Run the flow calibration once the printer settles to idle after the load.

        :param lane: The lane to calibrate
        :param gcmd: command context the calibration runs through
        :param attempts: Retry counter for the bounded idle-wait chain
        """
        name = lane.name
        if attempts == 0:
            if name in self._cal_pending:
                return
            self._cal_pending.add(name)
        try:
            if self.afc.function.is_printing():
                self.logger.debug(f"AFC autocal: {name} calibration skipped, printing")
                self._cal_pending.discard(name)
                return
            reason = self._cal_block_reason()
            if (reason == "prep not done"
                or (reason is not None
                    and reason.startswith("within startup"))):
                self.logger.debug(f"AFC autocal: {name} calibration skipped, {reason}")
                self._cal_pending.discard(name)
                return
            # Wait (bounded, about 4 min) for the tool change or extruder load to settle.
            if (reason is not None
                or self._extruder_load_in_flight(lane)):
                if attempts < 240:
                    self.reactor.register_callback(
                        lambda et, ln=lane, a=attempts + 1:
                            self._calibrate_when_loaded(ln, "callback", a),
                        self.reactor.monotonic() + 1.0)
                else:
                    self.logger.debug(f"AFC autocal: {name} calibration gave up waiting to "
                                      f"settle ({reason or 'load in flight'})")
                    self._cal_pending.discard(name)
                return
            self._cal_pending.discard(name)
            if not lane.tool_loaded:
                return
            # A command this waited out may have measured the lane itself.
            if self._get_lane_k(lane) is not None:
                self.logger.debug(f"AFC autocal: {name} calibration skipped, it has a K now")
                return
            # FLOW_CALIBRATE only measures the active toolhead extruder, so only calibrate when this
            # lane's tool is the one mounted.
            if not self._lane_on_active_toolhead(lane):
                self.logger.debug(f"AFC autocal: {name} calibration skipped, its tool is not "
                                  f"on the toolhead (active extruder="
                                  f"{self._active_extruder_name()}); pick up/load this lane's "
                                  f"tool to calibrate it")
                return
            self.logger.info(f"{name}: measuring flow K")
            self._calibrate_alone(lane, gcmd)
        except Exception as e:
            self._cal_pending.discard(name)
            self._log_error("deferred calibrate", e)

    def _calibrate_alone(self, lane: Any, gcmd: AFCGcmd) -> Optional[float]:
        """
        Calibrate with the gcode mutex held, so a command sent meanwhile waits for the calibration
        to end and cannot take its filament or its heat.

        :param lane: The lane to calibrate
        :param gcmd: command context the calibration runs through
        :return Optional[float]: the measured K, or None if none produced
        """
        if gcmd != "callback":
            # A command holds the mutex for whatever runs within it.
            return self._calibrate(lane, gcmd)
        with self.gcode.get_mutex():
            # The mutex is held right here, so the calibration borrows it.
            return self._calibrate(lane, "sub_command")

    def _active_extruder_name(self) -> str:
        """
        Klipper name of the toolhead's active extruder.

        :return str: the name
        """
        return self.printer.lookup_object('toolhead').get_extruder().get_name()

    def _lane_on_active_toolhead(self, lane: Any) -> bool:
        """
        True when this lane's extruder is the one currently mounted.

        :param lane: The lane whose extruder to check
        :return bool: True if the lane's tool is on the toolhead
        """
        return self._active_extruder_name() == self._extruder_name(lane)

    def _safe_to_calibrate(self) -> bool:
        """
        True when there's no reason blocking a calibration right now.

        :return bool: True if safe to calibrate
        """
        return self._cal_block_reason() is None

    def _cal_block_reason(self) -> Optional[str]:
        """
        None when it's safe to calibrate, else a short reason string.

        :return Optional[str]: the blocking reason, or None
        """
        if not self.afc.prep_done:
            return "prep not done"
        if self.reactor.monotonic() - self._ready_time < self._startup_cal_grace:
            return "within startup grace"
        if self.afc.current_state != State.IDLE:
            return f"state={self.afc.current_state} (not idle)"
        # AFC reads idle between the steps of a command that loads a lane and then goes on.
        if self._command_running():
            return "a command is running"
        return None

    def _command_running(self) -> bool:
        """
        Whether a gcode command is executing (the gcode mutex is held).

        :return bool: True while a command runs
        """
        return self.gcode.get_mutex().test()

    def _reapply_current_k(self) -> None:
        """
        Re-apply the current lane's cached K on the active toolhead.
        """
        if (not self.apply_stored_k
            or not self.afc.prep_done
            or self.afc.current_state != State.IDLE):
            return
        cur_lane = self.afc.function.get_current_lane_obj()
        if cur_lane is None:
            return
        # Only the cached K: no Spoolman read on this event path.
        if self._get_lane_k(cur_lane) is not None:
            self._apply_lane_k(cur_lane.name)

    def _handle_home_rails_end(self, homing_state: Any, rails: Any) -> None:
        """
        Re-applies the current lane's stored K after homing finishes, since a home can reset
        pressure advance on the toolhead.

        :param homing_state: The homing state object from the event
        :param rails: The rails that were just homed
        """
        try:
            self._reapply_current_k()
        except Exception as e:
            self._log_error("home reapply", e)

    def _handle_activate_extruder(self) -> None:
        """
        Re-applies the current lane's stored K whenever an extruder is activated, so an off-shuttle
        lane's cached K is restored once its tool is mounted.
        """
        try:
            self._reapply_current_k()
        except Exception as e:
            self._log_error("activate reapply", e)

    cmd_APPLY_LANE_FLOW_K_help = "Apply stored flow K for the current lane"
    def cmd_APPLY_LANE_FLOW_K(self, gcmd: GCodeCommand) -> None:
        """
        Apply the stored flow K for the current lane, pulling it from the cache or Spoolman first.

        Usage
        -------
        `AFC_APPLY_LANE_FLOW_K`

        Example
        -------
        ```
        AFC_APPLY_LANE_FLOW_K
        ```
        """
        cur_lane = self.afc.function.get_current_lane_obj()
        if cur_lane is None:
            gcmd.respond_info("AFC_autocal: no current lane")
            return
        # U1 mode applies to the active extruder, so refuse when this lane's tool is docked.
        if not self._apply_gate_ok(cur_lane):
            gcmd.respond_info(f"AFC_autocal: {cur_lane.name}'s tool is not on the toolhead, "
                              f"pick up/load its tool first")
            return
        if self._get_lane_k(cur_lane) is None:
            sid = self._norm_spool_id(cur_lane.spool_id)
            client = self._spoolman() if sid is not None else None
            k, read_ok = self._read_k(client, sid) if client is not None else (None, True)
            if k is None:
                gcmd.respond_info(f"AFC_autocal: no stored K for {cur_lane.name}" if read_ok
                                  else f"AFC_autocal: Spoolman did not send spool {sid}, so the "
                                       f"K of {cur_lane.name} is not known")
                return
            self._set_lane_k(cur_lane, k)
        msg = self._apply_lane_k(cur_lane.name)
        if msg is None:
            # The K is cached, so a None here means the lane's extruder could not take it (missing,
            # or no stepper).
            gcmd.respond_info(f"AFC_autocal: K for {cur_lane.name} was not applied, see the log")
            return
        gcmd.respond_info(msg)

    cmd_CALIBRATE_LANE_FLOW_K_help = "Run flow calibration on the current lane and store K"
    def cmd_CALIBRATE_LANE_FLOW_K(self, gcmd: GCodeCommand) -> None:
        """
        Run a flow calibration on the current lane and store the resulting K on its Spoolman spool.

        Usage
        -------
        `AFC_CALIBRATE_LANE_FLOW_K`

        Example
        -------
        ```
        AFC_CALIBRATE_LANE_FLOW_K
        ```
        """
        cur_lane = self.afc.function.get_current_lane_obj()
        if cur_lane is None:
            gcmd.respond_info("AFC_autocal: no current lane")
            return
        k = self._calibrate(cur_lane, gcmd)
        if k is not None:
            gcmd.respond_info(f"AFC_autocal: stored K={k:.6f} for {cur_lane.name}")
        else:
            gcmd.respond_info("AFC_autocal: calibration produced no new K")


def load_config(config: ConfigWrapper) -> AFC_autocal:
    """
    Klipper entry point that builds the AFC_autocal module from its config section.

    :param config: The Klipper config object for the [AFC_autocal] section
    :return AFC_autocal: The configured module instance
    """
    return AFC_autocal(config)
