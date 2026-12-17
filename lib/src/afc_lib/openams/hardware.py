# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# This file include code inspired/modified from OpenAms Project.
# https://github.com/OpenAMSOrg/klipper_openams
# Originally authored by JR Lomas(aka KnightRadiant) and licensed under the MIT license
# Full license text available at: https://mit-license.org/

# This code was updated and contributed by lindnjoe(aka J0eB0l)

"""
Per-unit service over the [oams] hardware controller.
"""

from __future__ import annotations

import threading
from typing import Any, Callable, Dict, Optional, Tuple, TYPE_CHECKING

from afc_lib.openams.events import AMSEventBus
from afc_lib.openams.lanes import LaneRegistry

if TYPE_CHECKING:
    from afc_lib.utils import AFC_logger
    from extras.AFC_OAMS import AFC_OAMS
    from klippy import Printer
    from reactor import SelectReactor as Reactor


class AMSHardwareService:
    """
    Per-(printer, unit) façade over the [oams] hardware controller.

    Resolves and caches the `[AFC_OAMS <name>]` controller, caches the latest
    status and per-lane snapshots, and publishes spool change events on the
    shared `AMSEventBus`. One instance exists per (printer, unit name) pair.
    Sensor polling itself lives on `afcOpenAMS._poll_oams_sensors`.
    """
    _instances: Dict[Tuple[int, str], AMSHardwareService] = {}

    def __init__(self, printer: Printer, name: str, logger: Optional[AFC_logger] = None) -> None:
        """
        Initialize service state, lookup the AFC logger, and wire shared singletons.

        :param printer: Klipper printer object.
        :param name: OpenAMS unit name (matches the `[AFC_OAMS <name>]` section).
        :param logger: optional logger; falls back to the AFC object's logger.
        """
        self.printer: Printer = printer
        self.name = name
        self.logger: AFC_logger
        if logger is not None:
            self.logger = logger
        else:
            self.logger = printer.lookup_object("AFC").logger
        self._controller: Optional[AFC_OAMS] = None
        self._lock = threading.RLock()
        self._status: Dict[str, Any] = {}
        self._lane_snapshots: Dict[str, dict] = {}
        self._status_callbacks: list[Callable] = []
        self.registry = LaneRegistry.for_printer(printer, logger=self.logger)
        self.event_bus = AMSEventBus.get_instance(logger=self.logger)
        self._reactor: Optional[Reactor] = None

    @classmethod
    def for_printer(
        cls, printer: Printer, name: str = "default", logger: Optional[AFC_logger] = None
    ) -> AMSHardwareService:
        """
        Return the cached service for a (printer, name) pair, creating it if needed.

        :param printer: Klipper printer object.
        :param name: OpenAMS unit name.
        :param logger: optional logger attached/updated on the instance.
        :return AMSHardwareService: the per-(printer, name) service singleton.
        """
        key = (id(printer), name)
        try:
            service = cls._instances[key]
        except KeyError:
            service = cls(printer, name, logger)
            cls._instances[key] = service
        else:
            if logger is not None:
                service.logger = logger
        return service

    def attach_controller(self, controller: Optional[AFC_OAMS]) -> None:
        """
        Bind an [oams] controller and seed the status cache from it.

        :param controller: the resolved `[oams]` controller object, or None.
        """
        with self._lock:
            self._controller = controller
        if controller is not None:
            try:
                status = controller.get_status(self._monotonic())
            except Exception:
                status = None
            if status:
                self._update_status(status)

    def resolve_controller(self) -> Optional[AFC_OAMS]:
        """
        Return the [oams] controller, looking it up and caching it if needed.

        :return object: the `[AFC_OAMS <name>]` controller object, or None if not found.
        """
        with self._lock:
            controller = self._controller
        if controller is not None:
            return controller
        lookup_name = f"AFC_OAMS {self.name}"
        try:
            controller = self.printer.lookup_object(lookup_name, None)
        except Exception:
            controller = None
        if controller is not None:
            self.attach_controller(controller)
        return controller

    def _monotonic(self) -> float:
        """
        Return the reactor monotonic time, caching the reactor on first use.

        :return float: current reactor monotonic timestamp.
        """
        if self._reactor is None:
            self._reactor = self.printer.get_reactor()
        return self._reactor.monotonic()

    def poll_status(self) -> Optional[Dict[str, Any]]:
        """
        Read the controller status (falling back to attribute reads) and cache it.

        :return dict: the latest status mapping, or None if no controller.
        """
        controller = self.resolve_controller()
        if controller is None:
            return None
        eventtime = self._monotonic()
        try:
            status = controller.get_status(eventtime)
        except Exception:
            status = {
                "current_spool": getattr(controller, "current_spool", None),
                "f1s_hes_value": list(getattr(controller, "f1s_hes_value", []) or []),
                "hub_hes_value": list(getattr(controller, "hub_hes_value", []) or []),
                "fps_value": getattr(controller, "fps_value", 0.0),
            }
            encoder = getattr(controller, "encoder_clicks", None)
            if encoder is not None:
                status["encoder_clicks"] = encoder
        self._update_status(status)
        return status

    def _update_status(self, status: Dict[str, Any]) -> None:
        """
        Replace the cached status snapshot under lock.

        :param status: status mapping to copy into the cache.
        """
        with self._lock:
            self._status = dict(status)

    def update_lane_snapshot(self, unit_name: str, lane_name: str, lane_state: bool,
                             hub_state: Optional[bool], eventtime: float, *,
                             spool_index: Optional[int] = None,
                             tool_state: Optional[bool] = None,
                             emit_spool_event: bool = True) -> None:
        """
        Update the cached snapshot for a lane and emit spool load/unload events.
        On a lane_state transition (with a known spool index) a
        `spool_loaded`/`spool_unloaded` event is published unless suppressed.

        :param unit_name: owning OpenAMS unit name.
        :param lane_name: AFC lane name.
        :param lane_state: truthy if filament is present in the lane.
        :param hub_state: hub occupancy (None leaves it unset).
        :param eventtime: timestamp recorded with the snapshot.
        :param spool_index: optional spool index; negatives are ignored.
        :param tool_state: optional tool-loaded flag to record.
        :param emit_spool_event: set False to skip publishing spool events.
        """
        key = f"{unit_name}:{lane_name}"
        normalized_index = None
        if spool_index is not None:
            try:
                normalized_index = int(spool_index)
            except (TypeError, ValueError):
                pass
            else:
                if normalized_index < 0:
                    normalized_index = None
        with self._lock:
            old_snapshot = self._lane_snapshots.get(key, {})
            self._lane_snapshots[key] = {
                "unit": unit_name, "lane": lane_name,
                "lane_state": bool(lane_state),
                "hub_state": None if hub_state is None else bool(hub_state),
                "timestamp": eventtime,
            }
            if normalized_index is not None:
                self._lane_snapshots[key]["spool_index"] = normalized_index
            elif "spool_index" in old_snapshot:
                self._lane_snapshots[key]["spool_index"] = old_snapshot["spool_index"]
            if tool_state is not None:
                self._lane_snapshots[key]["tool_state"] = bool(tool_state)
        event_spool_index = (normalized_index if normalized_index is not None
                             else old_snapshot.get("spool_index"))
        old_lane_state = old_snapshot.get("lane_state")
        new_lane_state = bool(lane_state)
        if (emit_spool_event
            and old_lane_state is not None
            and old_lane_state != new_lane_state
            and event_spool_index is not None):
            event_type = "spool_loaded" if new_lane_state else "spool_unloaded"
            self.event_bus.publish(event_type, unit_name=unit_name,
                                  lane_name=lane_name, spool_index=event_spool_index,
                                  eventtime=eventtime)

    def resolve_lane_for_spool(self, unit_name: str, spool_index: int) -> Optional[str]:
        """
        Resolve a lane name for a (unit, spool) pair via the registry.

        :param unit_name: owning OpenAMS unit name.
        :param spool_index: spool index (coerced to int).
        :return str: lane name or None.
        """
        if spool_index is None:
            return None
        try:
            normalized = int(spool_index)
        except (TypeError, ValueError):
            return None
        return self.registry.resolve_lane_name(unit_name, normalized)

    def resolve_lane_for_spool_with_afc(
        self, unit_name: str, spool_index: int
    ) -> Optional[str]:
        """
        Resolve a lane name for a spool, falling back to scanning AFC units.

        :param unit_name: owning OpenAMS unit name.
        :param spool_index: spool index.
        :return str: lane name or None.
        """
        lane_name = self.resolve_lane_for_spool(unit_name, spool_index)
        if lane_name is not None:
            return lane_name
        return self._resolve_lane_name_from_afc(unit_name, spool_index)

    def _resolve_lane_name_from_afc(
        self, unit_name: str, spool_index: int
    ) -> Optional[str]:
        """
        Find a lane name by scanning AFC units when the registry has no entry.
        Matches the unit by `oams_name` and the lane by its `unit:slot`
        suffix (slot = spool_index + 1).

        :param unit_name: owning OpenAMS unit name.
        :param spool_index: spool index.
        :return str: lane name or None.
        """
        if spool_index is None:
            return None
        try:
            normalized_index = int(spool_index)
        except (TypeError, ValueError):
            return None
        try:
            afc = self.printer.lookup_object("AFC", None)
        except Exception:
            afc = None
        if (afc is None
            or not hasattr(afc, 'units')):
            return None
        for unit_obj in afc.units.values():
            if not hasattr(unit_obj, 'oams_name'):
                continue
            if unit_obj.oams_name != unit_name:
                continue
            target_slot = normalized_index + 1
            for lane_name, lane_obj in getattr(unit_obj, 'lanes', {}).items():
                lane_unit = getattr(lane_obj, 'unit', None)
                if (lane_unit
                    and ':' in lane_unit):
                    try:
                        slot = int(lane_unit.split(':', 1)[1])
                    except (ValueError, IndexError):
                        continue
                    if slot == target_slot:
                        return lane_name
        return None
