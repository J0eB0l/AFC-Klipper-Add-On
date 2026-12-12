# AFCProject Automated Filament Changer Software
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# This file include code inspired/modified from OpenAms Project. https://github.com/OpenAMSOrg/klipper_openams
# Originally authored by JR Lomas(aka KnightRadiant) and licensed under the MIT license
# Full license text available at: https://mit-license.org/

# This code was updated and contributed by lindnjoe(aka J0eB0l)

"""
OpenAMS lane records and the registry that maps lanes to unit spool bays.
"""

from __future__ import annotations

import threading
from typing import Dict, Optional, Tuple, TYPE_CHECKING

from afc_lib.openams.events import AMSEventBus

if TYPE_CHECKING:
    from afc_lib.utils import AFC_logger
    from klippy import Printer


class LaneInfo:
    """
    Immutable-ish record describing one registered OpenAMS lane.

    Bundles the identifiers and optional hardware associations (FPS, hub, LED,
    custom load/unload commands) used by `LaneRegistry` for lookups.
    """
    def __init__(self, lane_name: str, unit_name: str, spool_index: int, extruder: str,
                 fps_name: Optional[str] = None, hub_name: Optional[str] = None,
                 led_index: Optional[int] = None) -> None:
        """
        Store the lane's identifiers and optional hardware associations.

        :param lane_name: AFC lane name.
        :param unit_name: owning OpenAMS unit name.
        :param spool_index: zero-based spool bay index within the unit.
        :param extruder: extruder name the lane feeds.
        :param fps_name: optional FPS buffer name.
        :param hub_name: optional hub name.
        :param led_index: optional LED index for the lane.
        """
        self.lane_name = lane_name
        self.unit_name = unit_name
        self.spool_index = spool_index
        self.extruder = extruder
        self.fps_name = fps_name
        self.hub_name = hub_name
        self.led_index = led_index

class LaneRegistry:
    """
    Per-printer registry mapping OpenAMS lanes to spools and extruders.

    Maintains lookup indexes (by lane name, by (unit, spool) pair, by extruder)
    so the hardware service can resolve lane identities from firmware events.
    One instance exists per printer object.
    """
    _instances: Dict[int, LaneRegistry] = {}
    _lock = threading.RLock()

    def __init__(self, printer: Printer, logger: Optional[AFC_logger] = None) -> None:
        """
        Initialize empty lane lists and lookup indexes.

        :param printer: Klipper printer object this registry serves.
        :param logger: optional AFC logger instance.
        """
        self.printer: Printer = printer
        self.logger: Optional[AFC_logger] = logger
        self._lanes: list[LaneInfo] = []
        self._by_lane_name: Dict[str, LaneInfo] = {}
        self._by_lane_name_lower: Dict[str, LaneInfo] = {}
        self._by_spool: Dict[Tuple[str, int], LaneInfo] = {}
        self._by_extruder: Dict[str, list[LaneInfo]] = {}
        self.event_bus = AMSEventBus.get_instance(logger=self.logger)

    @classmethod
    def for_printer(cls, printer: Printer, logger: Optional[AFC_logger] = None) -> LaneRegistry:
        """
        Return the registry for a printer, creating it on first use.

        :param printer: Klipper printer object used as the instance key.
        :param logger: optional logger attached/updated on the instance.
        :return LaneRegistry: the per-printer registry singleton.
        """
        with cls._lock:
            key = id(printer)
            if key not in cls._instances:
                cls._instances[key] = cls(printer, logger=logger)
            elif logger is not None:
                cls._instances[key].logger = logger
            return cls._instances[key]

    def register_lane(self, lane_name: str, unit_name: str, spool_index: int, extruder: str, *,
                      fps_name: Optional[str] = None, hub_name: Optional[str] = None,
                      led_index: Optional[int] = None) -> LaneInfo:
        """
        Register (or re-register) a lane and index it for fast lookup.
        Any existing registration for `lane_name` is removed first.

        :param lane_name: AFC lane name.
        :param unit_name: owning OpenAMS unit name.
        :param spool_index: zero-based spool bay index.
        :param extruder: extruder name the lane feeds.
        :param fps_name: optional FPS buffer name.
        :param hub_name: optional hub name.
        :param led_index: optional LED index.
        :return LaneInfo: the newly created lane record.
        """
        with self._lock:
            existing = self._by_lane_name.get(lane_name)
            if existing is not None:
                self._unregister_lane(existing)
            info = LaneInfo(
                lane_name=lane_name, unit_name=unit_name,
                spool_index=spool_index, extruder=extruder,
                fps_name=fps_name, hub_name=hub_name, led_index=led_index
            )
            self._lanes.append(info)
            self._by_lane_name[lane_name] = info
            self._by_lane_name_lower[lane_name.lower()] = info
            self._by_spool[(unit_name, spool_index)] = info
            if extruder not in self._by_extruder:
                self._by_extruder[extruder] = []
            self._by_extruder[extruder].append(info)
            return info

    def _unregister_lane(self, info: LaneInfo) -> None:
        """
        Remove a lane record from all lookup indexes.

        :param info: the LaneInfo record to remove.
        """
        if info in self._lanes:
            self._lanes.remove(info)
        self._by_lane_name.pop(info.lane_name, None)
        self._by_lane_name_lower.pop(info.lane_name.lower(), None)
        self._by_spool.pop((info.unit_name, info.spool_index), None)
        extruder_lanes = self._by_extruder.get(info.extruder, [])
        if info in extruder_lanes:
            extruder_lanes.remove(info)
            if not extruder_lanes:
                self._by_extruder.pop(info.extruder, None)

    def get_by_spool(self, unit_name: str, spool_index: int) -> Optional[LaneInfo]:
        """
        Return the LaneInfo for a (unit, spool) pair, or None.

        :param unit_name: owning OpenAMS unit name.
        :param spool_index: spool bay index.
        :return LaneInfo: matching record or None.
        """
        with self._lock:
            return self._by_spool.get((unit_name, spool_index))

    def resolve_lane_name(self, unit_name: str, spool_index: int) -> Optional[str]:
        """
        Return the lane name for a (unit, spool) pair, or None.

        :param unit_name: owning OpenAMS unit name.
        :param spool_index: spool bay index.
        :return str: lane name or None.
        """
        info = self.get_by_spool(unit_name, spool_index)
        return info.lane_name if info else None
