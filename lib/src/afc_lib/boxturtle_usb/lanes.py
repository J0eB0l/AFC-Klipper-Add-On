# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

"""
Putting a BoxTurtle USB lane's saved spool back on the lane.
"""

from __future__ import annotations

from typing import Any, Dict, TYPE_CHECKING


if TYPE_CHECKING:
    from afc_lib.utils import AFCGcmd
    from extras.AFC_lane import AFCLane


# A lane record's saved fields and the lane attributes PREP puts them on.
RESTORE_FIELDS = (("material", "material"), ("color", "color"), ("filament_name", "filament_name"),
                  ("spool_vendor", "spool_vendor"), ("weight", "weight"),
                  ("density", "filament_density"), ("diameter", "filament_diameter"),
                  ("empty_spool_weight", "empty_spool_weight"), ("bed_temp", "bed_temp"),
                  ("extruder_temp", "extruder_temp"))


def restore_lane(lane: AFCLane, rec: Dict[str, Any], afc: Any, *, gcmd: AFCGcmd) -> None:
    """
    Gives a lane a hot swap slot brings in the saved record PREP gives every lane at a start (all
    but its T# map, which the slot hands out).

    :param lane: The lane
    :param rec: Its saved record, as save_vars writes it
    :param afc: The AFC object
    :param gcmd: Command context Spoolman lookups run through
    """
    if not rec:
        return
    if 'spool_id' in rec:
        lane.spool_id = rec['spool_id']
    lane.filament_id = rec.get('filament_id', '') or ''
    if (afc.spoolman is not None
        and lane.spool_id):
        afc.spool.set_spoolID(lane, lane.spool_id, save_vars=False, gcmd=gcmd)
    else:
        for key, attr in RESTORE_FIELDS:
            if key in rec:
                setattr(lane, attr, rec[key])
        lane.multi_color = rec.get('multi_color_hexes') or []
        lane.color_mode = rec.get('color_mode') or ""
        lane.need_purge = rec.get('need_purge', False)
        for attr in ("bed_temp", "extruder_temp", "weight"):
            value = getattr(lane, attr, None)
            if value in ("", "NONE"):
                setattr(lane, attr, None)
            elif not isinstance(value, float):
                try:
                    setattr(lane, attr, float(value) if value else 0)
                except (TypeError, ValueError):
                    setattr(lane, attr, 0)
    if 'runout_lane' in rec:
        lane.runout_lane = None if rec['runout_lane'] in ('', 'NONE') else rec['runout_lane']
    if 'loaded_to_hub' in rec:
        lane.loaded_to_hub = rec['loaded_to_hub']
    if 'td1_data' in rec:
        lane.td1_data = rec['td1_data']
