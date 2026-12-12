# AFCProject Automated Filament Changer
#
# Copyright (C) 2024-2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""
Which RFID reader a unit gets when its section says ``rfid: True``.

Each unit type's reader lives in its own module, which offers ``attach(unit, config)``. The unit's
section name says which one.
"""
from __future__ import annotations

import importlib
from typing import TYPE_CHECKING, Any, Dict


if TYPE_CHECKING:
    from configfile import ConfigWrapper

#: Unit section type -> the module whose ``attach`` sets up that unit's reader.
READERS: Dict[str, str] = {
    "AFC_BambuAMS": "afc_lib.bambu.spoolman",
    "AFC_BoxTurtle": "afc_lib.rfid.boxturtle",
    "AFC_BoxTurtleUSB": "afc_lib.rfid.boxturtle",
    "AFC_vivid": "afc_lib.rfid.vivid",
    "AFC_OpenAMS": "afc_lib.rfid.openams",
    "AFC_ACE2": "afc_lib.rfid.ace2",
}


def attach(unit: Any, config: "ConfigWrapper") -> Any:
    """
    Set up the RFID reader for a unit whose section says ``rfid: True``.

    :param unit: the unit being configured
    :param config: the unit's section
    :return Any: the unit's reader object
    """
    kind = config.get_name().split()[0]
    module = READERS.get(kind)
    if module is None:
        error_str = (f"[{config.get_name()}]: 'rfid: True' is set, but {kind} units have no "
                     f"RFID reader. Units with one: {', '.join(sorted(READERS))}.")
        raise config.error(error_str)
    return importlib.import_module(module).attach(unit, config)
