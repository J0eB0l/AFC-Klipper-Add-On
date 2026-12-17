# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# The one RFID section. It holds what every reader shares, and the Snapmaker
# U1's own reader; a unit's reader is turned on in that unit's section.
#
#   [AFC_RFID]
#   bambu_master_key: <32 hex chars>        # enables Bambu tag decode
#   creality_key: <32 hex chars>            # enables Creality CFS decode (both
#   creality_encryption_key: <32 hex chars> # keys required together)
#   auto_spoolman_create: False             # a reader's default; a unit's own wins
#   u1_reader: True                         # the U1's reader, options as u1_<option>
#
#   [AFC_BoxTurtle Turtle_1]
#   rfid: True                              # this unit's reader, options as rfid_<option>
from __future__ import annotations

import traceback
from typing import TYPE_CHECKING, Any, Optional

from configfile import error

if TYPE_CHECKING:
    from configfile import ConfigWrapper

try: from afc_lib.rfid.config import PrefixedConfig, SHARED_OPTIONS
except:
    error_str = f"Error when trying to import afc_lib.rfid.config\n{traceback.format_exc()}"
    raise error(error_str)


def _hex_key(config: "ConfigWrapper", name: str) -> Optional[bytes]:
    """
    Parse a hex key config value to bytes, or None when unset. Raises a config
    error on a non-hex value so a typo is caught at startup, not on the first read.

    :param config: Klipper config wrapper for the section.
    :param name: Config option name to read.
    :return Optional[bytes]: Parsed key bytes, or None when unset.
    """
    raw = (config.get(name, "") or "").strip()
    if not raw:
        return None
    try:
        return bytes.fromhex(raw)
    except ValueError:
        error_str = f"AFC_RFID: '{name}' must be hex characters, got {raw!r}"
        raise config.error(error_str)


class AFC_RFID:
    """The ``[AFC_RFID]`` section: shared decode keys, the Spoolman default and the U1 reader."""

    def __init__(self, config: "ConfigWrapper") -> None:
        """
        Read the shared options, and start the U1's reader when the section asks for it.

        :param config: Klipper config wrapper for the section.
        """
        self.printer = config.get_printer()
        self.bambu_master_key = _hex_key(config, "bambu_master_key")
        self.creality_key = _hex_key(config, "creality_key")
        self.creality_encryption_key = _hex_key(config, "creality_encryption_key")
        self.auto_spoolman_create = config.getboolean("auto_spoolman_create", False)
        self.u1: Any = None
        if config.getboolean("u1_reader", False):
            from afc_lib.rfid.u1 import AFC_U1_RFID
            self.u1 = AFC_U1_RFID(PrefixedConfig(config, "u1_", "AFC_U1_rfid", shared=config,
                                                 shared_options=SHARED_OPTIONS))
            self.printer.add_object("AFC_U1_rfid", self.u1)
            from afc_lib.rfid.scan import register as register_rfid_scan
            register_rfid_scan(self.printer).add_reader(self.u1)

    def get_status(self, eventtime: Optional[float] = None) -> dict:
        """
        :param eventtime: reactor time (unused)
        :return dict: which keys are set and whether the U1 reader runs
        """
        return {"bambu_key": self.bambu_master_key is not None,
                "creality_keys": (self.creality_key is not None
                                  and self.creality_encryption_key is not None),
                "auto_spoolman_create": self.auto_spoolman_create,
                "u1_reader": self.u1 is not None}


def load_config(config: "ConfigWrapper") -> AFC_RFID:
    """
    Klipper entry point for the ``[AFC_RFID]`` section.

    :param config: Klipper config wrapper for the section.
    :return AFC_RFID: the section's object
    """
    return AFC_RFID(config)
