# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Shared RFID decode keys, configured once for every host-side AFC RFID reader
# (ACE 2 Pro, ViViD/BTT MMS), and how the readers parse the options they have in
# common. A reader's own section can override any key.
#
#   [AFC_rfid_keys]
#   bambu_master_key: <32 hex chars>        # enables Bambu tag decode
#   creality_key: <32 hex chars>            # enables Creality CFS decode (both
#   creality_encryption_key: <32 hex chars> # keys required together)
#
# The Snapmaker U1 decodes tags via the OpenRFID daemon, so its keys live in
# OpenRFID's openrfid_user.cfg instead.
from __future__ import annotations
import re
from typing import Dict, List, Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from configfile import ConfigWrapper


#: Every decode key is an AES-128 key: this many hex characters.
KEY_DIGITS = 32


def option_name(config: "ConfigWrapper", option: str) -> str:
    """
    An option as the printer config has it, for an error message.

    :param config: the section the option is in
    :param option: the option's name
    :return str: the section and the option's name
    """
    return f"[{config.get_name()}] {option}"


def decode_key(config: "ConfigWrapper", option: str) -> Optional[bytes]:
    """
    Read a tag decode key.

    :param config: the section the key is read from
    :param option: the key's option name
    :return Optional[bytes]: the 16 bytes of the key, None when it is not set
    :raises config.error: for anything else, without printing the key
    """
    digits = "".join((config.get(option, "") or "").split())
    if not digits:
        return None
    if not re.fullmatch("[0-9a-fA-F]+", digits):
        error_str = (f"{option_name(config, option)} must be {KEY_DIGITS} hex characters, "
                     f"but has other characters in it")
        raise config.error(error_str)
    if len(digits) != KEY_DIGITS:
        error_str = (f"{option_name(config, option)} must be {KEY_DIGITS} hex characters, "
                     f"but has {len(digits)}")
        raise config.error(error_str)
    return bytes.fromhex(digits)


def _entries(config: "ConfigWrapper", option: str) -> List[str]:
    """
    Split an option that holds a comma-separated list.

    :param config: the reader's section
    :param option: the option's name
    :return list: its entries, blank ones left out
    """
    return [entry.strip() for entry in (config.get(option, "") or "").split(",") if entry.strip()]


def slot_list(config: "ConfigWrapper") -> List[int]:
    """
    Read the ``slots`` a reader covers, such as ``0, 1``.

    :param config: the reader's section
    :return list: the slot numbers, as listed
    :raises config.error: for an entry that is not a slot number
    """
    slots = []
    for entry in _entries(config, "slots"):
        if not entry.isdecimal():
            error_str = f"{option_name(config, 'slots')}: {entry!r} is not a slot number"
            raise config.error(error_str)
        slots.append(int(entry))
    return slots


def lane_slots(config: "ConfigWrapper") -> Dict[str, int]:
    """
    Read a ``lane_slot_map``, such as ``lane1:0, lane2:1``.

    :param config: the reader's section
    :return dict: lane name -> slot number
    :raises config.error: for an entry that is not a lane and its slot
    """
    found = {}
    for entry in _entries(config, "lane_slot_map"):
        lane, _, slot = (part.strip() for part in entry.partition(":"))
        if (not lane
            or not slot.isdecimal()):
            error_str = (f"{option_name(config, 'lane_slot_map')}: {entry!r} is not a lane and "
                         f"its slot number, such as lane1:0")
            raise config.error(error_str)
        found[lane] = int(slot)
    return found


class AFC_rfid_keys:
    """Holds the shared RFID decode keys parsed from ``[AFC_rfid_keys]``."""

    def __init__(self, config: "ConfigWrapper") -> None:
        """
        Store the shared RFID decode keys parsed from the config section.

        :param config: Klipper config wrapper for the section.
        """
        self.bambu_master_key = decode_key(config, "bambu_master_key")
        self.creality_key = decode_key(config, "creality_key")
        self.creality_encryption_key = decode_key(config, "creality_encryption_key")


def load_config(config: "ConfigWrapper") -> "AFC_rfid_keys":
    """
    Klipper entry point for the ``[AFC_rfid_keys]`` section, the one shared
    place every host-side RFID reader looks up its decode keys.

    :param config: Klipper config wrapper for the section.
    :return AFC_rfid_keys: The parsed shared-keys object.
    """
    return AFC_rfid_keys(config)
