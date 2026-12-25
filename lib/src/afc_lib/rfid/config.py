# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""
A unit's ``rfid_`` options read as the RFID reader's own config section.

A unit turns RFID on in its own section (``rfid: True``) and gives its reader settings there with
a prefix (``rfid_serial``, ``rfid_reader0_lanes``). The readers were written against a section of
their own, so they are handed a :class:`PrefixedConfig` that reads ``<prefix><option>`` from the
unit's section and answers to the reader's old section name.
"""
from __future__ import annotations

import re
from typing import TYPE_CHECKING, Any, Dict, Iterable, List, Optional, Tuple

if TYPE_CHECKING:
    from configfile import ConfigWrapper


class PrefixedConfig:
    """
    Reads ``<prefix><option>`` from a config section, as if ``<option>`` were in a section of its
    own named ``name``.

    An option in ``shared_options`` that the section leaves out or empty is read, unprefixed, from
    the ``shared`` section instead (the decode keys and Spoolman default of ``[AFC_RFID]``).
    """

    def __init__(self, config: "ConfigWrapper", prefix: str, name: str,
                 shared: Optional[Any] = None, shared_options: Iterable[str] = ()) -> None:
        """
        :param config: the section the options are written in
        :param prefix: what each option is written with, such as ``rfid_``
        :param name: the section name the reader answers to, such as ``AFC_BoxTurtle_rfid``
        :param shared: the section unset shared options come from, or None
        :param shared_options: options read from ``shared`` when the section leaves them out
        """
        self._config = config
        self._prefix = prefix
        self._name = name
        self._shared = shared
        self._shared_options = frozenset(shared_options)
        # Klipper's error class, so `raise config.error(...)` is the section's own exception.
        self.error = config.error
        self.fileconfig = getattr(config, "fileconfig", None)

    def get_printer(self) -> Any:
        """:return Any: the printer the section belongs to"""
        return self._config.get_printer()

    def get_name(self) -> str:
        """:return str: the reader's section name"""
        return self._name

    def _source(self, option: str) -> Tuple[Any, str]:
        """
        Where an option is read from.

        :param option: the reader's option name
        :return tuple: (section, option name in it)
        """
        name = self._prefix + option
        if (self._shared is None
            or option not in self._shared_options
            or self._config.get(name, None) not in (None, "")):
            return self._config, name
        return self._shared, option

    def get(self, option: str, *args: Any, **kwargs: Any) -> Any:
        """
        The option's text, as ConfigWrapper.get.

        :param option: the reader's option name
        :return Any: the option's text
        """
        config, name = self._source(option)
        return config.get(name, *args, **kwargs)

    def getint(self, option: str, *args: Any, **kwargs: Any) -> Any:
        """
        The option as an int, as ConfigWrapper.getint.

        :param option: the reader's option name
        :return Any: the option as an int
        """
        config, name = self._source(option)
        return config.getint(name, *args, **kwargs)

    def getfloat(self, option: str, *args: Any, **kwargs: Any) -> Any:
        """
        The option as a float, as ConfigWrapper.getfloat.

        :param option: the reader's option name
        :return Any: the option as a float
        """
        config, name = self._source(option)
        return config.getfloat(name, *args, **kwargs)

    def getboolean(self, option: str, *args: Any, **kwargs: Any) -> Any:
        """
        The option as a bool, as ConfigWrapper.getboolean.

        :param option: the reader's option name
        :return Any: the option as a bool
        """
        config, name = self._source(option)
        return config.getboolean(name, *args, **kwargs)

    def getlist(self, option: str, *args: Any, **kwargs: Any) -> Any:
        """
        The option as a list, as ConfigWrapper.getlist.

        :param option: the reader's option name
        :return Any: the option as a list
        """
        config, name = self._source(option)
        return config.getlist(name, *args, **kwargs)

    def getchoice(self, option: str, *args: Any, **kwargs: Any) -> Any:
        """
        The option as one of its choices, as ConfigWrapper.getchoice.

        :param option: the reader's option name
        :return Any: the option as one of its choices
        """
        config, name = self._source(option)
        return config.getchoice(name, *args, **kwargs)

    def getsection(self, section: str) -> Any:
        """
        :param section: another section's name
        :return Any: that section, for Klipper's load_object
        """
        return self._config.getsection(section)

    def get_prefix_options(self, prefix: str) -> List[str]:
        """
        :param prefix: what the reader's options start with
        :return list: the reader's option names (without this config's prefix) that start with it
        """
        full = self._prefix + prefix
        return [opt[len(self._prefix):] for opt in self._config.get_prefix_options(full)]


#: Options a reader leaves out and takes from [AFC_RFID] instead.
SHARED_OPTIONS = ("bambu_master_key", "creality_key", "creality_encryption_key",
                  "auto_spoolman_create")


def shared_section(config: "ConfigWrapper") -> Optional[Any]:
    """
    :param config: any section of the printer config
    :return Optional[Any]: the ``[AFC_RFID]`` section, or None when the config has none
    """
    fileconfig = getattr(config, "fileconfig", None)
    if (fileconfig is None
        or not fileconfig.has_section("AFC_RFID")):
        return None
    return config.getsection("AFC_RFID")


def unit_reader_config(config: "ConfigWrapper", name: str,
                       prefix: str = "rfid_") -> PrefixedConfig:
    """
    A unit's ``rfid_`` options as its reader's own section, with [AFC_RFID] filling the shared ones.

    :param config: the unit's section
    :param name: the section name the reader answers to, such as ``AFC_BoxTurtle_rfid``
    :param prefix: what the reader's options are written with in the unit's section
    :return PrefixedConfig: the reader's config
    """
    return PrefixedConfig(config, prefix, name, shared=shared_section(config),
                          shared_options=SHARED_OPTIONS)


def reader_indexes(config: "ConfigWrapper", prefix: str = "rfid_reader") -> List[int]:
    """
    The readers a unit's section lists, as ``rfid_reader<n>_<option>``.

    :param config: the unit's section
    :param prefix: what each reader's options start with, before its number
    :return list: the reader numbers, lowest first
    """
    pattern = re.compile(re.escape(prefix) + r"(\d+)_")
    found = set()
    for option in config.get_prefix_options(prefix):
        match = pattern.match(option)
        if match:
            found.add(int(match.group(1)))
    return sorted(found)


def option_name(config: Any, option: str) -> str:
    """
    An option as the printer config has it, for an error message.

    :param config: a reader's PrefixedConfig, or a plain config section
    :param option: the reader's option name
    :return str: the section and the option's name in it
    """
    if isinstance(config, PrefixedConfig):
        config, option = config._source(option)
    return f"[{config.get_name()}] {option}"


#: Every decode key is an AES-128 key: this many hex characters.
KEY_DIGITS = 32


def decode_key(config: Any, option: str) -> Optional[bytes]:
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


def _entries(config: Any, option: str) -> List[str]:
    """
    Split an option that holds a comma-separated list.

    :param config: the reader's config
    :param option: the option's name
    :return list: its entries, blank ones left out
    """
    return [entry.strip() for entry in (config.get(option, "") or "").split(",") if entry.strip()]


def slot_list(config: Any) -> List[int]:
    """
    Read the ``slots`` a reader covers, such as ``0, 1``.

    :param config: the reader's config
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


def lane_slots(config: Any) -> Dict[str, int]:
    """
    Read a ``lane_slot_map``, such as ``lane1:0, lane2:1``.

    :param config: the reader's config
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
