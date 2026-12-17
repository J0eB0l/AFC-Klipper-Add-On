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
OpenAMS firmware status and result codes.
"""

from __future__ import annotations

from enum import IntEnum


class OAMSStatus(IntEnum):
    """
    Enumeration of firmware action/status codes reported by the OAMS MCU.

    These values mirror the `action` field of `oams_action_status` MCU
    messages and the local `action_status` used to track in-flight operations.
    """
    LOADING = 0
    UNLOADING = 1
    FORWARD_FOLLOWING = 2
    REVERSE_FOLLOWING = 3
    COASTING = 4
    STOPPED = 5
    CALIBRATING = 6
    ERROR = 7

class OAMSOpCode(IntEnum):
    """
    Enumeration of result/operation codes returned by OAMS firmware actions.

    These values appear in the `code` field of `oams_action_status` messages
    and are returned from load/unload helpers to describe success or the kind of
    failure encountered.
    """
    SUCCESS = 0
    ERROR_UNSPECIFIED = 1
    ERROR_BUSY = 2
    SPOOL_ALREADY_IN_BAY = 3
    NO_SPOOL_IN_BAY = 4
    ERROR_KLIPPER_CALL = 5
    CANCEL = 6


def _oams_enum_name(cls: type, value: int, kind: str) -> str:
    """
    Human-readable name for an OAMSStatus or OAMSOpCode value, from the matching class attribute,
    so STOPPED reads 'stopped' and NO_SPOOL_IN_BAY reads 'no spool in bay'.

    :param value: the code
    :param kind: the word for an unknown code, which reads as '<kind> <value>'
    :return str: the name
    """
    return next(
        (k.replace('_', ' ').lower()
         for k, v in vars(cls).items()
         if isinstance(v, int) and v == value),
        f"{kind} {value}")
