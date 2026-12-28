# AFCProject Automated Filament Changer
#
# Copyright (C) 2024-2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

from __future__ import annotations

import traceback

from configparser import Error as error
from typing import TYPE_CHECKING, Union

if TYPE_CHECKING:
    from configfile import ConfigWrapper
    from afc_lib.bambu.buffer import AFCBambuBuffer
    from extras.AFC_ACE2_buffer import AFCACEBuffer

try: from afc_lib.buffer import AFCBuffer, AFCFPSBuffer, FPS_PSF_TYPES
except: raise error("Error when trying to import afc_lib.buffer\n{trace}".format(
                    trace=traceback.format_exc()))

def load_config_prefix(config: ConfigWrapper) -> Union[AFCBuffer, AFCFPSBuffer, AFCACEBuffer,
                                                       AFCBambuBuffer]:
    """
    Build the buffer its `type` option names.

    :param config: the [AFC_buffer] config section
    :return AFCBuffer: the buffer object for that type
    """
    buffer_type = config.get("type", "switched")
    if buffer_type == "switched":
        return AFCBuffer(config)

    if (buffer_type in FPS_PSF_TYPES):
        return AFCFPSBuffer(config)

    if buffer_type == "bambu":
        # Bambu AMS buffer: an FPS buffer that also gates on the AMS odometer.
        from afc_lib.bambu.buffer import AFCBambuBuffer
        return AFCBambuBuffer(config)

    if buffer_type == "ace":
        # The ACE 2 Pro's own buffer (AFC_ACE2_buffer.py) as a toolhead load sensor.
        from extras.AFC_ACE2_buffer import AFCACEBuffer
        return AFCACEBuffer(config)

    msg = (f"{buffer_type} not valid, only switched(turtleneck style), FPS_PSF, COMP, "
           f"bambu or ace are valid options")
    raise error(msg)
